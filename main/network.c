/**
 * @file network.c
 * @brief Tarefa de rede – núcleo 1.
 *
 * TODO o tráfego é UDP/IPv4 (sem conexão, sem handshake, sem retransmissão):
 * cada pacote de telemetria é UM datagrama UDP independente, enviado em
 * broadcast. O conteúdo do datagrama é o JSON de packet.c.
 *
 * Política de tráfego (combinada com o Módulo 2, ver README):
 *   - NORMAL                : 1 datagrama 99/1 a cada 100 ms
 *   - PICKUP                : 1 datagrama 99/1 a cada 1 ms
 *   - TRIP e REARME         : 1 datagrama 99/2 a cada 1 ms
 *   - Cauda: ao voltar a NORMAL vindo de PICKUP ou REARME, mais 500 ms a 1 ms
 *     (99/1) antes dos 100 ms. A política está em tx_policy.c (testada no PC).
 *   - Envio IMEDIATO em: transição da máquina de proteção, variação grande de
 *     corrente, mudança de estado do sistema (ex.: link voltou).
 *   - Sem link: nada é enfileirado (o snapshot só guarda o último valor).
 *   - FALHA_HW: NADA é enviado. Sem medição válida não há o que publicar; o
 *     Módulo 2 detecta 300 ms de silêncio e marca a MU como fora da rede.
 *
 * Sockets do W5500 (todos em modo UDP, Sn_MR = 0x02):
 *   0 -> telemetria 99/x (broadcast 255.255.255.255:5000)
 *   1 -> comandos de configuração (UDP porta 5003, resposta unicast ao remetente)
 *   2 -> 100/10 do Módulo 2 (UDP porta 5002): só registro, não muda a cadência
 */
#include "network.h"
#include "app_config.h"
#include "w5500.h"
#include "packet.h"
#include "params.h"
#include "shared.h"
#include "acquisition.h"
#include "supervisor.h"
#include "mini_json.h"
#include "tx_policy.h"

#include "esp_timer.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>

static const char *TAG = "net";

#define SOCK_TELEM   0
#define SOCK_CFG     1
#define SOCK_ACK     2
#define TX_BUF_LEN   512
#define RX_BUF_LEN   512
#define REPLY_LEN    1024
#define FAIL_STREAK_REOPEN  10
#define FAIL_STREAK_FAULT   200

static TaskHandle_t  s_task;
static volatile bool s_eth_ok;
static volatile bool s_link_up;
static volatile bool s_link_reset_req;
static int           s_link_cnt;
static uint32_t      s_seq;
static int64_t       s_next_tx_us;
static int64_t       s_next_link_us;
static int64_t       s_next_health_us;
static int64_t       s_last_send_us;
#define DELTA_MIN_GAP_US 1000
static tx_policy_t   s_pol = { .last = PROT_NORMAL };
static int           s_fail_streak;
static int           s_ver_fail;
static app_params_t  s_par;

/* Motivo de cada envio (uso interno: agenda e medição de latência; não vai no pacote). */
typedef enum { MOT_PERIODICO, MOT_MUDANCA_ESTADO, MOT_VARIACAO, MOT_SISTEMA } motivo_t;
static uint32_t      s_par_gen = UINT32_MAX;

static char s_tx[TX_BUF_LEN];
static char s_rx[RX_BUF_LEN];
static char s_reply[REPLY_LEN];

static const uint8_t s_dst_ip[4] = NET_TELEMETRY_DST_IP;

/* ======================================================================== */
/* Sockets                                                                   */
/* ======================================================================== */
static esp_err_t open_sockets(void)
{
    esp_err_t err = w5500_udp_open(SOCK_TELEM, NET_TELEMETRY_PORT, true);
    if (err == ESP_OK) err = w5500_udp_set_dest(SOCK_TELEM, s_dst_ip, NET_TELEMETRY_PORT);
    if (err == ESP_OK) err = w5500_udp_open(SOCK_CFG, NET_CONFIG_PORT, false);
    if (err == ESP_OK) err = w5500_udp_open(SOCK_ACK, NET_ACK_PORT, true);
    return err;
}

esp_err_t net_hw_init(void)
{
    s_eth_ok = false;
    const w5500_net_cfg_t cfg = {
        .mac  = NET_MAC,
        .ip   = NET_IP,
        .mask = NET_MASK,
        .gw   = NET_GATEWAY,
    };
    esp_err_t err = w5500_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    w5500_lock();
    err = open_sockets();
    w5500_unlock();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "falha ao abrir sockets: %s", esp_err_to_name(err));
        return err;
    }
    s_fail_streak = 0;
    s_ver_fail = 0;
    s_eth_ok = true;
    return ESP_OK;
}

/* ======================================================================== */
/* Link e saúde do W5500                                                     */
/* ======================================================================== */
static void poll_link(int64_t now)
{
    if (now < s_next_link_us) return;
    s_next_link_us = now + NET_LINK_POLL_MS * 1000;

    if (s_link_reset_req) {
        s_link_reset_req = false;
        s_link_up = false;
        s_link_cnt = 0;
    }
    const bool raw = w5500_link_up();
    if (raw != s_link_up) {
        if (++s_link_cnt >= NET_LINK_DEBOUNCE) {
            s_link_up = raw;
            s_link_cnt = 0;
            ESP_LOGW(TAG, "link %s (PHYCFGR=0x%02X)", raw ? "UP" : "DOWN", w5500_phycfgr());
            supervisor_post_event(raw ? SYS_EV_LINK_UP : SYS_EV_LINK_DOWN);
        }
    } else {
        s_link_cnt = 0;
    }
}

static void poll_health(int64_t now)
{
    if (now < s_next_health_us) return;
    s_next_health_us = now + NET_HEALTH_POLL_MS * 1000;

    if (w5500_version() != W5500_VERSION_EXPECTED) {
        if (++s_ver_fail >= 2) {
            ESP_LOGE(TAG, "W5500 parou de responder");
            s_eth_ok = false;
            supervisor_post_event(SYS_EV_FALHA_ETH);
        }
    } else {
        s_ver_fail = 0;
    }
}

/* ======================================================================== */
/* Telemetria                                                                */
/* ======================================================================== */

static void handle_send_result(esp_err_t err)
{
    if (err == ESP_OK) {
        g_net_stats.tx_ok++;
        s_fail_streak = 0;
        return;
    }
    g_net_stats.tx_fail++;
    s_fail_streak++;
    if (s_fail_streak == FAIL_STREAK_REOPEN) {
        ESP_LOGW(TAG, "envios falhando (%s) - reabrindo sockets", esp_err_to_name(err));
        open_sockets();
    } else if (s_fail_streak >= FAIL_STREAK_FAULT) {
        s_eth_ok = false;
        s_fail_streak = 0;
        supervisor_post_event(SYS_EV_FALHA_ETH);
    }
}

static void send_packet(const meas_snapshot_t *s, motivo_t motivo)
{
    const packet_data_t d = {
        .id_mu        = s_par.id_mu,
        .seq          = s_seq++,
        .timestamp_us = (uint64_t)s->t_us,
        .irms         = { s->irms[0], s->irms[1], s->irms[2] },
        .anomalia     = s->anomaly,     /* vira a URI: 99/2 se true, 99/1 se false */
        .pickup_ativo = s->pickup,
    };
    const int len = packet_build_json(s_tx, sizeof(s_tx), &d);
    if (len <= 0) {
        g_net_stats.tx_fail++;
        return;
    }

    const int64_t t0 = esp_timer_get_time();
    const esp_err_t err = w5500_udp_send(SOCK_TELEM, s_tx, (size_t)len, NET_SEND_TIMEOUT_US);
    const int64_t t1 = esp_timer_get_time();

    const uint32_t dur = (uint32_t)(t1 - t0);
    g_net_stats.send_last_us = dur;
    if (dur > g_net_stats.send_max_us) g_net_stats.send_max_us = dur;

    if (err == ESP_OK) {
        for (int i = 0; i < 3; i++) g_last_sent_irms[i] = s->irms[i];
        if (motivo == MOT_MUDANCA_ESTADO) {
            /* RNF01: da amostra que causou a transição até o SEND_OK do W5500 */
            const uint32_t lat = (uint32_t)(t1 - g_prot_transition_t_us);
            g_net_stats.lat_last_us = lat;
            if (lat > g_net_stats.lat_max_us) g_net_stats.lat_max_us = lat;
        }
    }
    handle_send_result(err);
}

static void handle_telemetry(int64_t now, uint32_t bits)
{
    meas_snapshot_t s;
    shared_read(&s);
    if (!s.valid) {
        return;                                   /* janela RMS ainda enchendo */
    }
    tx_policy_update(&s_pol, s.prot_state, now, &s_par.tx);
    const int64_t period_us = (int64_t)tx_policy_period_ms(&s_pol, s.prot_state, now, &s_par.tx) * 1000;

    bool send = false;
    motivo_t motivo = MOT_PERIODICO;
    if (bits & NET_NOTIFY_PROT_CHANGE)      { motivo = MOT_MUDANCA_ESTADO; send = true; }
    else if (bits & NET_NOTIFY_SYS_CHANGE)  { motivo = MOT_SISTEMA;        send = true; }
    else if ((bits & NET_NOTIFY_DELTA) || g_delta_pending) {
        /* Variação grande: imediato, mas no máximo 1 a cada DELTA_MIN_GAP_US
         * (uma rampa de corrente não pode virar rajada contínua). */
        if (now - s_last_send_us >= DELTA_MIN_GAP_US) {
            motivo = MOT_VARIACAO;
            send = true;
        } else if (s_next_tx_us > s_last_send_us + DELTA_MIN_GAP_US) {
            s_next_tx_us = s_last_send_us + DELTA_MIN_GAP_US;   /* sai como periódico logo em seguida */
        }
    }
    if (!send && now >= s_next_tx_us)       { motivo = MOT_PERIODICO;      send = true; }

    if (!send) {
        return;
    }
    send_packet(&s, motivo);
    s_last_send_us = now;
    g_delta_pending = false;

    /* Agenda o próximo periódico. Periódico em dia: grade fixa (sem deriva).
     * Atrasado ou envio por evento: reinicia a contagem a partir de agora. */
    if (motivo == MOT_PERIODICO && (now - s_next_tx_us) < period_us) {
        s_next_tx_us += period_us;
    } else {
        s_next_tx_us = now + period_us;
    }
}

/* ======================================================================== */
/* 100/10 do Módulo 2 (porta 5002)                                          */
/* ======================================================================== */
/* {"URI":"100/10","idMU":1,"comando":0}  ->  comando 0 = curto identificado.
 * Só registra (contador, log, atraso desde a entrada em TRIP). A cadência de
 * envio NÃO muda: o Módulo 2 precisa das amostras de 1 ms depois do trip para
 * conferir a abertura do disjuntor (50BF). Não há resposta.                 */
static void handle_ack(int64_t now)
{
    uint8_t ip[4];
    uint16_t port = 0;
    const int n = w5500_udp_recv(SOCK_ACK, s_rx, sizeof(s_rx), ip, &port);
    if (n <= 0) {
        return;
    }
    char uri[16] = { 0 };
    float id = -1.0f, cmd = -1.0f;
    if (!json_get_string(s_rx, "URI", uri, sizeof(uri)) || strcmp(uri, "100/10") != 0 ||
        !json_get_number(s_rx, "idMU", &id) || (int)(id + 0.5f) != s_par.id_mu) {
        g_net_stats.ack_ignored++;           /* outro pacote ou outra MU */
        return;
    }
    json_get_number(s_rx, "comando", &cmd);

    g_net_stats.ack_count++;
    g_net_stats.ack_last_cmd = (int32_t)cmd;
    const bool em_anomalia = (s_pol.last == PROT_TRIP || s_pol.last == PROT_REARME);
    g_net_stats.ack_delay_us = em_anomalia ? (uint32_t)(now - s_pol.trip_enter_us) : 0;
    ESP_LOGW(TAG, "100/10 recebido de %d.%d.%d.%d (comando %d)%s, %.1f ms apos a entrada em TRIP",
             ip[0], ip[1], ip[2], ip[3], (int)cmd, em_anomalia ? "" : " fora de anomalia",
             g_net_stats.ack_delay_us / 1000.0);
}

/* ======================================================================== */
/* Comandos de configuração (porta 5003)                                     */
/* ======================================================================== */
static int build_status(char *out, size_t len, bool ok, const char *msg)
{
    app_params_t p;
    params_get(&p);
    char pj[600];
    if (params_to_json(&p, pj, sizeof(pj)) < 0) pj[0] = '\0';

    const uint32_t cpu_mhz = 240;
    const int n = snprintf(out, len,
        "{\"ok\":%s,\"msg\":\"%s\",\"versao\":\"%s\",\"sistema\":\"%s\",\"link\":%s,\"tcs\":%d,"
        "\"amostras\":%" PRIu64 ",\"overruns\":%" PRIu32 ",\"wcet_us\":%.1f,\"exec_us\":%.1f,"
        "\"pickups\":%" PRIu32 ",\"transientes\":%" PRIu32 ",\"trips_50\":%" PRIu32 ",\"trips_51\":%" PRIu32 ","
        "\"tx_ok\":%" PRIu32 ",\"tx_falha\":%" PRIu32 ",\"lat_max_us\":%" PRIu32 ",\"envio_max_us\":%" PRIu32 ","
        "\"conf_100_10\":%" PRIu32 ",\"conf_atraso_ms\":%.1f,"
        "\"nvs\":%s,%s}",
        ok ? "true" : "false", msg, FW_VERSION, sys_state_name(supervisor_state()),
        s_link_up ? "true" : "false", CT_COUNT,
        g_acq_stats.samples, g_acq_stats.overruns,
        (double)g_acq_stats.exec_max_cyc / cpu_mhz, (double)g_acq_stats.exec_last_cyc / cpu_mhz,
        g_acq_stats.n_pickups, g_acq_stats.n_transientes, g_acq_stats.n_trips_50, g_acq_stats.n_trips_51,
        g_net_stats.tx_ok, g_net_stats.tx_fail, g_net_stats.lat_max_us, g_net_stats.send_max_us,
        g_net_stats.ack_count, g_net_stats.ack_delay_us / 1000.0,
        params_loaded_from_nvs() ? "true" : "false", pj);
    return (n < 0 || (size_t)n >= len) ? -1 : n;
}

static void handle_command(const char *cmd_json, bool *reboot)
{
    char cmd[16] = { 0 };
    bool ok = true;
    const char *msg = "ok";

    if (!json_get_string(cmd_json, "cmd", cmd, sizeof(cmd))) {
        ok = false;
        msg = "campo cmd ausente";
    } else if (strcmp(cmd, "status") == 0) {
        /* só responde */
    } else if (strcmp(cmd, "set") == 0) {
        app_params_t p;
        params_get(&p);
        if (params_apply_json(&p, cmd_json) > 0) {
            params_set(&p);
            msg = "parametros aplicados (use save para gravar)";
        } else {
            ok = false;
            msg = "nenhum campo reconhecido";
        }
    } else if (strcmp(cmd, "reset") == 0) {
        acq_request_prot_reset();
        msg = "reset da protecao solicitado";
    } else if (strcmp(cmd, "save") == 0) {
        ok = params_save_nvs();
        msg = ok ? "gravado na NVS" : "falha ao gravar NVS";
    } else if (strcmp(cmd, "defaults") == 0) {
        app_params_t p;
        params_defaults(&p);
        params_set(&p);
        msg = "padroes restaurados (use save para gravar)";
    } else if (strcmp(cmd, "reboot") == 0) {
        *reboot = true;
        msg = "reiniciando";
    } else {
        ok = false;
        msg = "comando desconhecido";
    }

    if (build_status(s_reply, sizeof(s_reply), ok, msg) < 0) {
        snprintf(s_reply, sizeof(s_reply), "{\"ok\":%s,\"msg\":\"%s\"}", ok ? "true" : "false", msg);
    }
}

static void handle_rx(void)
{
    uint8_t ip[4];
    uint16_t port = 0;
    const int n = w5500_udp_recv(SOCK_CFG, s_rx, sizeof(s_rx), ip, &port);
    if (n <= 0) {
        return;
    }
    g_net_stats.rx_cmds++;
    ESP_LOGI(TAG, "comando de %d.%d.%d.%d:%u -> %s", ip[0], ip[1], ip[2], ip[3], port, s_rx);

    bool reboot = false;
    handle_command(s_rx, &reboot);
    /* Resposta sem esperar SEND_OK: um ARP lento não pode travar a telemetria. */
    w5500_udp_sendto(SOCK_CFG, ip, port, s_reply, strlen(s_reply), 0);

    if (reboot) {
        w5500_unlock();
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
}

/* ======================================================================== */
/* Tarefa                                                                    */
/* ======================================================================== */
static TickType_t compute_wait(bool active, bool tx_active, int64_t now)
{
    if (!active) {
        return pdMS_TO_TICKS(50);
    }
    int64_t next = s_next_link_us;
    if (s_next_health_us < next) next = s_next_health_us;
    if (tx_active && s_next_tx_us < next) next = s_next_tx_us;
    const int64_t dt = next - now;
    if (dt <= 0) return 0;
    return pdMS_TO_TICKS((dt + 999) / 1000);
}

static void net_task(void *arg)
{
    esp_task_wdt_add(NULL);
    bool active = false, tx_active = false;

    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, compute_wait(active, tx_active, esp_timer_get_time()));
        esp_task_wdt_reset();

        const sys_state_t sys = supervisor_state();
        active = s_eth_ok && (sys == SYS_AGUARDA_REDE || sys == SYS_OPERACIONAL || sys == SYS_FALHA_HW);
        if (!active) {
            tx_active = false;
            continue;
        }
        if (params_generation() != s_par_gen) {
            s_par_gen = params_generation();
            params_get(&s_par);
        }

        w5500_lock();
        const int64_t now = esp_timer_get_time();
        poll_link(now);
        poll_health(now);

        tx_active = s_link_up && sys == SYS_OPERACIONAL;
        if (tx_active) {
            handle_telemetry(now, bits);
        } else if (bits & (NET_NOTIFY_PROT_CHANGE | NET_NOTIFY_DELTA)) {
            /* Sem link: descarta, não enfileira. g_delta_pending continua true de
             * propósito, para a aquisição não re-notificar a cada amostra; ele é
             * limpo no primeiro envio após o link voltar. */
            g_net_stats.tx_skipped_nolink++;
        }
        if (s_eth_ok && s_link_up) {
            handle_ack(now);
            handle_rx();
        }
        w5500_unlock();
    }
}

esp_err_t net_create(void)
{
    BaseType_t ok = xTaskCreatePinnedToCore(net_task, "net", TASK_NET_STACK, NULL,
                                            TASK_NET_PRIO, &s_task, TASK_NET_CORE);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

TaskHandle_t net_task_handle(void)  { return s_task; }
void net_reset_link_state(void)     { s_link_reset_req = true; }
bool net_link_is_up(void)           { return s_link_up; }

void net_notify_sys_change(void)
{
    if (s_task) {
        xTaskNotify(s_task, NET_NOTIFY_SYS_CHANGE, eSetBits);
    }
}
