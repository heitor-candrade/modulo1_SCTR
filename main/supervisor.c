/**
 * @file supervisor.c
 * @brief Tarefa supervisora (núcleo 1, baixa prioridade).
 *
 * - Fila de eventos -> sys_fsm_dispatch() (uma transição por vez, sem reentrância).
 * - Ações de entrada dos estados fazem o trabalho "pesado" (init de hardware,
 *   autoteste, start/stop da aquisição) e geram o evento de resultado.
 * - LED de status, log das transições de proteção e estatísticas a cada 1 s.
 */
#include "supervisor.h"
#include "app_config.h"
#include "acquisition.h"
#include "network.h"
#include "params.h"
#include "shared.h"
#include "prot_fsm.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include <inttypes.h>

static const char *TAG = "sup";

static sys_fsm_t            s_fsm;
static QueueHandle_t        s_evq;
static volatile sys_state_t s_state = SYS_INIT;
static int                  s_retries;
static int64_t              s_retry_at_us;

/* ======================================================================== */
/* Ações de entrada                                                          */
/* ======================================================================== */
static void enter_init(sys_state_t from, sys_state_t to, sys_event_t ev)
{
    /* E1: carrega parâmetros (NVS ou padrão) */
    params_store_init();
    supervisor_post_event(SYS_EV_PARAMS_OK);
}

static void enter_init_hw(sys_state_t from, sys_state_t to, sys_event_t ev)
{
    /* E3: inicializa barramentos SPI, ADC (com autoteste) e W5500 */
    acq_stop();

    bool ok = true;
    esp_err_t err = acq_hw_init();
    if (err == ESP_OK) {
        acq_selftest_t st;
        err = acq_selftest(&st);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC/condicionamento com falha");
        ok = false;
    }

    err = net_hw_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "W5500 com falha: %s", esp_err_to_name(err));
        ok = false;
    }
    supervisor_post_event(ok ? SYS_EV_HW_OK : SYS_EV_HW_FALHA);
}

static void enter_aguarda_rede(sys_state_t from, sys_state_t to, sys_event_t ev)
{
    /* E2: aquisição e proteção rodam normalmente; só a transmissão fica suspensa. */
    if (from == SYS_INIT_HW) {
        s_retries = 0;
        net_reset_link_state();
        acq_start();
    }
    net_notify_sys_change();
}

static void enter_operacional(sys_state_t from, sys_state_t to, sys_event_t ev)
{
    /* Link presente: o primeiro pacote sai imediatamente com o estado atual. */
    net_notify_sys_change();
}

static void enter_falha_hw(sys_state_t from, sys_state_t to, sys_event_t ev)
{
    acq_stop();
    s_retries++;
    if (s_retries > HW_MAX_RETRIES) {
        ESP_LOGE(TAG, "falha de hardware persistente apos %d tentativas - reiniciando", HW_MAX_RETRIES);
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    }
    s_retry_at_us = esp_timer_get_time() + (int64_t)HW_RETRY_DELAY_MS * 1000;
    ESP_LOGW(TAG, "nova tentativa %d/%d em %d ms", s_retries, HW_MAX_RETRIES, HW_RETRY_DELAY_MS);
    net_notify_sys_change();
}

/* ======================================================================== */
/* LED de status                                                             */
/* ======================================================================== */
/*  INIT/INIT_HW   aceso fixo
 *  AGUARDA_REDE   2 piscadas curtas por segundo
 *  OPERACIONAL    NORMAL: pulso de 50 ms a cada 1 s | PICKUP: 5 Hz
 *                 TRIP: aceso fixo | REARME: 2 Hz
 *  FALHA_HW       1 Hz, 50 %                                             */
static void led_update(int64_t now_us)
{
    const uint32_t ms = (uint32_t)(now_us / 1000);
    meas_snapshot_t s;
    shared_read(&s);
    bool on = false;

    switch (s_state) {
    case SYS_INIT:
    case SYS_INIT_HW:      on = true; break;
    case SYS_AGUARDA_REDE: { const uint32_t t = ms % 1000; on = (t < 60) || (t >= 200 && t < 260); break; }
    case SYS_FALHA_HW:     on = (ms % 1000) < 500; break;
    case SYS_OPERACIONAL:
        switch (s.prot_state) {
        case PROT_PICKUP: on = (ms % 200) < 100; break;
        case PROT_TRIP:   on = true; break;
        case PROT_REARME: on = (ms % 500) < 250; break;
        default:          on = (ms % 1000) < 50; break;
        }
        break;
    default: break;
    }
    gpio_set_level(PIN_LED_STATUS, on);
}

/* ======================================================================== */
/* Logs                                                                      */
/* ======================================================================== */
static void drain_prot_log(void)
{
    prot_log_t lg;
    while (xQueueReceive(acq_prot_log_queue(), &lg, 0) == pdTRUE) {
        const char *cause = prot_cause_name((prot_cause_t)lg.cause);
        ESP_LOGW("prot", "[%" PRId64 " us] %s -> %s (evento %s%s%s) Imax=%.2f A",
                 lg.t_us, prot_state_name((prot_state_t)lg.from), prot_state_name((prot_state_t)lg.to),
                 prot_event_name((prot_event_t)lg.event),
                 (lg.to == PROT_TRIP && cause) ? ", ANSI " : "", (lg.to == PROT_TRIP && cause) ? cause : "",
                 (double)lg.i_max_a);
    }
}

static void log_stats(void)
{
    meas_snapshot_t s;
    shared_read(&s);
    static uint64_t last_samples;
    const uint64_t smp = g_acq_stats.samples;
    const uint64_t rate = smp >= last_samples ? smp - last_samples : smp;
    last_samples = smp;

    ESP_LOGI(TAG, "%s/%s | Ia=%.2f Ib=%.2f Ic=%.2f A | dc=%.0f/%.0f/%.0f | %" PRIu64 " SPS ovr=%" PRIu32
             " exec=%.1f/%.1f us | tx=%" PRIu32 " falha=%" PRIu32 " lat_max=%" PRIu32 " us",
             sys_state_name(s_state), prot_state_name(s.prot_state),
             (double)s.irms[0], (double)s.irms[1], (double)s.irms[2],
             (double)s.dc_counts[0], (double)s.dc_counts[1], (double)s.dc_counts[2],
             rate, g_acq_stats.overruns,
             g_acq_stats.exec_last_cyc / 240.0, g_acq_stats.exec_max_cyc / 240.0,
             g_net_stats.tx_ok, g_net_stats.tx_fail, g_net_stats.lat_max_us);
}

/* ======================================================================== */
/* Tarefa                                                                    */
/* ======================================================================== */
static void supervisor_task(void *arg)
{
    esp_task_wdt_add(NULL);

    sys_fsm_init(&s_fsm);
    s_fsm.on_enter[SYS_INIT]         = enter_init;
    s_fsm.on_enter[SYS_INIT_HW]      = enter_init_hw;
    s_fsm.on_enter[SYS_AGUARDA_REDE] = enter_aguarda_rede;
    s_fsm.on_enter[SYS_OPERACIONAL]  = enter_operacional;
    s_fsm.on_enter[SYS_FALHA_HW]     = enter_falha_hw;

    ESP_LOGI(TAG, "estado inicial: %s", sys_state_name(s_fsm.state));
    enter_init(SYS_INIT, SYS_INIT, SYS_EV_PARAMS_OK);   /* ação de entrada do estado inicial */

    int64_t next_stats = esp_timer_get_time() + STATS_LOG_PERIOD_MS * 1000;

    for (;;) {
        sys_event_t ev;
        if (xQueueReceive(s_evq, &ev, pdMS_TO_TICKS(25)) == pdTRUE) {
            const sys_state_t from = s_fsm.state;
            /* s_state é atualizado ANTES das ações de entrada, para que as outras
             * tarefas já enxerguem o novo modo enquanto a ação executa. */
            const sys_state_t next = sys_fsm_next(from, ev);
            if (next != SYS_NONE) {
                ESP_LOGW(TAG, "%s --%s--> %s", sys_state_name(from), sys_event_name(ev), sys_state_name(next));
                s_state = next;
            } else {
                ESP_LOGD(TAG, "evento %s ignorado em %s", sys_event_name(ev), sys_state_name(from));
            }
            sys_fsm_dispatch(&s_fsm, ev);
        }

        const int64_t now = esp_timer_get_time();
        if (s_fsm.state == SYS_FALHA_HW && now >= s_retry_at_us) {
            s_retry_at_us = INT64_MAX;
            supervisor_post_event(SYS_EV_RETRY);
        }
        drain_prot_log();
        led_update(now);
        if (now >= next_stats) {
            next_stats += STATS_LOG_PERIOD_MS * 1000;
            log_stats();
        }
        esp_task_wdt_reset();
    }
}

esp_err_t supervisor_start(void)
{
    const gpio_config_t led = {
        .pin_bit_mask = 1ULL << PIN_LED_STATUS,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);

    s_evq = xQueueCreate(16, sizeof(sys_event_t));
    BaseType_t ok = xTaskCreatePinnedToCore(supervisor_task, "sup", TASK_SUP_STACK, NULL,
                                            TASK_SUP_PRIO, NULL, TASK_SUP_CORE);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void supervisor_post_event(sys_event_t ev)
{
    if (s_evq && xQueueSend(s_evq, &ev, 0) != pdTRUE) {
        ESP_LOGE(TAG, "fila de eventos cheia, evento %s perdido", sys_event_name(ev));
    }
}

sys_state_t supervisor_state(void)
{
    return s_state;
}
