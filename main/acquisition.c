/**
 * @file acquisition.c
 * @brief Pipeline de aquisição e proteção – núcleo 0, prioridade máxima.
 *
 *   gptimer (40 MHz) ──ISR 7680 Hz──> vTaskNotifyGiveFromISR ──> acq_task
 *
 *   acq_task, a cada amostra (orçamento: 130,2 µs):
 *     1. lê os canais com TC no MCP3208 (~25 µs cada, SPI em polling)
 *        CT_COUNT = 1: só CH0 (fase A); B e C recebem cópia da fase A
 *     2. atualiza a janela deslizante de cada fase (O(1))
 *     3. supervisiona os canais (trilho / V_BIAS fora da faixa)
 *     4. executa um passo da máquina de PROTEÇÃO
 *     5. publica o snapshot para a rede
 *     6. em transição ou variação grande -> notifica a tarefa de rede (núcleo 1)
 *
 *   Sinais de depuração (osciloscópio):
 *     PIN_DBG_SAMPLE  alterna a cada ISR   -> frequência = 3840 Hz (período 260,4 µs) => RF01
 *     PIN_DBG_PROCESS alto durante 1..6    -> largura = tempo de execução por amostra
 */
#include "acquisition.h"
#include "app_config.h"
#include "mcp3208.h"
#include "rms_window.h"
#include "prot_fsm.h"
#include "params.h"
#include "shared.h"
#include "supervisor.h"

#include "driver/gptimer.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "freertos/queue.h"
#include <math.h>
#include <string.h>

static const char *TAG = "acq";

_Static_assert(CT_COUNT == 1 || CT_COUNT == 3, "CT_COUNT deve ser 1 ou 3");

/* ---- timer ---- */
static gptimer_handle_t s_timer;
static uint64_t         s_next_alarm;
static uint32_t         s_frac_acc;
#define TICKS_BASE  (ACQ_TIMER_RES_HZ / SAMPLE_RATE_HZ)   /* 5208 */
#define TICKS_FRAC  (ACQ_TIMER_RES_HZ % SAMPLE_RATE_HZ)   /* 2560 -> +1 tick a cada 3 amostras */

/* ---- tarefas ---- */
static TaskHandle_t  s_acq_task;
static TaskHandle_t  s_net_task;
static QueueHandle_t s_log_q;
static volatile bool s_run;           /* pedido de execução           */
static volatile bool s_active;        /* tarefa efetivamente amostrando */
static volatile bool s_reset_req;
static volatile bool s_fault_reported;
static bool          s_dbg_level;

/* ---- estado do processamento (acesso exclusivo da acq_task) ---- */
static rms_window_t  s_win[ADC_NUM_PHASES];
static prot_fsm_t    s_prot;
static app_params_t  s_par;
static uint32_t      s_par_gen;
static uint32_t      s_rail_run[ADC_NUM_PHASES];
static uint32_t      s_bias_run[ADC_NUM_PHASES];

static const uint8_t s_phase_ch[ADC_NUM_PHASES] = { ADC_CH_PHASE_A, ADC_CH_PHASE_B, ADC_CH_PHASE_C };

/* ======================================================================== */
/* ISR do timer                                                              */
/* ======================================================================== */
static bool IRAM_ATTR on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ctx)
{
    /* Período fracionário exato: 5208 ticks + 1 tick extra a cada 3 amostras
     * (acumulador de Bresenham) -> média de 5208,333 ticks = 130,2083 µs.   */
    uint32_t inc = TICKS_BASE;
    s_frac_acc += TICKS_FRAC;
    if (s_frac_acc >= SAMPLE_RATE_HZ) {
        s_frac_acc -= SAMPLE_RATE_HZ;
        inc++;
    }
    s_next_alarm = edata->alarm_value + inc;
    const gptimer_alarm_config_t cfg = { .alarm_count = s_next_alarm };
    gptimer_set_alarm_action(timer, &cfg);

    s_dbg_level = !s_dbg_level;
    if (s_dbg_level) REG_WRITE(GPIO_OUT_W1TS_REG, 1u << PIN_DBG_SAMPLE);
    else             REG_WRITE(GPIO_OUT_W1TC_REG, 1u << PIN_DBG_SAMPLE);

    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(s_acq_task, &hpw);
    return hpw == pdTRUE;
}

/* ======================================================================== */
/* Processamento de uma amostra                                              */
/* ======================================================================== */
static inline void dbg_process(bool on)
{
    REG_WRITE(on ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << PIN_DBG_PROCESS);
}

static void report_fault(const char *why, int ch)
{
    if (!s_fault_reported) {
        s_fault_reported = true;
        ESP_LOGE(TAG, "falha na aquisicao: %s (fase %c)", why, 'A' + ch);
        supervisor_post_event(SYS_EV_FALHA_AQUISICAO);
    }
}

static void reset_processing(void)
{
    for (int i = 0; i < ADC_NUM_PHASES; i++) {
        rms_window_reset(&s_win[i]);
        s_rail_run[i] = 0;
        s_bias_run[i] = 0;
    }
    params_get(&s_par);
    s_par_gen = params_generation();
    prot_init(&s_prot, &s_par.prot, (float)SAMPLE_RATE_HZ);
    s_fault_reported = false;
    g_delta_pending = false;
}

static void process_sample(uint64_t n)
{
    const uint32_t c0 = esp_cpu_get_cycle_count();
    dbg_process(true);

    /* 0) Parâmetros novos? Aplicados entre amostras, nunca no meio. */
    const uint32_t gen = params_generation();
    if (gen != s_par_gen) {
        s_par_gen = gen;
        params_get(&s_par);
        prot_set_params(&s_prot, &s_par.prot);
    }
    if (s_reset_req) {
        s_reset_req = false;
        prot_request_reset(&s_prot);
    }

    /* 1) Leitura das fases com TC instalado (CT_COUNT = 1 -> só a fase A) */
    int raw[ADC_NUM_PHASES];
    for (int i = 0; i < CT_COUNT; i++) {
        raw[i] = mcp3208_read(s_phase_ch[i]);
    }

    /* 2) Janela deslizante + 3) supervisão dos canais medidos */
    const uint32_t confirm = (uint32_t)(SAMPLE_RATE_HZ * ADC_FAULT_CONFIRM_MS / 1000);
    float ms[ADC_NUM_PHASES];
    float i2max = 0.0f;
    for (int i = 0; i < CT_COUNT; i++) {
        if (raw[i] < 0) {
            report_fault("erro no SPI do ADC", i);
            raw[i] = ADC_MIDSCALE;
        }
        rms_window_push(&s_win[i], raw[i] - ADC_MIDSCALE);

        /* trilho contínuo: canal "morto" (uma falta saturando cruza o meio a cada semiciclo) */
        s_rail_run[i] = (raw[i] <= ADC_RAIL_LOW || raw[i] >= ADC_RAIL_HIGH) ? s_rail_run[i] + 1 : 0;
        /* V_BIAS fora da faixa: amp-op/divisor com problema */
        const float dc = rms_window_mean(&s_win[i]);
        s_bias_run[i] = (fabsf(dc) > ADC_BIAS_TOLERANCE) ? s_bias_run[i] + 1 : 0;
        if (s_rail_run[i] >= confirm) report_fault("canal preso no trilho", i);
        if (s_bias_run[i] >= confirm) report_fault("V_BIAS fora da faixa", i);

        const float g = s_par.gain[i] * AMPS_PER_COUNT;
        ms[i] = rms_window_mean_square(&s_win[i]) * g * g;     /* A^2 */
        if (ms[i] > i2max) i2max = ms[i];
    }
    /* Fases sem TC: cópia literal da fase A (modo de 1 TC combinado com o professor). */
    for (int i = CT_COUNT; i < ADC_NUM_PHASES; i++) {
        ms[i] = ms[0];
    }
    const bool valid = rms_window_full(&s_win[0]);

    /* 4) Máquina de proteção (só com a janela cheia) */
    prot_result_t r = { 0 };
    if (valid) {
        r = prot_step(&s_prot, i2max);
    }

    /* 5) Snapshot */
    const int64_t now = esp_timer_get_time();
    meas_snapshot_t snap = {
        .sample_idx = n,
        .t_us       = now,
        .prot_state = s_prot.state,
        .prot_cause = s_prot.cause,
        .pickup     = prot_pickup_flag(&s_prot),
        .anomaly    = prot_anomaly_flag(&s_prot),
        .valid      = valid,
    };
    for (int i = 0; i < ADC_NUM_PHASES; i++) {
        const float irms = sqrtf(ms[i]);
        snap.irms[i] = (irms < s_par.zero_cutoff_a) ? 0.0f : irms;
        snap.dc_counts[i] = rms_window_mean(&s_win[i < CT_COUNT ? i : 0]);
    }
    shared_publish(&snap);

    /* 6) Eventos para a rede */
    if (r.changed) {
        g_prot_transition_t_us = now;
        xTaskNotify(s_net_task, NET_NOTIFY_PROT_CHANGE, eSetBits);

        g_acq_stats.n_pickups     = s_prot.n_pickups;
        g_acq_stats.n_transientes = s_prot.n_transientes;
        g_acq_stats.n_trips_50    = s_prot.n_trips_50;
        g_acq_stats.n_trips_51    = s_prot.n_trips_51;

        const prot_log_t lg = {
            .t_us = now, .from = r.from, .to = r.to, .event = r.event,
            .cause = s_prot.cause, .i_max_a = sqrtf(i2max),
        };
        xQueueSend(s_log_q, &lg, 0);   /* nunca bloqueia */
    } else if (valid && !g_delta_pending) {
        /* envio imediato por variação grande */
        for (int i = 0; i < ADC_NUM_PHASES; i++) {
            const float last = g_last_sent_irms[i];
            float thr = last * s_par.delta_pct * 0.01f;
            if (thr < s_par.delta_min_a) thr = s_par.delta_min_a;
            if (fabsf(snap.irms[i] - last) > thr) {
                g_delta_pending = true;
                xTaskNotify(s_net_task, NET_NOTIFY_DELTA, eSetBits);
                break;
            }
        }
    }

    dbg_process(false);
    const uint32_t cyc = esp_cpu_get_cycle_count() - c0;
    g_acq_stats.exec_last_cyc = cyc;
    if (cyc > g_acq_stats.exec_max_cyc) g_acq_stats.exec_max_cyc = cyc;
}

/* ======================================================================== */
/* Tarefa                                                                    */
/* ======================================================================== */
static void acq_task(void *arg)
{
    uint64_t n = 0;
    bool bus_held = false;

    for (;;) {
        const uint32_t pending = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));

        if (!s_run) {
            if (bus_held) {
                mcp3208_release_bus();
                bus_held = false;
            }
            s_active = false;
            continue;
        }
        if (!bus_held) {
            /* O VSPI é exclusivo do ADC: segurar o barramento elimina a
             * arbitragem do driver a cada transação (menos latência/jitter). */
            mcp3208_acquire_bus();
            bus_held = true;
            reset_processing();
            n = 0;
        }
        s_active = true;

        if (pending == 0) {
            g_acq_stats.timer_timeouts++;
            report_fault("timer de amostragem parado", 0);
            continue;
        }
        if (pending > 1) {
            /* Mais de uma ISR desde a última amostra = deadline perdido. */
            g_acq_stats.overruns += pending - 1;
        }
        process_sample(n++);
        g_acq_stats.samples = n;
    }
}

/* ======================================================================== */
/* API                                                                       */
/* ======================================================================== */
esp_err_t acq_create(TaskHandle_t net_task)
{
    s_net_task = net_task;
    s_log_q = xQueueCreate(16, sizeof(prot_log_t));

    const gpio_config_t dbg = {
        .pin_bit_mask = (1ULL << PIN_DBG_SAMPLE) | (1ULL << PIN_DBG_PROCESS),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&dbg);
    gpio_set_level(PIN_DBG_SAMPLE, 0);
    gpio_set_level(PIN_DBG_PROCESS, 0);

    BaseType_t ok = xTaskCreatePinnedToCore(acq_task, "acq", TASK_ACQ_STACK, NULL,
                                            TASK_ACQ_PRIO, &s_acq_task, TASK_ACQ_CORE);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    /* O ISR do gptimer é alocado no núcleo de quem chama gptimer_new_timer/enable.
     * Este código roda no app_main (núcleo 0) -> ISR no mesmo núcleo da acq_task. */
    const gptimer_config_t tcfg = {
        .clk_src       = GPTIMER_CLK_SRC_DEFAULT,
        .direction     = GPTIMER_COUNT_UP,
        .resolution_hz = ACQ_TIMER_RES_HZ,
        .intr_priority = 3,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &s_timer));
    const gptimer_event_callbacks_t cbs = { .on_alarm = on_alarm };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(s_timer));
    return ESP_OK;
}

esp_err_t acq_hw_init(void)
{
    return mcp3208_init();
}

esp_err_t acq_selftest(acq_selftest_t *out)
{
    memset(out, 0, sizeof(*out));
    if (s_run) {
        return ESP_ERR_INVALID_STATE;
    }
    const int N = 256;   /* 2 ciclos de 60 Hz a ~7,7 kHz */
    int64_t gnd = 0, sum[ADC_NUM_PHASES] = { 0 };
    int rail[ADC_NUM_PHASES] = { 0 };

    mcp3208_acquire_bus();
    for (int k = 0; k < N; k++) {
        const int g = mcp3208_read(ADC_CH_GND_REF);
        gnd += (g < 0) ? ADC_FULL_SCALE : g;
        for (int i = 0; i < CT_COUNT; i++) {
            int v = mcp3208_read(s_phase_ch[i]);
            if (v < 0) v = 0;
            sum[i] += v;
            if (v <= ADC_RAIL_LOW || v >= ADC_RAIL_HIGH) rail[i]++;
        }
        esp_rom_delay_us(100);
    }
    mcp3208_release_bus();

    out->gnd_counts = (int)(gnd / N);
    bool ok = out->gnd_counts <= ADC_GND_TOLERANCE;   /* CH3 aterrado precisa ler ~0 */
    if (!ok) {
        ESP_LOGE(TAG, "autoteste: CH3 (GND) leu %d contagens - SPI/ADC suspeito", out->gnd_counts);
    }
    for (int i = 0; i < ADC_NUM_PHASES; i++) {
        if (i >= CT_COUNT) {
            out->bias_counts[i] = out->bias_counts[0];   /* fase copiada: não há TC para testar */
            continue;
        }
        out->bias_counts[i] = (float)sum[i] / N;
        const bool bias_ok = fabsf(out->bias_counts[i] - ADC_MIDSCALE) <= ADC_BIAS_TOLERANCE;
        const bool rail_ok = rail[i] < N;    /* todas no trilho = canal morto */
        if (!bias_ok || !rail_ok) {
            ESP_LOGE(TAG, "autoteste: fase %c media=%.0f (esperado ~%d) - verifique V_BIAS/amp-op/trilha ADC_CH%d",
                     'A' + i, out->bias_counts[i], ADC_MIDSCALE, s_phase_ch[i]);
            ok = false;
        }
    }
    out->ok = ok;
    ESP_LOGI(TAG, "autoteste ADC: GND=%d  A=%.0f  B=%.0f  C=%.0f  -> %s",
             out->gnd_counts, out->bias_counts[0], out->bias_counts[1], out->bias_counts[2],
             ok ? "OK" : "FALHA");
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t acq_start(void)
{
    if (s_run) {
        return ESP_OK;
    }
    s_frac_acc = 0;
    s_next_alarm = TICKS_BASE;
    gptimer_set_raw_count(s_timer, 0);
    const gptimer_alarm_config_t cfg = { .alarm_count = s_next_alarm };
    gptimer_set_alarm_action(s_timer, &cfg);
    s_run = true;
    xTaskNotifyGive(s_acq_task);          /* acorda a tarefa para pegar o barramento */
    vTaskDelay(pdMS_TO_TICKS(2));
    esp_err_t err = gptimer_start(s_timer);
    ESP_LOGI(TAG, "aquisicao iniciada: %d SPS/fase, janela %d amostras, %d TC(s)%s", SAMPLE_RATE_HZ,
             RMS_WINDOW_SAMPLES, CT_COUNT, CT_COUNT == 1 ? " - fases B e C copiadas da A" : "");
    return err;
}

void acq_stop(void)
{
    if (!s_run) {
        return;
    }
    gptimer_stop(s_timer);
    s_run = false;
    /* espera a tarefa soltar o barramento (no máx. ~1 timeout da notificação) */
    for (int i = 0; i < 10 && s_active; i++) {
        xTaskNotifyGive(s_acq_task);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGW(TAG, "aquisicao parada");
}

bool acq_running(void)
{
    return s_run;
}

void acq_request_prot_reset(void)
{
    s_reset_req = true;
}

QueueHandle_t acq_prot_log_queue(void)
{
    return s_log_q;
}
