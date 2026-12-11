/**
 * @file acquisition.h
 * @brief Aquisição determinística (núcleo 0): timer 7680 Hz -> ADC -> RMS -> proteção.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** Bits de notificação enviados à tarefa de rede. */
#define NET_NOTIFY_PROT_CHANGE   (1u << 0)
#define NET_NOTIFY_DELTA         (1u << 1)
#define NET_NOTIFY_SYS_CHANGE    (1u << 2)

typedef struct {
    int   gnd_counts;          /* leitura média do CH3 (deveria ser ~0)   */
    float bias_counts[3];      /* leitura média dos canais de fase (~2048) */
    bool  ok;
} acq_selftest_t;

/** Cria GPIOs de depuração, timer e a tarefa (parada). Chamar uma vez. */
esp_err_t acq_create(TaskHandle_t net_task);

/** Inicializa o VSPI/MCP3208 (idempotente). */
esp_err_t acq_hw_init(void);

/** Autoteste do ADC (com aquisição PARADA). */
esp_err_t acq_selftest(acq_selftest_t *out);

/** Inicia/para a amostragem. A máquina de proteção é reiniciada no start. */
esp_err_t acq_start(void);
void      acq_stop(void);
bool      acq_running(void);

/** Pede reset da proteção (comando remoto). */
void      acq_request_prot_reset(void);

/** Fila de transições de proteção (para log no supervisor). */
typedef struct {
    int64_t t_us;
    uint8_t from, to, event, cause;
    float   i_max_a;
} prot_log_t;

QueueHandle_t acq_prot_log_queue(void);
