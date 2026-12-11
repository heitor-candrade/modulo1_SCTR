/**
 * @file main.c
 * @brief Módulo 1 – IED de medição contínua de corrente trifásica (Merging Unit).
 *
 * Arquitetura de execução (FreeRTOS, ESP32 dual-core):
 *
 *   Núcleo 0                                   Núcleo 1
 *   ───────────────────────────────            ──────────────────────────────────
 *   ISR gptimer 7680 Hz (nível 3)              net_task  (prio 22)
 *     └─> acq_task (prio 24)                     telemetria UDP, link, comandos
 *          ADC -> RMS -> PROTEÇÃO  ──notify──>  sup_task  (prio 5)
 *          snapshot (spinlock)                    máquina de estados do SISTEMA,
 *                                                 LED, logs
 *
 *   Barramentos independentes: VSPI = MCP3208 (só a acq_task usa),
 *                              HSPI = W5500   (net_task e supervisor, com mutex).
 */
#include "app_config.h"
#include "acquisition.h"
#include "network.h"
#include "supervisor.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "Modulo 1 - IED de medicao trifasica  fw v%s", FW_VERSION);
    ESP_LOGI(TAG, "Amostragem %d SPS/fase (%d amostras/ciclo @ %d Hz), %.4f A/contagem",
             SAMPLE_RATE_HZ, SAMPLES_PER_CYCLE, GRID_FREQ_HZ, (double)AMPS_PER_COUNT);
    ESP_LOGI(TAG, "TCs instalados: %d%s | telemetria UDP broadcast porta %d", CT_COUNT,
             CT_COUNT == 1 ? " (fases B e C = copia da fase A)" : "", NET_TELEMETRY_PORT);
    ESP_LOGI(TAG, "Pinos ADC(VSPI) SCLK=%d MISO=%d MOSI=%d CS=%d | ETH(HSPI) SCLK=%d MISO=%d MOSI=%d CS=%d RST=%d",
             PIN_ADC_SCLK, PIN_ADC_MISO, PIN_ADC_MOSI, PIN_ADC_CS,
             PIN_ETH_SCLK, PIN_ETH_MISO, PIN_ETH_MOSI, PIN_ETH_CS, PIN_ETH_RST);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* Ordem importa: a rede existe antes da aquisição (que a notifica), e o
     * supervisor por último (ele dispara a máquina de estados do sistema).
     * acq_create roda aqui no núcleo 0 -> ISR do timer fica no núcleo 0.   */
    ESP_ERROR_CHECK(net_create());
    ESP_ERROR_CHECK(acq_create(net_task_handle()));
    ESP_ERROR_CHECK(supervisor_start());
}
