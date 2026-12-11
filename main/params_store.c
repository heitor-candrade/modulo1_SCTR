/**
 * @file params_store.c
 * @brief Cópia compartilhada dos parâmetros (entre núcleos) + persistência NVS.
 *
 * Quem escreve: tarefa de rede (comando "set") e supervisor (boot).
 * Quem lê:      tarefa de aquisição (núcleo 0) detecta mudança pelo contador de
 *               geração e aplica os novos parâmetros ENTRE duas amostras, de forma
 *               atômica (nunca no meio do processamento de uma amostra).
 */
#include "params.h"
#include "freertos/FreeRTOS.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "params";

#define NVS_NS        "modulo1"
#define NVS_KEY       "params"
#define PARAMS_MAGIC  0x4D310003u   /* muda se a struct mudar -> ignora NVS antiga */

typedef struct {
    uint32_t     magic;
    app_params_t p;
} params_blob_t;

static app_params_t      s_params;
static volatile uint32_t s_gen;
static bool              s_from_nvs;
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;

void params_store_init(void)
{
    app_params_t p;
    params_defaults(&p);
    s_from_nvs = false;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        params_blob_t blob;
        size_t len = sizeof(blob);
        if (nvs_get_blob(h, NVS_KEY, &blob, &len) == ESP_OK &&
            len == sizeof(blob) && blob.magic == PARAMS_MAGIC) {
            p = blob.p;
            s_from_nvs = true;
        }
        nvs_close(h);
    }
    params_sanitize(&p);
    params_set(&p);
    ESP_LOGI(TAG, "parametros carregados (%s)", s_from_nvs ? "NVS" : "padrao");
}

void params_get(app_params_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_params;
    portEXIT_CRITICAL(&s_mux);
}

void params_set(const app_params_t *in)
{
    app_params_t p = *in;
    params_sanitize(&p);
    portENTER_CRITICAL(&s_mux);
    s_params = p;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

uint32_t params_generation(void)
{
    return s_gen;
}

bool params_loaded_from_nvs(void)
{
    return s_from_nvs;
}

bool params_save_nvs(void)
{
    params_blob_t blob = { .magic = PARAMS_MAGIC };
    params_get(&blob.p);

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_blob(h, NVS_KEY, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGI(TAG, "gravacao NVS: %s", esp_err_to_name(err));
    return err == ESP_OK;
}
