/**
 * @file params.h
 * @brief Parâmetros de execução (proteção, tráfego, calibração).
 *
 * params.c       -> lógica pura (padrões, validação, JSON)   [testável no PC]
 * params_store.c -> armazenamento compartilhado + NVS          [ESP-IDF]
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "prot_fsm.h"

typedef struct {
    uint16_t normal_ms;
    uint16_t pickup_ms;
    uint16_t trip_ms;
    uint16_t trip_burst_ms;   /* 0 = rajada sem limite */
    uint16_t trip_slow_ms;
    uint16_t rearme_ms;
    uint16_t tail_ms;         /* cauda de 1 ms ao voltar a NORMAL (0 = sem cauda) */
} tx_periods_t;

typedef struct {
    int           id_mu;          /* idMU do pacote 99/x (1..255)        */
    prot_params_t prot;
    tx_periods_t  tx;
    float         delta_pct;      /* envio imediato por variação (%)      */
    float         delta_min_a;    /* variação mínima absoluta (A)         */
    float         gain[3];        /* calibração por fase (multiplicativo) */
    float         zero_cutoff_a;
} app_params_t;

/* ---- lógica pura ---- */
void params_defaults(app_params_t *p);
void params_sanitize(app_params_t *p);

/**
 * Aplica os campos presentes no JSON de um comando "set" sobre *p.
 * Retorna quantos campos foram reconhecidos.
 */
int  params_apply_json(app_params_t *p, const char *json);

/** Serializa os parâmetros como fragmento JSON (sem chaves externas). */
int  params_to_json(const app_params_t *p, char *buf, size_t len);

/* ---- armazenamento compartilhado (params_store.c) ---- */
void     params_store_init(void);                 /* carrega NVS ou padrões */
void     params_get(app_params_t *out);           /* cópia atômica          */
void     params_set(const app_params_t *in);      /* valida + incrementa geração */
uint32_t params_generation(void);                 /* muda a cada params_set */
bool     params_save_nvs(void);
bool     params_loaded_from_nvs(void);
