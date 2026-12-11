/**
 * @file packet.h
 * @brief Montagem do pacote de telemetria 99/1 e 99/2 (JSON), no formato
 *        combinado com o Módulo 2 (guia de alinhamento de 03/12/2026).
 *
 * >>> ESTE É O ÚNICO LUGAR QUE PRECISA SER EDITADO PARA MUDAR O FORMATO <<<
 *
 * Transporte: cada pacote vira o payload de UM datagrama UDP (broadcast,
 * porta 5000), enviado pelo socket UDP do W5500. Aqui só se define o conteúdo.
 *
 * Exemplo (99/1):
 * {"URI":"99/1","idMU":1,"seq":1532,"timestamp":18274635,
 *  "rms_fase_a":12.04,"rms_fase_b":12.04,"rms_fase_c":12.04,"pickup_ativo":false}
 *
 *  URI          "99/1" regime normal | "99/2" anomalia (TRIP e REARME).
 *               É a ÚNICA indicação de anomalia: o campo "anomalia" foi retirado
 *               por ser sempre igual à URI (informação redundante).
 *  idMU         inteiro único por MU.
 *  seq          contador de datagramas (só se PKT_INCLUDE_SEQ = 1; pendente).
 *  timestamp    µs desde que a MU ligou, no instante da amostra.
 *  rms_fase_*   ampères RMS. Com CT_COUNT = 1, B e C são cópias da A.
 *  pickup_ativo corrente acima do pickup (true em PICKUP e em TRIP). Não é
 *               redundante com a URI: PICKUP é 99/1 com pickup true, REARME é
 *               99/2 com pickup false.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    int          id_mu;
    uint32_t     seq;
    uint64_t     timestamp_us;  /* instante da amostra (µs desde o boot) */
    float        irms[3];       /* A RMS, fases A/B/C                    */
    bool         anomalia;      /* decide a URI; não vai como campo      */
    bool         pickup_ativo;
} packet_data_t;

#define PKT_URI_NORMAL   "99/1"
#define PKT_URI_ANOMALIA "99/2"

/** Serializa em buf. Retorna o tamanho (sem o '\0') ou -1 se não couber. */
int packet_build_json(char *buf, size_t buflen, const packet_data_t *d);
