/**
 * @file shared.h
 * @brief Dados compartilhados entre o núcleo 0 (aquisição) e o núcleo 1 (rede).
 *
 * Modelo "último valor" (snapshot): a aquisição sobrescreve a cada amostra e a
 * rede lê quando precisa. Não existe fila de amostras, então a queda do link
 * NUNCA causa estouro de memória (requisito do estado E2 / AGUARDA_REDE).
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "prot_fsm.h"

typedef struct {
    uint64_t     sample_idx;      /* amostras desde o início da aquisição */
    int64_t      t_us;            /* esp_timer no instante da amostra      */
    float        irms[3];         /* A RMS (janela deslizante de 1 ciclo)  */
    float        dc_counts[3];    /* média da janela (diagnóstico do V_BIAS) */
    prot_state_t prot_state;
    prot_cause_t prot_cause;
    bool         pickup;
    bool         anomaly;
    bool         valid;           /* janela já cheia */
} meas_snapshot_t;

/* Estatísticas de tempo real (escritas por um único produtor cada). */
typedef struct {
    volatile uint64_t samples;
    volatile uint32_t overruns;         /* amostras perdidas (deadline estourado) */
    volatile uint32_t timer_timeouts;   /* timer não disparou                    */
    volatile uint32_t exec_last_cyc;    /* ciclos de CPU na última amostra       */
    volatile uint32_t exec_max_cyc;     /* pior caso observado (WCET medido)     */
    volatile uint32_t n_pickups;
    volatile uint32_t n_transientes;
    volatile uint32_t n_trips_50;
    volatile uint32_t n_trips_51;
} acq_stats_t;

typedef struct {
    volatile uint32_t tx_ok;
    volatile uint32_t tx_fail;
    volatile uint32_t tx_skipped_nolink;
    volatile uint32_t rx_cmds;
    volatile uint32_t lat_last_us;      /* detecção da transição -> SEND_OK (RNF01) */
    volatile uint32_t lat_max_us;
    volatile uint32_t send_last_us;     /* duração de um envio completo no SPI      */
    volatile uint32_t send_max_us;
    volatile uint32_t ack_count;        /* 100/10 recebidos para esta MU            */
    volatile uint32_t ack_ignored;      /* pacotes na porta 5002 que não eram para nós */
    volatile int32_t  ack_last_cmd;     /* último "comando" recebido                */
    volatile uint32_t ack_delay_us;     /* entrada em TRIP -> chegada do 100/10     */
} net_stats_t;

extern acq_stats_t g_acq_stats;
extern net_stats_t g_net_stats;

/* Instante (esp_timer, µs) da amostra em que ocorreu a última transição de proteção. */
extern volatile int64_t g_prot_transition_t_us;

/* Últimos valores enviados (para o envio por variação) – escrito pela rede. */
extern volatile float g_last_sent_irms[3];
/* true enquanto existe um pedido de envio por variação ainda não atendido. */
extern volatile bool  g_delta_pending;

void shared_publish(const meas_snapshot_t *s);   /* núcleo 0 */
void shared_read(meas_snapshot_t *s);            /* qualquer núcleo */
