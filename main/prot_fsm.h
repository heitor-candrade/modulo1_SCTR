/**
 * @file prot_fsm.h
 * @brief Máquina de estados de PROTEÇÃO (ANSI 50/51) – RF03.
 *
 * C puro, sem ESP-IDF: é executada a cada amostra (7680 Hz) pela tarefa de
 * aquisição e também nos testes de PC (test/host).
 *
 * Estados:
 *   NORMAL  - corrente abaixo do pickup.                 URI 99/1, pickup_ativo=0
 *   PICKUP  - sobrecorrente em avaliação (transiente?).  URI 99/1, pickup_ativo=1
 *   TRIP    - anomalia consolidada (curto/sobrecarga).   URI 99/2, pickup_ativo=1 *
 *   REARME  - corrente voltou ao normal; confirmando.    URI 99/2, pickup_ativo=0
 *
 *   * pickup_ativo = "corrente acima do pickup": em TRIP fica true enquanto a
 *     corrente não cair abaixo do dropout (só importa com a trava ligada, pois
 *     sem trava a queda abaixo do dropout já leva ao REARME).
 *   A URI 99/2 corresponde a prot_anomaly_flag() (TRIP ou REARME).
 *
 * Eventos (gerados a cada amostra a partir da corrente máxima entre as fases):
 *   I_BAIXA        I <  dropout (= pickup * 0,95)
 *   I_HISTERESE    dropout <= I < pickup
 *   I_ACIMA        pickup  <= I < instantânea
 *   I_INST         I >= instantânea (ANSI 50)
 *   TEMPO_51       temporizador/curva do 51 esgotado
 *   TEMPO_REARME   corrente baixa por t_rearme
 *   CMD_RESET      comando remoto de reset (para o modo com trava)
 *
 * A transição é feita por TABELA (estado x evento -> próximo estado), com
 * ações de entrada por estado. Ver prot_fsm.c e o README para o diagrama.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    PROT_NORMAL = 0,
    PROT_PICKUP,
    PROT_TRIP,
    PROT_REARME,
    PROT_NUM_STATES
} prot_state_t;

typedef enum {
    PROT_EV_I_BAIXA = 0,
    PROT_EV_I_HISTERESE,
    PROT_EV_I_ACIMA,
    PROT_EV_I_INST,
    PROT_EV_TEMPO_51,
    PROT_EV_TEMPO_REARME,
    PROT_EV_CMD_RESET,
    PROT_NUM_EVENTS
} prot_event_t;

typedef enum {
    PROT_CAUSE_NONE = 0,
    PROT_CAUSE_50,      /* instantânea */
    PROT_CAUSE_51,      /* temporizada */
} prot_cause_t;

typedef enum {
    PROT_CURVE_DEFINITE = 0,   /* tempo definido (cronômetro do documento de requisitos) */
    PROT_CURVE_IEC_SI,         /* IEC 60255 normal inversa   : 0,14 / (M^0,02 - 1) */
    PROT_CURVE_IEC_VI,         /* IEC 60255 muito inversa    : 13,5 / (M - 1)      */
    PROT_CURVE_IEC_EI,         /* IEC 60255 ext. inversa     : 80   / (M^2 - 1)    */
    PROT_NUM_CURVES
} prot_curve_t;

typedef struct {
    float        i_pickup_a;     /* ANSI 51 pickup (A RMS)                    */
    float        i_inst_a;       /* ANSI 50 (A RMS); <= 0 desabilita o 50      */
    float        dropout_ratio;  /* 0,5..0,99                                 */
    prot_curve_t curve;
    float        t_definite_ms;  /* usado em PROT_CURVE_DEFINITE              */
    float        tms;            /* multiplicador de tempo das curvas IEC     */
    float        t_rearme_ms;    /* tempo de confirmação do rearme            */
    bool         latch;          /* trip travado até CMD_RESET                */
} prot_params_t;

typedef struct {
    /* estado */
    prot_state_t state;
    prot_cause_t cause;
    float        acc_51;          /* progresso do 51: 0..1 (1 = trip)          */
    uint32_t     rearme_cnt;      /* amostras consecutivas em I_BAIXA no REARME */
    uint32_t     state_samples;   /* amostras desde a entrada no estado atual  */
    prot_event_t last_band;       /* faixa de corrente da última amostra       */
    volatile bool reset_req;      /* pedido de reset (vem de outra tarefa)     */

    /* parâmetros e constantes pré-calculadas (evita divisões por amostra) */
    prot_params_t p;
    float    fs_hz;
    float    dt_s;
    float    pickup2, inst2, dropout2;   /* limiares ao quadrado (A^2)     */
    float    definite_inc;               /* dt / t_definido                 */
    float    iec_k_tms_inv;              /* 1/(k*TMS)                       */
    float    iec_half_alpha;             /* alpha/2 (M^a = (I^2/Ip^2)^(a/2)) */
    uint32_t rearme_needed;

    /* estatísticas */
    uint32_t n_pickups;
    uint32_t n_transientes;   /* PICKUP -> NORMAL (transiente dissipado) */
    uint32_t n_trips_50;
    uint32_t n_trips_51;
    float    i_trip_a;        /* corrente no instante do último trip */
} prot_fsm_t;

typedef struct {
    bool         changed;
    prot_state_t from;
    prot_state_t to;
    prot_event_t event;
} prot_result_t;

/** Valida/satura parâmetros. Retorna false se algo foi corrigido. */
bool prot_params_sanitize(prot_params_t *p);

void prot_init(prot_fsm_t *f, const prot_params_t *p, float sample_rate_hz);

/** Troca parâmetros preservando o estado (chamar só do contexto da aquisição). */
void prot_set_params(prot_fsm_t *f, const prot_params_t *p);

/** Pede reset (thread-safe: só escreve uma flag). */
static inline void prot_request_reset(prot_fsm_t *f) { f->reset_req = true; }

/**
 * Executa um passo da máquina (uma amostra).
 * @param i2_max maior corrente RMS^2 entre as fases, em A^2.
 */
prot_result_t prot_step(prot_fsm_t *f, float i2_max);

static inline bool prot_pickup_flag(const prot_fsm_t *f)
{
    return f->state == PROT_PICKUP ||
           (f->state == PROT_TRIP && f->last_band != PROT_EV_I_BAIXA);
}
static inline bool prot_anomaly_flag(const prot_fsm_t *f) { return f->state == PROT_TRIP || f->state == PROT_REARME; }

const char *prot_state_name(prot_state_t s);
const char *prot_event_name(prot_event_t e);
const char *prot_cause_name(prot_cause_t c);   /* "50", "51" ou NULL */
const char *prot_curve_name(prot_curve_t c);
bool        prot_curve_from_name(const char *s, prot_curve_t *out);
