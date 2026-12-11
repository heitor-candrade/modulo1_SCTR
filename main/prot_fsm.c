/**
 * @file prot_fsm.c
 * @brief Implementação da máquina de estados de proteção (ver prot_fsm.h).
 */
#include "prot_fsm.h"
#include <math.h>
#include <string.h>
#include <float.h>

/* ------------------------------------------------------------------------- */
/* Tabela de transições: PROX_ESTADO[estado][evento]                          */
/* ------------------------------------------------------------------------- */
#define N PROT_NORMAL
#define P PROT_PICKUP
#define T PROT_TRIP
#define R PROT_REARME

static const prot_state_t s_next[PROT_NUM_STATES][PROT_NUM_EVENTS] = {
    /*            I_BAIXA I_HIST I_ACIMA I_INST TEMPO_51 T_REARME CMD_RESET */
    /* NORMAL */ {  N,      N,     P,      T,     N,       N,       N },
    /* PICKUP */ {  N,      P,     P,      T,     T,       P,       P },
    /* TRIP   */ {  R,      T,     T,      T,     T,       T,       R },
    /* REARME */ {  R,      R,     P,      T,     R,       N,       R },
};

#undef N
#undef P
#undef T
#undef R

/* Guardas: condições extras que podem BLOQUEAR uma transição da tabela. */
static bool guard_allows(const prot_fsm_t *f, prot_state_t to, prot_event_t ev, bool current_low)
{
    if (f->state == PROT_TRIP && to == PROT_REARME) {
        if (ev == PROT_EV_I_BAIXA) {
            return !f->p.latch;          /* com trava, só sai do TRIP por comando */
        }
        if (ev == PROT_EV_CMD_RESET) {
            return current_low;          /* reset só é aceito com a falta eliminada */
        }
    }
    return true;
}

/* ------------------------------------------------------------------------- */
/* Ações de entrada de cada estado                                            */
/* ------------------------------------------------------------------------- */
static void on_enter(prot_fsm_t *f, prot_state_t from, prot_event_t ev, float i2)
{
    f->state_samples = 0;
    switch (f->state) {
    case PROT_NORMAL:
        if (from == PROT_PICKUP) {
            f->n_transientes++;          /* "o transiente dissipou-se" */
        }
        f->cause  = PROT_CAUSE_NONE;
        f->acc_51 = 0.0f;
        break;
    case PROT_PICKUP:
        f->acc_51 = 0.0f;                /* dispara o cronômetro do 51 */
        f->n_pickups++;
        break;
    case PROT_TRIP:
        if (from != PROT_TRIP) {
            if (ev == PROT_EV_I_INST) {
                f->cause = PROT_CAUSE_50;
                f->n_trips_50++;
            } else {
                f->cause = PROT_CAUSE_51;
                f->n_trips_51++;
            }
            f->i_trip_a = sqrtf(i2);
        }
        break;
    case PROT_REARME:
        f->rearme_cnt = 0;
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------------- */
/* Parâmetros                                                                 */
/* ------------------------------------------------------------------------- */
static float clampf(float v, float lo, float hi)
{
    if (!(v == v)) return lo;            /* NaN */
    return v < lo ? lo : (v > hi ? hi : v);
}

bool prot_params_sanitize(prot_params_t *p)
{
    prot_params_t o = *p;
    p->i_pickup_a    = clampf(p->i_pickup_a, 0.5f, 500.0f);
    p->dropout_ratio = clampf(p->dropout_ratio, 0.50f, 0.99f);
    if (p->i_inst_a > 0.0f && p->i_inst_a <= p->i_pickup_a) {
        p->i_inst_a = p->i_pickup_a * 1.5f;   /* 50 precisa ficar acima do 51 */
    }
    if (p->i_inst_a > 1000.0f) p->i_inst_a = 1000.0f;
    if ((unsigned)p->curve >= PROT_NUM_CURVES) p->curve = PROT_CURVE_DEFINITE;
    p->t_definite_ms = clampf(p->t_definite_ms, 1.0f, 60000.0f);
    p->tms           = clampf(p->tms, 0.01f, 10.0f);
    p->t_rearme_ms   = clampf(p->t_rearme_ms, 0.0f, 60000.0f);
    return memcmp(&o, p, sizeof(o)) == 0;
}

static void precompute(prot_fsm_t *f)
{
    const prot_params_t *p = &f->p;
    f->pickup2  = p->i_pickup_a * p->i_pickup_a;
    f->dropout2 = f->pickup2 * p->dropout_ratio * p->dropout_ratio;
    f->inst2    = (p->i_inst_a > 0.0f) ? p->i_inst_a * p->i_inst_a : FLT_MAX;
    f->definite_inc  = f->dt_s / (p->t_definite_ms * 1e-3f);
    f->rearme_needed = (uint32_t)(p->t_rearme_ms * 1e-3f * f->fs_hz + 0.5f);

    float k = 0.14f, alpha = 0.02f;
    switch (p->curve) {
    case PROT_CURVE_IEC_VI: k = 13.5f; alpha = 1.0f; break;
    case PROT_CURVE_IEC_EI: k = 80.0f; alpha = 2.0f; break;
    default: break;
    }
    f->iec_k_tms_inv  = 1.0f / (k * p->tms);
    f->iec_half_alpha = alpha * 0.5f;
}

void prot_init(prot_fsm_t *f, const prot_params_t *p, float sample_rate_hz)
{
    memset(f, 0, sizeof(*f));
    f->fs_hz = sample_rate_hz;
    f->dt_s  = 1.0f / sample_rate_hz;
    f->p     = *p;
    prot_params_sanitize(&f->p);
    precompute(f);
    f->state = PROT_NORMAL;
    f->cause = PROT_CAUSE_NONE;
}

void prot_set_params(prot_fsm_t *f, const prot_params_t *p)
{
    f->p = *p;
    prot_params_sanitize(&f->p);
    precompute(f);
}

/* Incremento do integrador do 51 para uma amostra (só chamado com I >= pickup). */
static inline float inc_51(const prot_fsm_t *f, float i2)
{
    if (f->p.curve == PROT_CURVE_DEFINITE) {
        return f->definite_inc;
    }
    /* t_op = TMS*k / (M^a - 1)  ->  inc = dt / t_op = dt*(M^a - 1)/(k*TMS)
     * Integrar dt/t_op(I(t)) até 1 emula o disco de indução: funciona mesmo
     * com corrente variando durante a falta.                                 */
    const float ratio = i2 / f->pickup2;                 /* M^2 >= 1 */
    const float ma = powf(ratio, f->iec_half_alpha);     /* M^alpha  */
    float inc = f->dt_s * (ma - 1.0f) * f->iec_k_tms_inv;
    return inc > 0.0f ? inc : 0.0f;
}

/* ------------------------------------------------------------------------- */
/* Passo da máquina                                                           */
/* ------------------------------------------------------------------------- */
prot_result_t prot_step(prot_fsm_t *f, float i2)
{
    prot_result_t r = { .changed = false, .from = f->state, .to = f->state, .event = PROT_EV_I_BAIXA };

    /* 1) Classificação da corrente em faixas */
    prot_event_t band;
    if (i2 >= f->inst2)          band = PROT_EV_I_INST;
    else if (i2 >= f->pickup2)   band = PROT_EV_I_ACIMA;
    else if (i2 >= f->dropout2)  band = PROT_EV_I_HISTERESE;
    else                         band = PROT_EV_I_BAIXA;
    f->last_band = band;

    /* 2) Atividades "do" do estado atual (temporizadores) */
    if (f->state_samples < UINT32_MAX) f->state_samples++;
    if (f->state == PROT_PICKUP && (band == PROT_EV_I_ACIMA || band == PROT_EV_I_INST)) {
        f->acc_51 += inc_51(f, i2);          /* na histerese o cronômetro congela */
    } else if (f->state == PROT_REARME) {
        f->rearme_cnt = (band == PROT_EV_I_BAIXA) ? f->rearme_cnt + 1 : 0;
    }

    /* 3) Seleção do evento (ordem = prioridade) */
    const bool reset = f->reset_req;
    f->reset_req = false;                    /* pedido é consumido neste passo */

    prot_event_t ev;
    if (band == PROT_EV_I_INST)                                          ev = PROT_EV_I_INST;
    else if (f->state == PROT_PICKUP && f->acc_51 >= 1.0f)               ev = PROT_EV_TEMPO_51;
    else if (f->state == PROT_REARME && f->rearme_cnt >= f->rearme_needed) ev = PROT_EV_TEMPO_REARME;
    else if (reset)                                                      ev = PROT_EV_CMD_RESET;
    else                                                                 ev = band;
    r.event = ev;

    /* 4) Transição pela tabela + guarda */
    const prot_state_t next = s_next[f->state][ev];
    if (next != f->state && guard_allows(f, next, ev, band == PROT_EV_I_BAIXA)) {
        const prot_state_t from = f->state;
        f->state = next;
        on_enter(f, from, ev, i2);
        r.changed = true;
        r.to = next;
    }
    return r;
}

/* ------------------------------------------------------------------------- */
/* Nomes                                                                      */
/* ------------------------------------------------------------------------- */
const char *prot_state_name(prot_state_t s)
{
    static const char *n[] = { "NORMAL", "PICKUP", "TRIP", "REARME" };
    return (unsigned)s < PROT_NUM_STATES ? n[s] : "?";
}

const char *prot_event_name(prot_event_t e)
{
    static const char *n[] = { "I_BAIXA", "I_HISTERESE", "I_ACIMA", "I_INST",
                               "TEMPO_51", "TEMPO_REARME", "CMD_RESET" };
    return (unsigned)e < PROT_NUM_EVENTS ? n[e] : "?";
}

const char *prot_cause_name(prot_cause_t c)
{
    return c == PROT_CAUSE_50 ? "50" : (c == PROT_CAUSE_51 ? "51" : NULL);
}

static const char *s_curve_names[PROT_NUM_CURVES] = { "DT", "SI", "VI", "EI" };

const char *prot_curve_name(prot_curve_t c)
{
    return (unsigned)c < PROT_NUM_CURVES ? s_curve_names[c] : "?";
}

bool prot_curve_from_name(const char *s, prot_curve_t *out)
{
    for (int i = 0; i < PROT_NUM_CURVES; i++) {
        if (strcmp(s, s_curve_names[i]) == 0) {
            *out = (prot_curve_t)i;
            return true;
        }
    }
    return false;
}
