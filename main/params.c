#include "params.h"
#include "app_config.h"
#include "mini_json.h"
#include <string.h>
#include <stdio.h>

static uint16_t clamp_u16(float v, uint16_t lo, uint16_t hi)
{
    if (!(v == v) || v < lo) return lo;
    if (v > hi) return hi;
    return (uint16_t)(v + 0.5f);
}

static float clampf(float v, float lo, float hi)
{
    if (!(v == v)) return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

void params_defaults(app_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->id_mu = MU_ID_DEFAULT;

    p->prot.i_pickup_a    = PROT_I_PICKUP_A;
    p->prot.i_inst_a      = PROT_I_INST_A;
    p->prot.dropout_ratio = PROT_DROPOUT_RATIO;
    p->prot.curve         = PROT_CURVE_DEFAULT;
    p->prot.t_definite_ms = PROT_T_DEFINITE_MS;
    p->prot.tms           = PROT_TMS_DEFAULT;
    p->prot.t_rearme_ms   = PROT_T_REARME_MS;
    p->prot.latch         = PROT_LATCH_DEFAULT;

    p->tx.normal_ms     = TX_PERIOD_NORMAL_MS;
    p->tx.pickup_ms     = TX_PERIOD_PICKUP_MS;
    p->tx.trip_ms       = TX_PERIOD_TRIP_MS;
    p->tx.trip_burst_ms = TX_TRIP_BURST_MS;
    p->tx.trip_slow_ms  = TX_PERIOD_TRIP_SLOW_MS;
    p->tx.rearme_ms     = TX_PERIOD_REARME_MS;
    p->tx.tail_ms       = TX_TAIL_MS;

    p->delta_pct     = TX_DELTA_PCT_DEFAULT;
    p->delta_min_a   = TX_DELTA_MIN_A_DEFAULT;
    p->gain[0] = p->gain[1] = p->gain[2] = 1.0f;
    p->zero_cutoff_a = PROT_ZERO_CUTOFF_A;
}

void params_sanitize(app_params_t *p)
{
    if (p->id_mu < 1 || p->id_mu > 255) {
        p->id_mu = MU_ID_DEFAULT;
    }
    prot_params_sanitize(&p->prot);

    p->tx.normal_ms     = clamp_u16(p->tx.normal_ms, 1, 60000);
    p->tx.pickup_ms     = clamp_u16(p->tx.pickup_ms, 1, 60000);
    p->tx.trip_ms       = clamp_u16(p->tx.trip_ms, 1, 60000);
    p->tx.trip_burst_ms = clamp_u16(p->tx.trip_burst_ms, 0, 60000);
    p->tx.trip_slow_ms  = clamp_u16(p->tx.trip_slow_ms, 1, 60000);
    p->tx.rearme_ms     = clamp_u16(p->tx.rearme_ms, 1, 60000);
    p->tx.tail_ms       = clamp_u16(p->tx.tail_ms, 0, 60000);

    p->delta_pct   = clampf(p->delta_pct, 0.0f, 1000.0f);
    p->delta_min_a = clampf(p->delta_min_a, 0.0f, 1000.0f);
    for (int i = 0; i < 3; i++) {
        p->gain[i] = clampf(p->gain[i], 0.5f, 2.0f);
    }
    p->zero_cutoff_a = clampf(p->zero_cutoff_a, 0.0f, 5.0f);
}

int params_apply_json(app_params_t *p, const char *js)
{
    int n = 0;
    float f;
    bool b;
    char s[16];

    if (json_get_number(js, "idMU", &f))              { p->id_mu = (int)(f + 0.5f); n++; }
    if (json_get_number(js, "i_pickup", &f))          { p->prot.i_pickup_a = f; n++; }
    if (json_get_number(js, "i_inst", &f))            { p->prot.i_inst_a = f; n++; }
    if (json_get_number(js, "dropout", &f))           { p->prot.dropout_ratio = f; n++; }
    if (json_get_string(js, "curva", s, sizeof(s))) {
        prot_curve_t c;
        if (prot_curve_from_name(s, &c)) { p->prot.curve = c; n++; }
    }
    if (json_get_number(js, "t_def_ms", &f))          { p->prot.t_definite_ms = f; n++; }
    if (json_get_number(js, "tms", &f))               { p->prot.tms = f; n++; }
    if (json_get_number(js, "t_rearme_ms", &f))       { p->prot.t_rearme_ms = f; n++; }
    if (json_get_bool(js, "trava", &b))               { p->prot.latch = b; n++; }

    if (json_get_number(js, "p_normal_ms", &f))       { p->tx.normal_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "p_pickup_ms", &f))       { p->tx.pickup_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "p_trip_ms", &f))         { p->tx.trip_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "rajada_trip_ms", &f))    { p->tx.trip_burst_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "p_trip_lento_ms", &f))   { p->tx.trip_slow_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "p_rearme_ms", &f))       { p->tx.rearme_ms = clamp_u16(f, 0, 65535); n++; }
    if (json_get_number(js, "cauda_ms", &f))          { p->tx.tail_ms = clamp_u16(f, 0, 65535); n++; }

    if (json_get_number(js, "delta_pct", &f))         { p->delta_pct = f; n++; }
    if (json_get_number(js, "delta_min_a", &f))       { p->delta_min_a = f; n++; }
    if (json_get_number(js, "ganho_a", &f))           { p->gain[0] = f; n++; }
    if (json_get_number(js, "ganho_b", &f))           { p->gain[1] = f; n++; }
    if (json_get_number(js, "ganho_c", &f))           { p->gain[2] = f; n++; }
    if (json_get_number(js, "corte_zero_a", &f))      { p->zero_cutoff_a = f; n++; }

    params_sanitize(p);
    return n;
}

int params_to_json(const app_params_t *p, char *buf, size_t len)
{
    const int n = snprintf(buf, len,
        "\"idMU\":%d,\"i_pickup\":%.2f,\"i_inst\":%.2f,\"dropout\":%.2f,"
        "\"curva\":\"%s\",\"t_def_ms\":%.1f,\"tms\":%.3f,\"t_rearme_ms\":%.1f,\"trava\":%s,"
        "\"p_normal_ms\":%u,\"p_pickup_ms\":%u,\"p_trip_ms\":%u,\"rajada_trip_ms\":%u,"
        "\"p_trip_lento_ms\":%u,\"p_rearme_ms\":%u,\"cauda_ms\":%u,"
        "\"delta_pct\":%.1f,\"delta_min_a\":%.2f,"
        "\"ganho_a\":%.4f,\"ganho_b\":%.4f,\"ganho_c\":%.4f,\"corte_zero_a\":%.2f",
        p->id_mu, (double)p->prot.i_pickup_a, (double)p->prot.i_inst_a, (double)p->prot.dropout_ratio,
        prot_curve_name(p->prot.curve), (double)p->prot.t_definite_ms, (double)p->prot.tms,
        (double)p->prot.t_rearme_ms, p->prot.latch ? "true" : "false",
        p->tx.normal_ms, p->tx.pickup_ms, p->tx.trip_ms, p->tx.trip_burst_ms,
        p->tx.trip_slow_ms, p->tx.rearme_ms, p->tx.tail_ms,
        (double)p->delta_pct, (double)p->delta_min_a,
        (double)p->gain[0], (double)p->gain[1], (double)p->gain[2], (double)p->zero_cutoff_a);
    return (n < 0 || (size_t)n >= len) ? -1 : n;
}
