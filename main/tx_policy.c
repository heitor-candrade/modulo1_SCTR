#include "tx_policy.h"
#include <string.h>

void tx_policy_init(tx_policy_t *p)
{
    memset(p, 0, sizeof(*p));
    p->last = PROT_NORMAL;
}

bool tx_policy_update(tx_policy_t *p, prot_state_t st, int64_t now_us, const tx_periods_t *tx)
{
    if (st == p->last) {
        return false;
    }
    if (st == PROT_TRIP) {
        p->trip_enter_us = now_us;
    }
    if (st == PROT_NORMAL && tx->tail_ms > 0 &&
        (p->last == PROT_PICKUP || p->last == PROT_REARME)) {
        /* Voltou de 1 ms para 100 ms: mantém a cadência do estado que saiu. */
        p->tail_period_ms = (p->last == PROT_PICKUP) ? tx->pickup_ms : tx->rearme_ms;
        p->tail_until_us  = now_us + (int64_t)tx->tail_ms * 1000;
    } else if (st != PROT_NORMAL) {
        p->tail_until_us = 0;               /* saiu de NORMAL: a cauda não se aplica mais */
    }
    p->last = st;
    return true;
}

bool tx_policy_in_tail(const tx_policy_t *p, prot_state_t st, int64_t now_us)
{
    return st == PROT_NORMAL && p->tail_until_us != 0 && now_us < p->tail_until_us;
}

uint32_t tx_policy_period_ms(const tx_policy_t *p, prot_state_t st, int64_t now_us, const tx_periods_t *tx)
{
    switch (st) {
    case PROT_PICKUP:
        return tx->pickup_ms;
    case PROT_TRIP:
        if (tx->trip_burst_ms == 0 ||
            (now_us - p->trip_enter_us) < (int64_t)tx->trip_burst_ms * 1000) {
            return tx->trip_ms;
        }
        return tx->trip_slow_ms;
    case PROT_REARME:
        return tx->rearme_ms;
    default:
        if (tx_policy_in_tail(p, st, now_us)) {
            return p->tail_period_ms;
        }
        return tx->normal_ms;
    }
}
