#include "shared.h"
#include "freertos/FreeRTOS.h"

acq_stats_t g_acq_stats;
net_stats_t g_net_stats;
volatile int64_t g_prot_transition_t_us;
volatile float   g_last_sent_irms[3];
volatile bool    g_delta_pending;

static meas_snapshot_t s_snap;
static portMUX_TYPE    s_mux = portMUX_INITIALIZER_UNLOCKED;

void shared_publish(const meas_snapshot_t *s)
{
    portENTER_CRITICAL(&s_mux);
    s_snap = *s;
    portEXIT_CRITICAL(&s_mux);
}

void shared_read(meas_snapshot_t *s)
{
    portENTER_CRITICAL(&s_mux);
    *s = s_snap;
    portEXIT_CRITICAL(&s_mux);
}
