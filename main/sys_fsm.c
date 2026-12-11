#include "sys_fsm.h"
#include <string.h>

#define __ SYS_NONE
static const sys_state_t s_next[SYS_NUM_STATES][SYS_NUM_EVENTS] = {
    /*                 PARAMS_OK    HW_OK              HW_FALHA      LINK_UP          LINK_DOWN         FALHA_AQ      FALHA_ETH     RETRY      */
    /* INIT         */ { SYS_INIT_HW, __,                __,           __,              __,               __,           __,           __          },
    /* INIT_HW      */ { __,          SYS_AGUARDA_REDE,  SYS_FALHA_HW, __,              __,               __,           __,           __          },
    /* AGUARDA_REDE */ { __,          __,                __,           SYS_OPERACIONAL, __,               SYS_FALHA_HW, SYS_FALHA_HW, __          },
    /* OPERACIONAL  */ { __,          __,                __,           __,              SYS_AGUARDA_REDE, SYS_FALHA_HW, SYS_FALHA_HW, __          },
    /* FALHA_HW     */ { __,          __,                __,           __,              __,               __,           __,           SYS_INIT_HW },
};
#undef __

void sys_fsm_init(sys_fsm_t *f)
{
    memset(f, 0, sizeof(*f));
    f->state = SYS_INIT;
}

sys_state_t sys_fsm_next(sys_state_t s, sys_event_t ev)
{
    if ((unsigned)s >= SYS_NUM_STATES || (unsigned)ev >= SYS_NUM_EVENTS) {
        return SYS_NONE;
    }
    return s_next[s][ev];
}

bool sys_fsm_dispatch(sys_fsm_t *f, sys_event_t ev)
{
    const sys_state_t next = sys_fsm_next(f->state, ev);
    if (next == SYS_NONE) {
        return false;
    }
    const sys_state_t from = f->state;
    if (f->on_exit[from]) {
        f->on_exit[from](from, next, ev);
    }
    f->state = next;
    if (f->on_enter[next]) {
        f->on_enter[next](from, next, ev);
    }
    return true;
}

const char *sys_state_name(sys_state_t s)
{
    static const char *n[] = { "INIT", "INIT_HW", "AGUARDA_REDE", "OPERACIONAL", "FALHA_HW" };
    return (unsigned)s < SYS_NUM_STATES ? n[s] : "?";
}

const char *sys_event_name(sys_event_t e)
{
    static const char *n[] = { "PARAMS_OK", "HW_OK", "HW_FALHA", "LINK_UP", "LINK_DOWN",
                               "FALHA_AQUISICAO", "FALHA_ETH", "RETRY" };
    return (unsigned)e < SYS_NUM_EVENTS ? n[e] : "?";
}
