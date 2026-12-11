/**
 * @file sys_fsm.h
 * @brief Máquina de estados do SISTEMA (modo de operação do IED).
 *
 * C puro (núcleo da máquina). As ações de entrada/saída são registradas como
 * callbacks pelo supervisor (supervisor.c), o que permite testar a tabela no PC.
 *
 *   INIT ──PARAMS_OK──> INIT_HW ──HW_OK──> AGUARDA_REDE ──LINK_UP──> OPERACIONAL
 *                          │                    ▲   │                   │
 *                       HW_FALHA                │   └──────LINK_DOWN────┘
 *                          ▼                    │
 *                       FALHA_HW <──FALHA_AQUISICAO / FALHA_ETH── (AGUARDA_REDE, OPERACIONAL)
 *                          │
 *                        RETRY ──> INIT_HW
 *
 * Correspondência com o documento de requisitos (Figura 5):
 *   E1 Inicialização        -> INIT
 *   E3 Inicializa as MUs    -> INIT_HW (inclui autoteste do ADC e do W5500)
 *   E2 Erro de rede         -> AGUARDA_REDE (aquisição e proteção CONTINUAM rodando;
 *                              apenas a transmissão fica suspensa)
 *   E4..E9 (laço de medição)-> OPERACIONAL (o laço é a atividade do estado; os
 *                              estados E6/E7/E8 viraram a máquina de PROTEÇÃO)
 *   (novo) FALHA_HW         -> ADC/W5500 sem resposta: para tudo e tenta de novo
 */
#pragma once

#include <stdbool.h>

typedef enum {
    SYS_INIT = 0,
    SYS_INIT_HW,
    SYS_AGUARDA_REDE,
    SYS_OPERACIONAL,
    SYS_FALHA_HW,
    SYS_NUM_STATES,
    SYS_NONE = SYS_NUM_STATES   /* "sem transição" na tabela */
} sys_state_t;

typedef enum {
    SYS_EV_PARAMS_OK = 0,
    SYS_EV_HW_OK,
    SYS_EV_HW_FALHA,
    SYS_EV_LINK_UP,
    SYS_EV_LINK_DOWN,
    SYS_EV_FALHA_AQUISICAO,
    SYS_EV_FALHA_ETH,
    SYS_EV_RETRY,
    SYS_NUM_EVENTS
} sys_event_t;

typedef void (*sys_action_fn)(sys_state_t from, sys_state_t to, sys_event_t ev);

typedef struct {
    sys_state_t   state;
    sys_action_fn on_enter[SYS_NUM_STATES];
    sys_action_fn on_exit[SYS_NUM_STATES];
} sys_fsm_t;

void sys_fsm_init(sys_fsm_t *f);

/** Despacha um evento. Retorna true se houve transição. Não é reentrante:
 *  ações que geram eventos devem enfileirá-los (o supervisor faz isso). */
bool sys_fsm_dispatch(sys_fsm_t *f, sys_event_t ev);

/** Próximo estado segundo a tabela (SYS_NONE = evento ignorado no estado). */
sys_state_t sys_fsm_next(sys_state_t s, sys_event_t ev);

const char *sys_state_name(sys_state_t s);
const char *sys_event_name(sys_event_t e);
