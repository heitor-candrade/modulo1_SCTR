/**
 * @file supervisor.h
 * @brief Supervisor: executa a máquina de estados do SISTEMA (sys_fsm), LED e logs.
 */
#pragma once

#include "sys_fsm.h"
#include "esp_err.h"

esp_err_t   supervisor_start(void);

/** Enfileira um evento (seguro para qualquer tarefa; nunca bloqueia). */
void        supervisor_post_event(sys_event_t ev);

sys_state_t supervisor_state(void);
