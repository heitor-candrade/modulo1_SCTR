/**
 * @file network.h
 * @brief Tarefa de rede (núcleo 1): telemetria UDP, link, comandos de configuração.
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** Cria a tarefa (ociosa até o sistema entrar em AGUARDA_REDE). */
esp_err_t    net_create(void);
TaskHandle_t net_task_handle(void);

/** Inicializa/reinicializa o W5500 e abre os sockets (chamado pelo supervisor). */
esp_err_t    net_hw_init(void);

/** Esquece o estado de link (força nova detecção -> evento LINK_UP). */
void         net_reset_link_state(void);

/** Avisa a tarefa de rede de que o estado do sistema mudou. */
void         net_notify_sys_change(void);

bool         net_link_is_up(void);
