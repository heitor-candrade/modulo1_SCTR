/**
 * @file tx_policy.h
 * @brief Política de envio: de quanto em quanto tempo sai um datagrama 99/x.
 *
 * C puro (sem ESP-IDF) -> testada no PC (test/host). A tarefa de rede chama
 * tx_policy_update() a cada volta, com o estado de proteção do snapshot, e
 * usa tx_policy_period_ms() para agendar o próximo envio periódico.
 *
 *   NORMAL  -> p_normal_ms (100 ms)
 *   PICKUP  -> p_pickup_ms (1 ms)
 *   TRIP    -> p_trip_ms   (1 ms; após rajada_trip_ms, se > 0, cai para p_trip_lento_ms)
 *   REARME  -> p_rearme_ms (1 ms)
 *
 * CAUDA (pedido do Módulo 2, item c): sempre que o estado volta a NORMAL
 * vindo de PICKUP ou REARME, a cadência do estado que saiu (1 ms) é mantida
 * por mais cauda_ms (500 ms) antes de voltar aos 100 ms.
 *
 * Por quê: o Módulo 2 pode dar trip ainda com a MU em PICKUP (a curva dele vem
 * do Módulo 3 e pode ser mais rápida que o 51 da MU). O disjuntor abre, a
 * corrente cai abaixo do dropout e a MU volta a NORMAL com o RMS ainda em
 * ~14 A (a janela de 1 ciclo desce em rampa). Sem a cauda, o próximo pacote
 * sairia só 100 ms depois e a 50BF do Módulo 2 não veria a corrente zerar a
 * tempo, gerando um trip de retaguarda falso.
 *
 * A cauda é uma regra de TRANSMISSÃO, não um diagnóstico da corrente: por isso
 * fica aqui, e não como estado da máquina de proteção. Os pacotes da cauda
 * são 99/1 com pickup_ativo = false (o estado é NORMAL).
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "prot_fsm.h"
#include "params.h"

typedef struct {
    prot_state_t last;            /* último estado visto                    */
    int64_t      trip_enter_us;   /* instante em que entrou em TRIP         */
    int64_t      tail_until_us;   /* fim da cauda (0 = sem cauda)           */
    uint16_t     tail_period_ms;  /* cadência mantida durante a cauda       */
} tx_policy_t;

void     tx_policy_init(tx_policy_t *p);

/** Registra o estado atual. Retorna true se o estado mudou. */
bool     tx_policy_update(tx_policy_t *p, prot_state_t st, int64_t now_us, const tx_periods_t *tx);

/** Período de envio vigente, em ms. */
uint32_t tx_policy_period_ms(const tx_policy_t *p, prot_state_t st, int64_t now_us, const tx_periods_t *tx);

/** true enquanto a cauda de 1 ms estiver ativa. */
bool     tx_policy_in_tail(const tx_policy_t *p, prot_state_t st, int64_t now_us);
