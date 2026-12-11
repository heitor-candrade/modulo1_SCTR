/**
 * @file w5500.h
 * @brief Driver do W5500 usando a pilha TCP/IP EM HARDWARE do chip (modo socket).
 *
 * O ESP32 não roda lwIP: o W5500 faz IP/UDP/ARP sozinho. O firmware só escreve
 * o payload no buffer do socket e dá o comando SEND. Isso deixa o tempo de envio
 * curto e previsível (sem a thread tcpip do lwIP disputando CPU) – RNF01.
 *
 * Barramento: HSPI (SPI2_HOST) com DMA, independente do VSPI do ADC.
 * Quadro SPI do W5500: [endereço 16 bits][controle 8 bits][dados...]
 *   -> mapeado nas fases "command" (16 bits) e "address" (8 bits) do periférico.
 *
 * Acesso: todas as funções (exceto init) assumem que o chamador detém o lock
 * (w5500_lock/unlock), pois tarefa de rede e supervisor compartilham o chip.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

typedef struct {
    uint8_t mac[6];
    uint8_t ip[4];
    uint8_t mask[4];
    uint8_t gw[4];
} w5500_net_cfg_t;

#define W5500_VERSION_EXPECTED 0x04

esp_err_t w5500_init(const w5500_net_cfg_t *cfg);   /* reset + verificação + config de rede */

void      w5500_lock(void);
void      w5500_unlock(void);

uint8_t   w5500_version(void);
bool      w5500_link_up(void);
uint8_t   w5500_phycfgr(void);

esp_err_t w5500_udp_open(uint8_t sock, uint16_t src_port, bool block_broadcast_rx);
esp_err_t w5500_udp_set_dest(uint8_t sock, const uint8_t ip[4], uint16_t port);

/**
 * Envia um datagrama ao destino configurado.
 * @param wait_us  >0: espera SEND_OK até esse tempo (retorna ESP_ERR_TIMEOUT se não vier);
 *                  0: não espera (o próximo envio confere a conclusão).
 */
esp_err_t w5500_udp_send(uint8_t sock, const void *data, size_t len, uint32_t wait_us);

/** Envia para um destino específico (troca o destino do socket). */
esp_err_t w5500_udp_sendto(uint8_t sock, const uint8_t ip[4], uint16_t port,
                           const void *data, size_t len, uint32_t wait_us);

/**
 * Lê um datagrama, se houver. Retorna o tamanho (truncado em maxlen-1 e
 * terminado em '\0'), 0 se não há dados, ou <0 em erro.
 */
int       w5500_udp_recv(uint8_t sock, char *buf, size_t maxlen, uint8_t ip_out[4], uint16_t *port_out);
