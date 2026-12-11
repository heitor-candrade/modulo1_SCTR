/**
 * @file mcp3208.h
 * @brief Driver mínimo do MCP3208 (12 bits, 8 canais) no VSPI (SPI3_HOST).
 *
 * Quadro de 24 bits (3 bytes), modo SPI 0, single-ended:
 *   MOSI: 0000 0 1 S D2 | D1 D0 xx xxxx | xxxx xxxx   (S=1 single-ended)
 *   MISO: ---- ---- --- | --- 0 B11..B8  | B7 .. B0
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

esp_err_t mcp3208_init(void);              /* inicializa barramento + dispositivo (uma vez) */
esp_err_t mcp3208_acquire_bus(void);       /* reserva o VSPI para a tarefa chamadora */
void      mcp3208_release_bus(void);

/** Lê um canal (0..7). Bloqueia ~25 µs @ 1 MHz. Retorna 0..4095, ou -1 em erro. */
int       mcp3208_read(uint8_t ch);
