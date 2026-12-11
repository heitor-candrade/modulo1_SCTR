/**
 * @file mini_json.h
 * @brief Extração de campos simples de um objeto JSON plano (sem alocação).
 *
 * Suficiente para os comandos de configuração, ex.:
 *   {"cmd":"set","i_pickup":20,"curva":"SI","trava":true}
 * Não suporta objetos aninhados nem escapes dentro de strings.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

bool json_get_number(const char *js, const char *key, float *out);
bool json_get_string(const char *js, const char *key, char *out, size_t outlen);
bool json_get_bool(const char *js, const char *key, bool *out);
