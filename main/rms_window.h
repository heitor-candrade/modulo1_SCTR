/**
 * @file rms_window.h
 * @brief True RMS por janela deslizante (RF02), em aritmética inteira exata.
 *
 * C puro, sem dependência do ESP-IDF -> compila e é testado no PC (test/host).
 *
 * Para cada nova amostra x[n] (contagem centrada em 2048):
 *     S  += x[n] - x[n-N]            (soma)
 *     Q  += x[n]^2 - x[n-N]^2        (soma dos quadrados)
 *
 *     N^2 * var = N*Q - S^2          (exato, int64)
 *     I_rms^2   = var                -> RMS só da componente AC
 *
 * Vantagens para tempo real:
 *  - custo O(1) por amostra (independente do tamanho da janela);
 *  - sem deriva numérica (somas inteiras, sem ponto flutuante acumulado);
 *  - o offset DC (V_BIAS real, que nunca é exatamente 2048) é removido
 *    automaticamente pela média da própria janela -> não precisa calibrar offset.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifndef RMS_WINDOW_MAX
#define RMS_WINDOW_MAX 128   /* precisa ser potência de 2 */
#endif

typedef struct {
    int32_t  buf[RMS_WINDOW_MAX];
    uint32_t idx;        /* próxima posição a sobrescrever       */
    uint32_t count;      /* amostras válidas (até a janela encher) */
    int64_t  sum;        /* S */
    int64_t  sumsq;      /* Q */
} rms_window_t;

void rms_window_reset(rms_window_t *w);

/** Insere uma amostra (contagem já centrada: raw - 2048). O(1). */
static inline void rms_window_push(rms_window_t *w, int32_t x)
{
    const int32_t old = w->buf[w->idx];
    w->buf[w->idx] = x;
    w->sum   += (int64_t)x - old;
    w->sumsq += (int64_t)x * x - (int64_t)old * old;
    w->idx = (w->idx + 1u) & (RMS_WINDOW_MAX - 1u);
    if (w->count < RMS_WINDOW_MAX) {
        w->count++;
    }
}

static inline bool rms_window_full(const rms_window_t *w)
{
    return w->count >= RMS_WINDOW_MAX;
}

/** Média quadrática AC (variância) em contagens^2. */
static inline float rms_window_mean_square(const rms_window_t *w)
{
    const int64_t n = RMS_WINDOW_MAX;
    int64_t num = n * w->sumsq - w->sum * w->sum;   /* N^2 * var, sempre >= 0 */
    if (num < 0) {
        num = 0;
    }
    return (float)num / (float)(n * n);
}

/** Média (componente DC) da janela, em contagens centradas. */
static inline float rms_window_mean(const rms_window_t *w)
{
    return (float)w->sum / (float)RMS_WINDOW_MAX;
}
