/**
 * @file app_config.h
 * @brief Configuração central do firmware do Módulo 1 (Merging Unit / IED de medição).
 *
 * TUDO que é "ajustável" no projeto está aqui: pinagem, taxas, rede e
 * valores padrão dos parâmetros de proteção. Os parâmetros de proteção e de
 * tráfego também podem ser alterados em tempo de execução pela rede
 * (ver params.c / README) e gravados na NVS.
 *
 * Hardware de referência: placa "modulo1" (EasyEDA, V1.0, 2026-11-21)
 *   - ESP32 DevKit V1 30 pinos (U3 = lado esquerdo, U4 = lado direito)
 *   - MCP3208 (U2) no VSPI  -> CH0/CH1/CH2 = fases A/B/C, CH3..CH7 = GND
 *   - W5500   (U5) no HSPI  -> pilha TCP/IP em hardware (sockets UDP)
 *   - SCT-013 + burden 20 Ω (R3/R4/R5) + Sallen-Key (MCP6004) + V_BIAS = 1,65 V
 */
#pragma once

#include <stdint.h>

/* ------------------------------------------------------------------------- */
/* Identificação / versão (SemVer, conforme seção 2.3 dos requisitos)        */
/* ------------------------------------------------------------------------- */
#define FW_VERSION              "3.0.0"
#define MU_ID_DEFAULT           1           /* idMU: inteiro único por MU (a placa física é a MU 1;
                                               o mockup do Módulo 1b usa de 2 a 10). Alterável pela rede. */

/* Campo "seq" (contador de datagramas, detecta perda) no pacote 99/x.
 * PENDENTE: aguardando o Módulo 2 dizer se quer o campo. 1 = envia, 0 = não envia. */
#ifndef PKT_INCLUDE_SEQ
#define PKT_INCLUDE_SEQ         1
#endif

/* ------------------------------------------------------------------------- */
/* Pinagem (conferida com o esquemático + pinout do DevKit V1 30 pinos)       */
/* ------------------------------------------------------------------------- */
/* VSPI (SPI3_HOST) -> MCP3208. Pinos nativos IOMUX do VSPI.                 */
#define PIN_ADC_SCLK            18   /* U4.9  SPI_CLK  */
#define PIN_ADC_MISO            19   /* U4.10 SPI_MISO */
#define PIN_ADC_MOSI            23   /* U4.15 SPI_MOSI */
#define PIN_ADC_CS               5   /* U4.8  ADC_CS   */

/* HSPI (SPI2_HOST) -> W5500. Pinos nativos IOMUX do HSPI.                   */
#define PIN_ETH_SCLK            14   /* U3.11 ETH_SCK  */
#define PIN_ETH_MISO            12   /* U3.12 ETH_MISO (R14 10k p/ GND: mantém strap de 3,3 V da flash) */
#define PIN_ETH_MOSI            13   /* U3.13 ETH_MOSI */
#define PIN_ETH_CS              15   /* U4.3  ETH_CS   */
#define PIN_ETH_RST              4   /* U4.5  ETH_RST  */
#define PIN_ETH_INT             27   /* U3.10 ETH_INT (não usado: o driver trabalha por polling) */

/* Pinos livres do DevKit usados para depuração / sinalização.               */
#define PIN_LED_STATUS           2   /* LED azul do próprio DevKit            */
#define PIN_DBG_SAMPLE          21   /* alterna a cada interrupção de amostragem -> mede RF01 no osciloscópio */
#define PIN_DBG_PROCESS         22   /* nível alto enquanto a amostra é lida/processada -> mede WCET */

/* ------------------------------------------------------------------------- */
/* Aquisição                                                                  */
/* ------------------------------------------------------------------------- */
#define GRID_FREQ_HZ            60
#define SAMPLES_PER_CYCLE       128                                   /* RF01 */
#define SAMPLE_RATE_HZ          (GRID_FREQ_HZ * SAMPLES_PER_CYCLE)    /* 7680 SPS por fase */
#define RMS_WINDOW_SAMPLES      SAMPLES_PER_CYCLE                     /* janela deslizante = 1 ciclo */

/* O timer roda a 40 MHz (APB 80 MHz / 2). 40e6/7680 = 5208,333... ticks, que
 * não é inteiro; o ISR alterna 5208, 5208, 5209 ticks e a média fica EXATAMENTE
 * 130,2083 µs (7680,000 Hz), com jitter de 25 ns.                           */
#define ACQ_TIMER_RES_HZ        40000000UL

#define ADC_SPI_CLOCK_HZ        1000000     /* MCP3208 @3,3 V: ~1 MHz é o limite seguro do datasheet */
#define ADC_NUM_PHASES          3

/* Quantidade de TCs (SCT-013) realmente instalados: 1 ou 3.
 *   1 -> só a fase A (CH0) é lida. As fases B e C recebem CÓPIA exata da
 *        fase A (RMS, flags e decisões de proteção), conforme combinado com o
 *        professor. A placa continua com os canais CH1/CH2 prontos: para medir
 *        as 3 fases de verdade basta ligar os outros TCs e mudar para 3.
 *   3 -> leitura independente de CH0, CH1 e CH2.
 * Com 1 TC a amostra custa só 1 conversão SPI (~30 µs em vez de ~100 µs). */
#define CT_COUNT                1
#define ADC_CH_PHASE_A          0
#define ADC_CH_PHASE_B          1
#define ADC_CH_PHASE_C          2
#define ADC_CH_GND_REF          3           /* CH3..CH7 aterrados -> usados no autoteste */
#define ADC_FULL_SCALE          4096
#define ADC_MIDSCALE            2048        /* V_BIAS = 3,3/2 */

/* Conversão contagem -> ampère (primário).
 *  V = n * VREF/4096 ; I_sec = (V - V_BIAS)/R_burden ; I_prim = I_sec * N
 *  SCT-013-000: 100 A : 50 mA  -> N = 2000. Burden da placa: 20 Ω.
 *  => 0,0806 A/contagem ; fundo de escala ~113 A RMS antes de saturar.     */
#define ADC_VREF_V              3.3f
#define CT_RATIO                2000.0f
#define BURDEN_OHMS             20.0f
#define AMPS_PER_COUNT          ((ADC_VREF_V / ADC_FULL_SCALE) * CT_RATIO / BURDEN_OHMS)

/* Supervisão do canal analógico em operação */
#define ADC_RAIL_LOW            2           /* contagem considerada "trilho" */
#define ADC_RAIL_HIGH           (ADC_FULL_SCALE - 3)
#define ADC_BIAS_TOLERANCE      400         /* |média - 2048| aceitável (contagens) */
#define ADC_FAULT_CONFIRM_MS    1000        /* anomalia de canal precisa persistir este tempo */
#define ADC_GND_TOLERANCE       24          /* CH3 (GND) deve ler menos que isso no autoteste */

/* ------------------------------------------------------------------------- */
/* Rede (W5500, IP estático, UDP)                                             */
/* ------------------------------------------------------------------------- */
/* Todo o tráfego é UDP/IPv4: telemetria em datagramas broadcast (porta 5000) e
 * comandos de configuração em UDP unicast (porta 5003). Sem TCP.            */
#define ETH_SPI_CLOCK_HZ        20000000    /* 20 MHz: seguro com o módulo em barra de pinos */
#define NET_IP                  {192, 168, 1, 50}
#define NET_MASK                {255, 255, 255, 0}
#define NET_GATEWAY             {192, 168, 1, 1}
/* MAC "localmente administrado" (bit 1 do 1º byte = 1). Mude o último byte por IED. */
#define NET_MAC                 {0x02, 0x4D, 0x55, 0x00, 0x00, 0x01}

#define NET_TELEMETRY_PORT      5000        /* destino dos pacotes de medição (acordado com o grupo) */
#define NET_TELEMETRY_DST_IP    {255, 255, 255, 255}  /* broadcast limitado */
#define NET_CONFIG_PORT         5003        /* porta de comandos/parametrização (antes 5001) */
#define NET_ACK_PORT            5002        /* escuta do 100/10 (confirmação de curto do Módulo 2) */

#define NET_LINK_POLL_MS        50          /* leitura do PHYCFGR */
#define NET_LINK_DEBOUNCE       2           /* leituras iguais seguidas p/ aceitar mudança */
#define NET_HEALTH_POLL_MS      1000        /* checagem do VERSIONR do W5500 */
#define NET_SEND_TIMEOUT_US     2000        /* espera máxima pelo SEND_OK */

/* ------------------------------------------------------------------------- */
/* Política de tráfego (datagramas UDP) por estado de proteção, em ms         */
/*   NORMAL                    -> 100 ms (URI 99/1)                           */
/*   PICKUP, TRIP e REARME     ->   1 ms (PICKUP = 99/1; TRIP e REARME = 99/2)*/
/* O 1 ms começa já no PICKUP (pedido do Módulo 2: a F51 dele precisa das     */
/* amostras de 1 ms e o trip dele tem prazo de 32 ms após a chegada).         */
/* Toda transição de estado também gera um envio imediato.                    */
/* ------------------------------------------------------------------------- */
#define TX_PERIOD_NORMAL_MS     100         /* telemetria passiva             */
#define TX_PERIOD_PICKUP_MS     1           /* transiente em avaliação: 1 ms (combinado com o Módulo 2) */
#define TX_PERIOD_TRIP_MS       1           /* anomalia: inundação a cada 1 ms */
#define TX_TRIP_BURST_MS        0           /* 0 = 1 ms durante toda a anomalia. Se o switch sofrer
                                               (RNF02), pôr p.ex. 1000: após 1 s cai para o período abaixo */
#define TX_PERIOD_TRIP_SLOW_MS  10          /* só usado se TX_TRIP_BURST_MS > 0 */
#define TX_PERIOD_REARME_MS     1           /* anomalia ainda ativa (aguardando confirmação) */
#define TX_TAIL_MS              500         /* cauda: ao voltar a NORMAL vindo de PICKUP ou REARME,
                                               mantém 1 ms por mais este tempo (pedido c do Módulo 2).
                                               0 = sem cauda. Ver tx_policy.h */

/* Envio imediato por "variação grande" (enunciado do professor) */
#define TX_DELTA_PCT_DEFAULT    20.0f       /* % em relação ao último valor enviado */
#define TX_DELTA_MIN_A_DEFAULT  2.0f        /* variação mínima absoluta, evita disparo por ruído */

/* ------------------------------------------------------------------------- */
/* Proteção (padrões; alteráveis pela rede)                                   */
/* ------------------------------------------------------------------------- */
#define PROT_I_PICKUP_A         15.0f       /* ANSI 51: corrente de partida          */
#define PROT_I_INST_A           50.0f       /* ANSI 50: instantânea                   */
#define PROT_DROPOUT_RATIO      0.95f       /* histerese: volta abaixo de 95 % do pickup */
#define PROT_CURVE_DEFAULT      PROT_CURVE_DEFINITE
#define PROT_T_DEFINITE_MS      300.0f      /* tempo definido do 51                  */
#define PROT_TMS_DEFAULT        0.10f       /* multiplicador de tempo da curva IEC   */
#define PROT_T_REARME_MS        500.0f      /* corrente normal por este tempo -> NORMAL */
#define PROT_LATCH_DEFAULT      0           /* 1 = trip travado até comando "reset"   */
#define PROT_ZERO_CUTOFF_A      0.10f       /* abaixo disso o RMS é reportado como 0  */

/* ------------------------------------------------------------------------- */
/* Supervisor / tarefas                                                       */
/* ------------------------------------------------------------------------- */
#define HW_RETRY_DELAY_MS       2000
#define HW_MAX_RETRIES          5           /* depois disso: esp_restart()           */
#define STATS_LOG_PERIOD_MS     1000

#define TASK_ACQ_CORE           0
#define TASK_ACQ_PRIO           24          /* configMAX_PRIORITIES-1 */
#define TASK_ACQ_STACK          4096
#define TASK_NET_CORE           1
#define TASK_NET_PRIO           22
#define TASK_NET_STACK          6144
#define TASK_SUP_CORE           1
#define TASK_SUP_PRIO           5
#define TASK_SUP_STACK          6144
