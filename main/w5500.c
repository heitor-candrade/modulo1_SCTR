/**
 * @file w5500.c
 * @brief Driver W5500 (modo socket/UDP) – ver w5500.h.
 *
 * Referência: WIZnet W5500 Datasheet v1.0.9, cap. 4 (registradores).
 */
#include "w5500.h"
#include "app_config.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include <string.h>

static const char *TAG = "w5500";

/* ---------------- Registradores comuns (BSB = 0) ---------------- */
#define REG_MR        0x0000
#define REG_GAR       0x0001
#define REG_SUBR      0x0005
#define REG_SHAR      0x0009
#define REG_SIPR      0x000F
#define REG_RTR       0x0019
#define REG_RCR       0x001B
#define REG_PHYCFGR   0x002E
#define REG_VERSIONR  0x0039

/* ---------------- Registradores de socket ---------------- */
#define Sn_MR         0x0000
#define Sn_CR         0x0001
#define Sn_IR         0x0002
#define Sn_SR         0x0003
#define Sn_PORT       0x0004
#define Sn_DIPR       0x000C
#define Sn_DPORT      0x0010
#define Sn_TX_FSR     0x0020
#define Sn_TX_WR      0x0024
#define Sn_RX_RSR     0x0026
#define Sn_RX_RD      0x0028

#define Sn_MR_UDP     0x02
#define Sn_MR_BCASTB  0x40

#define CR_OPEN       0x01
#define CR_CLOSE      0x10
#define CR_SEND       0x20
#define CR_RECV       0x40

#define IR_SEND_OK    0x10
#define IR_TIMEOUT    0x08
#define IR_RECV       0x04

#define SR_CLOSED     0x00
#define SR_UDP        0x22

#define BSB_COMMON        0x00
#define BSB_SREG(s)       ((uint8_t)(((s) << 2) + 1))
#define BSB_STX(s)        ((uint8_t)(((s) << 2) + 2))
#define BSB_SRX(s)        ((uint8_t)(((s) << 2) + 3))

#define CTRL_WRITE        0x04
#define CTRL_VDM          0x00   /* tamanho variável controlado pelo CS */

#define W5500_MAX_SOCK    8
#define DMA_BUF_SIZE      1536

static spi_device_handle_t s_dev;
static bool                s_bus_ok;
static SemaphoreHandle_t   s_lock;
static bool                s_send_pending[W5500_MAX_SOCK];

/* Buffer DMA estático, alinhado em palavra -> o driver SPI não precisa alocar
 * nada em tempo de execução (determinismo). */
static WORD_ALIGNED_ATTR uint8_t s_dma_buf[DMA_BUF_SIZE];

/* ======================================================================== */
/* Acesso SPI de baixo nível                                                 */
/* ======================================================================== */
static esp_err_t xfer(uint8_t bsb, uint16_t addr, bool write, uint8_t *data, size_t len)
{
    spi_transaction_t t = {
        .cmd  = addr,                                   /* fase "command" = endereço 16 b */
        .addr = (uint64_t)((bsb << 3) | (write ? CTRL_WRITE : 0) | CTRL_VDM),
        .length = len * 8,
    };

    if (len <= 4) {
        /* Transferências curtas usam os registradores internos (sem DMA). */
        if (write) {
            t.flags = SPI_TRANS_USE_TXDATA;
            memcpy(t.tx_data, data, len);
        } else {
            t.flags = SPI_TRANS_USE_RXDATA;
            t.rxlength = len * 8;
        }
        esp_err_t err = spi_device_polling_transmit(s_dev, &t);
        if (err == ESP_OK && !write) {
            memcpy(data, t.rx_data, len);
        }
        return err;
    }

    if (len > DMA_BUF_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (write) {
        memcpy(s_dma_buf, data, len);
        t.tx_buffer = s_dma_buf;
    } else {
        /* Leitura com DMA: tamanho múltiplo de 4 evita buffer temporário no driver.
         * Ler alguns bytes a mais da memória do W5500 é inofensivo. */
        const size_t len4 = (len + 3u) & ~3u;
        if (len4 > DMA_BUF_SIZE) return ESP_ERR_INVALID_SIZE;
        t.length   = len4 * 8;
        t.rxlength = len4 * 8;
        t.rx_buffer = s_dma_buf;
    }
    esp_err_t err = spi_device_polling_transmit(s_dev, &t);
    if (err == ESP_OK && !write) {
        memcpy(data, s_dma_buf, len);
    }
    return err;
}

static inline void wr8(uint8_t bsb, uint16_t a, uint8_t v)   { xfer(bsb, a, true, &v, 1); }
static inline uint8_t rd8(uint8_t bsb, uint16_t a)           { uint8_t v = 0; xfer(bsb, a, false, &v, 1); return v; }
static inline void wr16(uint8_t bsb, uint16_t a, uint16_t v) { uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v }; xfer(bsb, a, true, b, 2); }
static inline uint16_t rd16(uint8_t bsb, uint16_t a)         { uint8_t b[2] = { 0 }; xfer(bsb, a, false, b, 2); return (uint16_t)((b[0] << 8) | b[1]); }

/* Registradores de 16 bits que o chip atualiza sozinho (FSR/RSR) devem ser
 * lidos até duas leituras seguidas coincidirem (recomendação do datasheet). */
static uint16_t rd16_stable(uint8_t bsb, uint16_t a)
{
    uint16_t v1, v2 = rd16(bsb, a);
    int guard = 8;
    do {
        v1 = v2;
        v2 = rd16(bsb, a);
    } while (v1 != v2 && --guard);
    return v2;
}

static esp_err_t sock_cmd(uint8_t s, uint8_t cmd)
{
    wr8(BSB_SREG(s), Sn_CR, cmd);
    /* O W5500 zera Sn_CR quando aceita o comando (tipicamente < 1 µs). */
    for (int i = 0; i < 1000; i++) {
        if (rd8(BSB_SREG(s), Sn_CR) == 0) {
            return ESP_OK;
        }
    }
    return ESP_ERR_TIMEOUT;
}

/* ======================================================================== */
/* API                                                                       */
/* ======================================================================== */
void w5500_lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); }
void w5500_unlock(void) { xSemaphoreGive(s_lock); }

uint8_t w5500_version(void) { return rd8(BSB_COMMON, REG_VERSIONR); }
uint8_t w5500_phycfgr(void) { return rd8(BSB_COMMON, REG_PHYCFGR); }
bool    w5500_link_up(void) { return (w5500_phycfgr() & 0x01) != 0; }

static esp_err_t bus_init_once(void)
{
    if (s_bus_ok) {
        return ESP_OK;
    }
    s_lock = xSemaphoreCreateMutex();

    const gpio_config_t rst = {
        .pin_bit_mask = 1ULL << PIN_ETH_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst);
    gpio_set_level(PIN_ETH_RST, 1);

    const spi_bus_config_t bus = {
        .mosi_io_num     = PIN_ETH_MOSI,
        .miso_io_num     = PIN_ETH_MISO,
        .sclk_io_num     = PIN_ETH_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = DMA_BUF_SIZE,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return err;
    }
    const spi_device_interface_config_t dev = {
        .command_bits   = 16,      /* endereço */
        .address_bits   = 8,       /* byte de controle */
        .mode           = 0,
        .clock_speed_hz = ETH_SPI_CLOCK_HZ,
        .spics_io_num   = PIN_ETH_CS,
        .queue_size     = 2,
    };
    err = spi_bus_add_device(SPI2_HOST, &dev, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
        return err;
    }
    s_bus_ok = true;
    return ESP_OK;
}

esp_err_t w5500_init(const w5500_net_cfg_t *cfg)
{
    esp_err_t err = bus_init_once();
    if (err != ESP_OK) {
        return err;
    }

    w5500_lock();

    /* Reset por hardware: RSTn baixo >= 500 µs, depois aguarda o PLL travar. */
    gpio_set_level(PIN_ETH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(PIN_ETH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t ver = 0;
    for (int i = 0; i < 20 && ver != W5500_VERSION_EXPECTED; i++) {
        ver = w5500_version();
        if (ver != W5500_VERSION_EXPECTED) vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (ver != W5500_VERSION_EXPECTED) {
        ESP_LOGE(TAG, "VERSIONR=0x%02X (esperado 0x04) - W5500 ausente ou SPI com problema", ver);
        w5500_unlock();
        return ESP_ERR_NOT_FOUND;
    }

    /* Reset por software e espera o bit RST voltar a zero */
    wr8(BSB_COMMON, REG_MR, 0x80);
    for (int i = 0; i < 50 && (rd8(BSB_COMMON, REG_MR) & 0x80); i++) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    xfer(BSB_COMMON, REG_SHAR, true, (uint8_t *)cfg->mac, 6);
    xfer(BSB_COMMON, REG_GAR,  true, (uint8_t *)cfg->gw, 4);
    xfer(BSB_COMMON, REG_SUBR, true, (uint8_t *)cfg->mask, 4);
    xfer(BSB_COMMON, REG_SIPR, true, (uint8_t *)cfg->ip, 4);

    /* Retransmissão de ARP (só afeta envios unicast): 200 ms x 3 tentativas */
    wr16(BSB_COMMON, REG_RTR, 2000);
    wr8(BSB_COMMON, REG_RCR, 3);

    /* Confere a escrita (detecta bit errado no barramento) */
    uint8_t ip_rb[4] = { 0 };
    xfer(BSB_COMMON, REG_SIPR, false, ip_rb, 4);
    if (memcmp(ip_rb, cfg->ip, 4) != 0) {
        ESP_LOGE(TAG, "readback do IP falhou - integridade do SPI comprometida");
        w5500_unlock();
        return ESP_ERR_INVALID_RESPONSE;
    }

    memset(s_send_pending, 0, sizeof(s_send_pending));
    w5500_unlock();

    ESP_LOGI(TAG, "W5500 ok (VERSIONR=0x%02X) IP %d.%d.%d.%d", ver,
             cfg->ip[0], cfg->ip[1], cfg->ip[2], cfg->ip[3]);
    return ESP_OK;
}

esp_err_t w5500_udp_open(uint8_t s, uint16_t src_port, bool block_broadcast_rx)
{
    if (s >= W5500_MAX_SOCK) return ESP_ERR_INVALID_ARG;

    sock_cmd(s, CR_CLOSE);
    wr8(BSB_SREG(s), Sn_IR, 0xFF);                       /* limpa interrupções */
    wr8(BSB_SREG(s), Sn_MR, Sn_MR_UDP | (block_broadcast_rx ? Sn_MR_BCASTB : 0));
    wr16(BSB_SREG(s), Sn_PORT, src_port);
    if (sock_cmd(s, CR_OPEN) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }
    const uint8_t sr = rd8(BSB_SREG(s), Sn_SR);
    if (sr != SR_UDP) {
        ESP_LOGE(TAG, "socket %u: Sn_SR=0x%02X (esperado 0x22)", s, sr);
        return ESP_FAIL;
    }
    s_send_pending[s] = false;
    return ESP_OK;
}

esp_err_t w5500_udp_set_dest(uint8_t s, const uint8_t ip[4], uint16_t port)
{
    if (s >= W5500_MAX_SOCK) return ESP_ERR_INVALID_ARG;
    xfer(BSB_SREG(s), Sn_DIPR, true, (uint8_t *)ip, 4);
    wr16(BSB_SREG(s), Sn_DPORT, port);
    return ESP_OK;
}

/* Verifica (sem bloquear) se o envio anterior do socket terminou. */
static bool previous_send_done(uint8_t s)
{
    if (!s_send_pending[s]) {
        return true;
    }
    const uint8_t ir = rd8(BSB_SREG(s), Sn_IR);
    if (ir & (IR_SEND_OK | IR_TIMEOUT)) {
        wr8(BSB_SREG(s), Sn_IR, ir & (IR_SEND_OK | IR_TIMEOUT));
        s_send_pending[s] = false;
        return true;
    }
    return false;
}

esp_err_t w5500_udp_send(uint8_t s, const void *data, size_t len, uint32_t wait_us)
{
    if (s >= W5500_MAX_SOCK || len == 0 || len > DMA_BUF_SIZE) return ESP_ERR_INVALID_ARG;

    if (!previous_send_done(s)) {
        return ESP_ERR_INVALID_STATE;     /* datasheet: não emitir SEND antes do SEND_OK anterior */
    }
    if (rd8(BSB_SREG(s), Sn_SR) != SR_UDP) {
        return ESP_ERR_INVALID_STATE;     /* socket fechou (ex.: reset do chip) */
    }
    if (rd16_stable(BSB_SREG(s), Sn_TX_FSR) < len) {
        return ESP_ERR_NO_MEM;
    }

    const uint16_t ptr = rd16(BSB_SREG(s), Sn_TX_WR);
    /* O W5500 aplica a máscara do tamanho do buffer sozinho: basta usar o ponteiro de 16 bits. */
    esp_err_t err = xfer(BSB_STX(s), ptr, true, (uint8_t *)data, len);
    if (err != ESP_OK) return err;
    wr16(BSB_SREG(s), Sn_TX_WR, (uint16_t)(ptr + len));

    if (sock_cmd(s, CR_SEND) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }
    s_send_pending[s] = true;

    if (wait_us == 0) {
        return ESP_OK;
    }
    const int64_t deadline = esp_timer_get_time() + wait_us;
    do {
        const uint8_t ir = rd8(BSB_SREG(s), Sn_IR);
        if (ir & IR_SEND_OK) {
            wr8(BSB_SREG(s), Sn_IR, IR_SEND_OK);
            s_send_pending[s] = false;
            return ESP_OK;
        }
        if (ir & IR_TIMEOUT) {
            wr8(BSB_SREG(s), Sn_IR, IR_TIMEOUT);
            s_send_pending[s] = false;
            return ESP_ERR_TIMEOUT;       /* ARP falhou (destino unicast inexistente) */
        }
    } while (esp_timer_get_time() < deadline);
    return ESP_ERR_TIMEOUT;               /* continua pendente; próximo envio confere */
}

esp_err_t w5500_udp_sendto(uint8_t s, const uint8_t ip[4], uint16_t port,
                           const void *data, size_t len, uint32_t wait_us)
{
    if (!previous_send_done(s)) {
        return ESP_ERR_INVALID_STATE;
    }
    w5500_udp_set_dest(s, ip, port);
    return w5500_udp_send(s, data, len, wait_us);
}

int w5500_udp_recv(uint8_t s, char *buf, size_t maxlen, uint8_t ip_out[4], uint16_t *port_out)
{
    if (s >= W5500_MAX_SOCK || maxlen < 2) return -1;

    const uint16_t rsr = rd16_stable(BSB_SREG(s), Sn_RX_RSR);
    if (rsr < 8) {
        return 0;
    }
    uint16_t ptr = rd16(BSB_SREG(s), Sn_RX_RD);

    /* Cabeçalho UDP do W5500: IP(4) + porta(2) + tamanho(2) */
    uint8_t hdr[8];
    xfer(BSB_SRX(s), ptr, false, hdr, sizeof(hdr));
    const uint16_t dlen = (uint16_t)((hdr[6] << 8) | hdr[7]);
    if (ip_out)   memcpy(ip_out, hdr, 4);
    if (port_out) *port_out = (uint16_t)((hdr[4] << 8) | hdr[5]);

    size_t n = dlen;
    if (n > maxlen - 1) n = maxlen - 1;
    if (n > 0) {
        xfer(BSB_SRX(s), (uint16_t)(ptr + 8), false, (uint8_t *)buf, n);
    }
    buf[n] = '\0';

    /* Descarta o datagrama inteiro (mesmo se truncado) */
    ptr = (uint16_t)(ptr + 8 + dlen);
    wr16(BSB_SREG(s), Sn_RX_RD, ptr);
    sock_cmd(s, CR_RECV);
    return (int)n;
}
