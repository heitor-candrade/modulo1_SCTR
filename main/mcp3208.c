#include "mcp3208.h"
#include "app_config.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"

static const char *TAG = "mcp3208";
static spi_device_handle_t s_dev;
static bool s_bus_ok;

esp_err_t mcp3208_init(void)
{
    if (s_bus_ok) {
        return ESP_OK;
    }
    const spi_bus_config_t bus = {
        .mosi_io_num     = PIN_ADC_MOSI,
        .miso_io_num     = PIN_ADC_MISO,
        .sclk_io_num     = PIN_ADC_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 4,
    };
    /* Sem DMA: 3 bytes por transação cabem nos registradores do periférico. */
    esp_err_t err = spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return err;
    }
    const spi_device_interface_config_t dev = {
        .mode           = 0,
        .clock_speed_hz = ADC_SPI_CLOCK_HZ,
        .spics_io_num   = PIN_ADC_CS,
        .queue_size     = 1,
        .cs_ena_pretrans  = 1,   /* tSUCS >= 100 ns */
        .cs_ena_posttrans = 1,
    };
    err = spi_bus_add_device(SPI3_HOST, &dev, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
        return err;
    }
    s_bus_ok = true;
    return ESP_OK;
}

esp_err_t mcp3208_acquire_bus(void)
{
    return spi_device_acquire_bus(s_dev, portMAX_DELAY);
}

void mcp3208_release_bus(void)
{
    spi_device_release_bus(s_dev);
}

int mcp3208_read(uint8_t ch)
{
    spi_transaction_t t = {
        .flags  = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 24,
        .tx_data = {
            (uint8_t)(0x06 | ((ch >> 2) & 0x01)),   /* start + single-ended + D2 */
            (uint8_t)((ch & 0x03) << 6),            /* D1 D0                     */
            0x00,
        },
    };
    /* polling: sem interrupção nem troca de contexto -> latência mínima e previsível */
    if (spi_device_polling_transmit(s_dev, &t) != ESP_OK) {
        return -1;
    }
    return ((t.rx_data[1] & 0x0F) << 8) | t.rx_data[2];
}
