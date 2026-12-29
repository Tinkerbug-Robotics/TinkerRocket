/** driver/spi_master.h — host stub: one SPI device, fake_llcc68.h. */
#pragma once

#include <cstddef>
#include <cstdint>

#include "../esp_err.h"
#include "../fake_llcc68.h"

typedef enum { SPI2_HOST = 1, SPI3_HOST = 2 } spi_host_device_t;
typedef enum { SPI_DMA_CH_AUTO = 3 } spi_dma_chan_t;
typedef void* spi_device_handle_t;

typedef struct
{
    int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num;
    int max_transfer_sz;
} spi_bus_config_t;

typedef struct
{
    uint8_t mode;
    int     clock_speed_hz;
    int     spics_io_num;
    int     queue_size;
    uint32_t flags;
    void (*pre_cb)(void*);
    void (*post_cb)(void*);
} spi_device_interface_config_t;

typedef struct
{
    size_t      length;      // bits
    const void* tx_buffer;
    void*       rx_buffer;
} spi_transaction_t;

inline esp_err_t spi_bus_initialize(spi_host_device_t, const spi_bus_config_t*, spi_dma_chan_t) { return ESP_OK; }
inline esp_err_t spi_bus_free(spi_host_device_t) { return ESP_OK; }
inline esp_err_t spi_bus_add_device(spi_host_device_t, const spi_device_interface_config_t*, spi_device_handle_t* dev)
{
    *dev = &FakeLlcc68::instance();
    return ESP_OK;
}
inline esp_err_t spi_bus_remove_device(spi_device_handle_t) { return ESP_OK; }
inline esp_err_t spi_device_acquire_bus(spi_device_handle_t, uint32_t) { return ESP_OK; }
inline void      spi_device_release_bus(spi_device_handle_t) {}
inline esp_err_t spi_device_polling_transmit(spi_device_handle_t, spi_transaction_t* t)
{
    FakeLlcc68::instance().transfer((const uint8_t*)t->tx_buffer, (uint8_t*)t->rx_buffer, t->length / 8);
    return ESP_OK;
}
