/** driver/gpio.h — host stub: the pins EspHal drives, wired to fake_llcc68.h. */
#pragma once

#include <cstdint>

#include "../esp_err.h"
#include "../fake_llcc68.h"

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#define ESP_INTR_FLAG_IRAM 0

typedef int gpio_num_t;
typedef enum { GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2 } gpio_mode_t;
typedef enum { GPIO_PULLUP_DISABLE = 0 } gpio_pullup_t;
typedef enum { GPIO_PULLDOWN_DISABLE = 0 } gpio_pulldown_t;
typedef enum { GPIO_INTR_DISABLE = 0, GPIO_INTR_POSEDGE = 1, GPIO_INTR_NEGEDGE = 2 } gpio_int_type_t;
typedef void (*gpio_isr_t)(void*);

typedef struct
{
    uint64_t        pin_bit_mask;
    gpio_mode_t     mode;
    gpio_pullup_t   pull_up_en;
    gpio_pulldown_t pull_down_en;
    gpio_int_type_t intr_type;
} gpio_config_t;

inline esp_err_t gpio_config(const gpio_config_t*) { return ESP_OK; }
inline esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    FakeLlcc68::instance().setLevel(pin, (int)level);
    return ESP_OK;
}
inline int gpio_get_level(gpio_num_t) { return 0; }   // BUSY never held, no DIO1 edge
inline esp_err_t gpio_install_isr_service(int) { return ESP_OK; }
inline esp_err_t gpio_set_intr_type(gpio_num_t, gpio_int_type_t) { return ESP_OK; }
inline esp_err_t gpio_isr_handler_add(gpio_num_t, gpio_isr_t, void*) { return ESP_OK; }
inline esp_err_t gpio_isr_handler_remove(gpio_num_t) { return ESP_OK; }
inline esp_err_t gpio_intr_enable(gpio_num_t) { return ESP_OK; }
