/** esp_err.h — host stub for the error codes EspHal.h names. */
#pragma once

typedef int esp_err_t;

#define ESP_OK 0
#define ESP_ERR_INVALID_STATE 0x103

inline const char* esp_err_to_name(esp_err_t) { return "?"; }
