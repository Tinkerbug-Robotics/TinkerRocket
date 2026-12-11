// Host stand-in for ESP-IDF's esp_partition.h: only the fields
// TR_OTA_Backend_esp reads. test_tr_ota_backend_esp.cpp owns the one
// partition and models its flash.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint32_t address;
    uint32_t size;
    uint32_t erase_size;
    char     label[17];
} esp_partition_t;
