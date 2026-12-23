#include "TR_OTA_Backend_esp.h"

#include <esp_log.h>

static const char* TAG = "TR_OTA_BE";

TR_OTA_Backend_esp::~TR_OTA_Backend_esp()
{
    abort();
}

int TR_OTA_Backend_esp::begin(size_t image_size)
{
    if (session_active_) return -1;

    partition_ = esp_ota_get_next_update_partition(nullptr);
    if (!partition_)
    {
        ESP_LOGE(TAG, "esp_ota_get_next_update_partition returned null");
        return -2;
    }

    // Refuse an image that cannot fit before anything is erased. With the
    // whole-image erase, esp_ota_begin() found this itself (the erase range ran
    // off the partition). With the sector-as-written erase nothing is erased
    // up front, so without this check an oversize image would only fail when
    // esp_ota_write() reached the end of the slot, after the whole transfer.
    if (image_size == 0 || image_size > partition_->size)
    {
        ESP_LOGE(TAG, "image size %u does not fit partition '%s' (%u bytes)",
                 (unsigned)image_size, partition_->label, (unsigned)partition_->size);
        partition_ = nullptr;
        return ESP_ERR_INVALID_SIZE;
    }

    const bool as_written = (erase_ == Erase::SectorAsWritten);
    esp_err_t err = esp_ota_begin(partition_,
                                  as_written ? OTA_WITH_SEQUENTIAL_WRITES : image_size,
                                  &handle_);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_begin(size=%u): %s", (unsigned)image_size, esp_err_to_name(err));
        partition_ = nullptr;
        return err;
    }

    session_active_ = true;
    ESP_LOGI(TAG, "OTA begin: partition '%s' @ 0x%08x, size=%u, erase %s",
             partition_->label, (unsigned)partition_->address, (unsigned)image_size,
             as_written ? "per sector as written" : "whole image done");
    return 0;
}

int TR_OTA_Backend_esp::write(const uint8_t* data, size_t len)
{
    if (!session_active_) return -1;
    esp_err_t err = esp_ota_write(handle_, data, len);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_write(len=%u): %s", (unsigned)len, esp_err_to_name(err));
        return err;
    }
    return 0;
}

int TR_OTA_Backend_esp::end()
{
    if (!session_active_) return -1;
    esp_err_t err = esp_ota_end(handle_);
    session_active_ = false;
    handle_ = 0;
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
        return err;
    }
    return 0;
}

int TR_OTA_Backend_esp::setBootPartition()
{
    if (!partition_) return -1;
    esp_err_t err = esp_ota_set_boot_partition(partition_);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition('%s'): %s",
                 partition_->label, esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "OTA boot partition set: '%s'", partition_->label);
    return 0;
}

int TR_OTA_Backend_esp::restoreBootPartition()
{
    // #1142 item 2.  esp_ota_set_boot_partition() has already rewritten otadata
    // by the time a session reaches ReadyToBoot, and there is no "undo" — the
    // only way back is to point it at the partition we are executing from.
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (!running) return -1;
    esp_err_t err = esp_ota_set_boot_partition(running);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "restore boot partition to '%s': %s",
                 running->label, esp_err_to_name(err));
        return err;
    }
    ESP_LOGW(TAG, "OTA boot partition RESTORED to the running image '%s' — "
                  "the cancelled update will not boot", running->label);
    return 0;
}

int TR_OTA_Backend_esp::readBack(size_t offset, uint8_t* buf, size_t len)
{
    if (!session_active_ || !partition_) return -1;
    esp_err_t err = esp_partition_read(partition_, offset, buf, len);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_partition_read('%s', %u, %u): %s", partition_->label,
                 (unsigned)offset, (unsigned)len, esp_err_to_name(err));
        return err;
    }
    return 0;
}

void TR_OTA_Backend_esp::abort()
{
    if (session_active_)
    {
        esp_ota_abort(handle_);
        session_active_ = false;
        handle_ = 0;
    }
    partition_ = nullptr;
}
