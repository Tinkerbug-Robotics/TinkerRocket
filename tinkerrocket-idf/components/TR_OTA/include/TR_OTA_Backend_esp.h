#ifndef TR_OTA_BACKEND_ESP_H
#define TR_OTA_BACKEND_ESP_H

#include "TR_OTA_Backend.h"

#include <esp_ota_ops.h>
#include <esp_partition.h>

// Real ESP-IDF backend. Wraps esp_ota_begin / esp_ota_write / esp_ota_end /
// esp_ota_set_boot_partition. Picks the next OTA partition via
// esp_ota_get_next_update_partition().
class TR_OTA_Backend_esp : public TR_OTA_Backend
{
public:
    // When the target slot is erased. Flash erase runs with the cache off on
    // both cores, so whatever task calls begin()/write() stops, and so does
    // everything else that is not in IRAM, for as long as one erase command
    // runs; ESP-IDF yields 1 tick between commands and no more.
    enum class Erase : uint8_t
    {
        // esp_ota_begin(image_size): erase the whole image range before
        // begin() returns. 64 KB block erases, ~233 ms each on the V9 out
        // computer, so ~3.5 s for a 985 kB image before ready can be sent.
        // The flight computer's relay receiver keeps this: it erases before it
        // flips its I2S link to receive, and its forward-only ingest ring must
        // not stall mid-image (#1154 item 13).
        WholeImageAtBegin,

        // esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES): begin() erases nothing,
        // and esp_ota_write() erases each 4 KB sector as the image reaches it.
        // For the out computer's and base station's own updates over BLE,
        // where begin() and every chunk run on the NimBLE host task: a
        // multi-second erase there dropped the phone's link (2026-12-11, V9 OC,
        // 985,216 B image: supervision timeout in the millisecond the erase
        // ended). One sector at a time keeps each stall to one sector erase.
        SectorAsWritten,
    };

    explicit TR_OTA_Backend_esp(Erase erase = Erase::WholeImageAtBegin) : erase_(erase) {}
    ~TR_OTA_Backend_esp() override;

    int  begin(size_t image_size) override;
    int  write(const uint8_t* data, size_t len) override;
    int  end() override;
    int  setBootPartition() override;
    int  restoreBootPartition() override;   // #1142 item 2
    void abort() override;
    int  readBack(size_t offset, uint8_t* buf, size_t len) override;

    Erase eraseMode() const { return erase_; }

private:
    const Erase            erase_;
    const esp_partition_t* partition_ = nullptr;
    esp_ota_handle_t       handle_ = 0;
    bool                   session_active_ = false;
};

#endif // TR_OTA_BACKEND_ESP_H
