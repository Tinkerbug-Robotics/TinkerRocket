// Fake TR_OTA_Backend for host tests. Tracks bytes written + lets tests
// inject failures into individual backend methods.
#ifndef FAKE_OTA_BACKEND_H
#define FAKE_OTA_BACKEND_H

#include <cstddef>
#include <cstdint>
#include <vector>

#include "TR_OTA_Backend.h"

class FakeOTABackend : public TR_OTA_Backend
{
public:
    // ---- failure injection (set non-zero to make the corresponding call fail) ----
    int begin_rc           = 0;
    int write_rc           = 0;
    int end_rc             = 0;
    int set_boot_rc        = 0;
    int restore_boot_rc    = 0;   // #1142 item 2
    bool fail_write_after_n = false;   // if true, write returns -100 after `write_fail_threshold` bytes
    size_t write_fail_threshold = 0;

    // ---- observable state ----
    bool   active = false;
    size_t total_size = 0;
    size_t bytes_written = 0;
    bool   boot_set = false;
    bool   aborted_once = false;
    bool   ended_once = false;
    int    begin_calls = 0;
    int    abort_calls = 0;
    int    restore_boot_calls = 0;   // #1142 item 2
    std::vector<uint8_t> bytes;   // exactly the data passed through write()

    // ---- read-back (the receiver re-hashes the staged image with it) ----
    bool   can_read_back = true;    // false: the base class's "cannot read back"
    int    read_back_rc = 0;        // non-zero: every read fails
    long   corrupt_read_at = -1;    // >= 0: that byte reads back flipped (a bad flash write)
    int    read_back_calls = 0;

    // ---- a write that stores other bytes than it was handed ----
    // >= 0: that byte of the image reaches flash flipped. With a caller that
    // hands over an image flipped at the same byte, the flash ends up holding
    // the right image while the bytes that were hashed on the way in were
    // wrong: the bench case of 2026-12-20 and 2026-12-31, where a refused
    // slot read back byte-for-byte correct.
    long   flip_on_write_at = -1;

    int begin(size_t image_size) override
    {
        ++begin_calls;
        if (begin_rc != 0) return begin_rc;
        active = true;
        total_size = image_size;
        bytes_written = 0;
        bytes.clear();
        bytes.reserve(image_size);
        return 0;
    }

    int write(const uint8_t* data, size_t len) override
    {
        if (write_rc != 0) return write_rc;
        if (fail_write_after_n && bytes_written + len > write_fail_threshold) return -100;
        if (!active) return -1;
        bytes.insert(bytes.end(), data, data + len);
        if (flip_on_write_at >= 0 && (size_t)flip_on_write_at >= bytes_written &&
            (size_t)flip_on_write_at < bytes_written + len)
        {
            bytes[(size_t)flip_on_write_at] ^= 0xFF;
        }
        bytes_written += len;
        return 0;
    }

    int end() override
    {
        ended_once = true;
        if (end_rc != 0) { active = false; return end_rc; }
        active = false;
        return 0;
    }

    int setBootPartition() override
    {
        if (set_boot_rc != 0) return set_boot_rc;
        boot_set = true;
        return 0;
    }

    // #1142 item 2: points otadata back at the running image.
    int restoreBootPartition() override
    {
        ++restore_boot_calls;
        if (restore_boot_rc != 0) return restore_boot_rc;
        boot_set = false;
        return 0;
    }

    int readBack(size_t offset, uint8_t* buf, size_t len) override
    {
        if (!can_read_back) return TR_OTA_Backend::readBack(offset, buf, len);
        ++read_back_calls;
        if (read_back_rc != 0) return read_back_rc;
        if (offset + len > bytes.size()) return -2;
        for (size_t i = 0; i < len; ++i)
        {
            buf[i] = bytes[offset + i];
            if ((long)(offset + i) == corrupt_read_at) buf[i] ^= 0xFF;
        }
        return 0;
    }

    void abort() override
    {
        ++abort_calls;
        aborted_once = true;
        active = false;
    }
};

#endif  // FAKE_OTA_BACKEND_H
