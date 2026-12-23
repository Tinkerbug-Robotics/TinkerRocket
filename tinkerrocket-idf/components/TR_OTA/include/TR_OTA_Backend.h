#ifndef TR_OTA_BACKEND_H
#define TR_OTA_BACKEND_H

#include <cstdint>
#include <cstddef>

// Pure-virtual flash-side of an OTA session. The real ESP-IDF
// implementation wraps esp_ota_begin / esp_ota_write / esp_ota_end /
// esp_ota_set_boot_partition. Tests inject a fake that just tracks bytes.
//
// Owning, single-session: at most one begin() in flight at a time. abort()
// is always safe to call. Return values are 0 on success, non-zero on
// failure (errors are surfaced as TR_OTA_Receiver::Error::WriteFailed etc
// rather than propagated verbatim).
class TR_OTA_Backend
{
public:
    virtual ~TR_OTA_Backend() = default;

    virtual int begin(size_t image_size) = 0;
    virtual int write(const uint8_t* data, size_t len) = 0;
    virtual int end() = 0;
    virtual int setBootPartition() = 0;

    /// #1142 item 2: undo setBootPartition() — point otadata back at the
    /// partition we are RUNNING FROM.  abort() from ReadyToBoot used to report
    /// Idle while otadata was already switched, so the next reset booted the
    /// image the operator had just cancelled.  Returns 0 on success.
    virtual int restoreBootPartition() = 0;
    virtual void abort() = 0;
    /// Read back `len` bytes of the image staged by this session, from
    /// `offset` into it. The receiver re-hashes the staged image with it when
    /// the digest it kept while the chunks arrived disagrees (bench
    /// 2026-12-20: an OC self-OTA in PRELAUNCH reported sha_mismatch twice
    /// for an image that read back byte-for-byte correct). Valid between
    /// begin() and end()/abort(). The default cannot read back (-1), and the
    /// receiver then keeps the streamed verdict.
    virtual int readBack(size_t offset, uint8_t* buf, size_t len)
    {
        (void)offset; (void)buf; (void)len;
        return -1;
    }
};

#endif // TR_OTA_BACKEND_H
