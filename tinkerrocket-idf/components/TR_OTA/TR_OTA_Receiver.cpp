#include "TR_OTA_Receiver.h"

#include <cstdio>
#include <cstring>

TR_OTA_Receiver::TR_OTA_Receiver(TR_OTA_Backend& backend)
    : backend_(backend)
{
}

TR_OTA_Receiver::~TR_OTA_Receiver()
{
    if (state_ != State::Idle && state_ != State::ReadyToBoot)
    {
        backend_.abort();
    }
}

void TR_OTA_Receiver::setStatusCallback(StatusCb cb, void* user_ctx)
{
    status_cb_ = cb;
    status_cb_user_ = user_ctx;
}

void TR_OTA_Receiver::resetSession()
{
    state_ = State::Idle;
    total_size_ = 0;
    bytes_written_ = 0;
    last_error_ = Error::Ok;
    std::memset(expected_sha_, 0, sizeof(expected_sha_));
    identity_done_ = false;          // #1125: per-session
    stream_hash_disagreed_ = false;
    hdr_len_ = 0;
    sha_.reset();
    report_ = VerifyReport{};
}

void TR_OTA_Receiver::notify()
{
    if (status_cb_)
    {
        status_cb_(status_cb_user_, state_, last_error_, bytes_written_);
    }
}

TR_OTA_Receiver::Check TR_OTA_Receiver::finishReceivedHash()
{
    sha_.finish(report_.received_sha);
    return (std::memcmp(report_.received_sha, expected_sha_, 32) == 0) ? Check::Matches
                                                                       : Check::Differs;
}

TR_OTA_Receiver::Check TR_OTA_Receiver::rehashStaged()
{
    TR_Sha256 staged;
    for (size_t off = 0; off < total_size_; off += sizeof(readback_))
    {
        const size_t left = total_size_ - off;
        const size_t n = (left < sizeof(readback_)) ? left : sizeof(readback_);
        if (backend_.readBack(off, readback_, n) != 0) return Check::Unreadable;
        staged.update(readback_, n);
    }
    staged.finish(report_.flash_sha);
    return (std::memcmp(report_.flash_sha, expected_sha_, 32) == 0) ? Check::Matches
                                                                    : Check::Differs;
}

size_t TR_OTA_Receiver::describeVerify(char* out, size_t cap) const
{
    if (!out || cap == 0) return 0;
    // The first 8 bytes of a digest, as 16 hex digits.
    auto head = [](const uint8_t sha[32], char hex[17]) {
        static const char kHex[] = "0123456789abcdef";
        for (int i = 0; i < 8; ++i)
        {
            hex[2 * i]     = kHex[sha[i] >> 4];
            hex[2 * i + 1] = kHex[sha[i] & 0x0F];
        }
        hex[16] = '\0';
    };
    char expected[17], received[17], flash[17];
    head(report_.expected_sha, expected);
    head(report_.received_sha, received);
    head(report_.flash_sha, flash);

    int n = 0;
    if (report_.received == Check::NotRun)
    {
        n = std::snprintf(out, cap, "app sent %s, nothing was checked", expected);
    }
    else
    {
        const char* verdict = (report_.received == Check::Matches) ? "matches" : "differs";
        switch (report_.flash)
        {
            case Check::Matches:
            case Check::Differs:
                n = std::snprintf(out, cap,
                                  "app sent %s, received bytes hash to %s (%s), "
                                  "flash reads back as %s (%s)",
                                  expected, received, verdict, flash,
                                  (report_.flash == Check::Matches) ? "matches" : "differs");
                break;
            case Check::Unreadable:
                n = std::snprintf(out, cap,
                                  "app sent %s, received bytes hash to %s (%s), "
                                  "flash could not be read back",
                                  expected, received, verdict);
                break;
            case Check::NotRun:
                n = std::snprintf(out, cap,
                                  "app sent %s, received bytes hash to %s (%s), "
                                  "flash not read back",
                                  expected, received, verdict);
                break;
        }
    }
    if (n < 0) { out[0] = '\0'; return 0; }
    return ((size_t)n < cap) ? (size_t)n : cap - 1;
}

TR_OTA_Receiver::Error TR_OTA_Receiver::begin(uint32_t total_size, const uint8_t sha256[32])
{
    if (state_ == State::Writing)
    {
        last_error_ = Error::AlreadyActive;
        notify();
        return Error::AlreadyActive;
    }

    // Clean restart from VerifyFailed / ReadyToBoot
    if (state_ != State::Idle)
    {
        backend_.abort();
        resetSession();
    }

    if (total_size == 0)
    {
        last_error_ = Error::BeginFailed;
        notify();
        return Error::BeginFailed;
    }

    int rc = backend_.begin(total_size);
    if (rc != 0)
    {
        last_error_ = Error::BeginFailed;
        state_ = State::VerifyFailed;
        notify();
        return Error::BeginFailed;
    }

    total_size_ = total_size;
    bytes_written_ = 0;
    std::memcpy(expected_sha_, sha256, sizeof(expected_sha_));
    sha_.reset();
    stream_hash_disagreed_ = false;
    report_ = VerifyReport{};
    std::memcpy(report_.expected_sha, sha256, sizeof(report_.expected_sha));

    identity_done_ = false;          // #1125: a fresh session re-checks
    hdr_len_ = 0;
    state_ = State::Writing;
    last_error_ = Error::Ok;
    notify();
    return Error::Ok;
}

void TR_OTA_Receiver::setExpectedIdentity(const char* project_name, const char* board_suffix)
{
    exp_project_[0] = '\0';
    exp_suffix_[0]  = '\0';
    if (project_name && project_name[0])
    {
        std::strncpy(exp_project_, project_name, sizeof(exp_project_) - 1);
        exp_project_[sizeof(exp_project_) - 1] = '\0';
    }
    if (board_suffix && board_suffix[0])
    {
        std::strncpy(exp_suffix_, board_suffix, sizeof(exp_suffix_) - 1);
        exp_suffix_[sizeof(exp_suffix_) - 1] = '\0';
    }
}

// #1125. Layout of esp_app_desc_t, which we parse by offset rather than by
// including esp_app_format.h so the component stays host-testable:
//   0  magic (u32)   4  secure_version (u32)   8  reserv1[2] (u32)
//   16 version[32]   48 project_name[32]       80 time[16]  96 date[16]
//   112 idf_ver[32]  144 app_elf_sha256[32]    176 reserv2[20]
bool TR_OTA_Receiver::checkImageIdentity()
{
    if (exp_project_[0] == '\0' && exp_suffix_[0] == '\0') return true;  // disabled

    const uint8_t* d = hdr_ + APP_DESC_OFFSET;
    uint32_t magic = 0;
    std::memcpy(&magic, d, sizeof(magic));
    if (magic != APP_DESC_MAGIC) return false;   // not an app image we can identify

    char version[33]      = {0};
    char project_name[33] = {0};
    std::memcpy(version,      d + 16, 32);
    std::memcpy(project_name, d + 48, 32);
    version[32] = '\0';
    project_name[32] = '\0';

    if (exp_project_[0] && std::strncmp(project_name, exp_project_, sizeof(exp_project_)) != 0)
    {
        return false;
    }
    // The version is "<sha><board suffix>[<bench suffix>]+<date>". A plain
    // search was unambiguous while every suffix was one digit (-v7 -v8 -v9
    // -m1), but "-v1" is a substring of "-v10" (#1593), so the match must also
    // END at a suffix boundary: '+' (the date), '-' (a bench or test suffix),
    // or the end of the string, where a 32-character version is clipped. The
    // apps parse the suffix with the same rule.
    if (exp_suffix_[0] && !hasBoardSuffix(version, exp_suffix_))
    {
        return false;
    }
    return true;
}

bool TR_OTA_Receiver::hasBoardSuffix(const char* version, const char* suffix)
{
    const size_t n = std::strlen(suffix);
    if (n == 0) return false;
    for (const char* p = std::strstr(version, suffix); p != nullptr; p = std::strstr(p + 1, suffix))
    {
        const char next = p[n];
        if (next == '\0' || next == '+' || next == '-') return true;
    }
    return false;
}

TR_OTA_Receiver::Error TR_OTA_Receiver::writeChunk(uint32_t offset, const uint8_t* data, size_t len)
{
    if (state_ != State::Writing)
    {
        // #1156 item 3: the StatusCb contract says the callback fires whenever
        // state_ OR last_error_ changes, and onFileTransferWrite relies on it
        // ("writeChunk pushes its own status via the receiver callback on
        // failure"). This was the one error path that changed last_error_ and
        // returned without notifying, so chunks arriving with no session open
        // produced no BLE status at all.
        last_error_ = Error::SessionNotActive;
        notify();
        return Error::SessionNotActive;
    }

    if (offset != bytes_written_)
    {
        last_error_ = Error::BadOffset;
        state_ = State::VerifyFailed;
        backend_.abort();
        notify();
        return Error::BadOffset;
    }

    if (bytes_written_ + len > total_size_)
    {
        last_error_ = Error::SizeOverflow;
        state_ = State::VerifyFailed;
        backend_.abort();
        notify();
        return Error::SizeOverflow;
    }

    // #1125: snapshot the head of the image so the app descriptor can be
    // identified. Runs before the backend write, so a wrong-board image is
    // refused rather than half-flashed.
    if (!identity_done_ && hdr_len_ < sizeof(hdr_))
    {
        const size_t want = sizeof(hdr_) - hdr_len_;
        const size_t take = (len < want) ? len : want;
        std::memcpy(hdr_ + hdr_len_, data, take);
        hdr_len_ += take;
        if (hdr_len_ >= sizeof(hdr_))
        {
            identity_done_ = true;
            if (!checkImageIdentity())
            {
                last_error_ = Error::ImageIdentityMismatch;
                state_ = State::VerifyFailed;
                backend_.abort();
                notify();
                return Error::ImageIdentityMismatch;
            }
        }
    }

    int rc = backend_.write(data, len);
    if (rc != 0)
    {
        last_error_ = Error::WriteFailed;
        state_ = State::VerifyFailed;
        backend_.abort();
        notify();
        return Error::WriteFailed;
    }

    sha_.update(data, len);
    bytes_written_ += len;
    // Don't notify on every chunk — the BLE layer rate-limits its own
    // status pushes. Caller can poll bytesWritten().
    return Error::Ok;
}

TR_OTA_Receiver::Error TR_OTA_Receiver::finish()
{
    if (state_ != State::Writing)
    {
        last_error_ = Error::SessionNotActive;
        notify();
        return Error::SessionNotActive;
    }

    // Everything from here is terminal work the caller cannot interrupt and
    // the device cannot report on: finishing the hash is cheap (the digest
    // was accumulated chunk by chunk), but backend_.end() is esp_ota_end(),
    // which re-reads and validates the whole staged image, and it blocks.
    // Announce that we have the image and are working on it BEFORE going
    // quiet — see State::Verifying for why silence alone is not good enough.
    state_ = State::Verifying;
    notify();

    if (bytes_written_ != total_size_)
    {
        last_error_ = Error::SizeMismatch;
        state_ = State::VerifyFailed;
        backend_.abort();
        notify();
        return Error::SizeMismatch;
    }

    // The hash is kept in software (TR_Sha256.h says why), so it is always
    // there and is a statement about the bytes this device was handed.
    report_.received = finishReceivedHash();
    bool accepted = (report_.received == Check::Matches);
    if (!accepted)
    {
        // Before refusing, hash what is actually in flash. Bench 2026-12-20
        // and 2026-12-31: an out computer on the pad refused an image whose
        // staged slot then read back, over USB, byte-for-byte correct. What
        // boots is what is in flash, so the read-back is the stronger check;
        // it only ever turns a refusal into an acceptance when the flash
        // holds exactly the image the app hashed. A backend that cannot read
        // back leaves the first verdict standing.
        report_.flash = rehashStaged();
        if (report_.flash == Check::Matches)
        {
            stream_hash_disagreed_ = true;
            accepted = true;
        }
    }
    if (!accepted)
    {
        last_error_ = Error::ShaMismatch;
        state_ = State::VerifyFailed;
        backend_.abort();
        notify();
        return Error::ShaMismatch;
    }

    int rc = backend_.end();
    if (rc != 0)
    {
        last_error_ = Error::EndFailed;
        state_ = State::VerifyFailed;
        notify();
        return Error::EndFailed;
    }

    rc = backend_.setBootPartition();
    if (rc != 0)
    {
        last_error_ = Error::SetBootFailed;
        state_ = State::VerifyFailed;
        notify();
        return Error::SetBootFailed;
    }

    state_ = State::ReadyToBoot;
    last_error_ = Error::Ok;
    notify();
    return Error::Ok;
}

TR_OTA_Receiver::Error TR_OTA_Receiver::abort()
{
    if (state_ == State::Writing || state_ == State::VerifyFailed)
    {
        backend_.abort();
    }
    else if (state_ == State::ReadyToBoot)
    {
        // #1142 item 2: finish() has already called setBootPartition(), so
        // otadata points at the new image RIGHT NOW.  Resetting to Idle here
        // told the app the update was cancelled while the next reset — a
        // watchdog, a brownout, the operator power-cycling because the app
        // said "idle" — would still boot the image they just cancelled.  On a
        // flight computer that is a different firmware than the one the
        // operator believes is loaded.
        //
        // The window is real and reachable: handleOtaFinish() arms the restart
        // 500 ms out, and BLE cmd 72 (abort) is dispatched in-place on the
        // NimBLE host task, which cancels that restart — so the vehicle keeps
        // running the old image with otadata pointing at the new one until
        // something resets it.
        if (backend_.restoreBootPartition() != 0)
        {
            // Could not put it back.  Stay in ReadyToBoot and say so — the
            // reboot IS still coming, and reporting Idle would be a lie.
            notify();
            return Error::BootAlreadyCommitted;
        }
    }
    resetSession();
    notify();
    return Error::Ok;
}
