#ifndef TR_OTA_RECEIVER_H
#define TR_OTA_RECEIVER_H

#include <cstdint>
#include <cstddef>

#include "TR_OTA_Backend.h"
#include "TR_Sha256.h"

// State-machine + SHA-256 accumulator on top of a TR_OTA_Backend.
//
// Chunk ordering: writeChunk() requires the offset to equal bytesWritten().
// The BLE transport already preserves order via write-with-response, so
// out-of-order is treated as a protocol error rather than buffered.
//
// Thread model: not thread-safe. Caller serializes on a single task.
class TR_OTA_Receiver
{
public:
    enum class State : uint8_t {
        Idle,           // No session
        Writing,        // begin() succeeded, chunks accepted
        // finish() accepted and the terminal work is running: esp_ota_end()
        // re-reads and validates the staged image, then the boot partition is
        // set. That work BLOCKS the caller — on the OC it blocks the BLE
        // command path — so the device cannot say anything more until it is
        // done. This state is emitted before it starts, which is the only
        // moment available to say "I have it, I am working on it".
        //
        // Measured on the bench 2026-09-10, out-computer console, 815,696 B
        // image: OTA_FINISH at t=43.71 s, ready to boot at t=44.09 s. So the
        // blocking work is 380 ms — far less than the finish window suggests.
        // What fills that window is the tail of the TRANSFER draining out of
        // the phone's BLE stack: the app stopped pumping ~26 s before this MCU
        // saw FINISH.
        //
        // This state is therefore not what rescues a slow flash — the 2 Hz
        // `writing` updates and their climbing byte count do that. What it
        // uniquely says is "I have the whole image and am committing it",
        // which separates a lost OTA_FINISH from a slow one.
        //
        // In-process only: nothing serializes this enum. The FC mirrors it
        // onto the wire as OTA_RELAY_VERIFYING and the OC renders it as the
        // "verifying" ota_status token.
        Verifying,
        ReadyToBoot,    // finish() OK; caller may esp_restart()
        VerifyFailed,   // terminal — abort() to return to Idle
    };

    enum class Error : uint8_t {
        Ok = 0,
        AlreadyActive,          // begin() called twice
        SessionNotActive,       // writeChunk/finish without begin
        BeginFailed,            // backend->begin() returned non-zero
        BadOffset,              // chunk offset != bytes_written_
        SizeOverflow,           // chunk would push past total_size_
        WriteFailed,            // backend->write() returned non-zero
        SizeMismatch,           // finish() called before total bytes received
        ShaMismatch,            // computed SHA != expected
        HashUnavailable,        // #1142 item 1: the SHA-256 was never computed.
                                // Never returned by this class since 2026-12-31:
                                // the hash is computed in software (TR_Sha256)
                                // and cannot fail. The value and its
                                // "hash_unavailable" token stay, because a unit
                                // on older firmware still sends it and both
                                // apps have a sentence for it.
        EndFailed,              // backend->end() returned non-zero
        SetBootFailed,          // backend->setBootPartition() returned non-zero
        ImageIdentityMismatch,  // #1125: the incoming image's app descriptor names a
                                // different project or a different board revision
        BootAlreadyCommitted,   // #1142 item 2: abort() from ReadyToBoot could not
                                // put otadata back — the new image WILL boot
        RelayRingOverflow,      // #1154 item 13: the FC's I2S ingest ring dropped
                                // bytes during an FC-relay session. Never returned
                                // by this class — the relay layer reports it in
                                // place of the SizeMismatch it would otherwise
                                // present as, because the OC image pump is
                                // forward-only and a single dropped byte ends the
                                // session with no retransmit.
    };

    // Optional status callback. Fired synchronously inside begin/writeChunk/
    // finish/abort whenever state_ or last_error_ changes. detail may be a
    // brief string (machine-stable token, not human prose) or nullptr.
    using StatusCb = void(*)(void* user_ctx, State state, Error err, size_t bytes_written);

    explicit TR_OTA_Receiver(TR_OTA_Backend& backend);

    // #1125: refuse an image that was not built for THIS project and board.
    //
    // Nothing in the OTA path inspected the incoming image: begin() takes a
    // size and a SHA, writeChunk() checks ordering, and esp_ota_end() validates
    // the header, segment layout and chip id — none of which distinguishes a
    // flight-computer image built for V8 from one built for V9. They differ
    // where it matters most: PYRO_ARM is GPIO5 on V8 and GPIO16 on V9, and on
    // V9 GPIO5 is the rail latch. A -v8 image on a V9 board therefore arms the
    // power-hold pin and never asserts the real ARM line, continuity still
    // reads normal on the pad, and no channel can conduct at apogee.
    //
    // `project_name` must match exactly. `board_suffix` is the CMake
    // TR_BOARD_SUFFIX ("-v9", "-v10", "-m1", ...) and must appear in the
    // image's version string followed by '+', '-' or the end, so "-v1" does
    // not match a "-v10" image (#1593). Pass nullptr or "" for either to skip
    // that half; with both unset the check is disabled and behaviour is
    // unchanged, which is what keeps existing callers and the host tests valid.
    void setExpectedIdentity(const char* project_name, const char* board_suffix);

    // Offset of esp_app_desc_t within an ESP-IDF app image: the image header
    // plus the first segment header. The descriptor is the first thing in that
    // segment, so it is fully present once this many bytes have arrived.
    static constexpr size_t APP_DESC_OFFSET = 32;
    static constexpr size_t APP_DESC_SIZE   = 256;
    static constexpr uint32_t APP_DESC_MAGIC = 0xABCD5432u;

    // True when `suffix` occurs in `version` and ends at a suffix boundary
    // ('+', '-' or the end of the string). The rule setExpectedIdentity uses.
    static bool hasBoardSuffix(const char* version, const char* suffix);
    ~TR_OTA_Receiver();

    TR_OTA_Receiver(const TR_OTA_Receiver&) = delete;
    TR_OTA_Receiver& operator=(const TR_OTA_Receiver&) = delete;

    void setStatusCallback(StatusCb cb, void* user_ctx);

    // Open a session. total_size: full image bytes; sha256: expected SHA-256
    // of the full image, exactly 32 bytes.
    Error begin(uint32_t total_size, const uint8_t sha256[32]);

    // Append the next chunk. offset must equal bytesWritten().
    Error writeChunk(uint32_t offset, const uint8_t* data, size_t len);

    // Verify SHA, end backend write, set boot partition. State becomes
    // ReadyToBoot on success (caller schedules reboot). On failure the
    // session is aborted internally — state becomes VerifyFailed.
    Error finish();

    // Cancel an in-flight session.
//
// #1142 item 2: NOT unconditionally "resets to Idle", which is what this said
// before.  From ReadyToBoot the boot partition has already been committed by
// finish(), so abort() must put otadata back before it may claim the session is
// gone.  If that restore fails the state stays ReadyToBoot and
// Error::BootAlreadyCommitted is returned, so the caller can tell the operator
// the reboot is still coming rather than showing them "idle".
    Error abort();

    State  state()         const { return state_; }
    Error  lastError()     const { return last_error_; }
    size_t bytesWritten()  const { return bytes_written_; }
    size_t expectedSize()  const { return total_size_; }
    /// The digest kept while the chunks arrived disagreed with the expected
    /// one, and re-hashing the staged image from flash then matched: the
    /// image was accepted on the read-back. Set by finish(), cleared by
    /// begin(). For a warning in the caller's log: the bytes that were hashed
    /// were not the bytes that reached flash, which is worth knowing about.
    bool   streamHashDisagreed() const { return stream_hash_disagreed_; }

    /// What one of finish()'s two hash checks found.
    enum class Check : uint8_t {
        NotRun,      // finish() did not get to it, or did not need it
        Matches,     // it is the hash the app sent
        Differs,     // it is another hash
        Unreadable,  // the flash check only: the staged image could not be read back
    };

    /// What finish() compared, for the caller's log. Until 2026-12-31 a
    /// refused image said `sha_mismatch` and nothing else, so three different
    /// faults looked the same on the console and on the phone: wrong bytes in
    /// flash, a hash that was wrong over right bytes, and a read-back that
    /// never ran. Filled by finish() once the whole image has arrived, cleared
    /// by begin(). The digests are whole, so one can be checked against a
    /// build machine's sha256sum.
    struct VerifyReport {
        Check   received = Check::NotRun;   // the hash kept while the chunks arrived
        Check   flash    = Check::NotRun;   // the hash of the staged image read back from flash
        uint8_t expected_sha[32] = {};      // what the app sent in OTA_BEGIN
        uint8_t received_sha[32] = {};      // valid unless `received` is NotRun
        uint8_t flash_sha[32]    = {};      // valid when `flash` is Matches or Differs
    };
    const VerifyReport& verifyReport() const { return report_; }

    /// The report as one console line, for example
    ///   "app sent 913729258b87b3fa, received bytes hash to 5a01bc3f9d2e6610
    ///    (differs), flash reads back as 913729258b87b3fa (matches)"
    /// Each digest is shown by its first 8 bytes. Always NUL-terminated;
    /// returns the length written. 160 bytes hold the longest line.
    size_t describeVerify(char* out, size_t cap) const;

private:
    TR_OTA_Backend& backend_;

    State state_ = State::Idle;
    Error last_error_ = Error::Ok;
    size_t total_size_ = 0;
    size_t bytes_written_ = 0;
    uint8_t expected_sha_[32] = {};

    // The image's SHA-256, kept in software as the chunks arrive. TR_Sha256.h
    // says why it is not the chip's hasher.
    TR_Sha256 sha_;
    bool  stream_hash_disagreed_ = false;
    VerifyReport report_;
    // rehashStaged() reads the staged image back through this. A member and
    // not the stack or the heap: finish() runs on the out computer's NimBLE
    // host task, whose stack is 4 KB, and a check that needs an allocation
    // can fail for a reason that says nothing about the image. Small, because
    // the read-back only runs after a disagreement.
    uint8_t readback_[256];

    // #1125 identity check
    char     exp_project_[32] = {0};
    char     exp_suffix_[16]  = {0};
    bool     identity_done_   = false;   // checked (or skipped) for this session
    uint8_t  hdr_[APP_DESC_OFFSET + APP_DESC_SIZE] = {0};
    size_t   hdr_len_         = 0;
    // Returns false when the buffered header names a different project/board.
    bool checkImageIdentity();

    StatusCb status_cb_ = nullptr;
    void* status_cb_user_ = nullptr;

    void resetSession();
    void notify();
    // Finishes the hash kept while the chunks arrived and compares it with
    // the app's: Matches or Differs.
    Check finishReceivedHash();
    // SHA-256 of the staged image read back from flash (backend readBack),
    // against the app's. Unreadable when the backend cannot read back or a
    // read fails.
    Check rehashStaged();
};

#endif // TR_OTA_RECEIVER_H
