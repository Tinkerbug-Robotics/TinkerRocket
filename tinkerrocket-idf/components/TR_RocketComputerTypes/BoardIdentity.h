#pragma once
// Board identity that survives a reflash (#773 step 2).
//
// THE PROBLEM. The only hardware signal on the wire today is the `-v9` suffix
// inside the running image's own version string, and TR_BOARD_REV_STR beside
// it. Both come from the image, so both are circular: a board flashed with the
// wrong build reports the wrong board forever, and reports it confidently.
//
// THE FIX is not to replace that value but to have a SECOND, independent one —
// written to NVS when the board is provisioned, surviving every OTA — and to
// treat a DISAGREEMENT between the two as the signal. "What this board is" and
// "what this image was built for" are different questions, and the interesting
// answer is when they differ.
//
// This header is the pure part: normalising a revision string, comparing two,
// and the FC->OC payload encoding. NVS and BLE live in the projects.
//
// The payload rides the EXISTING FC_IDENTITY message, which is already a
// variable-length string the OC copies with a bounded memcpy — no struct, no
// static_assert, no fixed-width wire field to keep in step on two ends. That
// matters: growing a packed struct across the FC<->OC link is the change class
// that killed the whole command path in #1257.

#include <compat.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace board_identity {

/// Longest canonical revision we store. "V10" and "M1" fit with room; the cap
/// exists so a corrupt NVS value cannot become an unbounded string on the wire.
static constexpr size_t kMaxRev = 7;

/// Canonicalise a revision string: upper-case, and cut at the first character
/// that is not a letter or digit.
///
/// This is what lets the compile-time constants be compared against a
/// provisioned value without either side having to agree on prose.
/// TR_BOARD_REV_STR is "V10" on one build and "M2 (Tinker-Beetle V2)" on
/// another; both reduce to a token. Images built before #1593 said "V9/V10",
/// which reduces to "V9" — deliberately: that image cannot arm a V10, so a V10
/// board provisioned as "V10" running it is a genuine mismatch worth showing
/// rather than hiding.
///
/// Returns the number of characters written (0 when there is nothing usable).
inline size_t normalizeRev(const char* in, char* out, size_t out_len)
{
    if (out == nullptr || out_len == 0) return 0;
    out[0] = '\0';
    if (in == nullptr) return 0;
    size_t n = 0;
    for (size_t i = 0; in[i] != '\0' && n < out_len - 1; ++i)
    {
        const char c = in[i];
        const bool is_alnum = (c >= '0' && c <= '9') ||
                              (c >= 'a' && c <= 'z') ||
                              (c >= 'A' && c <= 'Z');
        if (!is_alnum)
        {
            if (n > 0) break;      // token ended
            continue;              // leading junk: skip it
        }
        out[n++] = (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
    }
    out[n] = '\0';
    return n;
}

/// True when two revision strings name the same board, after normalising.
/// An empty side is NOT a match — "unprovisioned" must never read as agreement.
inline bool revsMatch(const char* a, const char* b)
{
    char na[kMaxRev + 1], nb[kMaxRev + 1];
    const size_t la = normalizeRev(a, na, sizeof(na));
    const size_t lb = normalizeRev(b, nb, sizeof(nb));
    if (la == 0 || lb == 0) return false;
    return strcmp(na, nb) == 0;
}

/// Encode the FC->OC identity payload: the version string, then a NUL, then the
/// provisioned revision. Returns the byte count written.
///
/// Old OC, new FC: the OC's bounded memcpy into a zeroed buffer yields the
/// version as a C string and simply never looks past the NUL. Nothing breaks.
/// New OC, old FC: no second field, so the revision reads empty, which is
/// exactly "unprovisioned" — the honest answer for a board that has not been.
///
/// `gnss` (optional, a gnssTypeName() from RocketComputerTypes.h) adds a third
/// field: which GNSS receiver the FC found, "<version>\0<rev>\0<gnss>". A NUL
/// always ends the revision then, even an empty one ("<version>\0\0<gnss>"),
/// because an OC's decodePayload reads the revision up to the next NUL and
/// skips leading non-alphanumerics: "V9mosaic-G5" would read as "V9MOSAIC",
/// and an unprovisioned board's "mosaic-G5" as "MOSAIC". Every OC that
/// predates the field stops at that NUL and never looks further. Null or
/// empty `gnss` writes exactly the two-field payload.
///
/// `ota_ok` (optional, '1' or '0') adds a fourth field, one character: whether
/// the running image has confirmed itself. '1': no rollback is pending
/// (cancelled, or never armed). '0': the image booted PENDING_VERIFY and has
/// not confirmed, so the next reset boots the previous image. The apps wait
/// for '1' after an update instead of a fixed time
/// (docs/plans/rocket-firmware-bundle.md, Phase 3). The third field is
/// written then even when empty ("<version>\0<rev>\0\0" "1"), so a reader
/// of three fields still finds no receiver. Any other value writes no
/// fourth field.
inline size_t encodePayload(const char* version, const char* rev,
                            char* out, size_t out_len, const char* gnss = nullptr,
                            char ota_ok = '\0')
{
    if (out == nullptr || out_len == 0) return 0;
    size_t n = 0;
    if (version != nullptr)
        for (size_t i = 0; version[i] != '\0' && n < out_len - 1; ++i) out[n++] = version[i];
    if (n >= out_len - 1) { out[out_len - 1] = '\0'; return out_len - 1; }
    out[n++] = '\0';
    char norm[kMaxRev + 1];
    const size_t rn = normalizeRev(rev, norm, sizeof(norm));
    for (size_t i = 0; i < rn && n < out_len; ++i) out[n++] = norm[i];
    const bool ota = (ota_ok == '0' || ota_ok == '1');
    size_t gn = 0;
    if (gnss != nullptr)
        while (gnss[gn] != '\0') ++gn;
    // The whole third field or none of it: a cut name could read as another.
    if (n + 1 + gn > out_len) gn = 0;
    if (gn == 0 && !ota) return n;
    if (n + 1 > out_len) return n;
    out[n++] = '\0';
    for (size_t i = 0; i < gn; ++i) out[n++] = gnss[i];
    // The fourth field whole, or not at all.
    if (!ota || n + 2 > out_len) return n;
    out[n++] = '\0';
    out[n++] = ota_ok;
    return n;
}

/// The fourth field of a received payload (see encodePayload).
enum class OtaState : uint8_t
{
    Unknown = 0,    ///< no fourth field: an FC that predates it
    Pending = 1,    ///< '0': the image has not confirmed itself
    Confirmed = 2,  ///< '1': no rollback pending
};

inline OtaState decodeOtaState(const char* payload, size_t len)
{
    if (payload == nullptr) return OtaState::Unknown;
    size_t i = 0;
    for (int field = 0; field < 3; ++field)   // past the version, revision and receiver
    {
        while (i < len && payload[i] != '\0') ++i;
        if (i >= len) return OtaState::Unknown;
        ++i;
    }
    if (i >= len) return OtaState::Unknown;
    // One character, then the end or NUL padding.
    if (i + 1 < len && payload[i + 1] != '\0') return OtaState::Unknown;
    if (payload[i] == '1') return OtaState::Confirmed;
    if (payload[i] == '0') return OtaState::Pending;
    return OtaState::Unknown;
}

/// The third field of a received payload (see encodePayload): the GNSS
/// receiver's name, as the FC sent it. Empty when the payload has no third
/// field (an FC that predates it, or one that found no receiver), and when
/// the name does not fit `out` whole: a cut name could read as another. Only
/// letters, digits and '-' pass, so the name can go into the app's JSON as it
/// is; anything else empties the field too.
inline void decodeGnss(const char* payload, size_t len, char* out, size_t out_len)
{
    if (out == nullptr || out_len == 0) return;
    out[0] = '\0';
    if (payload == nullptr) return;
    size_t i = 0;
    for (int field = 0; field < 2; ++field)   // past the version and the revision
    {
        while (i < len && payload[i] != '\0') ++i;
        if (i >= len) return;
        ++i;
    }
    size_t n = 0;
    for (; i < len && payload[i] != '\0'; ++i)
    {
        const char c = payload[i];
        const bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') ||
                        (c >= 'A' && c <= 'Z') || c == '-';
        if (!ok || n + 1 >= out_len) { out[0] = '\0'; return; }
        out[n++] = c;
    }
    out[n] = '\0';
}

/// Split a received payload back into its two fields. `rev_out` is left empty
/// when the payload carries only a version, which is the pre-#773 shape.
inline void decodePayload(const char* payload, size_t len,
                          char* version_out, size_t version_len,
                          char* rev_out, size_t rev_len)
{
    if (version_out != nullptr && version_len > 0) version_out[0] = '\0';
    if (rev_out != nullptr && rev_len > 0) rev_out[0] = '\0';
    if (payload == nullptr || len == 0) return;

    size_t split = 0;
    while (split < len && payload[split] != '\0') ++split;

    if (version_out != nullptr && version_len > 0)
    {
        const size_t n = (split < version_len - 1) ? split : version_len - 1;
        memcpy(version_out, payload, n);
        version_out[n] = '\0';
    }
    if (rev_out == nullptr || rev_len == 0 || split >= len) return;

    const char* rev = payload + split + 1;
    size_t rlen = (split + 1 <= len) ? len - split - 1 : 0;
    // The tail may be NUL-padded by a fixed-size sender; stop at the first NUL.
    size_t r = 0;
    while (r < rlen && rev[r] != '\0') ++r;
    char raw[kMaxRev + 1];
    const size_t n = (r < sizeof(raw) - 1) ? r : sizeof(raw) - 1;
    memcpy(raw, rev, n);
    raw[n] = '\0';
    normalizeRev(raw, rev_out, rev_len);
}

// --- One-byte revision code for the flight log (#413) -----------------------
//
// The log needs to say which board produced it, and FlightSettingsData has two
// bytes of headroom against MAX_PAYLOAD. A string will not fit, so the
// revision is coded into one byte — but only the revision. Everything else
// about identity stays in the string world above, where it belongs.
//
// Layout, low to high:
//   bits 0-3  the number   (V9 -> 9, V10 -> 10, M1 -> 1)
//   bits 4-6  the family   (1 = V, 2 = M, 3 = B)
//   bit  7    ASSERTED: this came from the image's own build flag rather than
//             from the board's provisioned NVS value.
//
// 0x00 is "unknown", which is what every pre-v9 log decodes as and exactly
// what those logs are — the field was not recorded.
//
// WHY THE TOP BIT EXISTS. #773's whole point is that the image's idea of its
// board is CIRCULAR: a board flashed with the wrong build reports the wrong
// revision, confidently, forever. The provisioned NVS value is the independent
// one. A log that quietly mixed the two would be worse than one that carried
// neither, because a post-flight reader would trust it. So the byte says which
// question it is answering, and an ASSERTED value should be read as "the image
// believed this" rather than "the board is this".
static constexpr uint8_t kRevUnknown   = 0x00;
static constexpr uint8_t kRevAsserted  = 0x80;  // bit 7
static constexpr uint8_t kRevFamilyV   = 0x10;
static constexpr uint8_t kRevFamilyM   = 0x20;
static constexpr uint8_t kRevFamilyB   = 0x30;

/// Encode a normalised revision string ("V9", "M1", "V10") into the log byte.
/// Returns kRevUnknown for anything it cannot represent — never a wrong guess.
inline uint8_t encodeRevCode(const char* rev, bool asserted)
{
    char n[kMaxRev + 1];
    if (normalizeRev(rev, n, sizeof(n)) < 2) return kRevUnknown;

    uint8_t family = 0;
    switch (n[0])
    {
        case 'V': family = kRevFamilyV; break;
        case 'M': family = kRevFamilyM; break;
        case 'B': family = kRevFamilyB; break;
        default:  return kRevUnknown;
    }

    unsigned num = 0;
    for (size_t i = 1; n[i] != '\0'; ++i)
    {
        if (n[i] < '0' || n[i] > '9') return kRevUnknown;
        num = num * 10 + (unsigned)(n[i] - '0');
        if (num > 15) return kRevUnknown;   // does not fit the nibble
    }
    if (num == 0) return kRevUnknown;

    return (uint8_t)(family | (uint8_t)num | (asserted ? kRevAsserted : 0));
}

/// Render a log byte back to "V9" / "M1 (asserted)" / "unknown".
/// `out` must hold at least 16 bytes.
inline void revCodeToString(uint8_t code, char* out, size_t out_len)
{
    if (out == nullptr || out_len == 0) return;
    out[0] = '\0';
    const uint8_t num = (uint8_t)(code & 0x0F);
    const uint8_t family = (uint8_t)(code & 0x70);
    char letter = '\0';
    switch (family)
    {
        case kRevFamilyV: letter = 'V'; break;
        case kRevFamilyM: letter = 'M'; break;
        case kRevFamilyB: letter = 'B'; break;
        default: break;
    }
    if (letter == '\0' || num == 0)
    {
        strncpy(out, "unknown", out_len - 1);
        out[out_len - 1] = '\0';
        return;
    }
    char buf[16];
    const char* suffix = (code & kRevAsserted) ? " (asserted)" : "";
    snprintf(buf, sizeof(buf), "%c%u%s", letter, (unsigned)num, suffix);
    strncpy(out, buf, out_len - 1);
    out[out_len - 1] = '\0';
}

}  // namespace board_identity
