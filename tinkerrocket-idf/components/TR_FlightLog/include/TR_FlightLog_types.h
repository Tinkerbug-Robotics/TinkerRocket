#pragma once

#include <stdint.h>
#include <stddef.h>

namespace tr_flightlog {

// ---- NAND geometry (#671): RUNTIME, supplied by the backend ----
// The driver (TR_LogToFlash) resolves the chip's real geometry from RDID and
// TR_NandBackend reports it up through pageSize()/pagesPerBlock()/blockCount().
// The old compile-time constants (4096/64/2048 — the F35SQB004G, which is only
// the V8 bench part) were deliberately retired so stale uses fail to compile.
// These maxima exist ONLY to size static buffers; all arithmetic must use the
// backend-reported values, captured by TR_FlightLog::begin().
constexpr uint32_t NAND_PAGE_SIZE_MAX   = 4096;
constexpr uint32_t NAND_BLOCK_COUNT_MAX = 2048;

// ---- Block state (2 bits per block in the persistent bitmap) ----
enum BlockState : uint8_t {
    BLOCK_FREE      = 0,
    BLOCK_ALLOCATED = 1,
    BLOCK_BAD       = 2,
    BLOCK_RESERVED  = 3,
};

// ---- Per-page self-description, first 16 bytes of every flight page ----
// CRC covers everything after the crc32 field (magic + seq + flight_id +
// payload) so a bit-flip anywhere in the page is detected by the scanner.
struct __attribute__((packed)) PageHeader {
    uint32_t crc32;         // CRC32 over bytes[4..runtime_page_size-1]
    uint32_t magic;         // FPAG_MAGIC
    uint32_t seq_number;    // monotonic within the flight
    uint32_t flight_id;     // matches FlightIndexEntry.flight_id
};
static_assert(sizeof(PageHeader) == 16, "PageHeader must be 16 bytes");

constexpr uint32_t FPAG_MAGIC = 0x47415046;  // 'FPAG' little-endian

// ---- Flight index entry, appended on finalize ----
// `filename` is 28 bytes to fit the longest legal form
// "flight_YYYYMMDD_HHMMSS.bin\0" (27 chars incl null).
struct __attribute__((packed)) FlightIndexEntry {
    uint32_t magic;              // FLGT_MAGIC
    uint32_t flight_id;          // monotonic, assigned at prepareFlight
    char     filename[28];       // "flight_YYYYMMDD_HHMMSS.bin\0" or "flight_NNN.bin\0"
    uint16_t start_block;
    uint16_t n_blocks;
    uint32_t final_bytes;
    uint16_t crc16;              // reserved; dual-copy metadata uses its own CRC
    uint16_t radio_flight_id;    // #2210: the flight ID the rocket sent while it logged this
                                 // (radioFlightIdFor below). 0 = not known: a flight stored
                                 // before #2210 (the field was `reserved`, always 0), or one
                                 // put back after a power loss
};
static_assert(sizeof(FlightIndexEntry) == 48, "FlightIndexEntry layout check");

// ---- The flight ID a rocket sends over the radio (#2210) ----
// A base station logs what it hears in a file of its own, so one flight leaves
// two logs. To put them together again, the rocket sends a number with its SLOW
// LoRa frame (LoRaSlowData::flight_id) and lists the same number with the
// flight's file (wire_format::encodeFileListJson).
//
// The number comes from the flight index's save count (FlightIndex::sequence):
// `index_save` is the save that will store the flight, sequence() + 1 when the
// flight is prepared. That count lives on the flash chip beside the flights,
// goes up with every flight stored, deleted or renamed and never comes down, so
// the ID needs no storage of its own and deleting flights does not bring an old
// ID back. IDs go up, not by one: a deleted flight uses one too.
//
// 0 means no flight. 65,535 IDs, then 1 again.
//
// It is a strong hint and not proof. It starts again at 1 on a chip whose index
// is lost, two boards count alike, and a flight that starts again in the air
// after a power loss logs to a second file, which carries the same ID or the
// next one (it depends on whether the first file is back in the index by then).
// Whatever joins two logs checks it against which board sent it and against
// what the logs themselves say: when, how long, how high.
constexpr uint16_t RADIO_FLIGHT_ID_NONE = 0;
constexpr uint16_t radioFlightIdFor(uint32_t index_save) {
    return (index_save == 0)
               ? RADIO_FLIGHT_ID_NONE
               : static_cast<uint16_t>((index_save - 1u) % 65535u + 1u);
}

constexpr uint32_t FLGT_MAGIC = 0x54474C46;  // 'FLGT' little-endian

// ---- Public status / error code ----
enum class Status : uint8_t {
    Ok = 0,
    Error,
    NoSpace,          // no free contiguous range of requested size
    NotFound,         // filename / flight_id not in index
    CrcMismatch,
    OutOfRange,
    NotInitialized,
    BackendFailed,    // underlying NAND op failed
    PartialFlight,    // recovery: last flight had no finalized index entry
    RecoveryPending,  // #1127: brownout recovery failed; stored flights are
                      // readable and deletable, but no NEW flight may start
                      // until the orphaned range is resolved
};

constexpr const char* to_string(Status s) {
    switch (s) {
        case Status::Ok:              return "Ok";
        case Status::Error:           return "Error";
        case Status::NoSpace:         return "NoSpace";
        case Status::NotFound:        return "NotFound";
        case Status::CrcMismatch:     return "CrcMismatch";
        case Status::OutOfRange:      return "OutOfRange";
        case Status::NotInitialized:  return "NotInitialized";
        case Status::BackendFailed:   return "BackendFailed";
        case Status::PartialFlight:   return "PartialFlight";
        case Status::RecoveryPending: return "RecoveryPending";
    }
    return "?";
}

}  // namespace tr_flightlog
