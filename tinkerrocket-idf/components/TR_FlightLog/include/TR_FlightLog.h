#pragma once

#include "BlockStateBitmap.h"
#include "FlightIndex.h"
#include "FlightLogLock.h"
#include "TR_BitmapStore.h"
#include "TR_FlightLog_types.h"
#include "TR_NandBackend.h"

namespace tr_flightlog {

// Custom append-only NAND flight-log layer. Replaces LittleFS on the write
// hot path; preserves BLE cmd 2 / 3 / 4 wire formats on the read side.
//
// Owns blocks [flight_region_start, flight_region_end) of the NAND as raw
// storage, plus four metadata blocks for the flight index + bitmap shadow.
//
// Stage 1 scaffold: only types and the interface are defined. Method bodies
// land in subsequent steps (see docs/plans/50-custom-nand-flight-log.md).
class TR_FlightLog {
public:
    struct Config {
        // Counts are in BLOCKS, whose byte size is runtime chip geometry
        // (#671): 256 KB on the legacy V8 bench part, 128 KB on the GD5F
        // parts — so 40 blocks is ~10 MB or ~5 MB depending on the chip.
        // prealloc history: was 256 (32 MB / ~8.5 min); with recovered
        // flights now trimmed (scanForBrownoutRecovery) that headroom was
        // pure waste/fragmentation.
        uint16_t prealloc_blocks     = 40;
        uint16_t extend_blocks       = 32;    // overflow step (~200 ms stall)
        uint16_t flight_region_start = 32;    // first block owned by this layer
        // #671: 0 = derive from the chip at begin(): flight_region_end =
        // blockCount - 4 and metadata = the top four blocks. The old
        // compile-time defaults (2044 / {2044..2047}) described the 2048-block
        // legacy part and were OFF-DIE on the mini's 1024-block chip. Callers
        // that need the numbers before begin() (auto-evict targets, bitmap
        // store binding) read the backend geometry and fill these explicitly.
        uint16_t flight_region_end   = 0;     // 0 = blockCount - 4
        uint16_t metadata_blocks[4]  = {0, 0, 0, 0};  // all-0 = top 4 blocks
        // #277: wall-clock cap on one brownout-recovery pass so a chip with many
        // large orphaned ranges can't scan for minutes and look hung past the
        // app's 180 s power-on watchdog. Checked at run boundaries (never
        // mid-run), so any unscanned runs simply defer to the next boot. 0 = off.
        uint32_t recovery_budget_ms  = 90000;  // 90 s, comfortably under 180 s
        // Monotonic-ms source for the budget; nullptr uses the built-in source
        // (esp_timer on hardware, 0 on host so the budget is inert in tests).
        uint32_t (*now_ms)()         = nullptr;

        // #315: rolling-buffer auto-eviction. When true, prepareFlight reclaims
        // space by deleting the oldest finalized flight(s) at arm time until the
        // new flight fits, an index slot is free, AND at least
        // auto_evict_target_free_blocks remain free. Default OFF (opt-in):
        // deleting an un-downloaded flight is destructive, so it stays gated
        // until bench-trusted. The active/in-progress flight is never a candidate
        // (it isn't in the index until finalizeFlight), and eviction runs only
        // here — before launch — never mid-flight. Evictions are counted
        // (autoEvictedCount) so the OC can surface them; never silent.
        bool     auto_evict_oldest             = false;
        // Free-block headroom to restore at arm time when auto_evict_oldest is on.
        // Eviction continues oldest-first until FREE blocks reach this floor, so
        // the card keeps a rolling buffer instead of evicting one flight per arm.
        // Clamped to the flight region; 0 means "reclaim only just enough to fit".
        uint16_t auto_evict_target_free_blocks = 0;
        // #1758: the room, unbroken, to clear for the new flight at arm when
        // auto_evict_oldest is on. Eviction also continues oldest-first until
        // the stretch the flight starts in holds this many FREE blocks from its
        // start. A flight is one contiguous range and nothing evicts in flight,
        // so a total-free floor alone let a long flight's log end at the next
        // stored flight. Clamped to the flight region; 0 = no room target.
        uint16_t auto_evict_target_room_blocks = 0;

        // #1279 follow-up: run the boot recovery scan OFF the caller's thread.
        // begin() then returns as soon as the bitmap and index are loaded, and
        // the caller drives the scan later via runDeferredRecovery() from a
        // task of its own. Default OFF, so every existing caller (the mini,
        // the host tests) keeps the synchronous behaviour unchanged.
        //
        // Why this exists: the scan walks the whole flight region reading
        // pages, and on a large orphaned run that is minutes. Synchronously,
        // that time is stolen from whatever called begin() — on the out
        // computer, the loop task that also dispatches every BLE command, so
        // the rocket could not be powered on at all until it finished (#1279).
        // The 90 s budget bounds the damage but cannot remove it, and it also
        // means a run bigger than the budget is re-scanned and re-abandoned on
        // every boot, so it never resolves. Deferring fixes both: the caller
        // comes up immediately, and the scan can then be allowed to RUN TO
        // COMPLETION because it is no longer holding anything up.
        bool     defer_recovery                = false;
    };

    TR_FlightLog() = default;

    // `bitmap_store` is optional — pass nullptr for volatile (test / first-boot)
    // operation. On hardware, supply an NVS-backed store so the bitmap survives
    // reboots.
    Status begin(TR_NandBackend& nand, const Config& cfg,
                 TR_BitmapStore* bitmap_store = nullptr);

    // Mark a block as bad (sticky; persists immediately if a store is attached).
    Status markBlockBad(uint32_t block);

    // Inspect the bitmap — exposed for tests and for diagnostic reporting.
    const BlockStateBitmap& bitmap() const { return bitmap_; }
    const FlightIndex&      index()  const { return index_; }

    // FREE blocks inside [flight_region_start, flight_region_end) — the space
    // this layer can actually give a flight. This, not
    // bitmap().countInState(BLOCK_FREE), is the number to compare against
    // prealloc_blocks: the whole-die count also holds the always-free
    // pre-region (LFS) and metadata blocks, so it reads 36 blocks high on
    // every shipping geometry and moved the OC's SH_BAD trip point from 80
    // genuinely free blocks to 44 (#1235 item 3). The #315 eviction floor has
    // always been measured this way; the health verdict now is too.
    uint32_t regionFreeBlocks() const;

    // #1758: the room a flight has to log in. room_blocks is the most blocks
    // its range can ever hold: the FREE blocks from its start until a stored
    // flight or the region end stops it (BAD blocks are stepped over, and a
    // flight cannot continue in a second range). While a flight is active,
    // that is the blocks it holds plus those it can still extend into.
    // Otherwise it is what the next prepareFlight() would give: with
    // auto_evict_oldest, after the evictions it would make, planned on a copy
    // of the bitmap with nothing deleted. region_free_blocks is
    // regionFreeBlocks() on the same terms, and evictions is how many stored
    // flights that arm would delete. All zero before begin() or after a failed
    // recovery.
    struct FlightRoom {
        uint32_t room_blocks        = 0;
        uint32_t region_free_blocks = 0;
        uint32_t evictions          = 0;
    };
    FlightRoom flightRoom();
    // flightRoom() without waiting for the lock (#2010): false, `out`
    // untouched, while another task holds it. The flush task holds it through
    // an arm's pre-create erase (~400 ms) and each in-flight extension; the
    // OC's loop, which sends the LoRa frames, must not wait that long.
    bool tryFlightRoom(FlightRoom& out);

    // Active-flight accessors (stable after prepareFlight, before finalizeFlight).
    bool      isFlightActive()     const { return flight_active_; }
    uint32_t  activeFlightId()     const { return active_flight_id_; }
    uint32_t  activeStartBlock()   const { return active_start_block_; }
    uint32_t  activeBlockCount()   const { return active_n_blocks_; }
    uint32_t  activePagesWritten() const { return active_next_page_; }

    // #2210: the flight ID to send over the radio (radioFlightIdFor): that of
    // the flight prepared last since begin(), so it stays after the flight is
    // finalized, until the next is prepared. 0 before the first. Read by the
    // OC's loop for each SLOW frame while the flush task prepares, so it is
    // one 16-bit value and takes no lock.
    uint16_t  radioFlightId()      const { return radio_flight_id_; }

    // For a flight that is written from recovered data (the OC's MRAM ring
    // after a dirty start), between its prepareFlight and its finalizeFlight:
    // none of it went out under the number that prepare took. So the flight
    // is stored with none, as the flights the recovery scan puts back are,
    // and the rocket sends none until a flight is prepared for logging. The
    // number is not handed out again.
    void      clearRadioFlightId()       { radio_flight_id_ = RADIO_FLIGHT_ID_NONE; }

    // Number of times the pre-allocated range has been extended mid-flight.
    // Useful for post-flight log analysis to spot overflow events.
    uint32_t  overflowExtensionCount() const { return extension_count_; }

    // #371 diagnostics. salvagedBlockCount(): runtime bad blocks that had
    // already-written pages relocated to a good block (distinguishes a
    // mid-block program failure — where data was preserved — from a clean
    // page-0 skip-ahead, which relocates nothing). unrecoverablePageCount():
    // salvaged pages that could not be re-read from the retired block and were
    // replaced with a zeroed placeholder to keep the stream aligned (expected
    // to stay 0; a non-zero value flags genuine, unavoidable loss).
    uint32_t  salvagedBlockCount()    const { return salvaged_block_count_; }
    uint32_t  unrecoverablePageCount() const { return unrecoverable_page_count_; }

    // #315 rolling-buffer eviction telemetry. autoEvictedCount(): cumulative
    // number of finalized flights auto-deleted since begin() to make room at arm
    // time (stays 0 unless Config::auto_evict_oldest). lastEvictedFlightId():
    // flight_id of the most recently auto-evicted flight (0 if none). The OC
    // surfaces both in the storage-stats telemetry + a log line so a rolling
    // eviction is observable, never silent.
    uint32_t  autoEvictedCount()      const { return auto_evicted_count_; }
    uint32_t  lastEvictedFlightId()   const { return last_evicted_flight_id_; }

    // #510 (#388 contention): wall time writeFrame spent BLOCKED acquiring
    // mutex_, per stats window — the flush task's per-page waits behind a
    // concurrent BLE listFlights/readFlightPage are otherwise folded
    // invisibly into the logger's write timing. Max single wait + window sum;
    // reset alongside the logger's resetIntervalTimings(). On host builds the
    // clock is inert (0), matching monotonic_ms().
    uint32_t  writeLockWaitMaxUs() const { return wf_lock_wait_max_us_; }
    uint32_t  writeLockWaitSumUs() const { return wf_lock_wait_sum_us_; }
    void      resetLockWaitStats()       { wf_lock_wait_max_us_ = 0; wf_lock_wait_sum_us_ = 0; }

    // Pre-launch: pick + erase a free contiguous range. Stalls for
    // cfg_.prealloc_blocks erases — ~120 ms at the current 40 (#837 item 10;
    // this said ~770 ms, the figure for the retired 256-block prealloc, so a
    // reader sizing the arm-time window planned for 6x the real stall).
    // Writes the assigned flight_id to `flight_id_out` on success.
    //
    // This is the synchronous form. On hardware, prefer
    // requestPrepareFlight() + servicePendingPrepareFlight() so the prealloc-sized
    // erase loop runs on the flush task's core (Core 0) instead of blocking
    // sensor ingest on the calling core (issue #77).
    Status prepareFlight(uint32_t& flight_id_out);

    // Defer a prepareFlight call. Sets a flag and returns immediately; the
    // prealloc-sized erase loop (~120 ms at 40 blocks) is performed by a
    // later servicePendingPrepareFlight()
    // call (typically from the flush task on Core 0). Idempotent — calling
    // multiple times before service queues at most one prepare. No-op if a
    // flight is already active.
    void requestPrepareFlight();

    // True iff requestPrepareFlight() has been called and the request has not
    // yet been picked up by servicePendingPrepareFlight().
    bool isPrepareFlightPending() const { return prepare_request_pending_; }

    // If a request is pending and no flight is currently active, runs
    // prepareFlight() inline and reports its outcome via id_out / status_out.
    // Returns true when work was done; false when there was nothing to do
    // (no request pending, or a flight is already active). The pending flag
    // is cleared in either case so a stale request can't fire after the
    // flight has been started by some other path.
    //
    // Intended call site: once per flush-task iteration on the same core that
    // owns expensive NAND I/O.
    bool servicePendingPrepareFlight(uint32_t& id_out, Status& status_out);

    // Hot path: deterministic page write. Called by flush task.
    // `page` must be exactly pageSize() bytes (runtime). No allocation, no metadata.
    // The caller owns the page layout — recovery requires a PageHeader at the
    // start; consider `writeFrame` instead for that case.
    Status writePage(const uint8_t* page);

    // Hot-path helper: wrap `payload` (up to payloadPerPage() — the runtime
    // page size minus the 16-byte PageHeader: 4080 on the legacy part, 2032
    // on the GD5F parts) in a PageHeader (active flight_id + monotonic seq +
    // CRC32) and program it. This is the recommended write API — pages written via
    // writeFrame are recoverable by the brownout scanner if finalizeFlight is
    // never called.
    Status writeFrame(const uint8_t* payload, size_t payload_len);

    // Post-flight: append index entry. May stall.
    Status finalizeFlight(const char* filename, uint32_t final_bytes);

    // BLE-facing read surface.
    size_t listFlights(FlightIndexEntry* out, size_t max, size_t page, size_t per_page);
    Status readFlightPage(const char* filename, uint32_t offset, uint8_t* buf,
                          size_t buf_len, size_t& out_len);
    Status deleteFlight(const char* filename);    // releases blocks for reuse
    Status renameFlight(const char* old_name, const char* new_name);

    // --- Introspection / test surface ---
    bool          isInitialized() const { return initialized_; }

    // #1127: true when begin()'s brownout-recovery scan failed. The stored
    // flights stay listable, readable and DELETABLE — deleting is the remedy
    // when the scan failed because the index was full — but prepareFlight()
    // refuses, because the orphaned range is unresolved and a new allocation
    // could land on it. A flight already being logged when a deferred scan
    // fails keeps logging: its range is apart from every orphan.
    bool          recoveryFailed() const { return recovery_failed_; }

    // #1279 follow-up. True between a defer_recovery begin() and the
    // runDeferredRecovery() that completes it — the index and bitmap are
    // usable, but orphaned runs have not been reconciled yet.
    //
    // NOT a write gate, deliberately. Allocation safety does not depend on the
    // scan: findContiguousFree only ever hands out BLOCK_FREE blocks, and an
    // orphaned run is BLOCK_ALLOCATED, so a new flight cannot land on one
    // whether or not recovery has run. What the scan adds is RECOVERING the
    // data in those runs and freeing their unused tails. A flight may be armed
    // and logged while it runs: the scan skips the active flight's range, does
    // each page read under the object lock, and a flight armed meanwhile gets
    // an id above every orphan's.
    bool          recoveryDeferred() const { return recovery_deferred_; }

    // Run the deferred scan to completion. Call from a task that can afford
    // minutes; it takes the object lock only in short bursts (never across the
    // page reads), so writeFrame and the download path are not stalled behind
    // it: one page read per burst. No-op unless begin() deferred. The budget is deliberately NOT
    // enforced here — it exists to stop the scan holding up a caller, and a
    // deferred scan holds up nobody.
    Status        runDeferredRecovery();

    // #1717: the newest orphaned flight's tail, found without the scan.
    //
    // A flight cut off by a reboot is an ALLOCATED range that no index entry
    // covers. runDeferredRecovery() indexes it, but it reads every page of the
    // run, which is minutes for a long flight, and an out computer resuming a
    // flight has to hand the flight computer its last snapshot within seconds.
    // This finds the same flight's end from far fewer reads:
    //   - page 0 of every orphaned block (each block holds one flight, and its
    //     page 0 is written first), for the newest flight id and its last
    //     block (a flight's range is contiguous and written in block order).
    //     begin() with defer_recovery has just read those pages for
    //     orphanNextIdAtBoot, so its answer is used while nothing has changed
    //     since, and the sweep is not repeated;
    //   - that block's pages from the top down, for its last valid page
    //     (a block's pages program in order);
    //   - then the last `window_pages` pages, oldest first, into `sink`.
    // The flight must be newer than every stored flight: an orphan older than
    // a flight logged after it is history, not a flight in progress.
    //
    // Read-only: nothing is indexed, freed or persisted, and runDeferredRecovery
    // later indexes the same flight as before. Each page read is one burst
    // under the object lock, as the scan's are. The active flight is skipped.
    struct OrphanTail {
        uint32_t flight_id   = 0;
        uint32_t start_block = 0;   // the flight's lowest orphaned block
        uint32_t last_seq    = 0;   // its last valid page's seq_number (its identity
                                    // with the id and start block; not a page count)
        uint32_t pages_read  = 0;   // NAND page reads this call made
        // The window reached the sink up to and including the last page. When
        // false the stream's final word is unknown (that page read back bad
        // the second time), so the caller must not trust what it found.
        bool     end_fed     = false;
        // Pages of the flight inside the window that were not fed: a page
        // that read back bad, or a block of the flight whose page 0 did. Its
        // frames are lost, and one of them could have been the FC's LANDED
        // clear, so a caller restoring a flight should require none (#846's
        // indexed path likewise refuses on any read error).
        uint32_t gaps        = 0;
    };
    // One page's payload, oldest first. `gap` is true when a page before it
    // in the window could not be read (a bad CRC, a read error, a block not
    // found), so a frame spanning that gap is broken.
    using TailSink = void (*)(void* ctx, const uint8_t* payload, size_t len, bool gap);
    // NotFound when there is no orphan newer than every stored flight; Ok with
    // `out` filled otherwise. `sink` may be null to locate the flight only.
    // The window takes four blocks at most: the last block's pages and three
    // before it.
    Status        newestOrphanTail(uint32_t window_pages, TailSink sink, void* ctx,
                                   OrphanTail& out);

    const Config& config() const        { return cfg_; }
#ifndef ESP_PLATFORM
    // Host tests only: does the calling thread hold the object lock? Lets a
    // test check, from inside the NAND backend, that a read is made under it.
    bool lockHeldByThisThreadForTest() const { return mutex_.heldByThisThread(); }
    // Host tests only: make newestOrphanTail sweep the blocks itself, as it
    // does once begin()'s sweep is out of date.
    void forgetBootOrphanForTest() { forgetBootOrphan(); }
#endif
    // #671: runtime geometry captured from the backend at begin(). Valid only
    // after begin(); before it these return the legacy figures. The flush
    // task's chunk quantum and the tail-scan window are denominated in
    // payloadPerPage().
    uint32_t pageSize()       const { return g_page_; }
    uint32_t pagesPerBlock()  const { return g_ppb_; }
    uint32_t blockCount()     const { return g_blocks_; }
    uint32_t payloadPerPage() const { return g_page_ - (uint32_t)sizeof(PageHeader); }

private:
    TR_NandBackend*    nand_          = nullptr;
    TR_BitmapStore*    bitmap_store_  = nullptr;
    BlockStateBitmap   bitmap_        = {};
    FlightIndex        index_         = {};
    Config             cfg_           = {};
    bool               initialized_   = false;
    bool               recovery_failed_ = false;   // #1127
    bool               recovery_deferred_ = false; // #1279 follow-up

    uint32_t active_flight_id_    = 0;
    uint32_t active_start_block_  = 0;
    uint32_t active_n_blocks_     = 0;
    uint32_t active_next_page_    = 0;  // absolute page index within the flight range
    volatile uint16_t radio_flight_id_ = RADIO_FLIGHT_ID_NONE;  // #2210: see radioFlightId()
    uint32_t extension_count_     = 0;
    uint32_t salvaged_block_count_    = 0;  // #371: bad blocks whose pages were relocated
    uint32_t unrecoverable_page_count_ = 0; // #371: salvage pages that would not re-read
    uint32_t auto_evicted_count_      = 0;  // #315: flights auto-deleted to make room
    uint32_t last_evicted_flight_id_  = 0;  // #315: id of the most recent auto-evict
    bool     flight_active_       = false;

    // Page-sized scratch buffers kept OFF the task stack. At the max (4 KB)
    // page size, the nested writeFrame -> writePageLocked ->
    // retireBlockAndSalvage path would otherwise put two 4 KB page[] arrays on
    // the flush task's 8 KB stack at once and overflow it. All uses are
    // serialized by mutex_ (or run at boot before the flush task exists);
    // salvage needs its own buffer because it is live while page_buf_ is still
    // held by the in-progress writeFrame/writePage call.
    // #671: statically MAX-sized; only the first g_page_ bytes are live.
    uint8_t  page_buf_[NAND_PAGE_SIZE_MAX]    = {};  // writeFrame / readFlightPage / recovery
    uint8_t  salvage_buf_[NAND_PAGE_SIZE_MAX] = {};  // retireBlockAndSalvage only

    // #671: runtime geometry, captured from the backend at begin(). Legacy
    // defaults so pre-begin() calls (none should exist) stay old-behaviour.
    uint32_t g_page_   = 4096;
    uint32_t g_ppb_    = 64;
    uint32_t g_blocks_ = 2048;

    // Single-producer (any task) / single-consumer (flush task) request flag
    // for the deferred prepareFlight path. `volatile` is sufficient because
    // the consumer is idempotent: a missed clear at worst causes one extra
    // service call that no-ops via the flight_active_ check.
    volatile bool prepare_request_pending_ = false;

    // Guards all mutation/read of index_ and bitmap_ across the two cores that
    // touch this instance (#388). Held for the whole logical operation.
    // requestPrepareFlight() deliberately does NOT take it — it only sets the
    // volatile flag above, so the high-priority I2S task can never block on a
    // prepareFlight erase that holds the lock (~120 ms at 40 blocks).
    FlightLogMutex mutex_;

    // #510: writeFrame's mutex_-acquire wall time (see writeLockWaitMaxUs).
    // Written only by the flush task, read cross-task for the stats print —
    // same unsynchronized-diagnostics convention as the logger's spi peaks.
    volatile uint32_t wf_lock_wait_max_us_ = 0;
    volatile uint32_t wf_lock_wait_sum_us_ = 0;

    // Lock-held implementations, called by the public wrappers and by the two
    // internal call chains (servicePendingPrepareFlight -> prepareFlightLocked,
    // writeFrame -> writePageLocked) so the non-recursive mutex is never taken
    // twice on one thread.
    Status prepareFlightLocked(uint32_t& flight_id_out);
    Status writePageLocked(const uint8_t* page);

    // Lock-held delete: frees the flight's blocks, removes its index entry, and
    // persists both. The public deleteFlight() wraps this; it is also the
    // eviction primitive (evictOldestLocked deletes via this path). Assumes
    // mutex_ is held so the non-recursive lock is never taken twice.
    Status deleteFlightLocked(const char* filename);

    // #315 rolling buffer. evictOldestLocked deletes the single oldest eligible
    // (finalized, non-active) flight and returns true, or false when the index
    // holds nothing eligible. evictOldestToTargetLocked deletes the oldest
    // flights planEvictionsLocked counts, and returns how many went. Both
    // assume mutex_ is held and are reached only from prepareFlightLocked (arm
    // time — no active flight to hit, since the active allocation is never in
    // the index).
    bool     evictOldestLocked();
    uint32_t evictOldestToTargetLocked();

    // #315 / #1758: the eviction plan, made on a copy of bitmap_ freed the way
    // deleteFlightLocked frees, in evictOldestLocked's order: how many of the
    // oldest flights must go until the prealloc fits, an index slot is free,
    // free blocks reach cfg_.auto_evict_target_free_blocks AND the new
    // flight's room reaches cfg_.auto_evict_target_room_blocks, with the room
    // and free count it then leaves. When the goals cannot all be met, the
    // fewest evictions that give the most room there is (none when no flight
    // can start at all). With auto_evict_oldest off it plans none. Not inlined,
    // so the 512-byte copy is never on the stack under the deletes it plans.
    // Assumes mutex_ is held.
    [[gnu::noinline]] FlightRoom planEvictionsLocked() const;
    FlightRoom flightRoomLocked();
    // flightRoom()'s cache key: a hash of what the plan reads.
    uint32_t planKeyLocked() const;
    FlightRoom room_cache_;
    uint32_t   room_cache_key_   = 0;
    bool       room_cache_valid_ = false;

    // On a mid-block program failure, retire `bad_block` (relative index
    // `rel_block`) and relocate the `valid_pages` pages already written at its
    // start to the next good block(s), advancing active_next_page_ to just past
    // them so the caller can retry the failed write there. The retired block
    // stays readable for its committed pages (the failure was on a later page),
    // so each is re-read and reprogrammed; a destination that also fails is
    // retired and the whole relocation restarts into the next block, so no
    // salvaged page is dropped. Returns false only on NoSpace. (#371)
    bool retireBlockAndSalvage(uint32_t bad_block, uint32_t rel_block,
                               uint32_t valid_pages);

    void persistBitmap();
    void seedBitmapFromBackend();  // initial bad-block scan into the fresh bitmap

    // Extend the active flight by cfg_.extend_blocks contiguous blocks after
    // the current range. Returns true on success; false if the adjacent slot
    // isn't free or erase fails.
    bool extendActiveRange();

    // After loading bitmap + index, scan for allocated ranges not covered by
    // any index entry — those are flights interrupted by a brownout before
    // finalizeFlight ran. For each, walk the PageHeader magic/CRC32 to find
    // the last valid page, synthesize a partial FlightIndexEntry, and persist.
    // Orphaned ranges with no valid pages are released back to FREE.
    Status scanForBrownoutRecovery(bool enforce_budget);
    // Is `block` inside an index entry's range? Caller holds mutex_ (or runs
    // before anything else can).
    bool     blockInIndexLocked(uint32_t block) const;
    // begin() with defer_recovery: one past the highest flight_id on page 0 of
    // any orphaned block, so a flight armed before the scan adopts the orphans
    // never shares an id with one (0 when there are none).
    uint32_t orphanNextIdAtBoot();
    uint32_t orphan_next_id_ = 0;
    // #1717: what orphanNextIdAtBoot's sweep found, for newestOrphanTail to
    // use instead of reading every orphaned block's page 0 again. Valid until
    // anything changes the blocks or the index (a flight prepared, finalized
    // or deleted, an eviction, a bad block, the deferred scan).
    struct BootOrphan {
        bool     valid     = false;   // the sweep ran and nothing has changed since
        bool     found     = false;   // it saw an orphan
        uint32_t id        = 0;
        uint32_t first_blk = 0;
        uint32_t last_blk  = 0;
    };
    BootOrphan boot_orphan_;
    void forgetBootOrphan() { boot_orphan_.valid = false; }
};

}  // namespace tr_flightlog
