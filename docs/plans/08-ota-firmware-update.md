# OTA firmware update via iOS app

**Issue:** [#8](https://github.com/Tinkerbug-Robotics/TinkerRocket/issues/8)
**Status:** Phase 1 — design. No firmware or iOS code lands in Phase 1.
**Last updated:** 2026-05-28

Enable over-the-air firmware updates for all three computers (Flight Computer, Out Computer, Base Station) directly from the iOS app over BLE. Today, every firmware change requires opening the rocket, plugging in USB-C, and running `idf.py flash` — fine on the bench, painful at the field.

This document is the contract that Phases 2–4 implement against.

## Phasing

| Phase | Scope | Why this order |
|---|---|---|
| 1 | Design doc covering all three targets | Lock the protocol, partition layout, identity contract, and FC relay strategy before any code lands. |
| 2 | Base Station implementation | BS is the lowest-risk target — handheld, easy USB recovery, not airborne. Shake the protocol down here first. |
| 3 | Out Computer implementation | Same protocol, ported. Mostly mechanical once Phase 2 is solid. |
| 4 | Flight Computer (relayed via OC) | Hardest. FC has no BLE; firmware must traverse OC → existing OC↔FC wires → FC. See §7 for the chosen split-bus design. |

## Resolved design decisions

| # | Decision |
|---|---|
| 1 | Partition layout: keep 3 MB app slots, add a second 3 MB `ota_1` slot. Drop SPIFFS entirely on OC and FC (never mounted in source today). BS keeps a 2 MB SPIFFS for SD-fallback logging. |
| 2 | BLE transport: reuse the existing File Transfer characteristic (made writable from the central) for image chunks; reuse the existing Command characteristic with three new command codes (70/71/72) for control; reuse the existing File Operations characteristic for status replies. No new GATT characteristics. |
| 3 | Integrity: full-image SHA-256 sent in `OTA_BEGIN`, verified by firmware before `esp_ota_set_boot_partition`. |
| 4 | Rollback: enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. Newly-booted firmware calls `esp_ota_mark_app_valid_cancel_rollback()` only after its first successful telemetry round-trip; anything earlier (panic, hang, BLE-stack init failure) auto-rolls back to `ota_0`. |
| 5 | Identity: add `"fw"` field to the existing `config_identity` JSON. Format: `<git_short_sha>+<build_yyyymmdd-hhmm>`. iOS uses it for pre-flash display and post-reboot verification. |
| 6 | iOS source for `.bin` files: native `.fileImporter` (Files / iCloud / AirDrop). No bundled-in-app firmware, no HTTPS distribution in v1. |
| 7 | FC relay path: cooperative FC-side OTA using the existing 5 wires — I2C (control plane) + I2S reconfigured OC→FC at high BCLK (data plane). FC pauses sensor operations during the transfer window. See §7. |
| 8 | Out of scope: secure boot v2 (separate hardening issue); HTTPS firmware distribution; OTA over LoRa; parallel multi-device flash. |

---

## 1. Partition layout

All three boards are 8 MB. New `partitions.csv`:

> **Superseded in part, 2026-08-24.** "All three boards are 8 MB" was true when
> this was written and is no longer true of the whole fleet: the 2026-08-09 fab
> close-out moved the boot NOR from a `W25Q64` (8 MB) to a `W25Q128` /
> `GD25Q128ESIG` (16 MB), so rocket-computer V9/V10 and base-station V3 carry
> the larger part while V7/V8 and base-station V1/V2 still carry the small one.
> The layouts below still describe the 8 MB boards. The base station's V3 table
> has since grown its spiffs to 9.94 MB and moved to `partitions_v3.csv` (#835
> item 1) — the OTA slots are unchanged, so nothing in this plan depends on it.
> See [board-versioning.md](../board-versioning.md#boot-nor-size-per-revision).


### Base Station

```
# Name,   Type, SubType, Offset,  Size
nvs,      data, nvs,     0x9000,  0x5000
otadata,  data, ota,     0xe000,  0x2000
ota_0,    app,  ota_0,   0x10000, 0x300000
ota_1,    app,  ota_1,   0x310000,0x300000
spiffs,   data, spiffs,  0x610000,0x1F0000
```

Total ends at `0x800000` (8 MB). BS keeps 2 MB SPIFFS because [base_station/main/main.cpp:2676](../../tinkerrocket-idf/projects/base_station/main/main.cpp:2676) mounts it as an SD-card fallback log store; 2 MB is enough for an emergency log when no SD is present.

### Out Computer

```
# Name,   Type, SubType, Offset,  Size
nvs,      data, nvs,     0x9000,  0x5000
otadata,  data, ota,     0xe000,  0x2000
ota_0,    app,  ota_0,   0x10000, 0x300000
ota_1,    app,  ota_1,   0x310000,0x300000
coredump, data, coredump,0x610000,0x10000
```

Total ends at `0x620000` (6.125 MB used of 8 MB). SPIFFS removed — `grep` confirms OC never mounts a SPIFFS partition. Coredump partition retained. ~1.9 MB trailing space available for future partitions (e.g., dedicated OTA staging area for Phase 4 if NAND staging proves awkward).

### Flight Computer

```
# Name,   Type, SubType, Offset,  Size
nvs,      data, nvs,     0x9000,  0x5000
otadata,  data, ota,     0xe000,  0x2000
ota_0,    app,  ota_0,   0x10000, 0x300000
ota_1,    app,  ota_1,   0x310000,0x300000
```

Total ends at `0x610000` (6.06 MB used of 8 MB). SPIFFS removed. ~2 MB trailing space available.

### Headroom

Current binaries (May 2026): BS = 763 KB, FC = 558 KB. The 3 MB app slot leaves ~4× headroom — sufficient for the medium-term feature roadmap. Revisit only if a single binary crosses ~2 MB.

### NVS offset unchanged

NVS stays at `0x9000` on every board, so existing NVS contents (unit name, network ID, rocket ID, mag-cal data, etc.) survive the partition-table change. No migration step needed.

---

## 2. BLE OTA protocol

Reuses existing characteristics defined in [TR_BLE_To_APP.h:213](../../tinkerrocket-idf/components/TR_BLE_To_APP/TR_BLE_To_APP.h):

- **Service** `4fafc201-1fb5-459e-8fcc-c5c9c331914b` (unchanged)
- **Command** `cba1d466-344c-4be3-ab3f-189f80dd7518` (write — extended with new command codes)
- **File Operations** `8d53dc1d-1db7-4cd3-868b-8a527460aa84` (notify — extended with `ota_status` JSON replies)
- **File Transfer** `1a2b3c4d-5e6f-7a8b-9c0d-1e2f3a4b5c6d` (currently read+notify; extended to also be writable)

### 2.1 Control commands (Command characteristic)

| Code | Name | Payload | Firmware action |
|------|------|---------|-----------------|
| 70 | `OTA_BEGIN` | `[target:1][total_size:4 LE][sha256:32]` (37 bytes) | `esp_ota_begin()` on `ota_1`; reset SHA-256 state; notify `ota_status: ready` |
| 71 | `OTA_FINISH` | none | Finalize SHA; compare to expected; if match: `esp_ota_set_boot_partition()` + schedule 500ms-deferred `esp_restart()`; if mismatch: `esp_ota_abort()`, notify `verify_failed` |
| 72 | `OTA_ABORT` | none | `esp_ota_abort()`; clear state; notify `aborted` |

(Codes 70/71/72 picked to clear the existing 1-60 range used for LoRa/servo/PID/etc. command dispatch in main.cpp. The originally-proposed 10/11/12 collided with `sendLoRaConfig` and friends; corrected before any code shipped.)

`target` field in `OTA_BEGIN`:
- `0` = app on this device (BS or OC self-update; Phase 2 and Phase 3)
- `1` = Flight Computer relay (OC only; Phase 4)

A new `OTA_BEGIN` while a session is already active aborts the prior session first.

### 2.2 Image stream (File Transfer characteristic)

Today this characteristic is read+notify (device → phone). For OTA we add the **write** property (`BLE_GATT_CHR_F_WRITE`) so the phone can stream chunks in.

Per-chunk write payload — **identical framing to the existing download direction**:

```
[offset:4 LE][length:2 LE][flags:1][data:length]
```

`flags` bit 0 = EOF marker (set on the final chunk).

The phone writes with response (`writeValue(_:for:type: .withResponse)`) — the BLE stack's per-write callback gives delivery acknowledgment. On callback failure the phone retries the same chunk. No application-layer per-chunk ACK protocol is needed.

Chunk size matches the existing download path: `MTU - 10` bytes of payload (so ~502 B at 512 MTU, ~175 B at 185 MTU).

### 2.3 Status replies (File Operations characteristic)

Firmware notifies JSON status as state changes. All replies use the `"type":"ota_status"` discriminator (existing convention — peer-existing types include `config_identity`, `config_rocket`, etc.).

```json
{"type":"ota_status","state":"ready","slot":1}
{"type":"ota_status","state":"writing","bytes":131072}
{"type":"ota_status","state":"verifying","bytes":647280}
{"type":"ota_status","state":"verify_failed","err":"sha_mismatch"}
{"type":"ota_status","state":"verify_failed","err":"write_failed"}
{"type":"ota_status","state":"aborted"}
{"type":"ota_status","state":"ready_to_boot","fw":"abc1234+20260601-1430"}
```

`writing` is rate-limited to ≤ 2 Hz to avoid drowning the notify queue mid-flash.

`verifying` (#773, 2026-09-10) is sent once, immediately before the device
starts the terminal work `OTA_FINISH` triggers: `esp_ota_end()` re-reads and
validates the staged image, then the boot partition is set. That work blocks —
on the out computer it blocks the BLE command path itself — so the device is
mute from then until it is done, and this is the last thing it can say.

**How long that actually is, measured.** Out-computer console, 2026-09-10, an
815,696 B image:

```
[ 5.87] OTA_BEGIN: size=815696
[ 9.10] OTA begin: partition 'ota_1'        <- 3.2 s erase
[43.71] OTA_FINISH (bytes_written=815696)   <- 34.6 s RECEIVING
[44.09] OTA: ready to boot                  <- 0.38 s of terminal work
```

So the blocking work is **380 ms**, not the seconds the window suggests. What
fills the finish window is the tail of the TRANSFER: the app stopped pumping
about 26 s before the device saw `OTA_FINISH`, because its writes sit in the
phone's BLE stack and drain long after the pump loop returns.

That is why both apps treat the finish window as a NO-PROGRESS budget rather
than a total, and why progress means **the state and the byte count** — the
device reports `writing` at 2 Hz with a climbing `bytes` throughout the drain,
and keying on the state alone makes all of it invisible, since `writing` →
`writing` is not a change. A device repeating the same byte count is not making
progress and must still time out.

`verifying` remains worth sending: it is the one moment the device can say "I
have the whole image and am committing it", which is the difference between a
lost `OTA_FINISH` and a slow one. Firmware older than this sends nothing, and
the wait still works — the `writing` updates carry it. On the relay path the FC
mirrors it as `OTA_RELAY_VERIFYING` and the out computer renders it into the
same token.

Each JSON message must stay under `MTU - 3` bytes — already enforced for the existing config JSONs by the guard at [TR_BLE_To_APP.cpp:800](../../tinkerrocket-idf/components/TR_BLE_To_APP/TR_BLE_To_APP.cpp:800). All `ota_status` messages above fit easily within 185-byte MTU.

### 2.4 Session lifecycle (happy path)

```
phone                                            device
  │  OTA_BEGIN(target, size, sha256)               │
  │ ────────────────────────────────────────────►  │  esp_ota_begin(ota_1), no erase (§2.7)
  │  ◄──────────────  {state:"ready"}              │
  │                                                │
  │  chunk[0..N]   (FileTransfer write)            │
  │ ────────────►                                  │  esp_ota_write, erasing each 4 KB sector it reaches
  │  ◄────────────  {state:"writing", bytes:…}     │  (throttled to 2 Hz)
  │                          …                     │
  │  chunk[N], EOF flag set                        │
  │ ────────────►                                  │
  │                                                │
  │  OTA_FINISH                                    │
  │ ────────────────────────────────────────────►  │  SHA verify, set_boot_partition
  │  ◄────────────  {state:"ready_to_boot", fw:…}  │
  │                                                │  esp_restart() after 500 ms
  │  (BLE disconnect)                              │
  │  reconnect → read identity → compare fw        │
```

### 2.5 Error paths

| Trigger | Firmware response | Phone reaction |
|---|---|---|
| SHA mismatch in `OTA_FINISH` | `verify_failed`, `esp_ota_abort`, no boot change | Send `OTA_ABORT`, surface error, allow retry from picker |
| Out-of-order or out-of-range chunk offset | `verify_failed: bad_offset`, `esp_ota_abort` | Treat as fatal; abort + restart from scratch |
| Phone-side disconnect mid-stream | (device times out after 30s of no chunks, calls `esp_ota_abort`) | On reconnect, send `OTA_ABORT` defensively then start fresh |
| Power loss mid-flash | (no change — `ota_1` is half-written but unused; bootloader still boots `ota_0`) | Restart OTA from scratch |
| `OTA_BEGIN` while a session is active | `esp_ota_abort` prior session, start new | (initiated by phone; phone considers prior session lost) |
| `OTA_BEGIN` refused (`bad_payload`, `bad_target`, `inflight_refused` — the OC flashes neither computer while the FC reports INFLIGHT (#1106), and the base station not itself while a rocket it hears is in flight (#2157) — or `pyro_armed`: the OC flashes neither computer while the pyro arm line is up, `ota_veto_policy.h`) | `verify_failed` with the token in `err`; no session opened | Send `OTA_ABORT`, report the refusal, not the begin timeout: a sentence, with the token under it as `Start refused: <err>` (§2.5.1). `inflight_refused` and `pyro_armed` have their own sentence, at `OTA_BEGIN` and at `OTA_FINISH` (`RocketUpdateText.boardRefusal`, #2157); allow retry with **Try again** |

Two phone-side rules hold across every row (#1049): the phone forgets its cached `ota_status` immediately before each `OTA_BEGIN`, so the begin wait only ever reads a status sent after that begin — a `verify_failed` left over from the previous run on the same connection used to fail the next run in 0 ms; and every failure exit after `OTA_BEGIN` sends `OTA_ABORT`, so the device and the phone agree the session is over (a begin or finish the device never answered may still have opened one, and on the FC relay the OC raises its session flags before the FC answers).

### 2.5.1 What the phone says when an update fails (2026-12-29, #2157 `GAP-U7`)

Both apps show one sentence for the person holding the phone, and under it, small, the unit's own word and the byte counts for whoever is asked to help (`UpdateFailureText`, `OtaSession.State.Failed.detail`). Until 2026-12-29 the screen showed the second line alone: "Device refused OTA_BEGIN: bad_target", "Verify failed: sha_mismatch — device took 0 of 600 B", "Device did not reconnect within 60s — try power-cycling".

A sentence says what **this unit** runs now and what to do next. It names the unit (the out computer, the flight computer, the base station), and it does not say "nothing was installed": in an update of the whole board, the out computer may already have its new firmware when the flight computer's transfer stops. The two refusals of §2.5 that have their own sentence keep it.

| What happened | Sentence (out computer shown) | Small line under it |
|---|---|---|
| The user cancelled | Update cancelled. The out computer keeps the firmware it had. | none |
| The user cancelled after the transfer, while the unit checked the file | Update cancelled, but the out computer already had the whole file and may still switch to it. Look at the firmware version it reports. | none |
| The file is under 64 bytes | This file is too small to be firmware. The out computer keeps the firmware it had. Choose the firmware file again. | `12 bytes` |
| No link when the update was to start | The phone is not connected to the board, so the update did not start. The out computer keeps the firmware it had. | none |
| `OTA_BEGIN` refused | The out computer did not start the update, and keeps the firmware it had. Try again. | `Start refused: bad_target` |
| `OTA_BEGIN` not answered | The out computer did not answer within 5 s, so the update did not start. It keeps the firmware it had. Try again. (The flight computer has its own, longer sentence: `OtaBeginFailure`.) | none |
| A chunk refused | The transfer stopped part-way. The out computer keeps the firmware it had. Keep the phone next to the rocket and try again. | `Transfer refused: bad_offset, 220 of 200000 B taken` |
| `image_identity_mismatch`, at the first chunk or at the end | The out computer refused this file: it is firmware for something else. It keeps the firmware it had. Choose the file made for it. | `Transfer refused: image_identity_mismatch, 0 of 200000 B taken` |
| The link dropped during the transfer | The phone lost its connection during the transfer. The out computer keeps the firmware it had. Keep the phone next to the rocket and try again. | `Connection lost at 1024 of 200000 B` |
| The phone's write failed | The phone could not send part of the file. The out computer keeps the firmware it had. Keep the phone next to the rocket and try again. | `Write failed at 2048 of 200000 B` |
| `sha_mismatch` or `size_mismatch` at `OTA_FINISH` | The file did not arrive whole, so the out computer discarded it and keeps the firmware it had. Keep the phone next to the rocket and try again. | `Check failed: sha_mismatch, 200000 of 200000 B taken` |
| Any other word at `OTA_FINISH` | The out computer could not finish the update, and keeps the firmware it had. Try again. | `Check failed: set_boot_failed, 200000 of 200000 B taken` |
| `verifying`, then silence for the finish window | The out computer began checking the file and then stopped answering for 45 s. Leave it on, and look at the firmware version it reports: if it is still the old one, try again. | none |
| No answer to `OTA_FINISH` | The out computer did not confirm the file within 45 s. Look at the firmware version it reports: if it is still the old one, try again. | none |
| `ready_to_boot`, then no reconnect in 60 s | The out computer took the update and restarted, but the phone did not find it again within 60 s. Once it is connected again, check the firmware version it reports. If the board does not show up, disconnect the battery, wait 10 seconds, and connect it again. (A base station: "switch it off and on again.") | none |

The iPhone app has two more, because it sends from a file where Android sends from bytes it has already read: the file could not be read, and the file read differently after the transfer than before it (a file kept in iCloud Drive). An update of the whole board puts the computer first: "Updating the flight computer stopped.", then the sentence, then the small line in brackets.

The cases both apps' tests play are in `tests_cpp/fixtures/app_behavior/update_failures.json`, with the screen's other words: the lines while it runs ("Reading the file…", "Sending the file…", "The out computer is checking the file…", "The out computer is restarting. Waiting up to 60 s for it to connect again…"), the results ("Updated", "Not Updated", "Version Not Reported", "Update Failed"), the button, and the line shown until a run has ended: "Keep the phone next to the rocket and this app open until the update finishes. If the new firmware does not start, the out computer goes back to the firmware it had."

**After a run** (`GAP-U8`): after a failure the button reads **Try again** and starts the same file again, through the same checks and the same question. After a run that reached the unit (updated, not updated, version not reported) the button is off, and choosing a file is the way to the next run. Android had "Flash another firmware" in every one of these states, which only cleared the screen.

### 2.6 Throughput estimate

At 502 B chunks and ~15 ms between write-with-response acks (BLE 4.2 typical):
- 800 KB BS binary → ~24 s
- 1.5 MB worst-case → ~45 s
- 3 MB hypothetical → ~90 s

Acceptable for a manual-trigger workflow. Phase 4's FC relay uses a faster path (high-speed I2S between OC and FC — see §7), so the OC↔FC leg is not the bottleneck even with the BLE leg in front of it.

### 2.7 When the slot is erased (2026-12-11)

The out computer and base station flash themselves through `TR_BLE_To_APP`, which runs `OTA_BEGIN` and every chunk on the NimBLE host task. Until 2026-12-11, `OTA_BEGIN` erased the whole image range there (`esp_ota_begin(partition, image_size)`) before it answered `ready`.

**Measured** (V9 out computer console, 2026-12-11, 985,216 B image): `OTA_BEGIN` at 876.6 s, `LOOP_STALL` lines through the erase, `OTA begin: partition 'ota_1'` at 880.149 s, and in the same millisecond the link dropped with reason 520 (HCI 0x08, supervision timeout). The app reported "Device did not accept OTA_BEGIN within 5s" twice. The 2026-09-10 bench above shows a 3.2 s erase of an 815,696 B image that the link survived.

**From the source** (ESP-IDF v6.0.1, the built V9 sdkconfig): the erase runs as 64 KB block erases, each with the flash cache off on both cores; `SPI_FLASH_YIELD_DURING_ERASE` gives the scheduler 1 tick (1 ms) between blocks, so the tasks get about 1 ms in every ~233 ms (3.5 s / 15 blocks). The controller's interrupt is IRAM-safe and its code is in ROM/IRAM (`BT_CTRL_RUN_IN_FLASH_ONLY` off), but its task and the NimBLE host task (both on core 0) barely run.

**Assumed, not shown:** that this starvation is what stopped the link. The library source cannot settle whether the controller keeps connection events going from its interrupt alone. Also assumed: the 2 s supervision timeout of the fast link set (`requestFastBLEParams`, used with the rail on and for 8 s after connect) was in force on 12-11, and the 4 s idle set was in force on 09-10. That would explain why 3.2 s survived and 3.5 s did not. No log here records which set was in force on either day.

**The change:** `TR_BLE_To_APP` now builds its backend with `TR_OTA_Backend_esp::Erase::SectorAsWritten`, which calls `esp_ota_begin(..., OTA_WITH_SEQUENTIAL_WRITES, ...)`. `OTA_BEGIN` erases nothing and answers `ready` at once; `esp_ota_write` erases each 4 KB sector as the image reaches it, so the host task never stalls for more than one sector erase. The backend still refuses an image larger than the slot at `OTA_BEGIN`, before anything is erased. The flight computer's relay receiver keeps `Erase::WholeImageAtBegin`: it erases before it flips its I2S link to receive, and its forward-only ingest ring must not stall mid-image. Host tests: `tests_cpp/test_tr_ota_backend_esp.cpp`.

The cost is time: on common SPI NOR parts a sector erase is slower per byte than a block erase, and the erases now fall inside the transfer. The sector erase time on these boards has not been measured; common SPI NOR datasheets give tens of milliseconds typical and a few hundred maximum. The app's waits are far longer (5 s per chunk on iOS, a 45 s no-progress budget for the finish), so neither app changes.

Boards still on older firmware keep the up-front erase until they run this fix, so their first update to it may drop the link the same way and need USB.

**Bench check** (one board on this firmware, USB console attached without a reset):

1. Out computer, rail on (the fast link set, 2 s supervision timeout, the 12-11 failure case): update to a ~1 MB out-computer image from the app. Pass: `ready` within a second of `OTA_BEGIN`; no `DISCONNECTED` line until the reboot; the app reports the new version. Record from the console the `Connection parameters now:` line in force, the `OTA_BEGIN` and `OTA_FINISH` times (09-10 rate for comparison: 815,696 B in 34.6 s), and the longest `LOOP_STALL` during the transfer.
2. Base station: the same update with a base-station image, once.

If run 1 drops the link anyway, the erase was not the cause and the console from that run is the next thing to read.

### 2.8 How the image is checked, and what the console says (2026-12-31)

At `OTA_FINISH` the receiver (`TR_OTA_Receiver::finish`, the same class in the out computer, the base station and the flight computer's relay receiver) makes up to two comparisons against the SHA-256 the app sent in `OTA_BEGIN`:

1. **The received bytes.** A hash kept while the chunks arrived, over the bytes each chunk handed to the flash write.
2. **The flash**, only when the first disagrees. The staged image is read back from its slot in 256-byte pieces and hashed again. If that hash matches, the image is accepted: what boots is what is in flash.

Then `esp_ota_end()` runs ESP-IDF's own check of the image (its header, segments and the hash appended to the file), and the boot slot is set.

**The hash is computed in software** (`TR_Sha256`, FIPS 180-4, in the `TR_OTA` component), not on the ESP32-S3's SHA hardware. Until 2026-12-31 both comparisons went through PSA Crypto, which on these builds (`CONFIG_MBEDTLS_HARDWARE_SHA=y`) is the chip's SHA peripheral.

**Measured** (Beetle V3 out computer on the pad, flight computer streaming, 2026-12-31): an update of a 1,030,800 B image stopped twice with `sha_mismatch, 1030800 of 1030800 B taken`. The slot it was written to, read over USB afterwards, held exactly the image: the first 1,030,800 bytes identical, SHA-256 equal to the one the app sent. No crash dump. That firmware already had the read-back of step 2. The same had been seen on the bench on 2026-12-20 and in September (#812, #1427).

**From the source** (ESP-IDF v6.0.1): on the ESP32-S3 an input longer than 256 bytes goes through the SHA peripheral's DMA mode (`SHA_DMA_MODE_THRESHOLD`), and a shorter one is hashed block by block. The old read-back's 1,024-byte pieces were above that, so the read-back used the DMA path. A chunk is the link's largest write less 7 bytes: 502 bytes at the 512-byte MTU the firmware asks for, which is the DMA path too, and under 256 bytes on a link that settled on a smaller MTU. The MTU of the 12-31 runs was not recorded, so whether the first comparison used that path is not known.

**Not found:** why that path gives a wrong digest with the board in its on-pad state. The firmware reported "the hash is wrong" and "the read-back could not run" with the same word, so the two runs do not say which happened. Reading ESP-IDF's driver did not show a fault. The cause is open; the update no longer depends on it.

**Not covered by this change:** `esp_ota_end()` still hashes with ESP-IDF's code. It reads the image through the flash mapping, which the driver hashes block by block, not by DMA (read from the source, not measured). If that check fails on a correct image, the update stops with `end_failed`, and the next step is to build the out computer without `CONFIG_MBEDTLS_HARDWARE_SHA`.

**Cost.** Estimated, not measured: well under a second of processor time for a 1 MB image, spread over the transfer's chunks. No heap is used (the old code allocated its hash state and a 1 KB read-back buffer), and a hash can no longer fail to be computed: `hash_unavailable` is not sent by firmware from this change on. The apps keep the word for boards on older firmware.

**The console line.** Every finish logs what was compared, with the first 8 bytes of each digest, on the unit that received the image (`OTA check:` on the out computer and base station, `[OTA] check:` on the flight computer). It is logged as a warning when the image was refused as a mismatch or accepted on the read-back, and as information otherwise:

| Line | Meaning |
|---|---|
| `app sent 913729258b87b3fa, received bytes hash to 913729258b87b3fa (matches), flash not read back` | The normal case. |
| `… received bytes hash to 5a01bc3f9d2e6610 (differs), flash reads back as 913729258b87b3fa (matches)` | Accepted. The bytes hashed on the way in were not the image, and the flash holds the image. |
| `… (differs), flash reads back as 5a01bc3f9d2e6610 (differs)` | Refused, `sha_mismatch`. The same digest twice: the bytes that arrived are not the file the app hashed. Two different digests: the flash does not hold what arrived. |
| `… (differs), flash could not be read back` | Refused, `sha_mismatch`. The read of the slot failed, so only the first comparison stands. |
| `app sent 913729258b87b3fa, nothing was checked` | Refused before any comparison (`size_mismatch`). |

The phone still shows `Check failed: sha_mismatch, …` for the refusals; the line above is on the unit's USB console.

**Bench check** (Beetle out computer on this firmware, on the pad with the flight computer streaming, USB console attached without a reset):

1. Update the out computer from the app, twice. Pass: both finish, the console shows `OTA check: … (matches), flash not read back`, and the app reports the new version.
2. If a run stops with `sha_mismatch` again, the `OTA check:` line says which comparison failed. If a run stops with `end_failed`, the paragraph "Not covered by this change" applies.
3. Update the whole board once (out computer and flight computer). Pass: the flight computer's console shows `[OTA] check: … (matches)`.

The update to this firmware is itself checked by the firmware the board runs now, so a board that shows the 12-31 failure may need its first copy over USB.

---

## 3. Identity / version contract

Add `"fw"` field to the existing `config_identity` JSON, built at [out_computer/main/main.cpp:2058](../../tinkerrocket-idf/projects/out_computer/main/main.cpp:2058) and the analogous BS / FC spots.

Format: `<git_short_sha>+<build_yyyymmdd-hhmm>`, e.g. `"fw":"dce9599+20260527-2103"`.

Source — compile-time macro injected by each project's `CMakeLists.txt`:

```cmake
execute_process(
    COMMAND git rev-parse --short HEAD
    OUTPUT_VARIABLE TR_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
string(TIMESTAMP TR_BUILD_DATE "%Y%m%d-%H%M")
add_compile_definitions(TR_FW_VERSION="${TR_GIT_SHA}+${TR_BUILD_DATE}")
```

JSON change:

```c
snprintf(id_buf, sizeof(id_buf),
         "{\"type\":\"config_identity\""
         ",\"uid\":\"%s\""
         ",\"un\":\"%s\""
         ",\"nid\":%u"
         ",\"rid\":%u"
         ",\"dt\":\"%s\""
         ",\"fw\":\"%s\"}",
         unit_id_hex, unit_name,
         (unsigned)network_id, (unsigned)rocket_id,
         config::DEVICE_TYPE, TR_FW_VERSION);
```

Size impact: ~30 bytes per identity payload. Stays well under any MTU (per [feedback_ble_json_size.md](../../../.claude/projects/-Users-christianpedersen-Documents-Hobbies-ModelRockets-Code/memory/feedback_ble_json_size.md)).

The 13-character `<sha>+<date>` form is also short enough to display verbatim in iOS UI.

---

## 4. Rollback safety

Enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` in all three sdkconfig defaults.

Sequence:

1. Phone sends `OTA_BEGIN` → chunks → `OTA_FINISH`.
2. Firmware verifies SHA, calls `esp_ota_set_boot_partition(ota_1)`, schedules `esp_restart()` 500 ms later (lets the final `ready_to_boot` status notification flush).
3. On reboot, bootloader sees `ota_1` is marked `PENDING_VERIFY` in `otadata`; boots it.
4. New firmware comes up. BLE stack starts. First client connects, requests identity, identity sent successfully.
5. **Only then** does firmware call `esp_ota_mark_app_valid_cancel_rollback()`. Image becomes permanent.
6. If any step in (4) fails — panic in startup, BLE stack init failure, hang — device reboots. Bootloader sees `PENDING_VERIFY` still set, automatically rolls back to `ota_0`.

The "first client round-trip" gate is deliberately strong: it proves not just that the firmware boots, but that BLE + identity-builder are intact. The user reconnecting and seeing the *old* firmware version signals rollback occurred.

### Migration for boards on single-slot factory image

Today's deployed boards run a single `app0/ota_0` image without an `ota_1` partition. After the new partition table is flashed (via USB once), the first OTA-installed image bootstraps the dual-slot contract. NVS offset stays at `0x9000`, so unit name / network ID / mag-cal data survive. No data migration code needed.

---

## 5. iOS UI

New `FirmwareUpdateView` reachable from each device's settings screen.

- **File picker**: `.fileImporter(allowedContentTypes: [.data])`. On selection, validate by extension (`.bin`) and parse first 256 bytes for an ESP32 app header magic byte (0xE9). Read entire file into memory (worst case ~3 MB — fine on iOS).
- **Pre-flash display**: file name, file size, computed SHA-256 of file, current device `firmwareVersion`. "Flash <device name>" button (disabled if not connected).
- **Flash state machine** (`OTASession` class):

  ```
  idle → uploading → verifying → rebooting → reconnecting → verified
                          │           │            │             │
                          └───────────┴────────────┴─► failed (with error)
                                                  └─► rollback_detected
  ```

- **Progress UI**: mirrors the existing `FileManagerView` linear progress bar at [FileManagerView.swift:63](../../TinkerRocketApp/Views/FileManagerView.swift:63). Show % + bytes-of-bytes + estimated remaining time.
- **Reconnect timeout**: 60 s. Beyond that the app says the unit took the update and restarted, and that the phone did not find it again (§2.5.1). (Recovery is via USB.)
- **Version verification**: on reconnect, read `config_identity`. If `fw` matches the expected (computed from the firmware file's git-sha header, or asked at pick-time — TBD in Phase 2), show "Updated to <version>". If it matches the pre-flash version, show "Not Updated": the unit is back on the firmware it had, because the new firmware did not start. If the device reports no version in the window ("unknown" counts as none), show "Version Not Reported": the image went in whole, but the app cannot tell which one runs, so it is not called a rollback.
- **Cancel button**: maps to `OTA_ABORT` cmd 72. Returns to file-picker state.

### Targeting

Initial Phase 2 implementation gates `FirmwareUpdateView` on `device.isBaseStation`. Phase 3 removes the gate. Phase 4 adds a "target" picker (this device / Flight Computer) when the connected device is an OC.

---

## 6. Rollback safety vs. secure boot

This design does *not* enable secure boot v2 / signed images. Anyone with physical USB access can flash arbitrary firmware. That's an intentional v1 tradeoff:

- Secure boot v2 requires burning eFuses — irreversible. We're not ready to commit to a signing key custody policy yet.
- The threat model for a hobbyist rocket is "I might brick it", not "an adversary will field-flash malicious firmware".
- Adding secure boot later is a separate hardening pass with its own ergonomics work (signing tool in CI, key rotation policy, USB-flash disabled).

Tracked as a follow-up; not blocking this issue.

---

## 7. Flight Computer relay strategy (Phase 4)

The FC has no BLE radio. Reaching it requires iOS → BLE → OC → wires → FC. The OC↔FC interface is 5 GPIOs split across two buses, both already in active use:

| Wires | Bus | Today's role | Rate |
|---|---|---|---|
| FC 23 / 27 / 28 | **I2S** (DOUT / BCLK / WS) | FC → OC high-frequency telemetry stream | 22 050 sample/s × 4 B ≈ 88 KB/s |
| FC 41 / 42 | **I2C** (SDA / SCL) | OC ↔ FC command/config | 400 kHz |

There is **no hardware reset or IO0 line** between OC and FC, so the ESP32 ROM bootloader path (`esptool` SLIP over UART) is not on the table without a hardware change. Whatever we ship must be cooperative — the FC firmware itself receives the new image and writes it to `ota_1`.

### Chosen design — split-bus cooperative OTA

Use both buses, each for what it's best at, mirroring the BLE-side split:

| Plane | Bus | Direction | Carries |
|---|---|---|---|
| **Control** | I2C (41/42) | bidirectional | `OTA_BEGIN(target=1, size, sha256)`, `OTA_FINISH`, `OTA_ABORT`, and `ota_status` reply frames. Reuses the existing `WireFormat.h` SOF/type/len/payload/CRC framing — new message types added. |
| **Data** | I2S (23/27/28), reconfigured | OC → FC | Image chunks. OC becomes I2S master TX, FC becomes I2S slave RX (direction reversed from normal). BCLK cranked up well past the audio-rate default. |

**Why this rather than I2C-only**: I2C at 400 kHz tops out around 30 KB/s after framing overhead, so a 600 KB FC image would take ~20 minutes. I2S can run BCLK in the multi-MHz range; even a modest 2.5 MHz BCLK on 16-bit stereo slots gives 10 Mbps raw ≈ 1.25 MB/s effective. A 600 KB image transfers in under a second of wall time; flash erase + write dominates total OTA time (~5-10 s including the I2C handshake and SHA verify).

**Why this rather than reconfiguring I2S pins to SPI**: We'd gain nothing material — I2S with DMA already drives the same physical pins at comparable rates, and we already have a working component (`TR_I2S_Stream`) that handles channel setup, DMA, and framing. SPI would mean writing a new slave-side ring buffer driver for no throughput win.

### Operating sequence

1. iOS → BLE → OC: `OTA_BEGIN(target=1, size, sha256)` arrives.
2. OC sends `OTA_BEGIN` to FC over I2C. FC pauses sensor reads and its I2S TX stream.
3. Both sides tear down the I2S channel and re-init it with **OC = master TX, FC = slave RX**, at the higher OTA BCLK. The TR_I2S_Stream component grows a `beginMasterTx`/`beginSlaveRx` variant pair for this — most of the channel/DMA setup is already there.
4. OC streams the image as raw bytes over the I2S data line; FC's `i2s_recv_cb_t` callback hands buffers to an `OTAReceiver` instance (same component as Phases 2/3) which calls `esp_ota_write` and updates the running SHA-256.
5. OC sends `OTA_FINISH` over I2C. FC finalizes SHA, compares, calls `esp_ota_set_boot_partition(ota_1)`, replies `ready_to_boot` over I2C, then reboots.
6. After FC reboot, the I2S channel is torn down + reverted to normal direction (FC = master TX) by both sides. Sensor stream resumes.
7. The same `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` contract from §4 applies on the FC: the new image marks itself valid only after publishing its first I2S frame back to OC.

### Rollback signal

FC has no direct phone-home path. The OC observes a watchdog window after the FC reboot — if FC doesn't resume I2S TX within (say) 10 s, OC notifies the phone over BLE as `{state:"verify_failed","err":"fc_no_resume"}`. The bootloader will already have auto-rolled back to `ota_0`; the FC will then come up on its previous firmware and the I2S stream resumes shortly after. OC reports the actual `fw` it observes from the FC's next `config_identity` response (relayed up over BLE).

### Pin assignment confirmed (no schematic check needed)

The original §7 listed "schematic check" as a Phase 1 follow-up. That's resolved: pin map is confirmed from [flight_computer/main/config.h:287-296](../../tinkerrocket-idf/projects/flight_computer/main/config.h:287). No additional hardware reset lines exist; the cooperative design above is the path.

### Phase 4 dependencies / things to settle when we get there

- **Maximum I2S BCLK** achievable between OC (ESP32-S3) and FC (ESP32-P4) over the existing PCB traces — bench-measure during Phase 4 bringup, back off if signal integrity is marginal. Doc target: 2.5 MHz, allow up to 10 MHz if traces handle it.
- **FC OTA mode entry** — how does FC firmware know to drop into OTA mode? Options:
  - Reactive: OTA_BEGIN over I2C interrupts sensor loop on a dedicated low-priority task.
  - Pre-armed: phone sends an "arm OTA" command earlier, FC enters a quieter mode, then OTA_BEGIN proceeds.
  - Default to reactive unless bench testing shows I2S-driver-teardown-while-running is unsafe.
- **Failure to enter OTA mode** — what if FC is unresponsive over I2C at OTA_BEGIN time? OC times out, phone surfaces "FC didn't acknowledge — recover via USB."

These are Phase 4 specifics, not Phase 1 design decisions.

---

## 8. Verification per phase

### Phase 1 (this doc)

- Read-through with maintainer. Adjust per feedback.

### Phase 2 (BS implementation)

1. `idf.py fullclean && idf.py build` on `base_station/` — confirm binary still fits in 3 MB slot. (Per [feedback_idf_fullclean_when_suspect.md](../../../.claude/projects/-Users-christianpedersen-Documents-Hobbies-ModelRockets-Code/memory/feedback_idf_fullclean_when_suspect.md): always `fullclean` when partition table changes.)
2. `idf.py partition-table` — confirm new layout parses.
3. `idf.py flash monitor` — clean boot; BLE up; identity JSON includes `"fw"` field; SPIFFS fallback still works when SD is absent.
4. Push a known-good firmware via a small Python `bleak` script (faster iteration than iOS for protocol debugging): observe `esp_restart`, reconnect, confirm identity `fw` matches.
5. Negative tests:
   - Corrupt one chunk → `verify_failed: sha_mismatch` → no flash damage.
   - Disconnect mid-upload → next session starts cleanly.
   - Power loss mid-flash → `otadata` keeps booting `ota_0`.
6. Rollback test: install a deliberately broken image (panic in `app_main` after 5 s). One panic → automatic rollback to `ota_0`. BLE comes back on old firmware.
7. iOS end-to-end on a physical iPhone: build firmware → AirDrop bin to phone → pick in app → watch flash → reconnect → confirm new `fw` shown.

### Phase 3 (OC implementation)

Same matrix as Phase 2, on OC. Additionally: smoke-test the I2C command-forward link to FC (existing app→FC commands like servo config, sim start should be unaffected).

### Phase 4 (FC relay)

Defined when we get there. Depends on §7 outcome.

---

## 9. Out of scope (explicit)

- Secure boot v2 / signed images (separate hardening issue)
- HTTPS firmware distribution from a release server
- OTA over LoRa
- Parallel multi-device flash (one device at a time)
- A/B-test framework for trying experimental firmware (just use git branches)
