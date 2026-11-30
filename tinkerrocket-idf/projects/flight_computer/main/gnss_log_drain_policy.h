#pragma once
// gnss_log_drain_policy.h — how many of the GNSS receiver's log frames the
// flight loop takes off its driver's ring a pass (GNSS_RTCM_MSG, main.cpp).
//
// #1801: every record takes one entry of the FC's I2S queue
// (config::I2S_TX_QUEUE_LEN, 512), whatever its size, and enqueueI2STx drops
// one that finds it full. The driver's ring fills before the loop first drains
// it (the boot) and behind a stall, and the loop took 8 frames a pass, each its
// records (up to 15 for a mosaic-G5 block), at a few thousand passes a second:
// a full ring was on the queue within a few ms. The link then sends that
// backlog at its own rate while the steady streams (the IMU, sent as a partial
// batch every pass, NonSensorData, the barometer) queue behind it. With the
// V10 board's gnss-sdr-dev board that came to about 520 of the 512 entries by
// the link-budget test's model (test_i2s_link_budget, I2SQueueDepth): IMU
// records dropped for GNSS frames.
//
// So a frame is taken only while fewer than kMaxQueued records wait in the
// queue. The backlog waits in the driver's ring instead, and leaves it as fast
// as the link takes the queue; a ring that overflows behind a long stall is
// counted (FcStatusData v3's gnss_frame_drops, #1800). In steady flight, with
// the link at 54-73 % (the budget), the queue is expected to hold a handful of
// records, under kMaxQueued, so nothing changes (inferred, not measured).
//
// With the gnss-sdr-dev board, the same frames feed the 4002 aid's fix and the
// board's status (sdrAidNoteBoardFrame, in the loop): a frame held in the ring
// reaches them later, and one the ring loses never does. That happens only
// while the queue stays deep (a burst, a sender stall, the link's no-channel
// backoff), and touches the status dot and the ground align, not navigation,
// whose raw epochs come by their own queue.
//
// Pure, header-only: host-tested in tests_cpp/test_i2s_link_budget.cpp
// (I2SQueueDepth: the queue's peak with it, and its bounds); the loop's use is
// checked by tests/unit/test_gnss_log_drain_wiring.py.

#include <stdint.h>

namespace GnssLogDrain
{

constexpr int      kFramesPerPass = 8;    // the most frames a pass takes, as before
constexpr uint32_t kMaxQueued     = 64;   // a frame only while fewer records than this wait in the I2S queue

// Whether the loop may take the next frame off the driver's ring, with
// `queued` records waiting in the I2S queue now
inline bool mayTake(uint32_t queued) { return queued < kMaxQueued; }

}  // namespace GnssLogDrain
