// #1782: a request to end the flight's log ends it only if the flight logged:
// the logger is logging, or the flight has pages written.
//
// The OC prepares the next flight at PRELAUNCH and starts logging at launch. A
// sim Stop (cmd 7) on the pad, or END_FLIGHT, finalized that prepared flight
// even though it had never logged. The entry took the last closed session's
// byte count, an earlier sim's, over blocks that were erased and never
// written: a phantom flight that downloads as 0xFF, that boot recovery never
// frees, and that auto-evict keeps while it takes real flights.
//
// These tests run the OC's sequence against the real TR_FlightLog on a fake
// NAND, at the chip geometry TR_TEST_NAND_GEOMETRY selects:
//   - a Stop on the pad after an earlier sim leaves no entry, and the next
//     launch logs into the flight prepared before the Stop;
//   - before the fix, the same Stop left a phantom of the earlier sim's size;
//   - a stray Stop on a real pad, and an END_FLIGHT before launch, keep the
//     prepared flight;
//   - a Stop mid-sim, and END_FLIGHT after a landing, end the flight as before;
//   - a flight with pages whose logger has closed (its finalize failed) is
//     finalized by the next request, with its own bytes, as before.

#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <vector>

#include "TR_FlightLog.h"
#include "fakes/fake_nand_backend.h"
#include "fakes/memory_bitmap_store.h"
#include "flight_log_end_policy.h"

using tr_flightlog::FlightIndexEntry;
using tr_flightlog::Status;
using tr_flightlog::TR_FlightLog;
using tr_flightlog_test::MemoryBitmapStore;

namespace {

struct Geo { uint32_t page, ppb, blocks; };
Geo geoFromEnv()
{
    const char* g = std::getenv("TR_TEST_NAND_GEOMETRY");
    if (g && std::string(g) == "gd2g") return {2048, 64, 2048};
    if (g && std::string(g) == "gd1g") return {2048, 64, 1024};
    return {4096, 64, 2048};
}

// The OC's flight log and the part of its logger the end request reads: the
// session's logging flag and the byte count of the last session it closed,
// which nothing resets when a new session opens (TR_LogToFlash).
struct Oc
{
    Geo                                  geo = geoFromEnv();
    tr_flightlog_test::FakeNandBackend   nand{geo.page, geo.ppb, geo.blocks};
    MemoryBitmapStore                    store;
    TR_FlightLog                         fl;
    bool                                 logging            = false;
    uint32_t                             session_bytes      = 0;
    uint32_t                             last_closed_bytes  = 0;
    int                                  names              = 0;
    bool                                 fixed              = true;

    Oc()
    {
        TR_FlightLog::Config cfg;
        cfg.prealloc_blocks   = 80;     // the OC's (main.cpp)
        cfg.auto_evict_oldest = true;
        EXPECT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    }

    // flightlogBeginFlight(): a no-op while a flight is active.
    void beginFlight()
    {
        if (fl.isFlightActive()) return;
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    }
    void prelaunch() { beginFlight(); }                 // the pre-create
    void launch()    { beginFlight(); logging = true; } // the NSF_LAUNCH edge
    void logPages(int n)
    {
        std::vector<uint8_t> payload(fl.payloadPerPage(), 0x5A);
        for (int i = 0; i < n; ++i)
        {
            ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
            session_bytes += fl.payloadPerPage();
        }
    }
    // A sim Stop, END_FLIGHT or the power-off: logger.endLogging() (a no-op
    // when not logging, #1148), then flightlogEndFlight(), whose finalize
    // reads the last closed session's bytes once the drain is done.
    void endRequest()
    {
        const uint32_t pages = fl.isFlightActive() ? fl.activePagesWritten() : 0;
        if (fixed && !FlightLogEnd::endsLog(logging, pages)) return;
        if (logging)
        {
            logging           = false;
            last_closed_bytes = session_bytes;
            session_bytes     = 0;
        }
        if (!fl.isFlightActive()) return;
        const std::string name = "flight_" + std::to_string(++names) + ".bin";
        ASSERT_EQ(fl.finalizeFlight(name.c_str(), last_closed_bytes), Status::Ok);
    }
    size_t entries() const { return fl.index().size(); }
    const FlightIndexEntry& newest() const { return fl.index().at(fl.index().size() - 1); }
};

// A sim earlier in this OC boot, flown and stopped: one entry, and its byte
// count left behind as the last closed session's.
void earlierSim(Oc& oc)
{
    oc.prelaunch();
    oc.launch();
    oc.logPages(300);
    oc.endRequest();
    ASSERT_EQ(oc.entries(), 1u);
    ASSERT_GT(oc.last_closed_bytes, 0u);
}

TEST(FlightLogEndPolicy, endsTheLogOnlyIfTheFlightLogged)
{
    EXPECT_TRUE(FlightLogEnd::endsLog(true, 0)) << "logging, nothing on NAND yet";
    EXPECT_TRUE(FlightLogEnd::endsLog(true, 9));
    EXPECT_TRUE(FlightLogEnd::endsLog(false, 1)) << "closed, but its finalize failed";
    EXPECT_FALSE(FlightLogEnd::endsLog(false, 0)) << "prepared, never logged";
}

TEST(FlightLogEndPolicy, aStopOnThePadLeavesNoEntryAndTheNextLaunchUsesThePreparedFlight)
{
    Oc oc;
    earlierSim(oc);
    oc.prelaunch();
    const uint32_t prepared = oc.fl.activeFlightId();
    oc.endRequest();   // the next sim, stopped before it lifts off
    EXPECT_EQ(oc.entries(), 1u) << "no phantom";
    ASSERT_TRUE(oc.fl.isFlightActive());
    EXPECT_EQ(oc.fl.activeFlightId(), prepared);

    oc.prelaunch();    // the FC back in PRELAUNCH: nothing to prepare
    oc.launch();
    EXPECT_EQ(oc.fl.activeFlightId(), prepared) << "the launch logs into it";
    oc.logPages(7);
    oc.endRequest();   // END_FLIGHT at LANDED
    ASSERT_EQ(oc.entries(), 2u);
    EXPECT_EQ(oc.newest().flight_id, prepared);
    EXPECT_EQ(oc.newest().final_bytes, 7u * oc.fl.payloadPerPage());
}

TEST(FlightLogEndPolicy, beforeTheFixAStopOnThePadLeftAPhantomOfTheEarlierSim)
{
    Oc oc;
    oc.fixed = false;
    earlierSim(oc);
    const uint32_t earlier_bytes = oc.last_closed_bytes;
    oc.prelaunch();
    oc.endRequest();
    ASSERT_EQ(oc.entries(), 2u);
    EXPECT_EQ(oc.newest().final_bytes, earlier_bytes) << "the earlier sim's size";
    EXPECT_GT(oc.newest().n_blocks, 0u) << "blocks held over erased pages";
    EXPECT_FALSE(oc.fl.isFlightActive()) << "the launch prepares again, at liftoff";

    std::vector<uint8_t> buf(oc.fl.payloadPerPage());
    size_t got = 0;
    ASSERT_EQ(oc.fl.readFlightPage(oc.newest().filename, 0, buf.data(), buf.size(), got), Status::Ok);
    ASSERT_GT(got, 0u);
    for (size_t i = 0; i < got; ++i) ASSERT_EQ(buf[i], 0xFF) << "erased bytes at " << i;
}

TEST(FlightLogEndPolicy, aStrayStopOnARealPadKeepsThePreparedFlight)
{
    Oc oc;
    earlierSim(oc);
    oc.prelaunch();
    const uint32_t prepared = oc.fl.activeFlightId();
    for (int i = 0; i < 3; ++i) oc.endRequest();   // the FC ignores them and stays in PRELAUNCH
    EXPECT_EQ(oc.entries(), 1u);
    oc.launch();
    EXPECT_EQ(oc.fl.activeFlightId(), prepared) << "no erase at liftoff";
}

TEST(FlightLogEndPolicy, anEndFlightBeforeTheLogOpenedKeepsThePreparedFlight)
{
    // The #1780 review's narrow cases: END_FLIGHT reaching a flight prepared
    // at PRELAUNCH that the OC never opened.
    Oc oc;
    oc.prelaunch();
    oc.endRequest();
    EXPECT_EQ(oc.entries(), 0u) << "not even a 0-byte entry";
    EXPECT_TRUE(oc.fl.isFlightActive());
}

TEST(FlightLogEndPolicy, aStopMidSimAndAnEndFlightAfterALandingEndTheFlightAsBefore)
{
    Oc oc;
    oc.prelaunch();
    oc.launch();
    oc.logPages(12);
    oc.endRequest();   // a Stop mid-sim
    ASSERT_EQ(oc.entries(), 1u);
    EXPECT_EQ(oc.newest().final_bytes, 12u * oc.fl.payloadPerPage());
    EXPECT_FALSE(oc.fl.isFlightActive());

    oc.prelaunch();
    oc.launch();
    oc.logPages(4);
    oc.endRequest();   // END_FLIGHT at LANDED
    ASSERT_EQ(oc.entries(), 2u);
    EXPECT_EQ(oc.newest().final_bytes, 4u * oc.fl.payloadPerPage());
    oc.endRequest();   // a Stop of the held LANDED: nothing left to end
    EXPECT_EQ(oc.entries(), 2u);
}

TEST(FlightLogEndPolicy, aFlightWithPagesWhoseLoggerClosedIsStillFinalized)
{
    // The drain closed the session, then the finalize failed (an index save to
    // the metadata blocks, say): the flight is still active with its pages, and
    // the logger no longer logs. The next request finalizes it again with the
    // closed session's bytes, which are this flight's.
    Oc oc;
    oc.prelaunch();
    oc.launch();
    oc.logPages(9);
    oc.logging           = false;
    oc.last_closed_bytes = oc.session_bytes;
    oc.session_bytes     = 0;
    ASSERT_TRUE(oc.fl.isFlightActive());
    ASSERT_GT(oc.fl.activePagesWritten(), 0u);
    oc.endRequest();   // the Stop that leaves a sim's held LANDED
    ASSERT_EQ(oc.entries(), 1u);
    EXPECT_EQ(oc.newest().final_bytes, 9u * oc.fl.payloadPerPage());
}

}  // namespace
