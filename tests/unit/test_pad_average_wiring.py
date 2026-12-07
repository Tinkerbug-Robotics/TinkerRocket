"""#1783: a sim's reset opens the pad average a sim's launch froze, and restarts a real flight's.

The FC freezes the pad survey's pad average at every launch, a sim's included, and resetFlightStateForSim() never
touched it: after a sim that reached its launch the average stayed frozen on the fixes from before the sim until a pad
calibration or a reboot. The rule is pad_average.h's (PadAvg: the freeze records whose launch it was, and simReset()
opens a sim's and restarts any other: a real flight's, a restored flight's, a rig replay's; host-tested in
tests_cpp/test_pad_average.cpp). These tests check that main.cpp keeps the average only in that header's State,
freezes it through freezeAtLaunch() with the add site's own flags and the time at the launch and at an in-flight
reboot's restore, and calls simReset() from the sim reset. The average is a rolling window (the fixes 10 s to 2 min
old), read at the time it is read and never restarted by a gyro calibration. main.cpp is not host-built, so they read
the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")

FLAGS = "sensor_collector.isReplay(), sensor_collector.isSimActive(), sim_flight_latched"


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_at(src, j):
    """The balanced {...} block opening at src[j]."""
    depth, k = 0, j
    while True:
        c = src[k]
        depth += (c == "{") - (c == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def block_after(src, head):
    i = src.index(head)
    return block_at(src, src.index("{", i + len(head) - 1))


def test_the_average_is_pad_average_hs_state_and_only_its_functions_change_it():
    src = code()
    assert '#include "pad_average.h"' in src
    assert "struct PadAverage" not in src and "PAD_AVG_R_M" not in src
    assert src.count("static PadAvg::State pad_avg;") == 1
    # nothing in main.cpp writes a field of it, or the whole of it
    writes = re.findall(r"pad_avg\s*(?:\.\s*\w+(?:\[[^\]]*\])?\s*)?(?:[+\-*/]?=(?!=)|\+\+|--)", src)
    assert writes == [], writes
    assert block_after(src, "static inline bool padAverageLla(uint32_t now_ms, double lla[3], float* scatter_m, "
                            "uint32_t* span_ms) {") == \
        "{ return PadAvg::lla(pad_avg, now_ms, lla, scatter_m, span_ms); }"


def test_the_status_reads_the_window_as_of_now():
    """The 0xD0 status's pad fields: the fixes 10 s to 2 min old at this pass, or as at the freeze once frozen."""
    src = code()
    status = block_after(src, "static void publishPadCalStatus(uint32_t now_ms) {")
    assert status.count("if (PadAvg::window(pad_avg, now_ms, w))") == 1
    assert src.count("PadAvg::window(") == 1


def test_a_fix_is_added_on_the_ellipsoid_through_the_header_and_only_while_open():
    """#1790: with the receiver's separation and whether it is known, through addFix."""
    body = block_after(code(), "static void padAverageAdd(double lat_rad, double lon_rad, double alt_m, "
                               "uint32_t now_ms) {")
    assert body == ("{ if (pad_avg.frozen) return; float sep = 0.0f; "
                    "const bool sep_known = sensor_collector.getGNSSGeoidSeparation(sep); "
                    "PadAvg::addFix(pad_avg, lat_rad, lon_rad, alt_m, sep_known, sep, now_ms); }"), body
    assert "PadAvg::add(" not in code(), "every fix goes through addFix"


def test_the_add_site_and_the_launch_read_the_same_flags():
    src = code()
    assert block_after(src, "static bool padAverageTakesFixes() {") == \
        "{ return PadAvg::takesFixes(" + FLAGS + "); }"
    site = "if (gnss_gate3_init && !degraded_flying && padAverageTakesFixes()) { " \
           "padAverageAdd(ekf_gnss.lat_rad, ekf_gnss.lon_rad, ekf_gnss.alt_m, now_ms); }"
    assert src.count(site) == 1
    assert src.count("padAverageAdd(") == 2, "the definition and the one add site"
    freeze = "PadAvg::freezeAtLaunch(pad_avg, PadAvg::launchKind(" + FLAGS + "), millis());"
    launch = block_after(src, "static void enterInflight(uint32_t now_ms, const char* from_state) {")
    assert launch.count(freeze) == 1
    assert src.count("PadAvg::freezeAtLaunch(") == 2, "the launch and the restore"
    assert "pad_avg.frozen = true" not in src


def test_a_flight_restored_after_a_reboot_is_frozen_as_at_its_launch():
    """Else its average takes the landing site's fixes, and a sim reset after it sees nothing to restart."""
    src = code()
    i = src.index('ESP_LOGW(TAG, "[RECOVERY] INFLIGHT REBOOT RECOVERY from %s", resetReasonStr(rst));')
    restore = src[i:src.index("launch_time_millis = RestoreClock::launchMs(", i)]
    freeze = "PadAvg::freezeAtLaunch(pad_avg, PadAvg::launchKind(" + FLAGS + "), millis());"
    assert restore.count(freeze) == 1, restore[:400]
    assert restore.index("rocket_state = INFLIGHT;") < restore.index(freeze)
    # after the bench restore's latch, so a restored sim is a sim's
    assert restore.index("sim_flight_latched = true;") < restore.index(freeze)


def test_the_sim_reset_opens_or_restarts_it():
    src = code()
    reset = block_after(src, "static void resetFlightStateForSim(const char* edge) {")
    assert reset.count("switch (PadAvg::simReset(pad_avg))") == 1
    assert src.count("PadAvg::simReset(") == 1
    # with the flight datum it goes with, before the reset leaves for READY's GNSS
    assert reset.index("ref_from_nav = false;") < reset.index("PadAvg::simReset(pad_avg)") \
        < reset.index("ekf_gnss_feed.reset();")


def test_neither_the_gyro_calibration_nor_the_ionosphere_restarts_it():
    """A rolling window forgets a move by itself; a calibration at home must not empty the pad's 2 minutes."""
    src = code()
    for head in ("static void padCalStart(const PadCalConfigData& cfg) {",
                 "static void padCalOfferIono(const PadCalConfigData& cfg) {"):
        body = block_after(src, head)
        assert "pad_avg" not in body and "padAverage" not in body, body
    assert "padAverageRestart" not in src
    assert "PadAvg::restart(" not in src, "only simReset() restarts it"
