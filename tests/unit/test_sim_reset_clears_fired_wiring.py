"""#2157: the FC's wiring of the FIRED marks a simulated flight leaves.

A sim dry-fires its channels: they go to Done with the FIRE pin held low. pyroSafeAll() keeps Done on purpose (#382), so
after a Stop the pad went on calling a live charge fired until the next launch or a restart.
sim_flight::resetClearsFired (host-tested in tests_cpp/test_sim_flight_policy.cpp) says which marks a sim's reset takes
back. main.cpp has to record how each Done came about, and apply the rule in the sim's reset and nowhere else: not in
the safing that LANDED runs. main.cpp is not host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def function_body(src, head):
    i = src.index(head + " {")
    depth, k = 0, src.index("{", i)
    j = k
    while True:
        c = src[k]
        depth += (c == "{") - (c == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def test_every_way_to_done_records_whether_the_pulse_was_dry():
    src = code()
    assert src.count("= PyroChState::Done;") == 2, "the pulse's end and the ground test; a new one must say which it is"
    assert "ch.state = PyroChState::Done; ch.phase_start_ms = 0; ch.dry_fired = dry;" in src
    assert ("pyro_ch[idx].state = PyroChState::Done; pyro_ch[idx].phase_start_ms = 0; "
            "pyro_ch[idx].dry_fired = false;") in src
    restore = "pyro_ch[i].state = spent[i] ? PyroChState::Done : PyroChState::Idle;"
    assert src.count("? PyroChState::Done") == 1
    assert restore + " pyro_ch[i].phase_start_ms = 0; pyro_ch[i].dry_fired = spent[i] && sim_flight_latched;" in src


def test_the_pulse_is_dry_by_the_latched_predicate():
    service = function_body(code(), "static void servicePyroChannels(uint32_t now_ms)")
    assert ("const bool dry = sim_flight::simulated(sim_flight_latched, sensor_collector.isSimActive());") in service


def test_the_sims_reset_clears_them_after_safing_and_before_the_latch_drops():
    reset = function_body(code(), "static void resetFlightStateForSim(const char* edge)")
    assert reset.index("pyroSafeAll();") < reset.index("pyroClearDryFired(edge);") < reset.index(
        "sim_flight_latched = false;")


def test_nothing_else_clears_them():
    src = code()
    assert src.count("pyroClearDryFired(") == 2, "its definition and the sim's reset"
    assert "resetClearsFired" not in function_body(src, "static void pyroSafeAll()"), "LANDED keeps its marks (#382)"
    body = function_body(src, "static void pyroClearDryFired(const char* edge)")
    assert ("sim_flight::resetClearsFired(pyro_ch[i].state == PyroChState::Done, pyro_ch[i].dry_fired)") in body


def test_a_launch_starts_unmarked():
    launch = function_body(code(), "static void enterInflight(uint32_t now_ms, const char* from_state)")
    assert "pyro_ch[i].dry_fired = false;" in launch
