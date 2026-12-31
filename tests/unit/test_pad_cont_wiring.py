"""#1716: the FC's wiring of the pad continuity reader (flight_computer/main/pad_cont_policy.h).

The policy is host-tested in tests_cpp/test_pad_cont_policy.cpp. What it fixes is in main.cpp: outside a fire the FC
read the continuity pins only at the READY -> PRELAUNCH edge and on the app's Test Continuity, and reported that one
reading for the whole pad wait. main.cpp is not host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def read():
    with open(MAIN_CPP) as fh:
        return fh.read()


def body(src, signature):
    # the definition, not a forward declaration: the line that starts with the
    # signature and is followed by its opening brace
    i = src.index(signature)
    while True:
        eol = src.index("\n", i)
        if src.startswith("\n{\n", eol):
            j = eol + 3
            return src[j:src.index("\n}\n", j)]
        i = src.index(signature, eol)


def code(text):
    return "\n".join(line.split("//", 1)[0] for line in text.splitlines())


def reader():
    return code(body(read(), "static void servicePadContinuity(uint32_t now_ms)"))


def test_the_loop_runs_the_reader_every_pass_outside_the_state_machine():
    src = code(read())
    calls = [m.start() for m in re.finditer(r"\bservicePadContinuity\(now_ms\);", src)]
    assert len(calls) == 1
    # ahead of the test-mode chain, whose else holds the state machine: a
    # ground or servo test on the pad must not stop the reads
    assert calls[0] < src.index("TestModeGatePolicy::launchFailsafeShouldCancel(")
    assert calls[0] < src.index("switch (rocket_state)")


def test_the_reader_is_gated_by_the_policy():
    fn = reader()
    assert re.search(r"PadCont::active\(rocket_state,\s*config::PYRO_CONT_NEEDS_ARM,\s*arm_up,\s*all_at_rest\)", fn)
    assert re.search(r"arm_up\s*=\s*pyro_arm_pin_state;", fn)
    # #2157: a fired channel (Done) must not stop the reads of all four
    assert re.search(r"if \(!PadCont::atRest\(pyro_ch\[i\]\.state\)\) all_at_rest = false;", fn)
    assert re.search(r"PadCont::due\(pad_cont_running,\s*now_ms,\s*pad_cont_last_ms\)", fn)


def test_a_pause_resets_every_channel_run():
    fn = reader()
    paused = fn[fn.index("PadCont::active("):fn.index("PadCont::due(")]
    assert re.search(r"for \(int i = 0; i < 4; \+\+i\) PadCont::reset\(pad_cont_ch\[i\]\);", paused)
    assert re.search(r"pad_cont_running = false;", paused)


def test_a_test_fire_resets_every_channel_run():
    # #2157: the fire runs inside one loop pass, so the reader sees no pause.
    # Without this a read from before the pulse pairs with the first after it.
    src = code(read())
    i = src.index("else if (out_pending_command == PYRO_FIRE_TEST)")
    handler = src[i:src.index("else if (out_pending_command ==", i + 10)]
    reset = re.search(r"for \(int i = 0; i < 4; \+\+i\) PadCont::reset\(pad_cont_ch\[i\]\);", handler)
    assert reset
    assert reset.start() > handler.index("gpio_set_level(fire_pin, 0);")


def test_the_reader_reads_bare_and_never_touches_the_arm():
    fn = reader()
    assert re.search(r"raw\[i\] = gpio_get_level\(\(gpio_num_t\)PYRO_CONT_PINS\[i\]\);", fn)
    for forbidden in ("pyroSetArmLocked", "pyroReadContRaw", "pyroWriteArmPins", "PYRO_FIRE_PINS", "gpio_set_level"):
        assert forbidden not in fn, forbidden


def test_each_read_goes_through_the_filter_under_the_lock():
    fn = reader()
    feed = fn.index("PadCont::feed(")
    lock = fn.rindex("portENTER_CRITICAL(&pyro_spinlock);", 0, feed)
    unlock = fn.index("portEXIT_CRITICAL(&pyro_spinlock);", feed)
    assert lock < feed < unlock
    assert re.search(r"PadCont::feed\(pad_cont_ch\[i\],\s*pyroContFromRaw\(raw\[i\]\),\s*"
                     r"pyro_ch\[i\]\.cont_known,\s*pyro_ch\[i\]\.cont\)", fn)
    # the log lines come after the lock is let go
    assert fn.index("ESP_LOGI(", unlock) > unlock
    assert "ESP_LOG" not in fn[lock:unlock]


def test_the_pads_are_reclaimed_when_the_reader_starts():
    fn = reader()
    start = re.search(r"if \(!pad_cont_running\) \{\s*for \(uint8_t pin : PYRO_CONT_PINS\) "
                      r"pyroContPinReclaim\(\(gpio_num_t\)pin\);\s*\}", fn)
    assert start
    assert start.start() > fn.index("PadCont::due(")
    assert start.start() < fn.index("gpio_get_level(")


def test_test_continuity_uses_the_same_reclaim():
    src = code(read())
    i = src.index("else if (out_pending_command == PYRO_CONT_TEST)")
    handler = src[i:src.index("else if (out_pending_command == PYRO_FIRE_TEST)", i)]
    assert "pyroContPinReclaim((gpio_num_t)PYRO_CONT_PINS[idx]);" in handler
    assert "esp_gpio_revoke" not in handler
    assert "gpio_reset_pin" not in handler
    reclaim = code(body(read(), "static void pyroContPinReclaim(gpio_num_t cont_pin)"))
    for step in ("esp_gpio_revoke(1ULL << cont_pin);", "gpio_reset_pin(cont_pin);",
                 "GPIO_MODE_INPUT", "GPIO_PULLUP_DISABLE", "GPIO_PULLDOWN_DISABLE", "gpio_config(&cont_cfg);"):
        assert step in reclaim, step


def test_the_prelaunch_edge_still_reads():
    src = code(read())
    edge = src.index("rocket_state = PRELAUNCH;")
    assert src.index("pyroPrelaunchContTest(now_ms);", edge) < src.index('"[STATE] READY -> PRELAUNCH"', edge)
