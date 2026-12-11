"""The out computer's restore boot: #1723 (no power-off before the FC is heard) and #1715 (the radio after the FC).

The policies are host-tested (tests_cpp/test_inflight_refusal_policy.cpp, test_restore_radio_defer_policy.cpp). The
OC's main.cpp is not host-built, so this reads the call sites:
- inflightHold() computes restore_wait from the restore flags and the FC's first frame; cmd 8's power-off, the
  self-OTA and the deferred power-off refuse on it; arm consent does not read it;
- the restore boot's initPeripherals() defers the LoRa radio, and loop_oc brings it up after serviceArmConsent(),
  servicing consent again first;
- a restore boot skips setup's 500 ms boot delay and the 32 kHz crystal retry (up to 2 s), both decided after the
  restore flags; a cold boot keeps them, and only a cold boot enters light sleep, which is what the crystal is for.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


OC = code(OC_MAIN)


def test_the_hold_knows_a_restore_boot_that_has_not_heard_the_fc():
    start = OC.index("static InflightHold inflightHold() {")
    body = OC[start:OC.index("return h; }", start)]
    assert ("h.restore_wait = InflightRefusalPolicy::refuseAwaitingFc(boot_rail_restored || boot_token_restore, "
            "latest_non_sensor_valid, now_ms);") in body


def test_the_power_offs_and_the_self_ota_refuse_on_it():
    assert "const bool refuse_off = !want_on && was_on && (hold.refuse || hold.restore_wait);" in OC
    ota = OC[OC.index("static bool ocOtaSelfFlashPermitted(void*) {"):]
    assert "return !hold.refuse && !hold.restore_wait; }" in ota[:ota.index("static volatile bool")]
    assert "if (hold.refuse || hold.restore_wait) { ESP_LOGW(\"PWR\", \"Deferred power off CANCELLED" in OC


def test_arm_consent_does_not_read_the_restore_wait():
    start = OC.index("static void serviceArmConsent() {")
    body = OC[start:OC.index("static ", start + 10)]
    assert "restore_wait" not in body
    assert "ArmConsentPolicy::decide(test_open, hold.refuse, is_sim);" in body


def test_a_restore_boot_brings_the_radio_up_after_the_fc():
    assert "initPeripherals(true);" in OC
    init = OC[OC.index("void initPeripherals(bool restore_boot = false) {"):]
    defer = init.index("if (restore_boot) { lora_radio_deferred = true;")
    assert defer < init.index("ocBeginSlaveRxLocked(\"boot\")")
    assert OC.count("initLoRaRadio();") == 2
    loop = OC[OC.index("serviceArmConsent(); if (lora_radio_deferred &&"):]
    block = loop[:loop.index("initLoRaRadio();")]
    assert "RestoreRadioDefer::due(latest_non_sensor_valid, millis() - lora_radio_deferred_since_ms)" in block
    assert block.count("serviceArmConsent();") == 2   # the pass's own, then again before the probe


SETUP = OC[OC.index("static void setup_oc() {"):OC.index("static void loop_oc() {")]


def test_a_restore_boot_skips_the_boot_delay():
    skip = "const bool restore_boot = boot_rail_restored || boot_token_restore; if (!restore_boot) delay(500);"
    assert skip in SETUP
    at = SETUP.index(skip)
    # both restore decisions are made before it
    assert SETUP.index("boot_rail_restored = RailRestorePolicy::shouldRestore(") < at
    assert SETUP.index("boot_token_restore = true;") < at
    assert SETUP.count("delay(500);") == 1, "no unconditional boot delay left in setup"


def test_a_restore_boot_skips_the_crystal_retry():
    assert "if (!restore_boot) { retry32kCrystal(); }" in SETUP
    assert OC.count("retry32kCrystal();") == 1
    assert SETUP.index("retry32kCrystal();") < SETUP.index("if (!ble_app.begin())")


def test_only_a_cold_boot_enters_light_sleep():
    # the premise for skipping the crystal: a restore boot never runs the low-power mode it is for
    assert OC.count("enterLowPowerMode();") == 1
    branch = SETUP.index("if (boot_rail_restored || boot_token_restore) {")
    rest = SETUP[branch:]
    assert rest.index("} else {") < rest.index("enterLowPowerMode();")
    assert "enterLowPowerMode();" not in rest[:rest.index("} else {")]
