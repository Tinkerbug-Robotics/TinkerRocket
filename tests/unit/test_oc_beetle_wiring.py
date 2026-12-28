"""The Tinker-Beetle V3's out computer: what main.cpp, CMake and the release say about it.

The rules themselves are pure headers, host-tested in tests_cpp (test_oc_board_map, test_power_off_policy,
test_pack_overvoltage_policy, test_arm_consent_policy). They only help if main.cpp uses them, and main.cpp is not
host-built, so these tests read the source:
  - one Beetle: -DTR_BOARD_M2=1 builds the V3 image, "-m3", with no second flag to forget. A build that took the
    INA230's ALERT for unconnected would hold a V3's own arm off;
  - the release page names that board and that flag;
  - the LoRa receive enable reaches the radio driver;
  - a power-off takes its order and its driven-low pads from power_off_policy.h;
  - a pack over 9 V is reported, vetoes arm consent, and refuses both fire-test commands;
  - the board switches itself off to save a LiPo only when pack_sleep_policy.h says so, asked with every field set.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer")
MAIN_CPP = os.path.join(OC, "main", "main.cpp")
CONFIG_H = os.path.join(OC, "main", "config.h")
BOARD_M2 = os.path.join(OC, "main", "board", "board_m2.h")
WORKFLOWS = os.path.join(ROOT, ".github", "workflows")


def read(*path):
    with open(os.path.join(*path)) as fh:
        return fh.read()


def code(src):
    """The source without comments, whitespace collapsed."""
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def body(src, signature):
    """The braces after `signature`, which must appear once as a definition."""
    at = [m.end() for m in re.finditer(re.escape(signature) + r"\s*\{", src)]
    assert len(at) == 1, "%s: %d definitions" % (signature, len(at))
    depth, i = 1, at[0]
    while depth:
        depth += {"{": 1, "}": -1}.get(src[i], 0)
        i += 1
    return src[at[0]:i - 1]


MAIN = code(read(MAIN_CPP))


# ── One Beetle ───────────────────────────────────────────────────────────────

def test_there_is_no_second_beetle_flag():
    for path in ((OC, "CMakeLists.txt"), (OC, "main", "CMakeLists.txt"), (CONFIG_H,), (BOARD_M2,),
                 (ROOT, "tests_cpp", "CMakeLists.txt"), (WORKFLOWS, "firmware-build.yml")):
        assert "BEETLE_V3" not in read(*path), path


def test_the_m2_build_is_stamped_m3():
    cmake = read(OC, "CMakeLists.txt")
    assert re.search(r'if\(TR_BOARD_M2\)\s*set\(TR_BOARD_SUFFIX "-m3"\)', cmake)
    assert '"-m2"' not in re.sub(r"#[^\n]*", "", cmake)
    assert '#define TR_BOARD_REV_STR "M3 (Tinker-Beetle V3)"' in read(CONFIG_H)


def test_the_arm_trip_fact_is_not_a_build_option():
    src = code(read(BOARD_M2))
    assert "INA_ALERT_DRIVES_ARM_TRIP = true;" in src
    assert "#if" not in src[src.index("struct board_pins"):], "board_m2.h: no variant inside the map"


def test_ci_builds_the_beetle_out_computer_once():
    rows = re.findall(r"project: out_computer\s+board: (\S+)\s+flags: ([^\n]+)", read(WORKFLOWS, "firmware-build.yml"))
    assert [f for _, f in rows if "TR_BOARD_M2" in f] == ["-B build_m2 -DTR_BOARD_M2=1"]


def test_the_release_page_gives_the_v3_its_flag():
    notes = read(WORKFLOWS, "firmware-release.yml")
    row = [ln for ln in notes.splitlines() if "| Tinker-Beetle" in ln]
    assert len(row) == 1
    assert "Tinker-Beetle V3" in row[0] and "`-DTR_BOARD_M2=1`" in row[0]
    assert "BEETLE_V3" not in notes


# ── LoRa receive ─────────────────────────────────────────────────────────────

def test_the_receive_enable_reaches_the_radio_driver():
    init = body(MAIN, "static void initLoRaRadio()")
    assert "lora_cfg.rxen_pin = config::LORA_RXEN_PIN;" in init
    assert init.index("lora_cfg.rxen_pin") < init.index("lora_direct_backend.begin(lora_cfg")


# ── Power-off ────────────────────────────────────────────────────────────────

def test_the_power_off_takes_its_order_from_the_policy():
    off = body(MAIN, "static void executePowerOff()")
    loop = off.index("PowerOffPolicy::steps(config::NAND_ON_SWITCHED_RAIL)")
    # each step once, and only inside the loop
    for step in ('quiesceStorageForRestart("power-off");', "digitalWrite(config::PWR_PIN, LOW);"):
        assert off.count(step) == 1, step
        assert off.index(step) > loop, step
    # and both before any pad is taken off the SPI bus
    assert off.index("digitalWrite(config::PWR_PIN, LOW);") < off.index("gpio_reset_pin(pin)")
    assert "PowerOffPolicy::drivenLowPins<config>()" in off


def test_nothing_else_drops_the_rail_in_a_running_session():
    # one write in setup_oc (the pin's first level), one in the power-off, and one before the pack sleep, where the
    # rail is down already
    assert MAIN.count("digitalWrite(config::PWR_PIN, LOW);") == 3
    assert "digitalWrite(config::PWR_PIN, LOW);" in body(MAIN, "static void enterPackSleep(float volts)")


def test_the_beetle_takes_consent_back_before_it_waits_for_the_log():
    off = body(MAIN, "static void executePowerOff()")
    drop = off.index("armConsentApplyPin(false);")
    assert "if constexpr (config::NAND_ON_SWITCHED_RAIL && config::ARM_CONSENT_PIN >= 0)" in off[:drop]
    assert drop < off.index("PowerOffPolicy::steps(")


# ── Pack overvoltage ─────────────────────────────────────────────────────────

def test_a_high_reading_goes_to_the_policy_before_it_can_be_a_failed_read():
    commit = body(MAIN, "static bool commitPowerSample(float bus_v, float current_a)")
    assert "bus_v > POWER_READ_V_MAX || !acceptPackVoltage(bus_v)" in commit
    assert ("POWER_READ_V_MAX = config::OVERVOLTAGE_REFUSES_FIRE_TEST ? PackOvervoltage::kFullScaleV : POWER_BUS_V_MAX;"
            in MAIN)


def test_both_downlinks_show_the_high_pack_as_bad():
    assert MAIN.count("SH_BATT_SHIFT, ocBatteryState(") == 2
    assert MAIN.count("battery::state(") == 1, "called only from ocBatteryState()"
    assert "shBatteryState(" not in MAIN, "battery::state() asks it, for a LiPo"
    assert MAIN.count("ble_telem.voltage = ocBatteryVolts(p.voltage);") == 2


# ── Battery type (cmd 88, BatteryType.h) ─────────────────────────────────────

def test_the_battery_type_judges_every_sample_and_both_downlinks():
    assert "return battery::state(cfg_battery_type, volts, config::PACK_ON_V);" in body(
        MAIN, "static SensorHealthState ocBatteryState(float volts)")
    commit = body(MAIN, "static bool commitPowerSample(float bus_v, float current_a)")
    assert "battery::chargeField(cfg_battery_type, bus_v, config::PACK_ON_V)" in commit
    # the flight computer off, and on: each direct-link frame names the type
    assert MAIN.count("ble_telem.battery_code = battery::codeOf(p.soc);") == MAIN.count("ble_telem.soc = p.soc;") == 2


def test_a_board_nobody_set_says_so():
    """Its default would otherwise turn a rocket's LiFePO4 back into a LiPo."""
    assert "itos(cfg_battery_type_set ? (int)cfg_battery_type : -1)" in body(
        MAIN, "static void sendLoraRegionReadback()")
    apply = body(MAIN, "static void applyBatteryType(uint8_t type)")
    refusal = apply.index("if (!battery::valid(type) || in_flight)")
    assert refusal < apply.index("return;") < apply.index("cfg_battery_type = type;")
    assert "config_readback_dirty = true;" in apply[refusal:apply.index("return;")]


# ── Switching itself off to save a LiPo (pack_sleep_policy.h) ────────────────

def test_the_board_switches_itself_off_only_by_the_policy():
    """And only from the branch the main loop takes with the rail off."""
    assert MAIN.count("esp_deep_sleep_start();") == 1
    assert "esp_deep_sleep_start();" in body(MAIN, "static void enterPackSleep(float volts)")
    assert len(re.findall(r"\benterPackSleep\(", MAIN)) == 2, "its definition and one call"
    service = body(MAIN, "static void servicePackSleep()")
    # built in only where the board's own switch opens too low for a LiPo
    assert service.strip().startswith("if constexpr (PackSleep::boardNeedsIt(config::PACK_OFF_V)) {")
    assert service.rstrip().endswith("if (PackSleep::due(pack_sleep_watch, in)) enterPackSleep(in.volts); }")
    loop = body(MAIN, "static void loop_oc()")
    assert MAIN.count("servicePackSleep();") == 1
    call = loop.index("servicePackSleep();")
    rail = "if (pwr_pin_on)"
    branch = loop[loop.rindex(rail, 0, call):loop.index(rail, call)]
    assert "servicePackSleep();" in body(branch.replace(body(branch, rail), ""), rail + " {} else")


def test_every_reason_to_stay_awake_is_asked():
    """A field left at its default would read as "no phone", "no update" and so on."""
    service = body(MAIN, "static void servicePackSleep()")
    header = code(read(OC, "main", "pack_sleep_policy.h"))
    fields = re.findall(r"\b(?:bool|float|uint64_t) (\w+) = [^;]+;", body(header, "struct Inputs"))
    assert len(fields) == 10
    for field in fields:
        assert service.count("in.%s = " % field) == 1, field


def test_the_sleep_is_told_once_and_the_rail_stays_down():
    sleep = body(MAIN, "static void enterPackSleep(float volts)")
    order = ['prefs.putUChar("slept", 1);', "gpio_hold_en(", "gpio_deep_sleep_hold_en();",
             "esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);", "esp_deep_sleep_start();"]
    at = [sleep.index(step) for step in order]
    assert at == sorted(at)
    assert MAIN.count('prefs.remove("slept");') == 1
    # cleared only behind a frame that went to a connected phone
    clear = MAIN.index('prefs.remove("slept");')
    before = MAIN[clear - 400:clear]
    assert "ble_app.sendTelemetry(ble_telem);" in before
    assert "ble_app.isConnected() && ble_app.isReadyForNotify()" in before


def test_consent_and_both_fire_tests_ask_the_verdict():
    consent = body(MAIN, "static void serviceArmConsent()")
    assert "ArmConsentPolicy::withPackVeto(due, packRefusesFireTest())" in consent
    # the veto is in what the pin gets, not only in the log
    assert consent.index("withPackVeto") < consent.index("armConsentApplyPin(wanted)")
    assert "const bool wanted = ArmConsentPolicy::pinHigh(why);" in consent
    # the queue call for each fire test sits behind the refusal
    fire = [m.start() for m in re.finditer(r"setPendingCommandWithConfig\(PYRO_FIRE_TEST,", MAIN)]
    assert len(fire) == 2
    for at in fire:
        assert "else if (packRefusesFireTest())" in MAIN[at - 900:at]
