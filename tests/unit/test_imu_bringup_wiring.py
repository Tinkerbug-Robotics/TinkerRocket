"""#1713: an IMU that does not come up no longer stops the FC in setup.

The ISM6HG256 is every board's IMU. Its bring-up used to stop begin() with `while (1)` on a failed WHO_AM_I read,
a wrong ID or a failed configuration write: no flight loop and no in-flight reboot recovery. It now uses the bounded
retry the magnetometer got in #1773 (TR_Sensor_Collector/sensor_bringup_retry.h, host-tested in
tests_cpp/test_sensor_bringup_retry.cpp). The collector is not host-built (ESP-IDF), so these tests read its source,
the driver's and main.cpp's:
- the IMU is brought up by SensorBringup::retryUntil, about 2 s on a boot and 100 ms on a flight in progress, and no
  unbounded loop is left in its bring-up;
- a part that does not come up leaves the boot with no IMU: ism6hg256Missing() set, use_ism6hg256 cleared (the poll
  task skips the part), no live rate change, and its interrupt never attached;
- the driver's begin() clears its enable flags, so a retried bring-up turns the outputs on again;
- main.cpp gives the IMU its short try on a flight in progress, and reports a missing IMU as degraded sensors,
  outside any #if.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
SC_DIR = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_Sensor_Collector")
COLLECTOR = os.path.join(SC_DIR, "TR_Sensor_Collector.cpp")
HEADER = os.path.join(SC_DIR, "TR_Sensor_Collector.h")
DRIVER = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_ISM6HG256", "TR_ISM6HG256.cpp")
MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(text):
    """The source without comments (string literals kept whole), all whitespace collapsed to one space, none just
    inside a parenthesis."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            i = text.find("\n", i)
            i = n if i < 0 else i
        elif text.startswith("/*", i):
            i = text.index("*/", i + 2) + 2
            out.append(" ")
        elif c in "\"'":
            j = i + 1
            while text[j] != c:
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        else:
            out.append(c)
            i += 1
    text = re.sub(r"\s+", " ", "".join(out))
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


def braced(src, i):
    """The braced block that opens at src[i] ('{'), braces included."""
    depth, k = 0, i
    while True:
        if src[k] == "{":
            depth += 1
        elif src[k] == "}":
            depth -= 1
            if depth == 0:
                return src[i:k + 1]
        k += 1


def imu_block(src):
    """begin()'s IMU bring-up: from its log line through the GNSS's."""
    a = src.index('ESP_LOGI(SC_TAG, "Initializing ISM6HG256...");')
    b = src.index('ESP_LOGI(SC_TAG, "Initializing GNSS (RX=%d TX=%d)...", GNSS_RX, GNSS_TX);', a)
    return src[a:b]


def bring_up_fn(src):
    i = src.index("bool SensorCollector::bringUpIsm6(uint8_t& whoami) {")
    return braced(src, src.index("{", i))


def test_no_unbounded_loop_is_left_in_the_imu_bring_up():
    src = code(read(COLLECTOR))
    for sec in (imu_block(src), bring_up_fn(src)):
        assert "while (1)" not in sec and "while (true)" not in sec and "for (;;)" not in sec
        assert not re.search(r"\bwhile\s*\(", sec), re.findall(r"while\s*\([^)]*\)", sec)


def test_the_imu_is_brought_up_by_the_bounded_retry():
    blk = imu_block(code(read(COLLECTOR)))
    assert "constexpr uint32_t kImuBringupTimeoutMs = 2000U;" in blk
    assert "constexpr uint32_t kImuFlightBringupTimeoutMs = 100U;" in blk
    assert ("const uint32_t imu_budget_ms = imu_quick_try_ ? kImuFlightBringupTimeoutMs : kImuBringupTimeoutMs;"
            in blk)
    assert "const uint32_t imu_pause_ms = imu_quick_try_ ? 20U : 250U;" in blk
    assert ("const bool imu_ok = SensorBringup::retryUntil([this, &whoami] { return bringUpIsm6(whoami); }, "
            "[imu_pause_ms] { delay_ms(imu_pause_ms); }, [] { return (uint32_t)millis(); }, "
            "imu_budget_ms, imu_attempts);") in blk
    assert '#include "sensor_bringup_retry.h"' in read(COLLECTOR)


def test_one_try_reads_the_id_then_configures_the_whole_part():
    fn = bring_up_fn(code(read(COLLECTOR)))
    order = ["ism6hg256.ReadWhoAmI(&whoami) != TR_ISM6HG256_OK", "!ism6_whoami::supported(whoami)",
             "ism6hg256.begin()", "ism6hg256.Enable_X()", "ism6hg256.Enable_HG_X()", "ism6hg256.Enable_G()",
             "ism6hg256.Set_X_OutputDataRate(", "ism6hg256.Set_G_FullScale(ism6_gyro_fs_dps_)",
             "configureIsm6Fifo(ISM6HG256_UPDATE_RATE)", "if (status != TR_ISM6HG256_OK)"]
    at = [fn.index(x) for x in order]
    assert at == sorted(at), order
    # each failure returns false; a whole configuration returns true, last
    assert fn.count("return false;") == 3
    assert fn.rstrip("} ").endswith("return true;")


def test_a_missing_imu_leaves_no_imu():
    blk = imu_block(code(read(COLLECTOR)))
    k = blk.index("if (!imu_ok) {")
    fail = braced(blk, blk.index("{", k))
    for line in ("ism6_missing_ = true;", "use_ism6hg256 = false;", "ism6_rate_applied_ = false;"):
        assert line in fail, line
    # the interrupt and the DRDY flush only for a part brought up: inside the else branch's own braces
    e = k + len("if (!imu_ok) ") + len(fail)
    assert blk[e:].startswith(" else {"), blk[e:e + 20]
    ok = braced(blk, blk.index("{", e))
    for line in ("ism6hg256_instance = this;",
                 "gpio_isr_handler_add((gpio_num_t)(ISM6HG256_INT), &onISM6HG256Int1Trampoline, nullptr);",
                 "gpio_intr_enable((gpio_num_t)(ISM6HG256_INT));"):
        assert line in ok, line
        assert blk.count(line) == 1, line
    hdr = code(read(HEADER))
    assert "bool ism6hg256Missing() const { return ism6_missing_; }" in hdr
    assert "bool ism6_missing_ = false;" in hdr
    assert re.search(r"\bbool use_ism6hg256;", hdr), "not const: begin() clears it"


def test_the_poll_task_and_the_calibration_skip_a_part_not_brought_up():
    src = code(read(COLLECTOR))
    assert "if (self->use_ism6hg256 && self->ism6_fifo_)" in src
    assert "if (self->use_ism6hg256 && (int32_t)(time_us() - self->ism6_temp_next_us) >= 0)" in src
    i = src.index("bool SensorCollector::startCalibration(")
    assert "if (!use_ism6hg256)" in braced(src, src.index("{", i))
    # a live rate change is staged for the poll task only once begin() programmed the chip
    j = src.index("bool SensorCollector::setIsm6Rate(uint16_t rate_hz) {")
    body = braced(src, src.index("{", j))
    assert body.index("if (!ism6_rate_applied_) {") < body.index("ism6_rate_pending_ = rate_hz;")


def test_the_drivers_begin_clears_its_enable_flags():
    src = code(read(DRIVER))
    i = src.index("TR_ISM6HG256Status TR_ISM6HG256::begin() {")
    body = braced(src, src.index("{", i))
    clear = body.index("acc_is_enabled = 0; acc_hg_is_enabled = 0; gyro_is_enabled = 0;")
    assert clear < body.index("ism6hg256x_xl_data_rate_set(&reg_ctx, ISM6HG256X_ODR_OFF)")
    # Enable_X() still returns at once on its flag: begin() is what makes a retry turn the output on again
    assert "if (acc_is_enabled == 1U) return TR_ISM6HG256_OK;" in src


def test_a_flight_in_progress_gives_the_imu_its_short_try():
    assert "void imuQuickTryThisBoot() { imu_quick_try_ = true; }" in code(read(HEADER))
    main = code(read(MAIN))
    i = main.index("if (raw_boot_ask.valid) {")
    assert main.index("sensor_collector_hw.imuQuickTryThisBoot();", i) < main.index("}", i)
    assert main.count("imuQuickTryThisBoot()") == 1
    assert (main.index("sensor_collector_hw.imuQuickTryThisBoot();")
            < main.index("sensor_collector.begin(config::SENSOR_CORE);"))


def test_main_reports_a_missing_imu_as_degraded_sensors():
    raw = read(MAIN)
    src = code(raw)
    want = "if (config::USE_ISM6HG256 && sensor_collector_hw.ism6hg256Missing()) {"
    assert src.count(want) == 1
    i = src.index(want)
    assert "fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);" in src[i:src.index("}", i)]
    pos = raw.index("sensor_collector_hw.ism6hg256Missing()")
    stack = []
    for line in raw[:pos].splitlines():
        t = line.strip()
        if re.match(r"#\s*if", t):
            stack.append(t)
        elif re.match(r"#\s*endif", t):
            stack.pop()
    assert stack == [], stack


def test_the_imus_health_reads_bad_with_no_samples():
    # no change needed: the status starts BAD and only a sample makes it OK
    src = code(read(MAIN))
    i = src.index("SensorHealthState imu_st = SH_BAD;")
    assert src.index("if (have_ism6_si) {", i) < src.index("sh = shSet(sh, SH_IMU_SHIFT, imu_st);", i)
