"""#1728: a live IMU rate change publishes what the FIFO holds before it reprograms the chip.

pollIMUdata applies a staged rate change (setIsm6Rate) at the top of its pass. On a board that reads the IMU through
its FIFO (ISM6_FIFO_CAPTURE: V9, V10, Beetle) the change ends in configureIsm6Fifo() -> TR_ISM6HG256::ConfigureFifo(),
which starts in bypass mode and so empties the FIFO. The FIFO was only read after that, so every sample since the
last drain was lost: up to ~2 ms at 3,840 Hz, at the deployment step to 960 Hz. The pass now drains the FIFO first,
with the main path's loop. The collector is not host-built (ESP-IDF), so these tests read its source and the
driver's.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
COLLECTOR = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
DRIVER = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_ISM6HG256", "TR_ISM6HG256.cpp")

DRAIN = "for (int pass = 0; pass < 4 && self->drainIsm6Fifo(); ++pass) {}"


def read(path):
    with open(path) as fh:
        return fh.read()


def code(text):
    """The source without // comments, all whitespace collapsed to one space."""
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    return re.sub(r"\s+", " ", text)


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


def poll_fn():
    src = code(read(COLLECTOR))
    i = src.index("void SensorCollector::pollIMUdata(void* parameter)")
    return braced(src, src.index("{", i))


def rate_block():
    fn = poll_fn()
    i = fn.index("if (self->ism6_rate_pending_ != 0)")
    return braced(fn, fn.index("{", i))


def test_the_rate_change_drains_the_fifo_before_any_rate_write():
    block = rate_block()
    drain = block.index(DRAIN)
    for write in ("self->ism6hg256.Set_X_OutputDataRate(", "self->ism6hg256.Set_HG_X_OutputDataRate(",
                  "self->ism6hg256.Set_G_OutputDataRate(", "self->configureIsm6Fifo(new_rate)"):
        assert drain < block.index(write), write


def test_the_drain_runs_only_on_a_fifo_board_with_its_imu_up():
    block = rate_block()
    guard = "if (self->use_ism6hg256 && self->ism6_fifo_) { " + DRAIN + " }"
    assert guard in block


def test_the_main_path_still_drains_after_the_rate_change():
    fn = poll_fn()
    rate = fn.index("if (self->ism6_rate_pending_ != 0)")
    main_drain = fn.index("if (self->use_ism6hg256 && self->ism6_fifo_) { const uint32_t ism6_t0 = time_us(); " + DRAIN)
    assert rate < main_drain


def test_reprogramming_still_empties_the_fifo():
    # The reason for the drain: if ConfigureFifo ever stops starting in bypass, revisit #1728.
    drv = code(read(DRIVER))
    i = drv.index("TR_ISM6HG256Status TR_ISM6HG256::ConfigureFifo(float rate_hz, uint8_t watermark_words)")
    body = braced(drv, drv.index("{", i))
    first_mode = re.search(r"ism6hg256x_fifo_mode_set\(&reg_ctx, (\w+)\)", body)
    assert first_mode.group(1) == "ISM6HG256X_BYPASS_MODE"
    src = code(read(COLLECTOR))
    j = src.index("TR_ISM6HG256Status SensorCollector::configureIsm6Fifo(uint16_t rate_hz)")
    cfg = braced(src, src.index("{", j))
    assert "ism6_fifo_dec_.reset();" in cfg
