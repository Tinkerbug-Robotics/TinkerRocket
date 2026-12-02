"""#1722: every reader of the GNSS board's epoch records carries the GPS week across its turn.

sdr_rtcm::WeekCarry is host-tested in tests_cpp/test_sdr_raw_feed.cpp (a week turn with the board's week stale for
6 s keeps the line and every epoch). The driver is not host-built and raw_replay is a tool, so this reads them: each
decodes a 4001 epoch record and carries its week before anything uses it, and the assembler does the same.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
SDR = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_GNSSReceiverSdr_Serial")
DRIVER = os.path.join(SDR, "TR_GNSSReceiverSdr_Serial.cpp")
ASSEMBLER = os.path.join(SDR, "SdrRawEpoch.h")
REPLAY = os.path.join(ROOT, "tools", "raw_replay", "raw_replay.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    return re.sub(r"\s+", " ", text)


def test_the_driver_carries_the_week_before_its_line_and_its_fix():
    src = code(DRIVER)
    at = src.index("if (sdr_rtcm::decodeTrEpoch(frame, len, e)) {")
    body = src[at:at + 400]
    assert body.index("e.week = week_carry_.apply(e.week, e.tow_ms);") < body.index("noteLink(frame, len, e, end_us);")
    head = "else if (sdr_rtcm::decodeTrFix(frame, len, f)) {"
    fix = src[src.index(head) + len(head):]
    assert fix.strip().startswith("f.week = week_carry_.carried(f.week, f.tow_ms);")


def test_the_assembler_carries_it_on_every_record():
    src = code(ASSEMBLER)
    at = src.index("if (number != kTrMessage || !decodeTrEpoch(frame, len, rec)) return false;")
    assert src[at:].split(";", 2)[1].strip() == "rec.week = week_carry_.apply(rec.week, rec.tow_ms)"


def test_the_replay_tool_carries_it_as_the_driver_does():
    src = code(REPLAY)
    at = src.index("if (sdr_rtcm::decodeTrEpoch(f, n, rec)) {")
    body = src[at:at + 1200]
    assert body.index("rec.week = sdr_week_carry.apply(rec.week, rec.tow_ms);") < body.index(
        "sdr_rtcm::lineSampleOf(f, n, rec, latch_s)")
    assert src.count("sdr_rtcm::decodeTrEpoch(") == 1
