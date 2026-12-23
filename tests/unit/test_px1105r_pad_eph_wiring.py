"""A PX1105R's ephemerides reach the flight log's pad context: main.cpp's side of the hand-off.

The PX1105R sends navigation subframes, not RTCM3, so its flight logs held no ephemerides and a replay needed a
broadcast file. The GNSS task now hands each satellite's set on as the RTCM3 message of its system
(TR_RawGnssShadow/PadEphRelay.h, host-tested in tests_cpp/test_pad_eph_relay.cpp), and
tests/unit/test_px1105r_pad_eph_replay.py runs the whole chain to a replay with tools/raw_replay's mirror of this
hand-off. No host build compiles main.cpp, so these tests read it:
- the relay exists in the PX1105R builds alone;
- the GNSS task marks a satellite only for a set the stage took, and pumps once a pass, after the driver's sets,
  into the ring the filter's task already reads its ephemeris frames from;
- nothing else touches the relay but the console line's two counts;
- the replay harness's mirror makes the same two calls.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")
HARNESS = os.path.join(ROOT, "tools", "raw_replay", "raw_replay.cpp")
RELAY = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_RawGnssShadow", "PadEphRelay.h")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(text):
    """The source without comments (string literals kept whole), each whitespace run collapsed to one space.
    Preprocessor lines are kept, each on its own line."""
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
    lines = []
    for line in "".join(out).split("\n"):
        s = line.strip()
        lines.append("\n" + s + "\n" if s.startswith("#") else " " + s)
    return re.sub(r"[ \t]+", " ", "".join(lines))


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def block(src, start):
    """The braces' contents that follow src[start:]."""
    j = src.index("{", start)
    depth, k = 0, j
    while True:
        if src[k] == "{":
            depth += 1
        elif src[k] == "}":
            depth -= 1
            if depth == 0:
                return src[j + 1:k]
        k += 1


def guard(src, at):
    """The #if line that encloses src[at] most closely."""
    depth, lines = 0, src[:at].split("\n")
    for line in reversed(lines):
        s = line.strip()
        if s.startswith("#endif"):
            depth += 1
        elif s.startswith("#if"):
            if depth == 0:
                return s
            depth -= 1
    return ""


def test_the_relay_is_the_px1105r_builds_alone():
    src = code(read(MAIN))
    for text in ("#include <PadEphRelay.h>", "static gnss_raw::PadEphRelay raw_pad_eph;"):
        assert src.count(text) == 1, text
        assert guard(src, src.index(text)) == "#if TR_RAW_NAV_PX1105R", text


def test_the_gnss_task_marks_what_the_stage_took_and_pumps_each_pass():
    src = code(read(MAIN))
    task = block(src, src.index("static void rawGnssMeasTask(void*)"))
    at = task.index("while (sensor_collector.getGNSSEphemerisDecoded(e))")
    assert guard(task, at) == "#if TR_RAW_NAV_PX1105R"
    px = block(task, task.rindex("RAW_NAV_WHEN(RAW_IS_PX)", 0, at))
    assert flat(px) == ("gps_eph_t e; while (sensor_collector.getGNSSEphemerisDecoded(e)) { if (st.addEphemeris(e)) "
                        "raw_pad_eph.note(e.sys, e.prn); seen = true; } (void)raw_pad_eph.pump(st, "
                        "raw_shadow_link.eph);"), flat(px)


def test_nothing_else_touches_the_relay():
    src = code(read(MAIN))
    uses = re.findall(r"raw_pad_eph\.(\w+)\(", src)
    assert sorted(uses) == ["note", "pump", "refused", "sent"], uses
    # the two counts are the filter task's console line's, each an atomic read (PadEphRelay.h)
    shadow = block(src, src.index("static void rawShadowTask(void*)"))
    assert "raw_pad_eph.sent()" in shadow and "raw_pad_eph.refused()" in shadow
    relay = code(read(RELAY))
    assert "std::atomic<uint32_t> sent_{0};" in relay and "std::atomic<uint32_t> refused_{0};" in relay


def test_the_filters_task_reads_the_ring_the_relay_fills():
    src = code(read(MAIN))
    shadow = block(src, src.index("static void rawShadowTask(void*)"))
    assert "while (raw_shadow_link.eph.pop(ef)) sh.onEphemeris(ef.data, ef.len);" in flat(shadow)
    # in every image with the filter and on every pass, not under one receiver's switch or in a block of its own
    at = shadow.index("raw_shadow_link.eph.pop(")
    assert guard(shadow, at) == ""
    assert shadow[:at].count("{") - shadow[:at].count("}") == 1      # the task's loop alone
    assert flat(shadow[:at]).endswith("gnss_raw::ShadowEphFrame ef; while (")
    # one reader: the ring is single-producer, single-consumer (ShadowLink.h)
    assert src.count("raw_shadow_link.eph.pop(") == 1


def test_the_replay_harness_mirrors_the_hand_off():
    src = code(read(HARNESS))
    assert src.count("gnss_raw::PadEphRelay pad_eph;") == 1
    at = src.index("pad_eph.note(e.sys, e.prn);")
    assert guard(src, at) == "#if RAW_REPLAY_PADEPH"
    # marked only for a set the stage took...
    before = flat(src[src.rindex("else if (stage.addEphemeris(e))", 0, at):at])
    assert before == "else if (stage.addEphemeris(e)) { eph_nav++; #if RAW_REPLAY_PADEPH", before
    # ... and each due satellite's frame on to the filter, as its task takes the ring's
    assert "while (pad_eph.take(stage, ef)) sh.onEphemeris(ef.data, ef.len);" in flat(src)
    assert sorted(set(re.findall(r"\bpad_eph\.(\w+)\(", src))) == ["note", "refused", "sent", "take"]
