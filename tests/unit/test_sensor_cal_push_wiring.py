"""#2157: the FC's wiring of a phone's saved calibrations: gyro and high-g (BLE 62), and mag (BLE 55).

The apps push the copy they have saved at every connect. sensor_cal::takesSavedCopy (host-tested in
tests_cpp/test_sensor_cal_session.cpp) says that the board takes it only where it has none of its own. main.cpp has to
ask that of what is in NVS, for the gyro and the high-g apart, change nothing it refuses, and tell the running filters
of gyro offsets it takes. The mag cal's push asks the same. main.cpp is not host-built, so these tests read the source.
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


def block_after(src, head):
    """The balanced {...} block that follows head."""
    i = src.index(head) + len(head)
    j = src.index("{", i)
    depth, k = 0, j
    while True:
        c = src[k]
        depth += (c == "{") - (c == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def handler():
    return block_after(code(), "else if (out_pending_command == SENSOR_CAL_APPLY_PENDING)")


def mag_handler():
    return block_after(code(), "else if (out_pending_command == MAG_CAL_APPLY_PENDING)")


def test_each_part_is_asked_of_what_is_stored():
    h = handler()
    ask = ('prefs.begin("cal", false); '
           'const bool take_gyro = sensor_cal::takesSavedCopy(prefs.isKey("gx")); '
           'const bool take_hg = sensor_cal::takesSavedCopy(prefs.isKey("hgbx"));')
    assert ask in h
    assert h.index(ask) < h.index("prefs.put"), "asked before anything is written"


def test_a_part_that_is_refused_changes_nothing():
    h = handler()
    gyro = block_after(h, "if (take_gyro)")
    hg = block_after(h, "if (take_hg)")
    rest = h.replace(gyro, "").replace(hg, "")
    for write in ("gyro_cal_x =", "gyro_cal_y =", "gyro_cal_z =", "setHighGBias(", "hg_bias_x_cmss =", "prefs.put"):
        assert write not in rest, write
    assert [k for k in ("gx", "gy", "gz") if f'prefs.putShort("{k}"' not in gyro] == []
    assert [k for k in ("hgbx", "hgby", "hgbz") if f'prefs.putFloat("{k}"' not in hg] == []


def test_the_filters_are_told_of_the_change_in_the_offsets():
    gyro = block_after(handler(), "if (take_gyro)")
    for axis in "xyz":
        moved = f"(int16_t)(ap.gyro_{axis} - sensor_collector_hw.gyro_cal_{axis})"
        assert moved in gyro
        assert gyro.index(moved) < gyro.index(f"sensor_collector_hw.gyro_cal_{axis} = ap.gyro_{axis};"), "the old offset"
    assert "if (!sensor_collector.isSimActive()) gyroOffsetHandOff(moved);" in gyro


def test_the_phone_hears_what_the_board_uses():
    h = handler()
    assert h.index("prefs.end();") < h.index("publishSensorCalFromNVS();")


def test_nothing_else_moves_the_gyro_offsets_without_telling_the_filters():
    src = code()
    writes = re.findall(r"sensor_collector_hw\.gyro_cal_x = ([\w.]+);", src)
    assert sorted(writes) == ["ap.gyro_x", "pending_gyro_cal_x"], writes   # the push; the boot, before the filters
    assert src.count("gyroOffsetHandOff(") == 3, "its definition, the pad calibration and the push"


def test_the_mag_cals_push_is_asked_of_what_is_stored():
    h = mag_handler()
    ask = ('prefs.begin("mag_cal", true); '
           'const bool take = sensor_cal::takesSavedCopy(magCalStored(prefs)); '
           'prefs.end(); if (take) {')
    assert ask in h


def test_a_mag_cal_that_is_refused_changes_nothing():
    h = mag_handler()
    taken = block_after(h, "if (take)")
    rest = h.replace(taken, "")
    for write in ("programMagOffset(", "magCalSaveNvs(", "prefs.put", "pending_mag_"):
        assert write not in rest, write
    assert "programMagOffset(ap.cx, ap.cy, ap.cz)" in taken
    assert "magCalSaveNvs(ap.cx, ap.cy, ap.cz, ap.R_uT, ap.res_uT);" in taken


def test_the_phone_hears_the_mag_cal_the_board_uses():
    h = mag_handler()
    taken = block_after(h, "if (take)")
    assert "publishMagCalStatusFromNVS();" not in taken, "a refusal is answered too"
    assert h.index("publishMagCalStatusFromNVS();") > h.index(taken) + len(taken) - 1


def test_a_stored_mag_cal_means_the_same_to_the_push_the_report_and_the_boot():
    src = code()
    stored = block_after(src, "static bool magCalStored(Preferences& p)")
    assert stored == ('{ return p.isKey("ver") && p.getUChar("ver", 0) == MAG_CAL_NVS_SCHEMA_VERSION '
                      '&& p.getBool("done", false); }')
    assert "if (magCalStored(p))" in block_after(src, "static void publishMagCalStatusFromNVS()")
    assert 'if (schema == MAG_CAL_NVS_SCHEMA_VERSION && prefs.getBool("done", false))' in src, "the boot's"
