"""A LiFePO4 pack in the log readers and the flight report (BatteryType.h, #2157).

The out computer logs a LiFePO4 pack with no percentage: the raw charge is -1, or -2 on a board that does not
start on such a pack. Read as a percentage that is "-25 %", and its resting 6.6 V is critical by a LiPo's limits.
"""
import math
import re
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import plot_flight_data_mini as pfd  # noqa: E402
from flight_report.modules import health  # noqa: E402

HEADER = REPO_ROOT / "tinkerrocket-idf" / "components" / "TR_RocketComputerTypes" / "BatteryType.h"


def _power(volts, raw):
    return {"POWER": [{"time_us": 1000 * k, "voltage": v, "current": -100.0, "soc": pfd.decode_soc(raw),
                       "lifepo4": pfd.is_lifepo4(raw), "cam_a": None, "servo_a": None}
                      for k, v in enumerate(volts)]}


@pytest.mark.parametrize("raw", [-1, -2])
def test_a_lifepo4_pack_has_no_percentage(raw):
    assert pfd.is_lifepo4(raw)
    assert math.isnan(pfd.decode_soc(raw))


def test_every_percentage_reads_as_before():
    for raw in (0, 5461, 15000, 32767):
        assert not pfd.is_lifepo4(raw)
        assert pfd.decode_soc(raw) == raw * 150.0 / 32767.0 - 25.0


@pytest.mark.parametrize("volts, status", [
    ([6.7, 6.6, 6.6], health.OK),
    ([6.6, 6.3, 6.5], health.CHECK),      # under the app's own line
    ([6.6, 5.6, 6.5], health.PROBLEM),    # where a V4's pack switch can open
])
def test_a_lifepo4_pack_is_judged_by_its_own_limits(volts, status):
    v = health._battery(_power(volts, -1))
    assert v["status"] == status, v
    assert "LiFePO4" in v["detail"] and "%" not in v["detail"], v


def test_a_lipo_is_judged_as_before():
    raw = round((60 + 25) * 32767 / 150)
    assert health._battery(_power([8.0, 7.8], raw))["status"] == health.OK
    assert "60% charge remaining" in health._battery(_power([8.0, 7.8], raw))["detail"]
    assert health._battery(_power([8.0, 6.9], raw))["status"] == health.CHECK
    assert health._battery(_power([8.0, 6.5], raw))["status"] == health.PROBLEM


def test_the_low_line_is_the_firmwares():
    m = re.search(r"kLfpMinV\s*=\s*([0-9.]+)f", HEADER.read_text())
    assert float(m.group(1)) == health.LIFEPO4_LOW_V
