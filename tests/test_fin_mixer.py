"""Offline reconstruction of post-mix fin commands."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

from flight_report import fin_mixer


def _cfg(max_fin=15.0, reverse=0, roll_reverse=0):
    return {
        "flight_stabilization": {"max_fin_deg": max_fin},
        "fin": {
            "azimuth_deg": [0.0, 90.0, 180.0, 270.0],
            "reverse_mask": reverse,
            "roll_reverse_mask": roll_reverse,
        },
    }


def test_default_layout_matches_the_firmware_axes():
    # 0/90/180/270: the side fins carry pitch, the top/bottom fins yaw.
    raw, clamped = fin_mixer.mix(10.0, 5.0, 0.0, 15.0,
                                 [0.0, 90.0, 180.0, 270.0], 0, 0)
    assert clamped[:, 0] == pytest.approx([-5.0, 10.0, 5.0, -10.0])
    assert raw[:, 0] == pytest.approx([-5.0, 10.0, 5.0, -10.0])


def test_roll_adds_common_mode_and_clamps_each_fin():
    raw, clamped = fin_mixer.mix(10.0, 5.0, 20.0, 15.0,
                                 [0.0, 90.0, 180.0, 270.0], 0, 0)
    assert raw[:, 0] == pytest.approx([15.0, 30.0, 25.0, 10.0])
    assert clamped[:, 0] == pytest.approx([15.0, 15.0, 15.0, 10.0])
    assert (np.abs(raw[:, 0]) > 15.0).tolist() == [False, True, True, False]


def test_reverse_masks_flip_independent_channels():
    raw, _ = fin_mixer.mix(10.0, 5.0, 2.0, 20.0,
                           [0.0, 90.0, 180.0, 270.0],
                           reverse_mask=0b0001, roll_reverse_mask=0b0010)
    # Fin 0: tilt reverse flips yaw; roll is not reversed.
    # Fin 1: tilt not reversed, roll reversed.
    # Fin 2: tilt not reversed, roll not reversed.
    # Fin 3: tilt not reversed, roll not reversed.
    assert raw[:, 0] == pytest.approx([5.0 + 2.0, 10.0 - 2.0, 5.0 + 2.0, -10.0 + 2.0])


def test_reconstruct_interpolates_roll_and_marks_saturation():
    frames = [
        {"time_us": 1_000_000, "pitch_fin_cmd": 10.0, "yaw_fin_cmd": 5.0, "active": True},
        {"time_us": 1_002_000, "pitch_fin_cmd": 10.0, "yaw_fin_cmd": 5.0, "active": True},
    ]
    ns = [
        {"time_us": 999_000, "roll_cmd": 0.0},
        {"time_us": 1_001_000, "roll_cmd": 10.0},
        {"time_us": 1_003_000, "roll_cmd": 20.0},
    ]
    r = fin_mixer.reconstruct_from_frames(_cfg(), frames, ns)
    assert r is not None
    assert r["roll"].tolist() == pytest.approx([5.0, 15.0])
    assert r["clamped_deg"].shape == (4, 2)
    assert r["any_saturated"].tolist() == [False, True]
    assert r["clamped_deg"][1, 1] == 15.0
    assert r["max_fin_deg"] == 15.0


def test_reconstruct_is_absent_without_layout_or_roll():
    assert fin_mixer.reconstruct_from_frames(_cfg(), [], []) is None
    old = [{"time_us": 1_000_000, "pitch_fin_cmd": None, "yaw_fin_cmd": None}]
    assert fin_mixer.reconstruct_from_frames(_cfg(), old, [{"time_us": 0, "roll_cmd": 0.0}]) is None
