"""tools/check_internal_ram.py, and that CI runs it on the Tinker-Beetle V3's flight computer: its one navigation
filter starts only if the image leaves it enough internal RAM."""
import importlib.util
import json
import os
import re

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
WORKFLOW = os.path.join(ROOT, ".github", "workflows", "firmware-build.yml")

spec = importlib.util.spec_from_file_location("check_internal_ram", os.path.join(ROOT, "tools", "check_internal_ram.py"))
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


def report(tmp_path, free, name="DIRAM"):
    p = tmp_path / "size.json"
    p.write_text(json.dumps({"version": "1.2", "layout": [
        {"name": "Flash Code", "total": 0, "used": 658044, "free": 0, "parts": {}},
        {"name": name, "total": 341760, "used": 341760 - free, "free": free, "parts": {}}]}))
    return str(p)


@pytest.mark.parametrize("free,rc", [(143163, 0), (136000, 0), (135999, 1), (116779, 1)])
def test_an_image_under_the_floor_fails(tmp_path, capsys, free, rc):
    assert tool.main([report(tmp_path, free), "--min-free", "136000"]) == rc
    out = capsys.readouterr()
    assert f"{free:,} B left" in out.out
    assert ("short" in out.err) == (rc == 1)


def test_a_report_without_the_region_is_an_error_not_a_pass(tmp_path):
    with pytest.raises(KeyError):
        tool.main([report(tmp_path, 200000, name="HP SRAM"), "--min-free", "136000"])


def test_ci_checks_the_beetle_v2s_flight_computer():
    with open(WORKFLOW) as fh:
        wf = fh.read()
    row = wf[wf.index("project: flight_computer\n            board: M2"):]
    row = row[:row.index("- line:")]
    assert re.search(r"^\s*min_internal_free: \d+$", row, re.M)
    step = wf[wf.index("    steps:"):]
    assert "if: ${{ matrix.min_internal_free }}" in step
    assert "check_internal_ram.py" in step and "--min-free ${{ matrix.min_internal_free }}" in step
