"""make_trfw.py: one file holding a rocket's two firmware images.

docs/plans/rocket-firmware-bundle.md. The apps' readers are tested against the
files in tests_cpp/fixtures/app_behavior/rocket_package/; the last test here
checks those files still match what their generator writes.
"""
import json
import subprocess
import sys
import zipfile
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
TOOLS = REPO / "tinkerrocket-idf" / "tools"
FIXTURES = REPO / "tests_cpp" / "fixtures" / "app_behavior" / "rocket_package"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(FIXTURES))
import make_trfw  # noqa: E402
import make_fixtures  # noqa: E402


def _write(tmp_path, name, project, version, chip):
    p = tmp_path / name
    p.write_bytes(make_fixtures.esp_image(project, version, chip))
    return p


def _pair(tmp_path, oc="beef0001-v10+20261211-1000", fc="beef0001-v10+20261211-1001"):
    return [_write(tmp_path, "oc.bin", "out_computer", oc, 0x0009),
            _write(tmp_path, "fc.bin", "flight_computer", fc, 0x0012)]


def test_a_package_is_a_stored_zip_with_one_bundle(tmp_path):
    out = tmp_path / "x.trfw"
    m = make_trfw.write_package(_pair(tmp_path), out)
    assert m["bundles"] == [{"product": "tinker-mantis", "board": "v10",
                             "oc": "oc.bin", "fc": "fc.bin"}]
    assert m["tag"] == "local-beef0001"
    with zipfile.ZipFile(out) as z:
        infos = z.infolist()
        assert [i.filename for i in infos] == ["manifest.json", "oc.bin", "fc.bin"]
        assert all(i.compress_type == zipfile.ZIP_STORED for i in infos)
        assert all(not (i.flag_bits & 0x08) for i in infos), "no data descriptors"
        assert json.loads(z.read("manifest.json")) == m
        assert z.read("fc.bin") == (tmp_path / "fc.bin").read_bytes()


def test_the_same_images_make_the_same_file(tmp_path):
    a, b = tmp_path / "a.trfw", tmp_path / "b.trfw"
    make_trfw.write_package(_pair(tmp_path), a)
    make_trfw.write_package(_pair(tmp_path), b)
    assert a.read_bytes() == b.read_bytes()


@pytest.mark.parametrize("oc,fc,why", [
    ("beef0001-v10+1", "cafe0002-v10+1", "different commits"),
    ("beef0001-v10+1", "beef0001-v9+1", "flies the v10 flight computer image"),
    ("beef0001-v7+1", "beef0001-v7+1", "no rocket in bundles.json"),
])
def test_a_pair_that_is_not_one_is_refused(tmp_path, oc, fc, why):
    with pytest.raises((make_trfw.PackageError, make_trfw.image_info.BundleError), match=why):
        make_trfw.package_manifest(_pair(tmp_path, oc, fc))


def test_two_images_of_one_computer_are_refused(tmp_path):
    a = _write(tmp_path, "a.bin", "out_computer", "beef0001-v10+1", 0x0009)
    b = _write(tmp_path, "b.bin", "out_computer", "beef0001-v10+2", 0x0009)
    with pytest.raises(make_trfw.PackageError, match="one out_computer and one flight_computer"):
        make_trfw.package_manifest([a, b])


def test_cli_packs_a_folder(tmp_path):
    _pair(tmp_path)
    out = tmp_path / "rocket.trfw"
    r = subprocess.run([sys.executable, str(TOOLS / "make_trfw.py"), str(tmp_path),
                        "-o", str(out), "--tag", "bench-1"],
                       capture_output=True, text=True, check=True)
    assert "tinker-mantis v10" in r.stdout
    with zipfile.ZipFile(out) as z:
        assert json.loads(z.read("manifest.json"))["tag"] == "bench-1"


def test_cli_fails_on_a_bad_pair(tmp_path):
    _pair(tmp_path, "beef0001-v10+1", "cafe0002-v10+1")
    r = subprocess.run([sys.executable, str(TOOLS / "make_trfw.py"), str(tmp_path),
                        "-o", str(tmp_path / "x.trfw")], capture_output=True, text=True)
    assert r.returncode == 1
    assert "different commits" in r.stderr
    assert not (tmp_path / "x.trfw").exists()


def _contents(path: Path):
    """What a reader sees: entry names, methods and bytes; raw bytes for a
    file that is not a zip."""
    try:
        with zipfile.ZipFile(path) as z:
            return [(i.filename, i.compress_type, z.read(i)) for i in z.infolist()]
    except zipfile.BadZipFile:
        return path.read_bytes()


def test_the_app_fixtures_match_their_generator(tmp_path):
    make_fixtures.write_all(tmp_path)
    committed = sorted(p.name for p in FIXTURES.glob("*.trfw"))
    assert committed == sorted(p.name for p in tmp_path.glob("*.trfw"))
    for name in committed:
        assert _contents(FIXTURES / name) == _contents(tmp_path / name), name
    cases = json.loads((FIXTURES.parent / "rocket_package.json").read_text())["cases"]
    assert sorted(c["file"] for c in cases) == committed
