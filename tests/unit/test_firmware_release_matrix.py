"""The firmware release matrices against the build matrix.

firmware-release.yml (fw-v*, what the apps offer) and firmware-release-legacy.yml
(fw-legacy-v*, flashed by hand) each repeat rows of firmware-build.yml, with an
image count typed beside them. A release runs only when a tag is pushed, so a row
that drifted, or a count left behind, shows up at the moment it must not.

Read as text, like the other workflow tests here: the unit-test job installs no
YAML parser.
"""
import re
from pathlib import Path

WORKFLOWS = Path(__file__).resolve().parents[2] / ".github" / "workflows"
BASE_CMAKE = (Path(__file__).resolve().parents[2] / "tinkerrocket-idf" / "projects"
              / "base_station" / "CMakeLists.txt")

# Built on every push but not released, and why.
HELD_BACK = {
    ("flight_computer", "-DTR_BOARD_V10=1"),                       # no V10 through bring-up (#1593)
    ("out_computer", "-DTR_BOARD_V10=1"),
    ("out_computer", "-DTR_BOARD_V10=1 -DTR_MANTIS_V11=1"),        # V11 in work
    ("flight_computer", "-DTR_BOARD_M2=1"),                        # no Beetle V3 through bring-up
    ("out_computer", "-DTR_BOARD_M2=1"),
    ("flight_computer", "-DTR_BOARD_V9=1 -DTR_GNSS_MOSAIC=1"),     # a special build of a released board
}
LEGACY_BY_HAND = {
    ("flight_computer", "-DTR_BOARD_V5=1"),
    ("out_computer", "-DTR_BOARD_V5=1"),
    ("flight_computer", "-DTR_BOARD_V8=1 -DTR_GNSS_AUTO=1"),
    ("flight_computer", "-DTR_BOARD_V8=1 -DTR_GNSS_MOSAIC=1"),
}


def text(name: str) -> str:
    return (WORKFLOWS / name).read_text()


def rows(name: str) -> list[dict]:
    """The matrix's rows, as {key: value}, comments left out."""
    out: list[dict] = []
    for ln in text(name).splitlines():
        m = re.match(r"          (- |  )(line|asset|project|path|board|flags): (.+)$", ln)
        if not m:
            continue
        if m.group(1) == "- ":
            out.append({})
        out[-1][m.group(2)] = m.group(3).strip()
    return out


def build_of(row: dict) -> tuple[str, str]:
    """Which image a row builds: the project and its -D flags, without the build dir."""
    return row["project"], re.sub(r"-B \S+\s*", "", row.get("flags", "")).strip()


def group(legacy: bool) -> set[tuple[str, str]]:
    return {build_of(r) for r in rows("firmware-build.yml")
            if r["line"] != "bench" and (r["line"] == "legacy") == legacy}


def test_the_product_release_is_the_product_line_less_the_boards_held_back():
    assert HELD_BACK <= group(legacy=False)
    assert {build_of(r) for r in rows("firmware-release.yml")} == group(legacy=False) - HELD_BACK


def test_the_legacy_release_is_the_legacy_group_less_the_builds_made_by_hand():
    assert LEGACY_BY_HAND <= group(legacy=True)
    assert ({build_of(r) for r in rows("firmware-release-legacy.yml")}
            == group(legacy=True) - LEGACY_BY_HAND)


def test_each_release_expects_and_names_every_image_it_builds():
    for name in ("firmware-release.yml", "firmware-release-legacy.yml"):
        src, assets = text(name), [r["asset"] for r in rows(name)]
        assert len(set(assets)) == len(assets), name
        assert re.findall(r'"\$COUNT" -ne (\d+)', src) == [str(len(assets))], name
        assert f"expected {len(assets)} — refusing" in src, name
        named = re.findall(r"`([\w-]+)\.bin`", src[src.index("--notes"):])
        assert sorted(named) == sorted(assets), f"{name}: the release notes table"


def test_each_base_station_image_is_released_once_under_its_own_board():
    """The Tinker-Base V1 is board 4 and V2 board 5; the full base station, board
    3, is a legacy one. The board in the asset name is the one stamped into the
    image, which is what the apps and the board itself go by."""
    def base(name: str) -> dict[str, str]:
        return {r["asset"]: r["flags"] for r in rows(name) if r["project"] == "base_station"}

    assert base("firmware-release.yml") == {
        "tinker-base-base_station-V4": "-B build_v4 -DTR_BS_BOARD=4",
        "tinker-base-base_station-V5": "-B build_v5 -DTR_BS_BOARD=5",
    }
    assert base("firmware-release-legacy.yml") == {
        "legacy-base_station-V2": "-B build_v2",
        "legacy-base_station-V3": "-B build_v3 -DTR_BS_BOARD=3",
    }
    cmake = BASE_CMAKE.read_text()
    assert 'set(TR_BOARD_SUFFIX "-v${TR_BS_BOARD}")' in cmake
    assert 'set(TR_BOARD_SUFFIX "-v2")' in cmake     # V2 is the build with no flag
