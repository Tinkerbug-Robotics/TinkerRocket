"""Read an OpenRocket design (.ork) into the outline the flight replay draws.

An .ork is a zip holding rocket.ork (XML); older files are gzipped XML or
plain XML. Only the outside of the airframe matters here: the nose cone, body
tubes and transitions laid end to end, the fin sets, launch lugs and rail
buttons, the colours they were given, the motor mount (for the nozzle) and the
parachutes (for canopy sizes). Internal parts are skipped.

    model = read_ork("Monarch.ork")      # -> dict, see `read_ork`

    python -m flight_report.openrocket Monarch.ork   # what it read

Positions are metres from the nose tip, aft positive; radii in metres; angles
in degrees. Shapes follow OpenRocket's own Transition.Shape formulas.
"""

from __future__ import annotations

import gzip
import io
import math
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from typing import Any, Optional, Union

PROFILE_STEPS = 28        # points along a nose cone or transition
ELLIPSE_STEPS = 24        # points along an elliptical fin's edge


def _xml_bytes(data: bytes) -> bytes:
    if data[:2] == b"PK":
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            names = [n for n in z.namelist() if n.lower().endswith(".ork")] or z.namelist()
            return z.read(names[0])
    if data[:2] == b"\x1f\x8b":
        return gzip.decompress(data)
    return data


def _num(el: Optional[ET.Element], default: Optional[float] = None) -> Optional[float]:
    """A number, or the value after "auto" ("auto 0.0335"), or `default`."""
    if el is None or el.text is None:
        return default
    parts = el.text.strip().split()
    for p in reversed(parts):
        try:
            return float(p)
        except ValueError:
            continue
    return default


def _is_auto(el: Optional[ET.Element]) -> bool:
    return el is not None and (el.text or "").strip().lower().startswith("auto")


def _color(el: ET.Element) -> Optional[list[float]]:
    """Paint colour as [r, g, b] in 0..1, from <appearance><paint> (OR 15+) or <color>."""
    for path in ("appearance/paint", "color"):
        c = el.find(path)
        if c is not None and c.get("red") is not None:
            try:
                return [round(int(c.get(k)) / 255, 4) for k in ("red", "green", "blue")]
            except (TypeError, ValueError):
                return None
    return None


def _shine(el: ET.Element) -> Optional[float]:
    s = el.find("appearance/shine")
    return _num(s)


# -- shapes, after OpenRocket's Transition.Shape ------------------------------

def _shape_radius(shape: str, x: float, length: float, radius: float, param: float) -> float:
    """Radius at distance x from the narrow end of a shape `length` long that
    grows to `radius`."""
    if length <= 0 or radius <= 0:
        return 0.0
    x = min(max(x, 0.0), length)
    if shape == "conical":
        return radius * x / length
    if shape == "ogive":
        if param < 0.001:
            return radius * x / length
        R = math.sqrt((length ** 2 + radius ** 2) * (((2 - param) * length) ** 2 + (param * radius) ** 2)
                      / (4 * (param * radius) ** 2))
        L = length / param
        y0 = math.sqrt(max(0.0, R * R - L * L))
        return max(0.0, math.sqrt(max(0.0, R * R - (L - x) ** 2)) - y0)
    if shape == "ellipsoid":
        xs = x * radius / length
        return math.sqrt(max(0.0, 2 * radius * xs - xs * xs))
    if shape == "power":
        return radius * (x / length) ** max(param, 1e-3)
    if shape == "parabolic":
        k = x / length
        return radius * ((2 * k - param * k * k) / (2 - param)) if param != 2 else radius * k * k
    if shape == "haack":
        theta = math.acos(1 - 2 * x / length)
        v = theta - math.sin(2 * theta) / 2 + param * math.sin(theta) ** 3
        return radius * math.sqrt(max(0.0, v / math.pi))
    return radius * x / length


def _transition_points(shape: str, param: float, length: float, r_fore: float, r_aft: float,
                       x0: float) -> list[list[float]]:
    pts = []
    for i in range(PROFILE_STEPS + 1):
        x = length * i / PROFILE_STEPS
        if r_aft >= r_fore:
            r = r_fore + _shape_radius(shape, x, length, r_aft - r_fore, param)
        else:
            r = r_aft + _shape_radius(shape, length - x, length, r_fore - r_aft, param)
        pts.append([round(x0 + x, 5), round(r, 5)])
    return pts


# -- placement -----------------------------------------------------------------

def _axial(el: ET.Element, own_len: float, parent_x0: float, parent_len: float) -> float:
    """Where a part's front sits, from the nose tip, given its parent's span."""
    ao = el.find("axialoffset")
    method = ao.get("method") if ao is not None else None
    val = _num(ao)
    if method is None:
        pos = el.find("position")
        method = pos.get("type") if pos is not None else "top"
        val = _num(pos)
    val = val or 0.0
    method = (method or "top").lower()
    if method == "middle":
        return parent_x0 + (parent_len - own_len) / 2 + val
    if method == "bottom":
        return parent_x0 + parent_len - own_len + val
    if method == "absolute":
        return val
    return parent_x0 + val          # top, after


def _angle(el: ET.Element) -> float:
    a = el.find("angleoffset")
    if a is not None:
        return _num(a, 0.0) or 0.0
    r = el.find("rotation")
    return _num(r, 0.0) or 0.0


def _fin_points(el: ET.Element) -> Optional[list[list[float]]]:
    tag = el.tag
    if tag == "trapezoidfinset":
        root = _num(el.find("rootchord"), 0.0)
        tip = _num(el.find("tipchord"), 0.0)
        sweep = _num(el.find("sweeplength"), 0.0)
        h = _num(el.find("height"), 0.0)
        return [[0.0, 0.0], [sweep, h], [sweep + tip, h], [root, 0.0]]
    if tag == "ellipticalfinset":
        root = _num(el.find("rootchord"), 0.0)
        h = _num(el.find("height"), 0.0)
        pts = []
        for i in range(ELLIPSE_STEPS + 1):
            a = math.pi * i / ELLIPSE_STEPS
            pts.append([root / 2 * (1 - math.cos(a)), h * math.sin(a)])
        return pts
    if tag == "freeformfinset":
        pts = [[float(p.get("x")), float(p.get("y"))] for p in el.findall("finpoints/point")]
        return pts or None
    return None


# -- the reader ----------------------------------------------------------------

def read_ork(src: Union[str, Path, bytes], name: Optional[str] = None) -> dict[str, Any]:
    """The outline of the rocket in an .ork file.

    Returns {"source": "openrocket", "file", "name", "designer", "length",
    "diameter", "profile": [{"part", "name", "points": [[x, r], ...],
    "color", "shine"}], "fins": [{"name", "count", "points", "x", "radius",
    "thickness", "angle", "cant", "color"}], "lugs": [{"kind", "x", "length",
    "radius", "angle"}], "motor": {"radius", "aftX", "designations"} | None,
    "parachutes": [{"name", "diameter"}], "warnings": [...]}.
    Raises ValueError for a file that holds no rocket.
    """
    if isinstance(src, (str, Path)):
        data = Path(src).read_bytes()
        name = name or Path(src).name
    else:
        data = src
    root = ET.fromstring(_xml_bytes(data))
    rocket = root.find("rocket")
    if rocket is None:
        raise ValueError("no <rocket> in this file; is it an OpenRocket design?")

    warnings: list[str] = []
    profile: list[dict[str, Any]] = []
    fins: list[dict[str, Any]] = []
    lugs: list[dict[str, Any]] = []
    parachutes: list[dict[str, Any]] = []
    motor: Optional[dict[str, Any]] = None
    pending_auto: list[tuple[dict, str]] = []   # (profile part, which end) to resolve

    x_cursor = 0.0
    stages = rocket.findall("subcomponents/stage")
    if not stages:
        raise ValueError("the design has no stages")
    if len(stages) > 1:
        warnings.append(f"{len(stages)} stages, drawn stacked as one airframe")

    def visit_children(parent: ET.Element, px0: float, plen: float, pradius: float) -> None:
        nonlocal motor
        for c in parent.findall("subcomponents/*"):
            tag = c.tag
            cname = (c.findtext("name") or tag).strip()
            if tag in ("trapezoidfinset", "ellipticalfinset", "freeformfinset"):
                pts = _fin_points(c)
                if not pts:
                    warnings.append(f"{cname}: fin shape not read")
                    continue
                chord = max(p[0] for p in pts) - min(p[0] for p in pts)
                count = int(_num(c.find("fincount"), _num(c.find("instancecount"), 3)) or 3)
                fins.append({
                    "name": cname, "count": count,
                    "points": [[round(x, 5), round(y, 5)] for x, y in pts],
                    "x": round(_axial(c, chord, px0, plen), 5),
                    "radius": round(pradius, 5),
                    "thickness": _num(c.find("thickness"), 0.003),
                    "angle": _angle(c), "cant": _num(c.find("cant"), 0.0),
                    "color": _color(c), "shine": _shine(c),
                })
            elif tag == "tubefinset":
                warnings.append(f"{cname}: tube fins are not drawn")
            elif tag == "launchlug":
                length = _num(c.find("length"), 0.05)
                lugs.append({"kind": "lug", "x": round(_axial(c, length, px0, plen), 5),
                             "length": length, "radius": _num(c.find("radius"), 0.003),
                             "angle": _num(c.find("radialdirection"), _angle(c)) or 0.0,
                             "bodyRadius": pradius})
            elif tag == "railbutton":
                h = _num(c.find("height"), 0.01)
                od = _num(c.find("outerdiameter"), 0.01)
                n = int(_num(c.find("instancecount"), 1) or 1)
                sep = _num(c.find("instanceseparation"), 0.0) or 0.0
                x = _axial(c, od, px0, plen)
                for k in range(n):
                    lugs.append({"kind": "button", "x": round(x + k * sep, 5), "length": od,
                                 "radius": od / 2, "height": h, "angle": _angle(c),
                                 "bodyRadius": pradius})
            elif tag == "innertube" and c.find("motormount") is not None:
                length = _num(c.find("length"), 0.0) or 0.0
                overhang = _num(c.find("motormount/overhang"), 0.0) or 0.0
                x = _axial(c, length, px0, plen)
                designations = sorted({(m.findtext("designation") or "").strip()
                                       for m in c.findall("motormount/motor")} - {""})
                cand = {"radius": _num(c.find("outerradius"), None),
                        "aftX": round(x + length + overhang, 5), "designations": designations}
                if motor is None or cand["aftX"] > motor["aftX"]:
                    motor = cand
                visit_children(c, x, length, pradius)
            elif tag == "parachute":
                d = _num(c.find("diameter"))
                if d:
                    parachutes.append({"name": cname, "diameter": round(d, 4)})
            elif tag == "streamer":
                parachutes.append({"name": cname, "diameter": None, "streamer": True})
            elif tag in ("podset", "parallelstage", "boosterset"):
                warnings.append(f"{cname}: pods and side boosters are not drawn")
            else:
                # Internal parts can hold parachutes and motor mounts too.
                length = _num(c.find("length"), 0.0) or 0.0
                if c.find("subcomponents") is not None:
                    visit_children(c, _axial(c, length, px0, plen), length, pradius)

    for stage in stages:
        for c in stage.findall("subcomponents/*"):
            tag = c.tag
            cname = (c.findtext("name") or tag).strip()
            length = _num(c.find("length"), 0.0) or 0.0
            x0 = x_cursor
            part: dict[str, Any] = {"part": tag, "name": cname, "x0": x0, "length": length,
                                    "color": _color(c), "shine": _shine(c)}
            if tag == "nosecone":
                flipped = (c.findtext("isflipped") or "false").strip() == "true"
                part.update(shape=(c.findtext("shape") or "ogive").strip(),
                            param=_num(c.find("shapeparameter"), 1.0),
                            rFore=0.0, rAft=_num(c.find("aftradius")))
                if flipped:
                    part["rFore"], part["rAft"] = part["rAft"], 0.0
                    if _is_auto(c.find("aftradius")) and part["rFore"] is None:
                        pending_auto.append((part, "rFore"))
                elif _is_auto(c.find("aftradius")) and part["rAft"] is None:
                    pending_auto.append((part, "rAft"))
            elif tag == "bodytube":
                r = _num(c.find("radius"))
                part.update(rFore=r, rAft=r)
                if r is None:
                    pending_auto.append((part, "both"))
            elif tag == "transition":
                part.update(shape=(c.findtext("shape") or "conical").strip(),
                            param=_num(c.find("shapeparameter"), 1.0),
                            rFore=_num(c.find("foreradius")), rAft=_num(c.find("aftradius")))
                if part["rFore"] is None:
                    pending_auto.append((part, "rFore"))
                if part["rAft"] is None:
                    pending_auto.append((part, "rAft"))
            else:
                if tag in ("podset", "parallelstage"):
                    warnings.append(f"{cname}: pods and side boosters are not drawn")
                continue
            profile.append(part)
            x_cursor += length
            part["_el"] = c

    if not profile:
        raise ValueError("the design has no nose cone, body tube or transition")

    # "auto" radii take their neighbour's.
    def neighbour(i: int, step: int, key: str) -> Optional[float]:
        j = i + step
        while 0 <= j < len(profile):
            v = profile[j].get(key)
            if v is not None:
                return v
            j += step
        return None

    for _ in range(3):
        for i, p in enumerate(profile):
            if p.get("rFore") is None:
                p["rFore"] = neighbour(i, -1, "rAft") or neighbour(i, 1, "rFore")
            if p.get("rAft") is None:
                p["rAft"] = neighbour(i, 1, "rFore") or neighbour(i, -1, "rAft")
    fallback = max((v for p in profile for v in (p.get("rFore"), p.get("rAft")) if v), default=0.025)
    for p in profile:
        p["rFore"] = p.get("rFore") if p.get("rFore") is not None else fallback
        p["rAft"] = p.get("rAft") if p.get("rAft") is not None else fallback
        if p["part"] == "nosecone" and p["rFore"] == fallback and p["rAft"] == fallback:
            p["rFore"] = 0.0

    # Children (fins, lugs, motor mount, parachutes) by their parent's span.
    for p in profile:
        visit_children(p.pop("_el"), p["x0"], p["length"], max(p["rFore"], p["rAft"]))

    out_profile = []
    for p in profile:
        if p["part"] == "bodytube":
            pts = [[round(p["x0"], 5), round(p["rFore"], 5)], [round(p["x0"] + p["length"], 5), round(p["rAft"], 5)]]
        else:
            pts = _transition_points(p.get("shape", "conical"), p.get("param") or 0.0, p["length"],
                                     p["rFore"], p["rAft"], p["x0"])
        out_profile.append({"part": p["part"], "name": p["name"], "points": pts,
                            "color": p["color"], "shine": p["shine"]})

    length = round(x_cursor, 5)
    diameter = round(2 * max(r for part in out_profile for _, r in part["points"]), 5)
    return {
        "source": "openrocket", "file": name, "version": root.get("version"),
        "creator": root.get("creator"),
        "name": (rocket.findtext("name") or "").strip() or None,
        "designer": (rocket.findtext("designer") or "").strip() or None,
        "length": length, "diameter": diameter,
        "profile": out_profile, "fins": fins, "lugs": lugs,
        "motor": motor, "parachutes": parachutes, "warnings": warnings,
    }


def find_ork_for(log_path: Union[str, Path]) -> Optional[Path]:
    """The design attached to a flight log: <stem>.ork beside it, else the only
    .ork in its folder. None when there is none or the choice is ambiguous."""
    p = Path(log_path)
    same = p.with_suffix(".ork")
    if same.exists():
        return same
    cands = sorted(p.parent.glob("*.ork"))
    return cands[0] if len(cands) == 1 else None


if __name__ == "__main__":
    import json
    import sys
    m = read_ork(sys.argv[1])
    print(json.dumps({k: v for k, v in m.items() if k not in ("profile",)}, indent=1))
    for part in m["profile"]:
        print(part["part"], part["name"], part["points"][0], part["points"][-1])
