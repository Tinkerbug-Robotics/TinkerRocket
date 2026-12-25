"""Read saved OpenRocket flight simulations from an .ork.

OpenRocket stores each simulation's conditions, summary flightdata, events, and
the plotted datapoints.  Those datapoints include mass, motor mass, longitudinal
and rotational inertia, CG/CP and stability over time.  They are useful as a
model reference, but a saved run can be older than the current component mass
layout; callers should compare it with the component-derived mass before using
it as the flying model.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable, Optional

from .ork_parser import _extract_xml

_STATE_COLUMNS = {
    "time_s": "Time",
    "mass_kg": "Mass",
    "motor_mass_kg": "Motor mass",
    "longitudinal_inertia_kg_m2": "Longitudinal moment of inertia",
    "rotational_inertia_kg_m2": "Rotational moment of inertia",
    "cg_from_nose_m": "CG location",
    "cp_from_nose_m": "CP location",
    "stability_margin_cal": "Stability margin calibers",
    "thrust_n": "Thrust",
}

_CONDITION_FIELDS = (
    "launchrodlength", "launchrodangle", "launchroddirection",
    "windaverage", "windturbulence", "winddirection",
    "launchaltitude", "launchlatitude", "launchlongitude",
    "timestep", "maxtime",
)


def _num(text: Optional[str]) -> Optional[float]:
    if text is None:
        return None
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(value) or math.isinf(value) else value


def _state(row: dict[str, str], columns: dict[str, str]) -> dict[str, Any]:
    return {field: _num(row.get(column)) for field, column in columns.items()}


def read_ork_simulations(ork_path: str | Path,
                         motors: Optional[Iterable[str]] = None) -> list[dict[str, Any]]:
    """Return saved simulations, optionally restricted to motor designations.

    Each result has the ORK simulation name/status, the motor designation, the
    summary ``flightdata``, the launch/rod/wind conditions, event times, and the
    nearest datapoint at launch and burnout (if present).
    """
    root = ET.fromstring(_extract_xml(Path(ork_path)))
    config_to_motor = {
        m.attrib.get("configid"): m.findtext("designation")
        for m in root.findall(".//motor")
        if m.attrib.get("configid") and m.findtext("designation")
    }
    wanted = {m.upper() for m in motors} if motors is not None else None
    out: list[dict[str, Any]] = []

    for sim in root.findall(".//simulation"):
        conditions_el = sim.find("conditions")
        config_id = conditions_el.findtext("configid") if conditions_el is not None else None
        motor = config_to_motor.get(config_id)
        if wanted is not None and (motor or "").upper() not in wanted:
            continue

        flightdata_el = sim.find("flightdata")
        flightdata = {
            key: _num(value) for key, value in (flightdata_el.attrib.items()
                                                if flightdata_el is not None else [])
        }
        conditions = {}
        if conditions_el is not None:
            for field in _CONDITION_FIELDS:
                conditions[field] = _num(conditions_el.findtext(field))
            conditions["atmosphere"] = conditions_el.find("atmosphere").attrib.get("model") \
                if conditions_el.find("atmosphere") is not None else None
            conditions["windmodeltype"] = conditions_el.findtext("windmodeltype")

        events = {e.attrib.get("type"): _num(e.attrib.get("time"))
                  for e in sim.findall(".//event")}
        branch = sim.find(".//databranch")
        if branch is None:
            continue
        headers = [h.strip() for h in branch.attrib.get("types", "").split(",")]
        col = {h: i for i, h in enumerate(headers)}
        requested_columns = {
            field: name for field, name in _STATE_COLUMNS.items() if name in col
        }
        rows: list[dict[str, str]] = []
        for dp in branch.findall("datapoint"):
            vals = (dp.text or "").split(",")
            rows.append({h: (vals[i] if i < len(vals) else "")
                         for h, i in col.items() if h in set(requested_columns.values())})
        if not rows:
            continue

        def at(t: Optional[float]) -> Optional[dict[str, Any]]:
            if t is None:
                return None
            times = [_num(r.get("Time")) for r in rows]
            pairs = [(abs((tt if tt is not None else -1e9) - t), i)
                     for i, tt in enumerate(times)]
            if not pairs:
                return None
            nearest = min(pairs)[1]
            return _state(rows[nearest], requested_columns)

        launch_t = events.get("launch", events.get("liftoff", 0.0))
        out.append({
            "name": sim.findtext("name"),
            "status": sim.attrib.get("status"),
            "motor": motor,
            "config_id": config_id,
            "flightdata": flightdata,
            "conditions": conditions,
            "events_s": events,
            "launch": at(launch_t),
            "burnout": at(events.get("burnout")),
        })

    return out
