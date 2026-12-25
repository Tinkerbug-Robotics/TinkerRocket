"""Analysis module registry and shared result type."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, TYPE_CHECKING

if TYPE_CHECKING:
    import matplotlib.figure
    from .flight import Flight


@dataclass
class AnalysisResult:
    """Output of one analysis module for one flight."""

    name: str                              # short id, e.g. "gaps"
    title: str                             # display title, e.g. "Frame Gaps"
    metrics: dict[str, Any] = field(default_factory=dict)
    # Column headings for the metrics table. "Metric"/"Value" suits a list of
    # measurements; a table that is not measurements needs to say so.
    metric_headers: tuple[str, str] = ("Metric", "Value")
    figures: list["matplotlib.figure.Figure"] = field(default_factory=list)
    charts: list[dict[str, Any]] = field(default_factory=list)  # Plotly specs, see charts.py
    maps: list[dict[str, Any]] = field(default_factory=list)    # Leaflet specs, see maps.py
    globes: list[dict[str, Any]] = field(default_factory=list)  # Cesium specs, see modules/globe.py
    replays: list[dict[str, Any]] = field(default_factory=list)  # 3D replay specs, see modules/replay.py
    # Raw channel data for the Explore panel to plot on demand. Shipped through
    # the same gzip transport as charts, but it is not a chart: it has no traces
    # and nothing draws until the reader asks for something.
    datasets: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    # Grouped two-column tables — [{"name": heading, "rows": [(label, value)]}] —
    # laid out side by side. For reference material such as the settings
    # snapshot, where the app's own section headings are the right grouping
    # and one long table would lose them.
    groups: list[dict[str, Any]] = field(default_factory=list)
    # One quiet line under the heading: what the section is or is not showing.
    note: str = ""
    text: str = ""                         # optional pre-formatted block (monospace)
    error: str | None = None               # if module crashed, captured here


AnalyzeFn = Callable[["Flight"], AnalysisResult]

# One report. There used to be a second, "detailed" level for board bring-up and
# firmware validation, and the two drifted: the same word meant different
# instants in each, and a number a flyer read on one contradicted the other. The
# sections worth keeping were folded into this one and the split was removed.
#
# The level is still carried because the renderer and the CLI name it, and
# because a second document may come back for a different audience — but nothing
# should read it as "which of two reports is this".
LEVEL_FLIGHT = "flight"
LEVELS = (LEVEL_FLIGHT,)


def _build_module_list() -> list[tuple[str, AnalyzeFn, str]]:
    """Import each module and collect its `analyze` function. Order = report order.

    Only modules that appear in the table below are imported.
    """
    from .modules import (
        overview,
        deployment,
        globe,
        replay,
        explore,
        gnss_signal,
        flight_stabilization,
        roll,
        apogee,
        sample_rates,
        vibration,
        stability,
        staging,
        health,
        power,
        rocket_state,
        barometer,
        lora_link,
        motor,
        parser_stats,
        timing,
        settings,
        gaps,
        kinematic_checks,
        roll_pid,
        timestamps,
    )

    return [
        # The 3D path leads: it is the one view that shows the whole flight at
        # once, and it is what a flyer wants to see first. The charts that follow
        # then run position -> velocity -> acceleration.
        ("globe",             globe.analyze,             LEVEL_FLIGHT),
        # The same flight played back: the rocket on that path with its logged
        # attitude, the motor, the canopies and the numbers as they happened.
        # Beside the globe because both are "watch it fly"; the globe is the
        # whole path at once on real terrain, this is the flight in time.
        ("replay",            replay.analyze,            LEVEL_FLIGHT),
        # Directly under the 3D path: that view answers "where did it go", and
        # this answers "show me anything else", before the curated sections
        # start answering questions somebody else chose.
        ("explore_time",      explore.analyze_time,      LEVEL_FLIGHT),
        # Against another channel rather than the clock. A separate section, not
        # a mode toggle: it needs an X picker and is confined to one stream, and
        # putting that behind a radio made the common case carry it too.
        ("explore_xy",        explore.analyze_xy,        LEVEL_FLIGHT),
        ("overview",          overview.analyze,          LEVEL_FLIGHT),
        # Directly below the kinematic charts: roll is the one axis those three
        # say nothing about, and on a roll-control flight it is the whole story.
        ("roll",              roll.analyze,              LEVEL_FLIGHT),
        # The control-loop view of the same axis: plant gain, oscillation,
        # phase margin, and recommended gains. Skips itself when roll_cmd ≡ 0,
        # so non-control flights never see it.
        ("roll_pid",          roll_pid.analyze,          LEVEL_FLIGHT),
        # The other half of the control story on a guided flight: when it
        # steered, what it asked the fins for, and why it stopped. Skips itself
        # unless the flight flew with flight stabilization enabled or logged flight stabilization frames.
        ("flight_stabilization",          flight_stabilization.analyze,          LEVEL_FLIGHT),
        ("apogee",            apogee.analyze,            LEVEL_FLIGHT),
        # Straight after the detectors: this is where their votes land, and the
        # step out of coast is the master flag latching.
        ("rocket_state",      rocket_state.analyze,      LEVEL_FLIGHT),
        ("stability",         stability.analyze,         LEVEL_FLIGHT),
        # Straight after stability: the same tilt, as the board IMU read it for
        # the staging and air-start channels, with the forecast "Delay until
        # predicted tilt" fires on checked against it. The trace is logged on
        # every flight, so this shows on any flight from firmware that logs it.
        ("staging",           staging.analyze,           LEVEL_FLIGHT),
        # Only on a log with detailed GNSS data (a receiver's own measurement
        # epochs, or a satellite list): every satellite's C/N0 as a waterfall.
        # After the flight's own sections and before the record's health, since
        # what the receiver could hear is part of how the flight went.
        ("gnss_signal",       gnss_signal.analyze,       LEVEL_FLIGHT),
        # Late, but on the flight report rather than only in the detailed one:
        # a sensor that logged short makes every number above it thinner than
        # it looks, so it belongs where the numbers are read.
        ("sample_rates",      sample_rates.analyze,      LEVEL_FLIGHT),
        # Back without its entry form (#750): every row is measured from the
        # log, and the impulse is quoted per kilogram because that is what an
        # accelerometer can know. It sits after the kinematics it is derived
        # from, and before the health sections that are about the airframe
        # rather than the motor.
        ("motor",             motor.analyze,             LEVEL_FLIGHT),
        # What the IMU was measuring besides the vehicle: the motor, the mounts,
        # and anything loose. Before health because a railed gyro or an
        # impact-like boost is a health finding the verdicts do not make.
        ("vibration",         vibration.analyze,         LEVEL_FLIGHT),
        ("health",            health.analyze,            LEVEL_FLIGHT),
        # The trace behind the battery verdict, and the record's ending: whether
        # the pack was drawn down, sagged, chattered, or was simply cut.
        ("power",             power.analyze,             LEVEL_FLIGHT),
        # The tail of the report: what happened after the charge fired, then the
        # raw signal behind every altitude, then the radio, then the record of
        # the record itself. Reference rather than reading, in that order.
        ("deployment",        deployment.analyze,        LEVEL_FLIGHT),
        ("barometer",         barometer.analyze,         LEVEL_FLIGHT),
        ("lora_link",         lora_link.analyze,         LEVEL_FLIGHT),
        ("parser_stats",      parser_stats.analyze,      LEVEL_FLIGHT),
        ("timing",            timing.analyze,            LEVEL_FLIGHT),
        ("settings",          settings.analyze,          LEVEL_FLIGHT),
        ("system",            settings.analyze_system,   LEVEL_FLIGHT),
        # Deployment & recovery — descent profile, the flat ground-track map and
        # the KML links. Detailed-level by decision: the flat map is the one that
        # still draws with no network (it degrades to graph paper with the track
        # on it), so it lives with the rest of the diagnostic set rather than
        # duplicating the globe in the flight report.
    ]


MODULES: list[tuple[str, AnalyzeFn, str]] = _build_module_list()


def modules_for(level: str | None) -> list[tuple[str, AnalyzeFn, str]]:
    """Modules for one level, or all of them when `level` is None."""
    if level is None:
        return list(MODULES)
    if level not in LEVELS:
        raise ValueError(f"unknown report level {level!r}; expected one of {LEVELS}")
    return [m for m in MODULES if m[2] == level]


def run_module(name: str, fn: AnalyzeFn, flight: "Flight") -> AnalysisResult:
    """Invoke a module; capture any exception into `result.error`."""
    try:
        return fn(flight)
    except Exception as e:  # noqa: BLE001  — by design, modules don't take down report
        import traceback
        return AnalysisResult(
            name=name,
            title=name.replace("_", " ").title(),
            error=f"{type(e).__name__}: {e}\n\n{traceback.format_exc()}",
        )
