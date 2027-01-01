# 3 in Blue Tube Guidance Testbed: first simulator model (CFD at 80 m/s, and estimates)

`vehicle_estimate.json` holds every number of the model with its low and high value, where it comes from,
and which CFD case or test replaces it.  Tab force, normal force and centre of pressure come
from the CFD at 80 m/s since 2026-12-31. Nothing in it has been weighed or flown.  When a result arrives, change the
number, its range and its `basis` there; no code changes.  The plan that uses it is
[docs/analysis/3in-testbed-characterization](../../../docs/analysis/3in-testbed-characterization/README.md).

The simulator C++ extensions must be built first (see `../gtv_blue_f67_20261206/README.md`).  From `tinkerrocket-sim/`:

```bash
python3 scripts/margins_3in_testbed.py                      # how close each law is to swinging, by speed and servo lag (10 s)
```

```bash
python3 scripts/sensitivity_3in_testbed.py --motor H242     # fly every uncertain number low and high (2.5 min)
```

```bash
python3 scripts/pulse_study_3in_testbed.py --flights 60     # what one flight can measure, with and without tab pulses (10 s)
```

`--set` changes a controller setting and `--rocket` a rocket number for every flight, for example
`--set map_v_ref=65 servo_tau_s=0.04 --rocket tab=1.3`.  `--cases` picks rows by name.

Limits of the model:

- Tab force follows the CFD's curve at 80 m/s (`curve_80mps`: 5, 10 and 15 deg computed, 20 deg continued from them) and grows with speed squared.  200 m/s is not computed yet.
- `force_N_per_deg` is the slope for small movements.  The margins and the pulse study use that slope alone, the flights use the curve.
- `tab_20deg_N` in `--rocket` sets the force at 20 deg, for example 14.7 for a hinge gap that closes there.
- No effect of Mach number.  The J350 reaches about Mach 0.6.
- The gains are the plan's, `PROPOSED` in `testbed_3in.py`, one set for both motors. `scripts/airframe_gains.py --testbed-3in` works them out from this file.
- Pad attitude, rail, sensors and the shape of the wind are those of the 2026-12-06 GTV Blue flight.
