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

- Tab force grows in a straight line with angle and with speed squared.  The CFD has it at 10 deg and 80 m/s only; 15 and 20 deg and 200 m/s will show whether it does.
- No effect of Mach number.  The J350 reaches about Mach 0.6.
- The gains are the plan's, `PROPOSED` in `testbed_3in.py`. The tilt hold is one constant while the motor burns: 35 deg per rad on the H242, 8 on the J350.
- Pad attitude, rail, sensors and the shape of the wind are those of the 2026-12-06 GTV Blue flight.
