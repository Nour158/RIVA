#!/usr/bin/env python3
"""Grid search of SIMULATION heading gains on the lite simulator (control_steps scenario).

Cost = mean overshoot (deg) + 2 x mean settling time to +-5 deg (s) over the
heading steps; a step that never settles counts as 60 s. The winner is only
a starting point for water tests: the hydrodynamic model is an estimate.
"""
import itertools
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
for pkg in (ROOT / "ros2_ws" / "src").iterdir():
    sys.path.insert(0, str(pkg))

from riva_control.pid import PidGains  # noqa: E402
from riva_simulation import metrics as M  # noqa: E402
from riva_simulation import scenarios as S  # noqa: E402
from riva_simulation.closed_loop import ClosedLoop  # noqa: E402


def evaluate(kp, ki, kd):
    sc, setup = S.control_steps()
    sc.controller.heading_gains = PidGains(kp=kp, ki=ki, kd=kd, output_min=-0.6, output_max=0.6,
                                           integrator_limit=0.15)
    cl = ClosedLoop(sc)
    setup(cl)
    a = cl.run().arrays()
    sched = sc.heading_schedule
    res = []
    for i in range(1, len(sched)):
        t0, h, _ = sched[i]
        if not math.isfinite(h):
            continue
        t1 = sched[i + 1][0]
        res.append(M.step_response(a["t"], a["psi"], t0, t1, sched[i - 1][1], h))
    ov = sum(r["overshoot_deg"] for r in res) / len(res)
    st = sum(60.0 if not math.isfinite(r["settling_time_s"]) else r["settling_time_s"] for r in res) / len(res)
    ss = max(r["steady_state_error_deg"] for r in res)
    return ov + 2 * st, ov, st, ss


rows = []
for kp, kd, ki in itertools.product((0.5, 0.7, 0.9, 1.2), (0.6, 1.0, 1.5, 2.0), (0.0, 0.05)):
    c, ov, st, ss = evaluate(kp, ki, kd)
    rows.append(dict(kp=kp, ki=ki, kd=kd, cost=round(c, 2), overshoot_deg=round(ov, 1),
                     settling_s=round(st, 1), worst_ss_err_deg=round(ss, 2)))
    print(rows[-1], flush=True)
rows.sort(key=lambda r: r["cost"])
out = ROOT / "results" / "lite_sim" / "heading_gain_search.json"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps({"note": "lite simulator, estimated hydrodynamics; SIMULATION gains only",
                           "best": rows[0], "all": rows}, indent=1))
print("BEST", rows[0])
