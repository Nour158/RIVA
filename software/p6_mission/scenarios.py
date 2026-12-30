"""Repeatable discussion scenarios A-E. Run: python scenarios.py  (or: python scenarios.py D)"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from interfaces import State
from simulation import Simulation, replay


def in_state(*states):
    return lambda sim: sim.mission.state in states


def logged(*names):
    return lambda sim: bool(sim.log.of_type(*names))


class Checks:
    def __init__(self):
        self.rows = []

    def __call__(self, text, ok):
        self.rows.append((text, bool(ok)))


def neutral(sim):
    return not sim.mcu.armed and sim.p5.telemetry().outputs_neutral


def visited(sim):
    return [e["data"]["target"] for e in sim.log.transitions]


def start_mission(sim, check):
    sim.run(500)
    check("Starts in IDLE, disarmed and neutral", sim.mission.state is State.IDLE and neutral(sim))
    sim.operator("start")
    sim.run_until(logged("PREFLIGHT_PASSED"), 5000)
    sim.run(1000)
    check("Preflight passes but does not arm by itself",
          sim.mission.state is State.PREFLIGHT and not sim.mcu.armed)
    sim.operator("arm")
    sim.run_until(in_state(State.SEARCH), 1000)
    check("SEARCH begins only after explicit arming", sim.mission.state is State.SEARCH and sim.mcu.armed)
    sim.run(1500)


def scenario_a(sim, check):
    start_mission(sim, check)
    sim.inject("waste")
    check("Reaches APPROACH", sim.run_until(in_state(State.APPROACH), 5000))
    check("Reaches COLLECT", sim.run_until(in_state(State.COLLECT), 30000))
    check("Item confirmed by simulated intake feedback", sim.run_until(logged("COLLECTION_CONFIRMED"), 15000))
    check("Resumes SEARCH", sim.run_until(in_state(State.SEARCH), 5000))
    names = [e["event"] for e in sim.log.events]
    check("Lock confirmed before conveyor confirmed",
          names.index("WINGS_LOCK_CONFIRMED") < names.index("CONVEYOR_CONFIRMED"))
    sim.run(3000)
    check("Conveyor stopped and wings closed while searching",
          sim.mcu.o.conveyor == 0 and sim.mcu.wing_state == "CLOSED")
    check("Exactly one item counted", sim.mission.collected == 1)


def scenario_b(sim, check):
    start_mission(sim, check)
    sim.inject("waste")
    check("Reaches APPROACH", sim.run_until(in_state(State.APPROACH), 5000))
    sim.run(1500)
    sim.inject("target_loss", True)
    check("Approach cancelled, back to SEARCH", sim.run_until(in_state(State.SEARCH), 2000))
    check("TARGET_LOST logged", logged("TARGET_LOST")(sim))
    sim.run(2000)
    check("Never entered COLLECT and nothing counted",
          "COLLECT" not in visited(sim) and sim.mission.collected == 0)


def scenario_c(sim, check):
    start_mission(sim, check)
    sim.inject("auto_intake", False)
    sim.inject("waste")
    sim.run_until(lambda s: s.mission.phase == "COLLECTING", 40000)
    check("Collection under way", sim.mission.phase == "COLLECTING" and sim.mcu.o.conveyor > 0)
    sim.inject("bin_full", True)
    check("Return requested", sim.run_until(in_state(State.RETURN), 1000))
    check("Conveyor stopped", sim.mcu.o.conveyor == 0)
    check("Reaches home and disarms", sim.run_until(in_state(State.IDLE), 60000) and neutral(sim))
    check("No item invented", sim.mission.collected == 0)


def scenario_d(sim, check):
    start_mission(sim, check)
    sim.run(2000)
    sim.inject("gps_loss", True)
    check("Enters SAFE_STOP", sim.run_until(in_state(State.SAFE_STOP), 1000))
    check("Return explicitly rejected", logged("RETURN_REJECTED")(sim) and "RETURN" not in visited(sim))
    sim.run(500)
    check("P5 disarmed with neutral outputs", neutral(sim))
    sim.inject("gps_loss", False)
    sim.run(3000)
    check("GPS recovery alone does not restart the mission", sim.mission.state is State.SAFE_STOP)


def scenario_e(sim, check):
    start_mission(sim, check)
    sim.inject("auto_intake", False)
    sim.inject("waste")
    sim.run_until(lambda s: s.mission.phase == "COLLECTING", 40000)
    sim.run(300)
    check("Conveyor and propulsion active before the stop", sim.mcu.o.conveyor > 0 and sim.mcu.o.left > 0)
    sim.inject("estop", True)
    sim.step()
    check("P5 neutral and P6 in FAULT on the next tick", neutral(sim) and sim.mission.state is State.FAULT)
    sim.operator("reset")
    sim.run(200)
    check("Reset refused while E-stop is pressed", sim.mission.state is State.FAULT)
    sim.inject("estop", False)
    sim.run(3000)
    check("Releasing E-stop does not restart", sim.mission.state is State.FAULT and neutral(sim))
    sim.operator("reset")
    sim.run(3000)
    check("Reset returns to IDLE, still disarmed", sim.mission.state is State.IDLE and not sim.mcu.armed)
    sim.operator("start")
    sim.run_until(logged("PREFLIGHT_PASSED"), 5000)
    sim.run(500)
    sim.operator("arm")
    sim.run(500)
    check("Runs again only after new preflight and explicit arm", sim.mcu.armed
          and visited(sim)[visited(sim).index("FAULT"):][:4] == ["FAULT", "IDLE", "PREFLIGHT", "SEARCH"])


SCENARIOS = {
    "A": ("Successful mission", scenario_a),
    "B": ("Target lost during approach", scenario_b),
    "C": ("Bin full, return home", scenario_c),
    "D": ("GPS failure, unsafe return rejected", scenario_d),
    "E": ("Emergency stop, no automatic restart", scenario_e),
}


def run_scenario(key):
    sim, check = Simulation(), Checks()
    SCENARIOS[key][1](sim, check)
    again = replay(sim.recording, sim.clock.now_ms)
    check("Recorded replay gives an identical event log and trace",
          again.log.events == sim.log.events and again.log.trace == sim.log.trace)
    return sim, check.rows


def main(keys):
    out = Path(__file__).with_name("results")
    out.mkdir(exist_ok=True)
    lines, failures = ["SIMULATION ONLY - no camera, robot or hardware was used.", ""], 0
    for key in keys:
        sim, rows = run_scenario(key)
        title = f"Scenario {key}: {SCENARIOS[key][0]}"
        stats = sim.mission.statistics()
        lines += [title, "  States: IDLE > " + " > ".join(visited(sim)),
                  f"  Simulated time: {sim.clock.now_ms / 1000:.1f} s | confirmed items: {stats['confirmed_collected_items']}"]
        lines += [f"  {'PASS' if ok else 'FAIL'}  {text}" for text, ok in rows] + [""]
        failures += sum(not ok for _, ok in rows)
        sim.log.export(out, f"scenario_{key}_", stats, title)
        (out / f"scenario_{key}_recording.json").write_text(json.dumps(
            {"mode": "SIMULATION", "title": title, "duration_ms": sim.clock.now_ms, "inputs": sim.recording}, indent=1), encoding="utf-8")
        if key == "A":
            sim.log.export(out, "", stats, title)
    lines.append(f"OVERALL: {'PASS' if not failures else str(failures) + ' CHECK(S) FAILED'}")
    print("\n".join(lines))
    if len(keys) == len(SCENARIOS):
        (out / "scenario_results.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return failures


if __name__ == "__main__":
    chosen = [k.upper() for k in sys.argv[1:]] or list(SCENARIOS)
    if any(k not in SCENARIOS for k in chosen):
        raise SystemExit(f"Choose from {', '.join(SCENARIOS)}")
    raise SystemExit(1 if main(chosen) else 0)
