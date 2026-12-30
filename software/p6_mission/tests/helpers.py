import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from interfaces import State  # noqa: E402
from simulation import Simulation  # noqa: E402


def armed(items=0):
    sim = Simulation()
    sim.run(300)
    sim.operator("start")
    sim.run(300)
    sim.operator("arm")
    sim.run(200)
    assert sim.mission.state is State.SEARCH, sim.log.events[-3:]
    for _ in range(items):
        sim.inject("waste")
    return sim


def reach(sim, state, limit=40000):
    assert sim.run_until(lambda s: s.mission.state is state, limit), (sim.mission.state, sim.log.events[-4:])
    return sim


def collecting(auto=False):
    sim = armed(items=1)
    sim.inject("auto_intake", auto)
    assert sim.run_until(lambda s: s.mission.phase == "COLLECTING", 40000)
    sim.run(200)
    return sim


def names(sim):
    return [e["event"] for e in sim.log.events]


def neutral(sim):
    t = sim.p5.telemetry()
    return not sim.mcu.armed and t.outputs_neutral and sim.mcu.o.left == 0 and sim.mcu.o.conveyor == 0
