"""Wires the mission manager to the mocks on one shared simulated clock. Used by tests, scenarios and dashboard."""
from __future__ import annotations

from event_logger import EventLogger
from interfaces import CollectionEvent, MissionConfig
from mission_manager import MissionManager
from mock_mcu import SimulatedActuators, new_p5
from mock_navigation import MockNavigation, World
from mock_vision import MockVision

INTAKE_RANGE_M = 0.6
TRACE_PERIOD_MS = 100


class Simulation:
    def __init__(self, config: MissionConfig | None = None):
        self.cfg = config or MissionConfig.load()
        self.clock, self.mcu, self.p5 = new_p5()
        self.hardware = SimulatedActuators(self.mcu)
        self.world = World()
        self.vision = MockVision(self.clock, self.world)
        self.nav = MockNavigation(self.clock, self.world, self.vision.item_for_track)
        self.log = EventLogger(self.clock)
        self.mission = MissionManager(self.clock, self.p5, self.nav, self.cfg, self.log)
        self.auto_intake = True
        self.recording: list[dict] = []
        self.path: list[tuple] = [(0.0, 0.0)]
        self._events: list[CollectionEvent] = []
        self._event_number = 0
        self.pending: list[dict] = []       # recorded inputs still to be replayed

    # ---- the only two inputs; both are recorded so a run can be replayed exactly
    def operator(self, name, **args):
        self.recording.append({"t_ms": self.clock.now_ms, "type": "operator", "name": name, "args": args})
        self.mission.command(name, **args)

    def inject(self, name, value=True):
        self.recording.append({"t_ms": self.clock.now_ms, "type": "inject", "name": name, "args": {"value": value}})
        getattr(self, f"_inject_{name}")(value)
        self.log.log("SIMULATION_INJECTION", self.mission.state.value, f"{name} = {value}")

    def _inject_waste(self, value):
        self.world.add_ahead(phantom=value == "phantom")

    def _inject_target_loss(self, value):
        self.vision.hidden = value

    def _inject_collection(self, value):
        self._event_number += 1
        self._events.append(CollectionEvent(f"injected-{self._event_number}", self.clock.now_ms))

    def _inject_auto_intake(self, value):
        self.auto_intake = value

    def _inject_bin_full(self, value):
        self.mcu.s.bin_full = value

    def _inject_sensor_invalid(self, channel):
        """P5 receives this reading marked as not valid. Use sensor_ok to end it."""
        self._sample(channel, valid=False)

    def _inject_sensor_frozen(self, channel):
        """The sensor stops updating, so P5 rejects its last reading once it is too old."""
        self._sample(channel, valid=True)

    def _inject_sensor_ok(self, channel):
        self.mcu.resume_simulated_sensor(channel)

    def _inject_bin_sensor_fault(self, value):
        self._inject_sensor_invalid("bin_full") if value else self._inject_sensor_ok("bin_full")

    def _inject_battery_sensor_fault(self, value):
        self._inject_sensor_invalid("battery_v") if value else self._inject_sensor_ok("battery_v")

    def _sample(self, channel, valid):
        group, _, name = channel.rpartition(".")
        value = getattr(getattr(self.mcu.s, group) if group else self.mcu.s, name)
        self.mcu.set_sensor(channel, value, valid=valid)

    def _inject_battery(self, value):
        self.mcu.s.battery_v = value

    def _inject_gps_loss(self, value):
        self.nav.gps_ok = not value

    def _inject_propulsion_loss(self, value):
        self.nav.propulsion_ok = not value

    def _inject_nav_silence(self, value):
        self.nav.silent = value

    def _inject_obstacle(self, value):
        self.nav.obstacle = value

    def _inject_jam(self, value):
        self.hardware.jam = value

    def _inject_wing_stuck(self, value):
        self.hardware.wing_stuck = value

    def _inject_lock_failure(self, value):
        self.hardware.lock_failure = value

    def _inject_leak(self, value):
        self.mcu.s.leak = value

    def _inject_estop(self, value):
        self.mcu.s.estop = value

    def _inject_comm_loss(self, value):
        self.p5.link_up = not value

    def _inject_reply_loss(self, value):
        self.p5.reply_lost = value

    def _inject_camera_restart(self, value):
        self.vision.restart()

    def _inject_label(self, value):
        self.vision.label = value

    def _inject_vision_silence(self, value):
        self.vision.silent = value

    def _inject_vision_latency(self, value):
        self.vision.latency_ms = value

    def _inject_confidence(self, value):
        self.vision.confidence = value

    def _inject_flicker(self, value):
        self.vision.flicker = value

    # ---- time
    def step(self):
        while self.pending and self.pending[0]["t_ms"] <= self.clock.now_ms:
            row = self.pending.pop(0)
            (self.operator if row["type"] == "operator" else self.inject)(row["name"], **row["args"])
        dt = self.cfg.tick_ms
        self.clock.advance(dt)
        self.hardware.update(dt)
        self.mcu.tick()                                       # P5 keeps protecting itself even with no messages
        self.world.move(self.mcu.o.left, self.mcu.o.right, dt)   # the boat obeys P5 outputs, not P6 requests
        self._simulate_intake()
        self.nav.update()
        events, self._events = self._events, []
        self.mission.step(self.vision.poll(), events)
        if self.clock.now_ms % TRACE_PERIOD_MS == 0:
            self._trace()

    def run(self, ms):
        for _ in range(ms // self.cfg.tick_ms):
            self.step()

    def run_until(self, condition, limit_ms=120_000) -> bool:
        for _ in range(limit_ms // self.cfg.tick_ms):
            if condition(self):
                return True
            self.step()
        return condition(self)

    def _simulate_intake(self):
        if not self.auto_intake or self.mcu.o.conveyor <= 0 or not self.mcu.wings_ready():
            return
        for item in list(self.world.items):
            distance, bearing = self.world.relative(item)
            if not item.phantom and distance <= INTAKE_RANGE_M and abs(bearing) < 0.8:
                self.world.items.remove(item)
                self._events.append(CollectionEvent(f"intake-item-{item.item_id}", self.clock.now_ms))

    def _trace(self):
        m, o, s, w = self.mission, self.mcu.o, self.mcu.s, self.world
        v = self.vision.latest
        self.path.append((w.x, w.y))
        self.log.trace.append({
            "t_ms": self.clock.now_ms, "mode": "SIMULATION", "state": m.state.value, "phase": m.phase,
            "armed": self.mcu.armed, "nav_request": m.nav_request.kind,
            "target_track": m.target_id if m.target_id is not None else "",
            "horizontal_error": round(v.horizontal_error, 4) if v and v.valid else "",
            "x_m": round(w.x, 3), "y_m": round(w.y, 3), "heading_rad": round(w.heading, 3),
            "left_out": o.left, "right_out": o.right, "conveyor_out": o.conveyor,
            "wing_state": self.mcu.wing_state, "conveyor_state": self.mcu.conveyor_state,
            "battery_v": s.battery_v, "bin_full": s.bin_full,
            "p5_sensors_valid": not (m.tel and m.tel.invalid_sensors), "collected": m.collected,
            "p5_faults": "|".join(sorted(self.mcu.faults))})


def replay(recording: list[dict], duration_ms: int, config: MissionConfig | None = None) -> Simulation:
    """Re-run recorded operator commands and injections at their original simulated times."""
    sim = Simulation(config)
    sim.pending = list(recording)
    sim.run(duration_ms)
    return sim
