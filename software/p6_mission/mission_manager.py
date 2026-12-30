"""P6 mission manager: a deterministic state machine that requests behaviour and never drives hardware.

Order inside every step(): read P5 -> safety -> operator commands -> current state -> safety -> renew requests.
Safety is also checked after every P5 response, so a fault reported by one command blocks the next one.
"""
from __future__ import annotations

from collections import deque
from typing import Iterable, Optional

from event_logger import EventLogger
from interfaces import (ActuatorPort, CollectionEvent, MissionConfig, NavigationPort, NavRequest,
                        NavStatus, State, VisionObservation, KNOWN_FAULTS, WINGS_MOVING, is_number)

S = State
ALLOWED = {
    S.IDLE: {S.PREFLIGHT, S.FAULT},
    S.PREFLIGHT: {S.IDLE, S.SEARCH, S.FAULT},
    S.SEARCH: {S.APPROACH, S.RETURN, S.MANUAL, S.SAFE_STOP, S.FAULT},
    S.APPROACH: {S.SEARCH, S.COLLECT, S.RETURN, S.MANUAL, S.SAFE_STOP, S.FAULT},
    S.COLLECT: {S.SEARCH, S.RETURN, S.MANUAL, S.SAFE_STOP, S.FAULT},
    S.RETURN: {S.IDLE, S.MANUAL, S.SAFE_STOP, S.FAULT},
    S.MANUAL: {S.SEARCH, S.SAFE_STOP, S.FAULT},
    S.SAFE_STOP: {S.IDLE, S.FAULT},
    S.FAULT: {S.IDLE},
}
AUTONOMOUS = {S.SEARCH, S.APPROACH, S.COLLECT, S.RETURN}
ACTIVE = AUTONOMOUS | {S.MANUAL}
STOPPED = {S.SAFE_STOP, S.FAULT}
OPERATOR_COMMANDS = ("start", "arm", "abort", "manual", "resume_auto", "return_home", "reset", "manual_drive")


class InvalidTransition(RuntimeError):
    pass


class TargetGate:
    """Decides whether P4 observations are fresh, confident and persistent enough to act on.

    The last good target is remembered only to tolerate a short loss. It never authorizes motion or
    collection: that needs `current`, which any newer unusable frame clears.
    """

    def __init__(self, cfg: MissionConfig):
        self.cfg = cfg
        self.last_frame = self.last_stamp = -1
        self.last_good_frame_ms: Optional[int] = None   # any fresh, well-formed frame
        self.last_rejection: Optional[str] = None
        self.ignored: dict[int, int] = {}
        self.epoch = 0                                  # increases when the camera restarts and track IDs start over
        self.reset()

    def reset(self):
        self.target: Optional[VisionObservation] = None
        self.count = 0
        self.current = False

    def offer(self, obs: VisionObservation, now: int) -> Optional[str]:
        """Process one observation; return the rejection reason or None."""
        reason = self.last_rejection = self._offer(obs, now)
        # An exact repeat carries no news. Every other rejection breaks the run of good frames.
        if reason and reason != "OLD_OR_DUPLICATE_FRAME":
            self.count, self.current = 0, False
        return reason

    def _offer(self, obs, now):
        problem = obs.problem()
        if problem:
            return problem
        index, stamp = obs.frame_index, obs.source_timestamp_ms
        if stamp > now:
            return "FUTURE_TIMESTAMP"
        if now - stamp > self.cfg.vision_max_age_ms:
            return "STALE"
        restarted = index <= self.last_frame and stamp > self.last_stamp
        if index <= self.last_frame and not restarted:
            return "OLD_OR_DUPLICATE_FRAME"
        if stamp <= self.last_stamp:
            return "TIMESTAMP_NOT_INCREASING"
        self.last_frame, self.last_stamp, self.last_good_frame_ms = index, stamp, stamp
        if restarted:
            # Frame numbers went back while time went on: old track IDs no longer mean the same object.
            self.reset()
            self.ignored.clear()
            self.epoch += 1
            return "CAMERA_RESTART"
        if not obs.valid:
            self.count, self.current = 0, False
            return None
        if obs.label.casefold() not in self.cfg.allowed_labels:
            return "LABEL_NOT_ALLOWED"
        if obs.confidence < self.cfg.min_confidence:
            return "LOW_CONFIDENCE"
        if self.ignored.get(obs.track_id, -1) > now:
            return "TARGET_IGNORED"
        consecutive = (self.count > 0 and self.target.track_id == obs.track_id and
                       stamp - self.target.source_timestamp_ms <= self.cfg.persistence_max_gap_ms)
        self.count = self.count + 1 if consecutive else 1
        self.target, self.current = obs, True
        return None

    def current_target(self, now) -> Optional[VisionObservation]:
        """The target, only if the newest frame showed it and that frame is still fresh."""
        if self.current and now - self.target.source_timestamp_ms <= self.cfg.vision_max_age_ms:
            return self.target
        return None

    def persistent_target(self, now) -> Optional[VisionObservation]:
        return self.current_target(now) if self.count >= self.cfg.persistence_frames else None


class MissionManager:
    def __init__(self, clock, p5: ActuatorPort, nav: NavigationPort, cfg: MissionConfig, logger: EventLogger):
        self.clock, self.p5, self.nav, self.cfg, self.log_ = clock, p5, nav, cfg, logger
        self.state = S.IDLE
        self.entered_ms = clock.now_ms
        self.gate = TargetGate(cfg)
        self.tel = None
        self.nav_status: Optional[NavStatus] = None
        self.preflight_report: dict[str, tuple[bool, str]] = {}
        self.stop_reason = ""
        self.last_command = ""
        self.collected = 0
        self.mission_ms = 0
        self._seen_events: set[str] = set()
        self._commands: deque = deque()
        self._next_request = 1
        self.nav_request: Optional[NavRequest] = None
        self._heartbeat_ms: Optional[int] = None
        self._rejections = 0
        self._replied = False                   # P5 answered this step's poll with valid telemetry
        self._disarm_pending = False            # an arm attempt failed, so P5's state is uncertain
        self._waiting_events: list[CollectionEvent] = []
        self._target_id: Optional[int] = None
        self._target_epoch = 0
        self._phase = ""
        self._phase_ms = 0
        self._collecting_since = 0
        self._conveyor_on = False
        self._conveyor_sent_ms = 0
        self._conveyor_stop_since: Optional[int] = None
        self._close_wings = False
        self._low_battery_since: Optional[int] = None
        self._obstacle_since: Optional[int] = None
        self._manual_request: Optional[tuple] = None
        self._stop_confirmed = self._stop_warned = False
        self._last_conveyor_state = ""
        self._last_vision_log: Optional[str] = None
        self._log("SYSTEM_START", "Disarmed; waiting for operator")
        self._request_nav("HOLD", "startup")

    # ------------------------------------------------------------ helpers
    @property
    def now(self):
        return self.clock.now_ms

    @property
    def phase(self):
        return self._phase

    @property
    def target_id(self):
        return self._target_id

    def _log(self, event, detail="", **data):
        self.log_.log(event, self.state.value, detail, **data)

    def _in_state_ms(self):
        return self.now - self.entered_ms

    def _set_phase(self, phase):
        self._phase, self._phase_ms = phase, self.now

    def _request_nav(self, kind, reason="", target: Optional[VisionObservation] = None, update=False):
        """update=True refreshes the current request (new image error) without starting a new one."""
        if update:
            request_id = self.nav_request.request_id
        else:
            request_id = self._next_request
            self._next_request += 1
        self.nav_request = NavRequest(request_id, kind, self.now, reason,
                                      target.track_id if target else None,
                                      target.horizontal_error if target else None)
        self.nav.request(self.nav_request)
        if not update:
            self._log("NAV_REQUEST", f"{kind}: {reason}", request_id=request_id)

    def _send(self, kind, data=None, source="system"):
        """Send to P5 and inspect the ACK. Acceptance is never treated as physical confirmation."""
        ack = self.p5.send(kind, data, source)
        self.tel = self.p5.telemetry()
        if ack is None:
            return None
        if ack.accepted:
            if kind not in ("heartbeat", "status"):
                self._rejections = 0
        else:
            self._log("P5_REJECTED", f"{kind}: {ack.reason}")
            if ack.reason != "WING_BUSY":
                self._rejections += 1
        return ack

    def _ok(self, ack) -> bool:
        """The command was answered, accepted, and came back with trustworthy telemetry."""
        return ack is not None and ack.accepted and self.telemetry_problem() is None

    def _still_safe(self) -> bool:
        """Repeat the safety checks after a P5 response. False means the state changed; send nothing more."""
        before = self.state
        self._check_safety()
        return self.state is before

    def _seen_target(self) -> Optional[VisionObservation]:
        """Last good sighting of the object being approached, possibly old."""
        t = self.gate.target
        return t if t and t.track_id == self._target_id and self.gate.epoch == self._target_epoch else None

    def _target_is_current(self) -> bool:
        return self._seen_target() is not None and self.gate.current_target(self.now) is not None

    def statistics(self) -> dict:
        return {"mission_state": self.state.value, "mission_duration_ms": self.mission_ms,
                "confirmed_collected_items": self.collected, "state_transitions": len(self.log_.transitions),
                "stops_and_faults": len(self.log_.faults)}

    # ------------------------------------------------------------ transitions
    def _go(self, to: State, reason: str):
        if to not in ALLOWED[self.state]:
            self._log("TRANSITION_REFUSED", f"{self.state.value} -> {to.value}: {reason}")
            raise InvalidTransition(f"{self.state.value} -> {to.value}")
        old, self.state = self.state, to
        self.log_.log("STATE_TRANSITION", to.value, f"{old.value} -> {to.value}: {reason}",
                      source=old.value, target=to.value, reason=reason)
        self.entered_ms = self.now
        self._set_phase("")
        self._obstacle_since = None
        self._manual_request = None
        self._rejections = 0
        getattr(self, f"_enter_{to.value.lower()}")(reason)

    def _enter_idle(self, reason):
        self.stop_reason = ""
        self._request_nav("HOLD", "idle")

    def _enter_preflight(self, reason):
        self.preflight_report = {}
        self._set_phase("CHECKING")

    def _enter_search(self, reason):
        self._target_id = None
        self.gate.reset()
        self._stop_collection("search")
        self._request_nav("SEARCH", reason)

    def _enter_approach(self, reason):
        self._request_nav("APPROACH", reason, self.gate.target)

    def _enter_collect(self, reason):
        self._close_wings = False
        self._conveyor_stop_since = None
        self._set_phase("OPENING_WINGS")
        self._request_nav("HOLD", "wait for wings")

    def _enter_return(self, reason):
        self._target_id = None
        self._stop_collection("return")
        self._request_nav("RETURN", reason)

    def _enter_manual(self, reason):
        self._target_id = None
        self._conveyor_stop_since = None
        self._conveyor_on = self._close_wings = False    # P5 already neutralised on the mode change
        self._request_nav("HOLD", "manual control")

    def _enter_safe_stop(self, reason):
        self._stop_everything("SAFE_STOP_ENTERED", reason)

    def _enter_fault(self, reason):
        self._stop_everything("FAULT_ENTERED", reason)

    def _stop_everything(self, event, reason):
        self.stop_reason = reason
        self._target_id = None
        self._conveyor_on = self._close_wings = self._stop_confirmed = self._stop_warned = False
        self._conveyor_stop_since = None
        self._log(event, reason)
        self._request_nav("HOLD", reason)
        self._send("disarm")
        self._log("OPERATOR_ASSISTANCE_REQUESTED", reason)

    def _stop_collection(self, why):
        if self._conveyor_on:
            self._send("conveyor", {"speed": 0}, "autonomous")
            self._conveyor_on = False
            self._conveyor_stop_since = self.now        # confirmed later from telemetry
            self._log("CONVEYOR_STOP_REQUESTED", why)
        self._close_wings = bool(self.tel and self.tel.wing_state != "CLOSED")

    # ------------------------------------------------------------ main step
    def command(self, name: str, **args):
        """Queue an operator command. It is judged on the next step, after the safety checks."""
        if name not in OPERATOR_COMMANDS:
            raise ValueError(f"Unknown operator command {name!r}")
        self._commands.append((name, args))

    def step(self, observations: Iterable[VisionObservation] = (), collections: Iterable[CollectionEvent] = ()):
        if self.state in ACTIVE:
            self.mission_ms += self.cfg.tick_ms
        self._poll_p5()
        self.nav_status = self.nav.status()
        self._read_vision(observations)
        self._check_safety()
        self._handle_commands()
        self._handle_collections(collections)
        getattr(self, f"_run_{self.state.value.lower()}")()
        self._check_safety()
        self._renew_requests()

    def _poll_p5(self):
        due = self._heartbeat_ms is None or self.now - self._heartbeat_ms >= self.cfg.heartbeat_period_ms
        ack = self._send("heartbeat" if due else "status")
        self._replied = self._ok(ack)
        if due and self._replied:
            self._heartbeat_ms = self.now
        if self.tel and self.tel.conveyor_state != self._last_conveyor_state:
            self._last_conveyor_state = self.tel.conveyor_state
            self._log("CONVEYOR_STATE", self.tel.conveyor_state)

    def _read_vision(self, observations):
        for obs in observations:
            reason = self.gate.offer(obs, self.now)
            if reason == "CAMERA_RESTART":
                self._log("CAMERA_RESTART", "target and track history cleared", frame_index=obs.frame_index)
            elif reason and reason != self._last_vision_log:
                self._log("VISION_REJECTED", reason, frame_index=obs.frame_index)
            self._last_vision_log = reason

    # ------------------------------------------------------------ safety
    def telemetry_problem(self) -> Optional[str]:
        if self.p5.telemetry_error():
            return f"INVALID_TELEMETRY {self.p5.telemetry_error()}"
        if self.tel is None:
            return "NO_TELEMETRY"
        age = self.now - self.tel.timestamp_ms
        if age < 0:
            return "INVALID_TELEMETRY FUTURE_TIMESTAMP"
        if age > self.cfg.telemetry_max_age_ms:
            return "COMM_LOSS"
        return None

    def nav_problem(self) -> Optional[str]:
        n = self.nav_status
        if n is None:
            return "NAV_MISSING"
        if n.problem():
            return n.problem()
        if not 0 <= self.now - n.timestamp_ms <= self.cfg.nav_max_age_ms:
            return "NAV_STALE"
        if not n.localization_valid:
            return "LOCALIZATION_LOST"
        if not n.propulsion_available:
            return "PROPULSION_UNAVAILABLE"
        return None

    def _check_safety(self):
        if self.state is S.FAULT:
            return
        problem = self.telemetry_problem()
        if self.tel and not problem:
            unsafe = self._p5_reports_unsafe()
            if unsafe:
                return self._go(S.FAULT, unsafe)
        if self.state not in ACTIVE:
            return
        if problem:
            return self._go(S.FAULT, problem)
        if not self.tel.connected:
            return self._go(S.FAULT, "P5_DISCONNECTED")
        if not self.tel.heartbeat_ok:
            return self._go(S.FAULT, "P5_HEARTBEAT_LOST")
        if not self.tel.armed:
            return self._go(S.FAULT, "UNEXPECTED_DISARM")
        if self.tel.mode != ("manual" if self.state is S.MANUAL else "autonomous"):
            return self._go(S.SAFE_STOP, "P5_MODE_MISMATCH")
        if self._rejections >= self.cfg.max_consecutive_rejections:
            return self._go(S.SAFE_STOP, "P5_REJECTING_REQUESTS")
        if self.tel.battery_v <= self.cfg.battery_stop_v:
            return self._go(S.SAFE_STOP, f"BATTERY_STOP {self.tel.battery_v:.2f} V")
        if self.state is S.RETURN and self.tel.battery_v < self.cfg.battery_min_for_return_v:
            return self._go(S.SAFE_STOP, f"INSUFFICIENT_ENERGY {self.tel.battery_v:.2f} V during return")
        if self.state is S.MANUAL:
            return
        if self.nav_problem():
            return self._return_or_stop(self.nav_problem())
        if self.state is S.RETURN:
            return
        if self.tel.bin_full:
            return self._return_or_stop("BIN_FULL")
        if self.tel.bin_full is None:       # P5 blocks the conveyor, so nothing more can be collected
            return self._return_or_stop("BIN_SENSOR_INVALID")
        if self.tel.battery_v > self.cfg.battery_return_v:
            self._low_battery_since = None
        elif self._low_battery_since is None:
            self._low_battery_since = self.now
        elif self.now - self._low_battery_since >= self.cfg.battery_return_persist_ms:
            return self._return_or_stop(f"LOW_BATTERY {self.tel.battery_v:.2f} V")

    def _p5_reports_unsafe(self) -> Optional[str]:
        t = self.tel
        if t.faults:
            return "P5 fault: " + ", ".join(f if f in KNOWN_FAULTS else f"{f} (unrecognised)" for f in t.faults)
        if t.invalid_critical_sensors:
            return "P5 sensor unusable: " + ", ".join(f"{n} {q}" for n, q in t.invalid_critical_sensors)
        if t.active_safety_flags:
            return "P5 safety sensor active: " + ", ".join(t.active_safety_flags)
        if not t.armed and not t.outputs_neutral and self.state is not S.SAFE_STOP:
            return "OUTPUT_ACTIVE_WHILE_DISARMED"
        return None

    def return_blockers(self) -> list[str]:
        """Every condition that currently forbids an autonomous return."""
        blockers = [p for p in (self.telemetry_problem(), self.nav_problem()) if p]
        if self.tel and (self.tel.battery_v is None or self.tel.battery_v < self.cfg.battery_min_for_return_v):
            blockers.append("INSUFFICIENT_ENERGY")
        if self.tel and (self.tel.faults or not self.tel.armed):
            blockers.append("P5_NOT_READY")
        if self.nav_status and self.nav_status.obstacle:
            blockers.append("OBSTACLE")
        return blockers

    def _return_or_stop(self, reason):
        blockers = self.return_blockers()
        if blockers:
            self._log("RETURN_REJECTED", f"{reason}; blocked by {', '.join(blockers)}")
            self._go(S.SAFE_STOP, reason)
        elif self.state is not S.RETURN:
            self._go(S.RETURN, reason)

    # ------------------------------------------------------------ operator
    def _handle_commands(self):
        while self._commands:
            name, args = self._commands.popleft()
            refusal = getattr(self, f"_cmd_{name}")(**args)
            self.last_command = f"{name}: " + (f"refused ({refusal})" if refusal else "accepted")
            self._log("OPERATOR_REFUSED" if refusal else "OPERATOR_COMMAND", self.last_command, **args)
            self._check_safety()        # the command's own P5 response may have reported a problem

    def _cmd_start(self):
        if self.state is not S.IDLE:
            return "only from IDLE"
        self._go(S.PREFLIGHT, "operator start")

    def _cmd_arm(self):
        if self.state is not S.PREFLIGHT:
            return "only from PREFLIGHT"
        self.preflight_report = self._preflight_checks()
        failed = [k for k, (ok, _) in self.preflight_report.items() if not ok]
        if failed:
            return "preflight not passed: " + ", ".join(failed)
        for kind, data in (("set_mode", {"mode": "autonomous"}), ("arm", None)):
            ack = self._send(kind, data)
            if not self._ok(ack):
                self._disarm_pending = True     # the command may have worked although its answer was lost
                return f"P5 {kind}: {ack.reason if ack else 'no valid reply'}"
        if not self.tel.armed:
            self._disarm_pending = True
            return "P5 did not confirm armed"
        self.mission_ms = self.collected = 0
        self._low_battery_since = None
        self._go(S.SEARCH, "operator armed")

    def _cmd_abort(self):
        if self.state is S.PREFLIGHT:
            self._go(S.IDLE, "operator abort")
        elif self.state in ACTIVE:
            self._go(S.SAFE_STOP, "OPERATOR_ABORT")
        else:
            return "no active mission"

    def _cmd_manual(self):
        if self.state not in AUTONOMOUS:
            return "only during an armed autonomous mission"
        ack = self._send("set_mode", {"mode": "manual"})
        if not self._ok(ack) or self.tel.mode != "manual":
            return "P5 did not confirm manual mode"
        self._go(S.MANUAL, "operator override")

    def _cmd_resume_auto(self):
        if self.state is not S.MANUAL:
            return "only from MANUAL"
        if self.nav_problem():
            return self.nav_problem()
        ack = self._send("set_mode", {"mode": "autonomous"})
        if not self._ok(ack) or self.tel.mode != "autonomous":
            return "P5 did not confirm autonomous mode"
        self._go(S.SEARCH, "operator resumed autonomy")

    def _cmd_return_home(self):
        if self.state not in (S.SEARCH, S.APPROACH, S.COLLECT):
            return "only during SEARCH, APPROACH or COLLECT"
        blockers = self.return_blockers()
        if blockers:
            return ", ".join(blockers)
        self._go(S.RETURN, "operator request")

    def _cmd_manual_drive(self, left, right):
        if self.state is not S.MANUAL:
            return "only in MANUAL"
        if not all(is_number(v) and abs(v) <= 1 for v in (left, right)):
            return "values must be between -1 and 1"
        self._manual_request = (left, right, self.now + self.cfg.manual_drive_hold_ms)

    def _cmd_reset(self):
        if self.state not in STOPPED:
            return "only from SAFE_STOP or FAULT"
        problem = self.telemetry_problem()
        if problem or not self._replied:
            return problem or "P5 is not answering"
        if self.tel.armed or not self.tel.outputs_neutral:
            return "P5 is not disarmed and neutral"
        if self.state is S.FAULT:
            ack = self._send("reset")
            if not self._ok(ack) or self.tel.faults:
                return f"P5 reset: {ack.reason if ack else 'no valid reply'}"
        self._go(S.IDLE, "operator reset; still disarmed")

    # ------------------------------------------------------------ states
    def _preflight_checks(self):
        t, c = self.tel, self.cfg
        problem = self.telemetry_problem()
        ok = t is not None and not problem
        n = self.nav_status
        frame = self.gate.last_good_frame_ms
        checks = {
            "P5 telemetry": (ok, problem or "fresh and valid"),
            "P5 heartbeat": (ok and t.connected and t.heartbeat_ok, "heartbeat accepted by P5"),
            "No P5 faults": (ok and not t.faults, ", ".join(t.faults) if t and t.faults else "none latched"),
            "Disarmed, neutral": (ok and not t.armed and t.outputs_neutral, "safe before arming"),
            "Battery": (ok and t.battery_v is not None and t.battery_v >= c.battery_preflight_v,
                        f"{t.battery_v:.1f} V, needs {c.battery_preflight_v} V" if t and t.battery_v is not None
                        else "no usable reading"),
            "Bin not full": (ok and t.bin_full is False, "sensor unusable" if t and t.bin_full is None else "bin sensor"),
            "Navigation": (not self.nav_problem(), self.nav_problem() or "localization and propulsion ready"),
            "Path clear": (bool(n and not n.obstacle), "obstacle flag"),
            "Vision frames": (frame is not None and self.now - frame <= c.vision_max_age_ms, "fresh P4 frames"),
        }
        return {k: (bool(v), detail) for k, (v, detail) in checks.items()}

    def _run_idle(self):
        self._ensure_disarmed()

    def _ensure_disarmed(self):
        if self._disarm_pending or (self.tel and self.tel.armed):
            if self._ok(self._send("disarm")) and not self.tel.armed:
                self._disarm_pending = False

    def _run_preflight(self):
        self._ensure_disarmed()
        self.preflight_report = self._preflight_checks()
        failed = [k for k, (ok, _) in self.preflight_report.items() if not ok]
        if self._phase == "CHECKING":
            if not failed:
                self._log("PREFLIGHT_PASSED", "waiting for explicit arm")
                self._set_phase("READY_TO_ARM")
            elif self._in_state_ms() >= self.cfg.preflight_timeout_ms:
                self._log("PREFLIGHT_FAILED", ", ".join(failed))
                self._go(S.IDLE, "preflight failed: " + ", ".join(failed))
        elif failed:
            self._log("PREFLIGHT_LOST", ", ".join(failed))
            self.entered_ms = self.now
            self._set_phase("CHECKING")
        elif self.now - self._phase_ms >= self.cfg.arm_wait_timeout_ms:
            self._go(S.IDLE, "arming timeout")

    def _obstacle_hold(self) -> bool:
        """Hold while Team A reports an obstacle. P6 does not plan avoidance."""
        if not self.nav_status.obstacle:
            if self._obstacle_since is not None:
                self._log("OBSTACLE_CLEARED")
            self._obstacle_since = None
            return False
        if self._obstacle_since is None:
            self._obstacle_since = self.now
            self._log("OBSTACLE_HOLD", "motion requests withheld")
        elif self.now - self._obstacle_since >= self.cfg.obstacle_timeout_ms:
            self._go(S.SAFE_STOP, "OBSTACLE_TIMEOUT")
        return True

    def _run_search(self):
        last = self.gate.last_good_frame_ms
        if last is None or self.now - last >= self.cfg.vision_silence_ms:
            return self._go(S.SAFE_STOP, "VISION_SILENT")
        if self._obstacle_hold():
            return
        target = self.gate.persistent_target(self.now)
        if target:
            self._target_id, self._target_epoch = target.track_id, self.gate.epoch
            self._log("TARGET_CONFIRMED", f"track {target.track_id}", confidence=target.confidence,
                      consecutive_frames=self.gate.count)
            self._go(S.APPROACH, f"persistent target {target.track_id}")

    def _run_approach(self):
        if self._obstacle_hold():
            if self.state is S.APPROACH:
                self._go(S.SEARCH, "approach cancelled: obstacle")
            return
        t = self._seen_target()
        if t is None or self.now - t.source_timestamp_ms > self.cfg.target_loss_ms:
            self._log("TARGET_LOST", f"track {self._target_id}")
            return self._go(S.SEARCH, "approach cancelled: target lost")
        if self._in_state_ms() >= self.cfg.approach_timeout_ms:
            self._ignore_target()
            return self._go(S.SEARCH, "approach timeout")
        if not self._target_is_current():
            return      # remembered but not visible now: motion is withheld until it is seen again
        # Only Team A's readiness flag for THIS request starts collection, never the image box.
        if self.nav_status.collection_ready \
                and self.nav_status.active_request_id == self.nav_request.request_id:
            return self._go(S.COLLECT, "navigation reports collection ready")
        if t.horizontal_error != self.nav_request.horizontal_error:
            self._request_nav("APPROACH", "target update", t, update=True)

    def _ignore_target(self):
        if self._target_id is not None:
            self.gate.ignored[self._target_id] = self.now + self.cfg.ignored_target_ms

    def _run_collect(self):
        """An obstacle cancels the collection unless the item is already confirmed and only clearing remains."""
        obstacle = self._obstacle_hold()
        if self.state is not S.COLLECT:
            return
        if obstacle and self._phase != "CLEARING":
            self._log("COLLECTION_CANCELLED", "obstacle; not counted")
            return self._go(S.SEARCH, "collection cancelled: obstacle")
        if not self._replied:
            return      # nothing advances on old telemetry
        elapsed, t, c = self.now - self._phase_ms, self.tel, self.cfg
        if self._phase == "OPENING_WINGS":
            ack = self._send("wings", {"action": "open"}, "autonomous")
            if not self._still_safe():
                return
            if self._ok(ack):
                self._log("WINGS_OPEN_REQUESTED", "accepted by P5; not yet confirmed")
                self._phase = "CONFIRMING_WINGS"
            elif elapsed >= c.wing_confirm_timeout_ms:
                self._go(S.SAFE_STOP, "WING_REQUEST_TIMEOUT")
        elif self._phase == "CONFIRMING_WINGS":
            if t.wing_state == "OPEN_LOCKED" and t.wings_open_and_locked and t.timestamp_ms > self._phase_ms:
                self._log("WINGS_LOCK_CONFIRMED", "both open switches and both locks")
                ack = self._send("conveyor", {"speed": c.conveyor_speed}, "autonomous")
                if not self._still_safe():
                    return
                if self._ok(ack):
                    self._conveyor_on, self._conveyor_sent_ms = True, self.now
                    self._set_phase("CONFIRMING_CONVEYOR")
                else:
                    self._go(S.SAFE_STOP, "CONVEYOR_START_NOT_ACKNOWLEDGED")
            elif elapsed >= c.wing_confirm_timeout_ms:
                self._go(S.SAFE_STOP, "WING_CONFIRM_TIMEOUT")
        elif self._phase == "CONFIRMING_CONVEYOR":
            # A later poll must show it running; the start command's own reply is not proof.
            if t.conveyor_state == "RUNNING" and t.conveyor > 0 and t.timestamp_ms > self._phase_ms:
                self._log("CONVEYOR_CONFIRMED", f"output {t.conveyor}")
                self._set_phase("COLLECTING")
                self._collecting_since = self.now
                self._request_nav("COLLECT", "move target into intake")
            elif elapsed >= c.conveyor_confirm_timeout_ms:
                self._go(S.SAFE_STOP, "CONVEYOR_CONFIRM_TIMEOUT")
        elif self._phase == "COLLECTING":
            if elapsed >= c.collection_timeout_ms:
                self._log("COLLECTION_UNCONFIRMED", "no intake feedback; not counted")
                self._ignore_target()
                self._go(S.SEARCH, "collection unconfirmed")
        elif self._phase == "CLEARING" and elapsed >= c.conveyor_clear_ms:
            self._go(S.SEARCH, "item collected")

    def _handle_collections(self, collections):
        events, self._waiting_events = self._waiting_events + list(collections), []
        if events and self.state is S.COLLECT and not self._replied:
            self._waiting_events = events       # judge them when P5 answers again, not on old telemetry
            return
        for event in events:
            if event.event_id in self._seen_events:
                reason = "duplicate"
            elif self.state is not S.COLLECT or self._phase not in ("COLLECTING", "CLEARING"):
                reason = "not collecting"
            elif self.tel.conveyor_state != "RUNNING" or self.tel.conveyor <= 0:
                reason = "conveyor not running"
            elif not self._collecting_since <= event.timestamp_ms <= self.now:
                reason = "timestamp outside this collection"
            else:
                reason = None
            self._seen_events.add(event.event_id)
            if reason:
                self._log("COLLECTION_IGNORED", reason, event_id=event.event_id)
                continue
            self.collected += 1
            self._log("COLLECTION_CONFIRMED", f"total {self.collected}", event_id=event.event_id)
            if self._phase == "COLLECTING":
                self._request_nav("HOLD", "clear conveyor")
            self._set_phase("CLEARING")      # another item restarts the clearing time

    def _run_return(self):
        if self._obstacle_hold():
            return
        if self.nav_status.home_reached and self.nav_status.active_request_id == self.nav_request.request_id:
            if self._ok(self._send("disarm")) and not self.tel.armed and self.tel.outputs_neutral:
                self._log("MISSION_COMPLETE", "home reached and disarmed")
                self._go(S.IDLE, "home reached")
        elif self._in_state_ms() >= self.cfg.return_timeout_ms:
            self._go(S.SAFE_STOP, "RETURN_TIMEOUT")

    def _run_manual(self):
        pass    # requests are renewed below; P5 arbitrates them

    def _run_safe_stop(self):
        self._confirm_stop()

    def _run_fault(self):
        self._confirm_stop()

    def _confirm_stop(self):
        """Keep asking P5 to disarm until telemetry newer than the stop shows it disarmed and neutral."""
        if not self._stop_is_visible():
            self._send("disarm")
        if self._stop_is_visible():
            if not self._stop_confirmed:
                self._stop_confirmed = True
                self._log("NEUTRAL_CONFIRMED", "P5 reports disarmed and zero outputs")
        elif self._stop_confirmed:
            if not self.telemetry_problem():        # losing the link later does not undo a confirmed stop
                self._stop_confirmed = False
                if self.state is S.SAFE_STOP:
                    self._go(S.FAULT, "P5_ACTIVE_AFTER_STOP")
        elif self._in_state_ms() >= self.cfg.stop_confirm_ms:
            if self.state is S.SAFE_STOP:
                self._go(S.FAULT, f"STOP_NOT_CONFIRMED after {self.stop_reason}")
            elif not self._stop_warned:
                self._stop_warned = True
                self._log("STOP_NOT_CONFIRMED", "P5 has not confirmed the stop; use the physical E-stop")

    def _stop_is_visible(self) -> bool:
        return (self.telemetry_problem() is None and self.tel.timestamp_ms >= self.entered_ms
                and not self.tel.armed and self.tel.outputs_neutral)

    # ------------------------------------------------------------ command leases
    def _motion_allowed(self) -> bool:
        kind = self.nav_request.kind
        if kind == "HOLD" or self.nav_status.obstacle \
                or self.nav_status.active_request_id != self.nav_request.request_id:
            return False
        if kind == "APPROACH":
            return self._target_is_current()
        if kind == "COLLECT":
            # The item leaves the camera view at the intake, so a short, bounded blind creep is allowed.
            seen = self._seen_target()
            last = max(self._collecting_since, seen.source_timestamp_ms if seen else 0)
            return self.now - last <= self.cfg.collect_blind_creep_ms
        return True

    def _renew_requests(self):
        """Renew short P5 leases only while the state still wants the action and P5 is answering."""
        if self.state not in ACTIVE:
            return
        source = "manual" if self.state is S.MANUAL else "autonomous"
        if not self._replied:
            self._send("propulsion", {"left": 0, "right": 0}, source)      # P5 may still hear us
            return
        if self.state is S.MANUAL:
            self._renew_manual()
        else:
            self._renew_autonomous()
        self._check_safety()

    def _renew_manual(self):
        if self._manual_request and self.now < self._manual_request[2]:
            self._send("propulsion", {"left": self._manual_request[0], "right": self._manual_request[1]}, "manual")
        elif self._manual_request and self._ok(self._send("propulsion", {"left": 0, "right": 0}, "manual")):
            self._manual_request = None

    def _renew_autonomous(self):
        n = self.nav_status
        left, right = (n.left_request, n.right_request) if self._motion_allowed() else (0, 0)
        self._send("propulsion", {"left": left, "right": right}, "autonomous")
        if not self._still_safe():
            return
        if self._conveyor_on and self.now - self._conveyor_sent_ms >= self.cfg.conveyor_refresh_ms:
            if self._ok(self._send("conveyor", {"speed": self.cfg.conveyor_speed}, "autonomous")):
                self._conveyor_sent_ms = self.now
            if not self._still_safe():
                return
        if self._conveyor_stop_since is not None:
            self._confirm_conveyor_stop()
            if self.state not in AUTONOMOUS or not self._still_safe():
                return
        if n.obstacle:
            if self.tel.wing_state in WINGS_MOVING and self._ok(self._send("wings", {"action": "stop"}, "autonomous")):
                self._close_wings = True        # finish closing once the obstacle has gone
                self._log("WINGS_STOPPED", "obstacle")
        elif self._close_wings and self._ok(self._send("wings", {"action": "close"}, "autonomous")):
            self._close_wings = False
            self._log("WINGS_CLOSE_REQUESTED", "accepted by P5")

    def _confirm_conveyor_stop(self):
        t = self.tel
        if t.timestamp_ms > self._conveyor_stop_since and t.conveyor == 0 and t.conveyor_state == "STOPPED":
            self._conveyor_stop_since = None
            self._log("CONVEYOR_STOP_CONFIRMED", "zero output reported")
        elif self.now - self._conveyor_stop_since >= self.cfg.stop_confirm_ms:
            self._go(S.SAFE_STOP, "CONVEYOR_STOP_NOT_CONFIRMED")
        else:
            self._send("conveyor", {"speed": 0}, "autonomous")
