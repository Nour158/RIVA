"""P5 fake MCU by Jaslim. Extracted verbatim from his notebook by tools/extract_p5.py.
DO NOT EDIT: P5 owns this code. Simulation only.
"""
from dataclasses import dataclass, asdict, field
from typing import Optional
import json
import math
import zlib

# All times use one deterministic monotonic simulation clock (milliseconds).
class SimClock:
    def __init__(self):
        self.now_ms = 0

    def advance(self, ms):
        if type(ms) is not int or ms < 0:
            raise ValueError("Clock advances by nonnegative integer milliseconds")
        self.now_ms += ms

@dataclass(frozen=True)
class Config:
    # Illustrative simulation values; NOT verified hardware specifications.
    heartbeat_timeout_ms: int = 1000
    propulsion_timeout_ms: int = 400
    conveyor_timeout_ms: int = 700
    max_message_age_ms: int = 500
    sensor_timeout_ms: int = 250  # simulated only; invalid at age >= timeout
    wing_timeout_ms: int = 1500
    lock_timeout_ms: int = 500
    unlock_timeout_ms: int = 500
    output_limit: float = 0.65
    reversible_propulsion: bool = True
    mock_esc_neutral: int = 0
    mock_esc_forward_max: int = 1000
    mock_esc_reverse_min: int = -1000
    critical_battery_v: float = 11.0
    thruster_overcurrent_a: float = 15.0
    wing_overcurrent_a: float = 4.0
    conveyor_jam_a: float = 3.0
    conveyor_hard_overcurrent_a: float = 7.0
    jam_detect_ms: int = 150
    recovery_ms: int = 200
    max_jam_retries: int = 2
    reverse_recovery_supported: bool = False
    recovery_speed: float = 0.25
    conveyor_requires_locked_wings: bool = True

    def __post_init__(self):
        for name in ("heartbeat_timeout_ms", "propulsion_timeout_ms",
                     "conveyor_timeout_ms", "max_message_age_ms",
                     "wing_timeout_ms", "lock_timeout_ms", "unlock_timeout_ms",
                     "sensor_timeout_ms",
                     "jam_detect_ms", "recovery_ms"):
            if type(getattr(self, name)) is not int or getattr(self, name) <= 0:
                raise ValueError(name + " must be a positive integer")
        for name in ("reversible_propulsion", "reverse_recovery_supported",
                     "conveyor_requires_locked_wings"):
            if type(getattr(self, name)) is not bool:
                raise ValueError(name + " must be boolean")
        if not 0 < self.output_limit <= 1 or not 0 < self.recovery_speed <= 1:
            raise ValueError("Output limits must be in (0,1]")
        if type(self.max_jam_retries) is not int or self.max_jam_retries < 0:
            raise ValueError("Retries must be a nonnegative integer")
        thresholds = (self.critical_battery_v, self.thruster_overcurrent_a,
                      self.wing_overcurrent_a, self.conveyor_jam_a,
                      self.conveyor_hard_overcurrent_a)
        if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in thresholds):
            raise ValueError("Thresholds must be positive finite numbers")
        if self.conveyor_hard_overcurrent_a <= self.conveyor_jam_a:
            raise ValueError("Hard overcurrent must exceed jam threshold")
        if not self.mock_esc_reverse_min < self.mock_esc_neutral < self.mock_esc_forward_max:
            raise ValueError("Invalid mock ESC range")

@dataclass
class WingSensors:
    is_open: bool = False
    is_closed: bool = True
    locked: bool = False
    current_a: float = 0.0

@dataclass
class Sensors:
    estop: bool = False
    leak: bool = False
    driver_fault: bool = False
    battery_v: float = 12.4
    bin_full: bool = False
    left_thruster_a: float = 0.0
    right_thruster_a: float = 0.0
    conveyor_a: float = 0.0
    left_wing: WingSensors = field(default_factory=WingSensors)
    right_wing: WingSensors = field(default_factory=WingSensors)

@dataclass
class Outputs:
    left: float = 0.0
    right: float = 0.0
    left_esc_mock: int = 0
    right_esc_mock: int = 0
    left_wing: int = 0        # +1 open; -1 close; 0 stop
    right_wing: int = 0
    left_lock: str = "OFF"    # OFF / LOCK / UNLOCK
    right_lock: str = "OFF"
    conveyor: float = 0.0   # normalized; negative only for supported recovery

def number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False

def in_range(value, low, high):
    return number(value) and low <= value <= high

def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")

# Fixed channel registry. Only bin_full is a local conveyor interlock.
BOOL_CHANNELS = (
    "estop", "leak", "driver_fault", "bin_full",
    "left_wing.is_open", "left_wing.is_closed", "left_wing.locked",
    "right_wing.is_open", "right_wing.is_closed", "right_wing.locked",
)
CURRENT_CHANNELS = (
    "left_thruster_a", "right_thruster_a", "conveyor_a",
    "left_wing.current_a", "right_wing.current_a",
)
SENSOR_CHANNELS = BOOL_CHANNELS + ("battery_v",) + CURRENT_CHANNELS
_AUTO_TIMESTAMP = object()


# Framing: one UTF-8 JSON envelope per LF. CRC32 covers the canonical payload bytes.
def encode_frame(payload):
    return canonical({"payload": payload, "crc32": f"{zlib.crc32(canonical(payload)) & 0xffffffff:08x}"}) + b"\n"

def _unique_pairs(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError("Duplicate JSON key")
        obj[key] = value
    return obj

def _reject_constant(value):
    raise ValueError("Invalid JSON constant")

def decode_frame(frame):
    if not isinstance(frame, bytes) or not frame.endswith(b"\n") or len(frame) > 4096:
        raise ValueError("FRAMING")
    try:
        env = json.loads(frame.decode("utf-8"), object_pairs_hook=_unique_pairs,
                         parse_constant=_reject_constant)
        if type(env) is not dict or set(env) != {"payload", "crc32"}:
            raise ValueError("Envelope fields")
        p = env["payload"]
        if type(p) is not dict or type(env["crc32"]) is not str:
            raise ValueError("Envelope types")
        if env["crc32"] != f"{zlib.crc32(canonical(p)) & 0xffffffff:08x}":
            raise ValueError("CRC")
    except (ValueError, UnicodeError, TypeError, OverflowError, RecursionError) as e:
        raise ValueError("CRC" if str(e) == "CRC" else "MALFORMED") from e
    return p

REQUIRED = {"version", "session", "seq", "timestamp_ms", "source", "kind", "data"}
SYSTEM_KINDS = {"heartbeat", "arm", "disarm", "reset", "set_mode", "status"}
ACTUATOR_KINDS = {"propulsion", "wings", "conveyor"}

def validate_payload(p):
    if set(p) != REQUIRED:
        return "FIELDS"
    if type(p["version"]) is not int or p["version"] != 1:
        return "VERSION"
    if type(p["session"]) is not str or not p["session"] or len(p["session"]) > 64:
        return "SESSION"
    if type(p["seq"]) is not int or not 0 <= p["seq"] <= 2**63 - 1:
        return "SEQUENCE"
    if type(p["timestamp_ms"]) is not int or p["timestamp_ms"] < 0:
        return "TIMESTAMP"
    kind, source, d = p["kind"], p["source"], p["data"]
    if type(kind) is not str or type(source) is not str or type(d) is not dict:
        return "TYPES"
    if kind in SYSTEM_KINDS:
        if source != "system":
            return "SOURCE"
        if kind == "set_mode":
            if set(d) != {"mode"} or d["mode"] not in ("manual", "autonomous"):
                return "MODE"
        elif d:
            return "DATA"
    elif kind in ACTUATOR_KINDS:
        if source not in ("manual", "autonomous"):
            return "SOURCE"
        if kind == "propulsion":
            if set(d) != {"left", "right"} or not all(in_range(v, -1, 1) for v in d.values()):
                return "RANGE"
        elif kind == "wings":
            if set(d) != {"action"} or d["action"] not in ("open", "close", "stop"):
                return "ACTION"
        elif kind == "conveyor":
            if set(d) != {"speed"} or not in_range(d["speed"], 0, 1):
                return "RANGE"
    else:
        return "UNKNOWN_COMMAND"
    return None


class FakeMCU:
    """Hardware-independent controller. tick() is the non-blocking control loop."""
    def __init__(self, clock, config=None, sensors=None):
        self.clock = clock
        self.cfg = config or Config()
        self.s = sensors if sensors is not None else Sensors()
        # Legacy direct assignments represent continuously sampled mock inputs.
        # Explicit injection opts that channel into timestamped/validity-controlled mode.
        self._sample_at = {name: clock.now_ms for name in SENSOR_CHANNELS}
        self._declared_valid = {name: True for name in SENSOR_CHANNELS}
        self._explicit_samples = set()
        self.o = Outputs()
        self.armed = False
        self.connected = False
        self.mode = "autonomous"
        self.faults = set()
        self.session = None
        self._session_number = 0
        self.last_seq = -1
        self.heartbeat_at = None
        self.propulsion_at = None
        self.conveyor_at = None
        self.wing_state = "CLOSED" if all(
            self._raw_sensor(side + ".is_closed") is True
            for side in ("left_wing", "right_wing")) else "STOPPED"
        self.wing_deadline = None
        self.conveyor_state = "STOPPED"
        self.jam_retries = 0
        self.jam_since = None
        self.recovery_until = None
        self.conveyor_request = 0.0
        self.events = []
        self._neutral_propulsion()

    @property
    def now(self):
        return self.clock.now_ms

    def log(self, event, detail=""):
        self.events.append({"timestamp_ms": self.now, "event": event, "detail": detail})

    def _neutral_propulsion(self):
        self.o.left = self.o.right = 0.0
        self.o.left_esc_mock = self.o.right_esc_mock = self.cfg.mock_esc_neutral
        self.propulsion_at = None

    def _stop_wings(self, state="STOPPED"):
        self.o.left_wing = self.o.right_wing = 0
        self.o.left_lock = self.o.right_lock = "OFF"
        self.wing_deadline = None
        self.wing_state = state

    def _stop_conveyor(self, state="STOPPED"):
        self.o.conveyor = 0.0
        self.conveyor_request = 0.0
        self.conveyor_at = None
        self.jam_since = self.recovery_until = None
        if self.conveyor_state != "JAM_LOCKOUT":
            self.conveyor_state = state

    def _stop_all(self):
        self._neutral_propulsion()
        if self.wing_state not in ("FAULT", "OPEN_LOCKED", "CLOSED"):
            self._stop_wings()
        else:
            self._stop_wings(self.wing_state)
        self._stop_conveyor()

    def trip(self, reason):
        if reason not in self.faults:
            self.faults.add(reason)
            self.log("FAULT_LATCHED", reason)
        self.armed = False
        if reason == "INVALID_WING_FEEDBACK":
            # Do not claim a known mechanical state when feedback is unusable.
            self._stop_wings("FAULT")
        self._stop_all()

    def connect(self):
        # In production a boot/session nonce must be negotiated with the host.
        if self.connected and self.armed:
            self.trip("COMM_LOSS")
        self._stop_all()
        self.armed = False
        self.connected = True
        self._session_number += 1
        self.session = f"sim-{self._session_number}"
        self.last_seq = -1
        self.heartbeat_at = None
        self.mode = "autonomous"
        self.log("CONNECTED", self.session)
        return self.session

    def disconnect(self):
        if self.armed:
            self.trip("COMM_LOSS")
        self.armed = False
        self.connected = False
        self._stop_all()
        self.heartbeat_at = None
        self.log("DISCONNECTED")

    def heartbeat_ok(self):
        return self.connected and self.heartbeat_at is not None and self.now - self.heartbeat_at < self.cfg.heartbeat_timeout_ms

    def _raw_sensor(self, name):
        parent, _, leaf = name.rpartition(".")
        obj = getattr(self.s, parent, None) if parent else self.s
        # A missing/malformed wing object is an invalid input, not a crash.
        return getattr(obj, leaf, None)

    def set_sensor(self, name, value, *, timestamp_ms=_AUTO_TIMESTAMP, valid=True):
        """Inject one simulated acquisition. Explicit channels do not auto-refresh.

        Timestamp omitted means acquired now. Explicit None, future time or
        malformed metadata is invalid; a stale sample is never refreshed by tick().
        Call tick() (or send a request) to evaluate safety immediately.
        """
        if name not in SENSOR_CHANNELS:
            raise ValueError("Unknown sensor channel")
        parent, _, leaf = name.rpartition(".")
        if parent:
            if not isinstance(getattr(self.s, parent, None), WingSensors):
                setattr(self.s, parent, WingSensors(None, None, None, None))
            setattr(getattr(self.s, parent), leaf, value)
        else:
            setattr(self.s, leaf, value)
        self._explicit_samples.add(name)
        ts = self.now if timestamp_ms is _AUTO_TIMESTAMP else timestamp_ms
        # Reject invalid/future acquisition times permanently for this sample.
        # A future-dated reading must not become valid merely as time advances.
        self._sample_at[name] = ts if type(ts) is int and 0 <= ts <= self.now else None
        self._declared_valid[name] = valid

    def resume_simulated_sensor(self, name):
        """Return a channel to continuous mock sampling (not fault reset/rearm)."""
        if name not in SENSOR_CHANNELS:
            raise ValueError("Unknown sensor channel")
        self._explicit_samples.discard(name)
        self._sample_at[name] = self.now
        self._declared_valid[name] = True

    def _refresh_simulated_inputs(self):
        for name in SENSOR_CHANNELS:
            if name not in self._explicit_samples:
                self._sample_at[name] = self.now
                self._declared_valid[name] = True

    def _sensor_reading(self, name):
        raw = self._raw_sensor(name)
        ts = self._sample_at[name]
        # Never serialize invalid metadata or payloads, including huge integers.
        timestamp_ok = type(ts) is int and 0 <= ts <= self.now
        age = self.now - ts if timestamp_ok else None
        if not timestamp_ok:
            quality = "INVALID_TIMESTAMP"
        elif self._declared_valid[name] is not True:
            quality = "DECLARED_INVALID"
        elif raw is None:
            quality = "UNKNOWN"
        elif name in BOOL_CHANNELS and type(raw) is not bool:
            quality = "INVALID_TYPE"
        elif name not in BOOL_CHANNELS and type(raw) not in (int, float):
            quality = "INVALID_TYPE"
        elif name not in BOOL_CHANNELS and not number(raw):
            quality = "NON_FINITE"
        elif name not in BOOL_CHANNELS and raw < 0:
            quality = "OUT_OF_RANGE"
        elif age >= self.cfg.sensor_timeout_ms:
            quality = "STALE"
        else:
            quality = "VALID"
        valid = quality == "VALID"
        # Numeric channels are reported in floating-point SI units, bounding
        # telemetry length even for unusually large finite integer injections.
        value = (raw if name in BOOL_CHANNELS else float(raw)) if valid else None
        return (value,
                {"valid": valid, "quality": quality,
                 "timestamp_ms": ts if timestamp_ok else None, "age_ms": age})

    def _sensor_valid(self, name):
        return self._sensor_reading(name)[1]["valid"]

    def _sensor_faults(self):
        c = self.cfg
        faults = []
        values = {}
        invalid = {
            "estop": "INVALID_ESTOP", "leak": "INVALID_LEAK",
            "driver_fault": "INVALID_DRIVER_FAULT", "battery_v": "INVALID_BATTERY",
        }
        for name in SENSOR_CHANNELS:
            value, meta = self._sensor_reading(name)
            values[name] = value
            if name == "bin_full" or meta["valid"]:
                continue
            code = ("INVALID_CURRENT" if name in CURRENT_CHANNELS else
                    invalid.get(name, "INVALID_WING_FEEDBACK"))
            faults.append(code)
            if meta["quality"] == "STALE":
                faults.append("STALE_CRITICAL_SENSOR")
        for name, code in (("estop", "ESTOP"), ("leak", "LEAK"),
                           ("driver_fault", "DRIVER_FAULT")):
            if values[name] is True:
                faults.append(code)
        if values["battery_v"] is not None and values["battery_v"] <= c.critical_battery_v:
            faults.append("BATTERY_CRITICAL")
        for name, limit, code in (
            ("left_thruster_a", c.thruster_overcurrent_a, "THRUSTER_OVERCURRENT"),
            ("right_thruster_a", c.thruster_overcurrent_a, "THRUSTER_OVERCURRENT"),
            ("left_wing.current_a", c.wing_overcurrent_a, "WING_OVERCURRENT"),
            ("right_wing.current_a", c.wing_overcurrent_a, "WING_OVERCURRENT"),
            ("conveyor_a", c.conveyor_hard_overcurrent_a, "CONVEYOR_OVERCURRENT"),
        ):
            if values[name] is not None and values[name] >= limit:
                faults.append(code)
        for side in ("left_wing", "right_wing"):
            op, cl, lock = (values[side + "." + key]
                            for key in ("is_open", "is_closed", "locked"))
            if op is True and cl is True:
                faults.append("WING_SWITCH_CONFLICT")
            if lock is True and op is False:
                faults.append("WING_LOCK_INCONSISTENT")
        return list(dict.fromkeys(faults))

    def wings_ready(self):
        return all(self._sensor_reading(side + "." + key)[0] is expected
                   for side in ("left_wing", "right_wing")
                   for key, expected in (("is_open", True), ("is_closed", False),
                                         ("locked", True)))

    def _conveyor_interlock(self):
        bin_value, meta = self._sensor_reading("bin_full")
        if not meta["valid"]:
            return "BIN_SENSOR_INVALID"
        if bin_value is True:
            return "BIN_FULL"
        if self.cfg.conveyor_requires_locked_wings and not self.wings_ready():
            return "WINGS_NOT_READY"
        return None

    def _esc(self, x):
        c = self.cfg
        end = c.mock_esc_forward_max if x >= 0 else c.mock_esc_reverse_min
        return round(c.mock_esc_neutral + abs(x) * (end - c.mock_esc_neutral))

    def _propulsion(self, left, right):
        c = self.cfg
        if not c.reversible_propulsion and min(left, right) < 0:
            return "FORWARD_ONLY"
        self.o.left = max(-c.output_limit, min(c.output_limit, left))
        self.o.right = max(-c.output_limit, min(c.output_limit, right))
        self.o.left_esc_mock = self._esc(self.o.left)
        self.o.right_esc_mock = self._esc(self.o.right)
        self.propulsion_at = self.now
        return "OK"

    def _start_wings(self, action):
        if action == "stop":
            self._stop_wings()
            return "OK"
        if action == "close":
            self._stop_conveyor()
        # Refreshing a request cannot extend its existing timeout.
        if self.wing_state in ("UNLOCKING_" + action.upper(), action.upper() + "ING") or (
            action == "open" and self.wing_state in ("OPENING", "LOCKING", "OPEN_LOCKED")
            and (self.wing_state != "OPEN_LOCKED" or self.wings_ready())):
            return "OK"
        if action == "close" and self.wing_state == "CLOSING":
            return "OK"
        if action == "close" and all(w.is_closed and not w.locked for w in (self.s.left_wing, self.s.right_wing)):
            self._stop_wings("CLOSED")
            return "OK"
        if self.wing_state in ("OPENING", "CLOSING", "LOCKING", "UNLOCKING_OPEN", "UNLOCKING_CLOSE"):
            return "WING_BUSY"
        if action == "open" and self.wings_ready():
            self._stop_wings("OPEN_LOCKED")
            return "OK"
        self._stop_wings("UNLOCKING_" + action.upper())
        self.wing_deadline = self.now + self.cfg.unlock_timeout_ms
        self.o.left_lock = self.o.right_lock = "UNLOCK"
        self._update_wings()
        return "OK" if not self.faults else "WING_FAULT"

    def _wing_fault(self, reason):
        self._stop_wings("FAULT")
        self.trip(reason)

    def _update_wings(self):
        l, r = self.s.left_wing, self.s.right_wing
        c, state = self.cfg, self.wing_state
        if state == "OPEN_LOCKED" and not self.wings_ready():
            self._wing_fault("WING_LOCK_LOST")
            return
        # Half-open phase interval: feedback must be evaluated strictly BEFORE
        # deadline. At equality or later, timeout wins even if feedback is present.
        if self.wing_deadline is not None and self.now >= self.wing_deadline:
            reason = ("WING_UNLOCK_TIMEOUT" if state.startswith("UNLOCKING_") else
                      "WING_LOCK_TIMEOUT" if state == "LOCKING" else "WING_MOTION_TIMEOUT")
            self._wing_fault(reason)
            return
        if state.startswith("UNLOCKING_"):
            if not l.locked and not r.locked:
                self.o.left_lock = self.o.right_lock = "OFF"
                self.wing_state = "OPENING" if state.endswith("OPEN") else "CLOSING"
                self.wing_deadline = self.now + c.wing_timeout_ms
                state = self.wing_state
        if state in ("OPENING", "CLOSING"):
            if l.locked or r.locked:
                self._wing_fault("WING_LOCK_DURING_MOTION")
                return
            opening = state == "OPENING"
            reached = (l.is_open, r.is_open) if opening else (l.is_closed, r.is_closed)
            if all(reached):
                self.o.left_wing = self.o.right_wing = 0
                if opening:
                    self.wing_state = "LOCKING"
                    self.wing_deadline = self.now + c.lock_timeout_ms
                    self.o.left_lock = self.o.right_lock = "LOCK"
                else:
                    self._stop_wings("CLOSED")
            else:
                direction = 1 if opening else -1
                self.o.left_wing = 0 if reached[0] else direction
                self.o.right_wing = 0 if reached[1] else direction
        elif state == "LOCKING":
            if not l.is_open or not r.is_open:
                self._wing_fault("WING_OPEN_LOST")
            elif self.wings_ready():
                self._stop_wings("OPEN_LOCKED")
            else:
                self.o.left_lock = "OFF" if l.locked else "LOCK"
                self.o.right_lock = "OFF" if r.locked else "LOCK"

    def _command_conveyor(self, speed):
        if speed == 0:
            self._stop_conveyor()
            return "OK"
        if self.conveyor_state == "JAM_LOCKOUT":
            return "JAM_LOCKOUT"
        interlock = self._conveyor_interlock()
        if interlock:
            return interlock
        self.conveyor_request = speed
        self.conveyor_at = self.now
        if self.conveyor_state != "RECOVERY":
            self.conveyor_state = "RUNNING"
            self.o.conveyor = speed
        return "OK"

    def _update_conveyor(self):
        c = self.cfg
        interlock = self._conveyor_interlock()
        if interlock:
            if self.conveyor_state in ("RUNNING", "RECOVERY"):
                self.log("CONVEYOR_INTERLOCK", interlock)
                # Also clears lease, recovery timer and stored request.
                self._stop_conveyor()
            return
        if self.conveyor_at is not None and self.now - self.conveyor_at >= c.conveyor_timeout_ms:
            self.log("COMMAND_TIMEOUT", "conveyor")
            self._stop_conveyor()
            return
        if self.conveyor_state == "RECOVERY":
            if self.now >= self.recovery_until:
                self.conveyor_state = "RUNNING"
                self.o.conveyor = self.conveyor_request
                self.jam_since = None
            return
        if self.conveyor_state != "RUNNING":
            return
        if self.s.conveyor_a < c.conveyor_jam_a:
            self.jam_since = None
            return
        if self.jam_since is None:
            self.jam_since = self.now
        elif self.now - self.jam_since >= c.jam_detect_ms:
            if self.jam_retries >= c.max_jam_retries:
                self.conveyor_state = "JAM_LOCKOUT"
                self._stop_conveyor("JAM_LOCKOUT")
                self.trip("CONVEYOR_JAM_LOCKOUT")
            else:
                self.jam_retries += 1
                self.conveyor_state = "RECOVERY"
                self.recovery_until = self.now + c.recovery_ms
                self.o.conveyor = -c.recovery_speed if c.reverse_recovery_supported else 0.0
                self.log("JAM_RECOVERY", f"attempt {self.jam_retries}")
                self.jam_since = None

    def tick(self):
        self._refresh_simulated_inputs()
        for reason in self._sensor_faults():
            self.trip(reason)
        if self.armed and not self.heartbeat_ok():
            self.trip("WATCHDOG")
        if not self.armed or self.faults:
            self._stop_all()
            return
        if self.propulsion_at is not None and self.now - self.propulsion_at >= self.cfg.propulsion_timeout_ms:
            self._neutral_propulsion()
            self.log("COMMAND_TIMEOUT", "propulsion")
        self._update_wings()
        if self.armed:
            self._update_conveyor()

    def status(self):
        # Preserve the original nested sensor values; supplement them with
        # per-channel quality. Invalid/stale readings are null, never healthy defaults.
        sensors, quality = {}, {}
        for name in SENSOR_CHANNELS:
            value, meta = self._sensor_reading(name)
            parent, _, leaf = name.rpartition(".")
            if parent:
                sensors.setdefault(parent, {})[leaf] = value
            else:
                sensors[leaf] = value
            quality[name] = meta
        return {"version": 1, "timestamp_ms": self.now, "source": "fake_mcu",
                "quality": "SIMULATED", "valid": self.connected,
                "session": self.session, "last_seq": self.last_seq,
                "connected": self.connected, "armed": self.armed,
                "heartbeat_ok": self.heartbeat_ok(), "mode": self.mode,
                "faults": sorted(self.faults), "wing_state": self.wing_state,
                "conveyor_state": self.conveyor_state, "jam_retries": self.jam_retries,
                "conveyor_interlock": self._conveyor_interlock(),
                "sensors": sensors, "sensor_quality": quality,
                "sensors_valid": all(q["valid"] for q in quality.values()),
                "outputs": asdict(self.o)}

    def _reply(self, seq, reason):
        return {"version": 1, "kind": "ack", "session": self.session,
                "timestamp_ms": self.now, "seq": seq,
                "accepted": reason == "OK", "reason": reason,
                "status": self.status()}

    def receive(self, frame):
        self.tick()
        try:
            p = decode_frame(frame)
        except ValueError as e:
            return self._reply(None, str(e))
        error = validate_payload(p)
        seq = p.get("seq") if type(p.get("seq")) is int and 0 <= p["seq"] <= 2**63-1 else None
        if error:
            return self._reply(seq, error)
        if not self.connected or p["session"] != self.session:
            return self._reply(seq, "SESSION")
        if seq <= self.last_seq:
            return self._reply(seq, "DUPLICATE_OR_OLD_SEQUENCE")
        age = self.now - p["timestamp_ms"]
        if not 0 <= age <= self.cfg.max_message_age_ms:
            return self._reply(seq, "STALE_OR_FUTURE")
        self.last_seq = seq
        kind, data = p["kind"], p["data"]
        reason = "OK"
        if kind == "heartbeat":
            self.heartbeat_at = self.now
        elif kind == "status":
            pass
        elif kind == "disarm":
            self.armed = False
            self._stop_all()
            self.log("DISARMED")
        elif kind == "reset":
            if self.armed:
                reason = "DISARM_FIRST"
            elif self._sensor_faults() or self.s.conveyor_a >= self.cfg.conveyor_jam_a:
                reason = "FAULT_STILL_PRESENT"
            elif not self.heartbeat_ok():
                reason = "NO_HEARTBEAT"
            else:
                self.faults.clear()
                self.jam_retries = 0
                self.conveyor_state = "STOPPED"
                self._stop_wings("OPEN_LOCKED" if self.wings_ready() else "STOPPED")
                self._stop_all()
                self.log("FAULT_RESET", "still disarmed")
        elif kind == "arm":
            if self.faults:
                reason = "FAULT_LATCHED"
            elif not self.heartbeat_ok():
                reason = "NO_HEARTBEAT"
            else:
                if not self.armed:
                    self._stop_all()
                    self.armed = True
                    self.log("ARMED")
        elif kind == "set_mode":
            if self.mode != data["mode"]:
                self._stop_all()
                self.mode = data["mode"]
                self.log("MODE_CHANGED", self.mode)
        elif not self.armed or self.faults:
            reason = "NOT_ARMED"
        elif p["source"] != self.mode:
            reason = "MODE_REJECTED"
        elif kind == "propulsion":
            reason = self._propulsion(data["left"], data["right"])
        elif kind == "wings":
            reason = self._start_wings(data["action"])
        elif kind == "conveyor":
            reason = self._command_conveyor(data["speed"])
        self.tick()
        if reason == "OK" and kind in (ACTUATOR_KINDS | {"arm"}) and not self.armed:
            reason = "FAULT_LATCHED"
        return self._reply(seq, reason)


class FakeSerial:
    """Byte-stream loopback; no port, real ESP32, or third-party package required."""
    MAX_FRAME = 4096
    def __init__(self, mcu):
        self.mcu = mcu
        self.buffer = bytearray()
        self.discard = False
        self.session = mcu.connect()
        self.seq = 0

    def reconnect(self):
        self.buffer.clear()
        self.discard = False
        self.session = self.mcu.connect()
        self.seq = 0

    def close(self):
        self.buffer.clear()
        self.discard = False
        self.mcu.disconnect()

    def write(self, chunk):
        replies = []
        if not isinstance(chunk, (bytes, bytearray)):
            # API boundary: reject a non-byte chunk; do not splice partial frames.
            self.buffer.clear()
            self.discard = False
            self.mcu.tick()
            return [encode_frame(self.mcu._reply(None, "FRAMING"))]
        for byte in chunk:
            if self.discard:
                if byte == 10: self.discard = False
                continue
            self.buffer.append(byte)
            if len(self.buffer) > self.MAX_FRAME:
                self.buffer.clear()
                self.discard = byte != 10
                self.mcu.tick()
                replies.append(encode_frame(self.mcu._reply(None, "FRAME_TOO_LARGE")))
            elif byte == 10:
                replies.append(encode_frame(self.mcu.receive(bytes(self.buffer))))
                self.buffer.clear()
        return replies

    def frame(self, kind, data=None, source="system", **overrides):
        payload = {"version": 1, "session": self.session, "seq": self.seq,
                   "timestamp_ms": self.mcu.now, "source": source, "kind": kind,
                   "data": {} if data is None else data}
        self.seq += 1
        payload.update(overrides)
        return encode_frame(payload)

    def send(self, kind, data=None, source="system", **overrides):
        reply, = self.write(self.frame(kind, data, source, **overrides))
        return decode_frame(reply)

def new_system(config=None):
    clock = SimClock()
    mcu = FakeMCU(clock, config)
    link = FakeSerial(mcu)
    return clock, mcu, link

def arm(link):
    assert link.send("heartbeat")["accepted"]
    assert link.send("arm")["accepted"]

def simulate_wings_open(mcu, link):
    assert link.send("wings", {"action": "open"}, "autonomous")["accepted"]
    for w in (mcu.s.left_wing, mcu.s.right_wing):
        w.is_closed, w.is_open = False, True
    mcu.tick()
    for w in (mcu.s.left_wing, mcu.s.right_wing):
        w.locked = True
    mcu.tick()
    assert mcu.wing_state == "OPEN_LOCKED"
