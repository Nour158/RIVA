"""P6 interfaces: mission configuration and the messages shared with P4, P5 and Team A.

No ROS, Streamlit or hardware dependency. All times are integer milliseconds on one shared clock.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, fields
from enum import Enum
from pathlib import Path
from typing import Any, Optional, Protocol


class State(str, Enum):
    IDLE = "IDLE"
    PREFLIGHT = "PREFLIGHT"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    COLLECT = "COLLECT"
    RETURN = "RETURN"
    MANUAL = "MANUAL"
    SAFE_STOP = "SAFE_STOP"
    FAULT = "FAULT"


def is_number(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:       # an integer too large for a float
        return False


def is_count(value: Any) -> bool:
    return type(value) is int and 0 <= value <= 2 ** 63 - 1


@dataclass(frozen=True)
class MissionConfig:
    tick_ms: int
    heartbeat_period_ms: int
    conveyor_refresh_ms: int
    telemetry_max_age_ms: int
    nav_max_age_ms: int
    vision_max_age_ms: int
    vision_silence_ms: int
    min_confidence: float
    persistence_frames: int
    persistence_max_gap_ms: int
    target_loss_ms: int
    ignored_target_ms: int
    preflight_timeout_ms: int
    arm_wait_timeout_ms: int
    approach_timeout_ms: int
    wing_confirm_timeout_ms: int
    conveyor_confirm_timeout_ms: int
    collection_timeout_ms: int
    collect_blind_creep_ms: int
    conveyor_clear_ms: int
    return_timeout_ms: int
    obstacle_timeout_ms: int
    stop_confirm_ms: int
    manual_drive_hold_ms: int
    max_consecutive_rejections: int
    conveyor_speed: float
    battery_preflight_v: float
    battery_return_v: float
    battery_return_persist_ms: int
    battery_min_for_return_v: float
    battery_stop_v: float
    allowed_labels: tuple

    def __post_init__(self):
        if not self.allowed_labels or not all(type(v) is str and v for v in self.allowed_labels):
            raise ValueError("allowed_labels must list at least one class name")
        for f in fields(self):
            if f.name == "allowed_labels":
                continue
            value = getattr(self, f.name)
            if not is_number(value) or value <= 0:
                raise ValueError(f"{f.name} must be a positive number")
            if f.type == "int" and type(value) is not int:
                raise ValueError(f"{f.name} must be an integer")
        if self.min_confidence > 1 or self.conveyor_speed > 1:
            raise ValueError("min_confidence and conveyor_speed must be at most 1")
        if not (self.battery_stop_v < self.battery_min_for_return_v
                < self.battery_return_v < self.battery_preflight_v):
            raise ValueError("Battery thresholds must rise: stop < min_for_return < return < preflight")

    @classmethod
    def load(cls, path: Optional[Path] = None, **overrides) -> "MissionConfig":
        path = path or Path(__file__).with_name("config.json")
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        raw = {k: v for k, v in raw.items() if not k.startswith("_")}
        raw.update(overrides)
        raw["allowed_labels"] = tuple(str(v).casefold() for v in raw["allowed_labels"])
        return cls(**raw)


# ---------------------------------------------------------------- P4 -> P6
@dataclass(frozen=True)
class VisionObservation:
    """Andrew's V0.2 selected-target fields, plus the source timestamp still being agreed."""
    valid: bool
    track_id: Optional[int]
    label: Optional[str]
    confidence: Optional[float]
    bbox_xywh: Optional[tuple]
    horizontal_error: Optional[float]
    aligned: bool
    frame_width: Optional[int]
    frame_height: Optional[int]
    frame_index: Optional[int]
    source_timestamp_ms: Optional[int]   # NOT supplied by P4 V0.2 today
    simulated: bool = True

    @classmethod
    def from_p4(cls, target: dict, source_timestamp_ms: Optional[int], simulated: bool) -> "VisionObservation":
        """Wrap P4 Target.to_dict(). The caller must supply the acquisition time; it is never invented here."""
        names = ("valid", "track_id", "label", "confidence", "bbox_xywh", "horizontal_error",
                 "aligned", "frame_width", "frame_height", "frame_index")
        if not isinstance(target, dict):
            raise ValueError("P4 observation must be a dictionary")
        missing = [n for n in names if n not in target]
        if missing:
            raise ValueError(f"P4 observation is missing fields: {missing}")
        return cls(**{n: target[n] for n in names},
                   source_timestamp_ms=source_timestamp_ms, simulated=simulated)

    def problem(self) -> Optional[str]:
        """Return why this message is malformed, or None. A valid=False frame can be well formed."""
        if type(self.valid) is not bool:
            return "BAD_VALID_FLAG"
        if type(self.aligned) is not bool:
            return "BAD_ALIGNED_FLAG"
        if not is_count(self.source_timestamp_ms):
            return "NO_TIMESTAMP"
        if not is_count(self.frame_index):
            return "BAD_FRAME_INDEX"
        if not all(is_count(v) and v > 0 for v in (self.frame_width, self.frame_height)):
            return "BAD_FRAME_SIZE"
        if not self.valid:
            return None
        if not is_count(self.track_id):
            return "BAD_TRACK_ID"
        if type(self.label) is not str or not self.label:
            return "BAD_LABEL"
        if not is_number(self.confidence) or not 0 <= self.confidence <= 1:
            return "BAD_CONFIDENCE"
        box = self.bbox_xywh
        if not isinstance(box, (tuple, list)) or len(box) != 4 or not all(map(is_number, box)) \
                or box[2] <= 0 or box[3] <= 0:
            return "BAD_BBOX"
        # P4 clips boxes to the image; one pixel allows for rounding.
        if box[0] < -1 or box[1] < -1 or box[0] + box[2] > self.frame_width + 1 \
                or box[1] + box[3] > self.frame_height + 1:
            return "BBOX_OUT_OF_FRAME"
        if not is_number(self.horizontal_error) or abs(self.horizontal_error) > 1:
            return "BAD_HORIZONTAL_ERROR"
        half = self.frame_width / 2
        if abs((box[0] + box[2] / 2 - half) / half - self.horizontal_error) > 0.02:
            return "ERROR_BBOX_MISMATCH"
        return None


# ---------------------------------------------------------------- P6 <-> Team A
@dataclass(frozen=True)
class NavRequest:
    """High-level request. P6 never computes heading PID or motor mixing."""
    request_id: int
    kind: str                       # HOLD / SEARCH / APPROACH / COLLECT / RETURN
    timestamp_ms: int
    reason: str = ""
    target_track_id: Optional[int] = None
    horizontal_error: Optional[float] = None


@dataclass(frozen=True)
class NavStatus:
    timestamp_ms: int
    active_request_id: Optional[int]
    localization_valid: bool
    propulsion_available: bool
    obstacle: bool
    collection_ready: bool          # Team A says the target is at the intake
    home_reached: bool
    left_request: float             # already mixed by Team A, normalized -1..1
    right_request: float
    x_m: float
    y_m: float
    heading_rad: float
    waypoint_index: int = 0
    simulated: bool = True

    def problem(self) -> Optional[str]:
        if type(self.timestamp_ms) is not int:
            return "NAV_BAD_TIMESTAMP"
        flags = (self.localization_valid, self.propulsion_available, self.obstacle,
                 self.collection_ready, self.home_reached)
        if any(type(f) is not bool for f in flags):
            return "NAV_BAD_FLAGS"
        if not all(is_number(v) and abs(v) <= 1 for v in (self.left_request, self.right_request)):
            return "NAV_BAD_MOTOR_REQUEST"
        if self.active_request_id is not None and type(self.active_request_id) is not int:
            return "NAV_BAD_REQUEST_ID"
        if self.localization_valid and not all(map(is_number, (self.x_m, self.y_m, self.heading_rad))):
            return "NAV_BAD_POSE"
        return None


class NavigationPort(Protocol):
    def request(self, req: NavRequest) -> None: ...
    def status(self) -> Optional[NavStatus]: ...


# ---------------------------------------------------------------- intake sensor -> P6
@dataclass(frozen=True)
class CollectionEvent:
    """Explicit item-passed-intake feedback. Rev G and P5 have no such sensor yet: simulated only."""
    event_id: str
    timestamp_ms: int
    simulated: bool = True


# ---------------------------------------------------------------- P5 -> P6
@dataclass(frozen=True)
class Ack:
    accepted: bool
    reason: str

    @classmethod
    def parse(cls, reply: Any, seq: int, session: str) -> "Ack":
        """Check that this is P5's well-formed answer to exactly this command."""
        if not isinstance(reply, dict) or reply.get("kind") != "ack" or reply.get("version") != 1:
            raise ValueError("BAD_ACK FORMAT")
        accepted, reason = reply.get("accepted"), reply.get("reason")
        if type(accepted) is not bool or type(reason) is not str or accepted != (reason == "OK"):
            raise ValueError("BAD_ACK RESULT")
        # P5 answers an unreadable frame with seq null; that can only ever be a rejection.
        if reply.get("session") != session or (reply.get("seq") != seq and (accepted or reply.get("seq") is not None)):
            raise ValueError("BAD_ACK IDENTITY")
        return cls(accepted, reason)


WING_STATES = {"CLOSED", "STOPPED", "OPENING", "CLOSING", "LOCKING", "UNLOCKING_OPEN",
               "UNLOCKING_CLOSE", "OPEN_LOCKED", "FAULT"}
WINGS_MOVING = {"OPENING", "CLOSING", "LOCKING", "UNLOCKING_OPEN", "UNLOCKING_CLOSE"}
CONVEYOR_STATES = {"STOPPED", "RUNNING", "RECOVERY", "JAM_LOCKOUT"}
SAFETY_FLAGS = ("estop", "leak", "driver_fault")
WING_CHANNELS = tuple(f"{side}.{key}" for side in ("left_wing", "right_wing") for key in ("is_open", "is_closed", "locked"))
BOOL_CHANNELS = SAFETY_FLAGS + ("bin_full",) + WING_CHANNELS
NUMBER_CHANNELS = ("battery_v", "left_thruster_a", "right_thruster_a", "conveyor_a",
                   "left_wing.current_a", "right_wing.current_a")
SENSOR_QUALITIES = {"VALID", "UNKNOWN", "INVALID_TYPE", "NON_FINITE", "OUT_OF_RANGE", "DECLARED_INVALID",
                    "INVALID_TIMESTAMP", "STALE"}
# Codes P5 uses today. An unknown code is still a fault; it is only marked so the operator notices.
KNOWN_FAULTS = {"ESTOP", "LEAK", "DRIVER_FAULT", "BATTERY_CRITICAL", "INVALID_CURRENT", "THRUSTER_OVERCURRENT",
                "WING_OVERCURRENT", "CONVEYOR_OVERCURRENT", "WING_SWITCH_CONFLICT", "WING_LOCK_INCONSISTENT",
                "COMM_LOSS", "WATCHDOG", "WING_LOCK_LOST", "WING_UNLOCK_TIMEOUT", "WING_LOCK_DURING_MOTION",
                "WING_MOTION_TIMEOUT", "WING_OPEN_LOST", "WING_LOCK_TIMEOUT", "CONVEYOR_JAM_LOCKOUT",
                "INVALID_ESTOP", "INVALID_LEAK", "INVALID_DRIVER_FAULT", "INVALID_BATTERY",
                "INVALID_WING_FEEDBACK", "STALE_CRITICAL_SENSOR"}


@dataclass(frozen=True)
class P5Telemetry:
    timestamp_ms: int
    armed: bool
    connected: bool
    heartbeat_ok: bool
    mode: str
    faults: tuple
    wing_state: str
    conveyor_state: str
    battery_v: Optional[float]      # None when P5 marks the reading unusable
    bin_full: Optional[bool]        # None when unusable; P5 then blocks only the conveyor
    wings_open_and_locked: bool     # from the switches, not from the command ACK
    left: float
    right: float
    conveyor: float
    wing_drive: tuple
    locks: tuple
    invalid_sensors: tuple          # (channel, quality) for every reading P5 marks unusable
    conveyor_interlock: Optional[str]
    active_safety_flags: tuple      # raw E-stop, leak and driver sensors, independent of latched faults
    raw: dict

    @property
    def outputs_neutral(self) -> bool:
        return self.left == self.right == self.conveyor == 0 and self.wing_drive == (0, 0) \
            and self.locks == ("OFF", "OFF")

    @property
    def invalid_critical_sensors(self) -> tuple:
        """Everything except the bin sensor is critical in P5's specification."""
        return tuple((n, q) for n, q in self.invalid_sensors if n != "bin_full")

    @classmethod
    def parse(cls, s: Any) -> "P5Telemetry":
        """Validate every field of a P5 status. Raises ValueError with a reason; extra fields are allowed."""
        def need(ok, reason):
            if not ok:
                raise ValueError(reason)
        try:
            sensors, out = s["sensors"], s["outputs"]
            wings = (sensors["left_wing"], sensors["right_wing"])
            values, invalid = cls._read_sensors(s, need)
            need(type(s["version"]) is int and s["version"] == 1, "VERSION")
            need(is_count(s["timestamp_ms"]), "TIMESTAMP")
            need(s["valid"] is True, "P5_MARKED_INVALID")
            need(all(type(s[k]) is str and s[k] for k in ("session", "source", "quality")), "IDENTITY")
            need(type(s["last_seq"]) is int and -1 <= s["last_seq"] <= 2 ** 63 - 1, "LAST_SEQ")
            need(is_count(s["jam_retries"]), "JAM_RETRIES")
            need(all(type(s[k]) is bool for k in ("armed", "connected", "heartbeat_ok")), "BAD_FLAGS")
            interlock = s["conveyor_interlock"]
            need(interlock is None or type(interlock) is str and interlock, "CONVEYOR_INTERLOCK")
            need(interlock is not None or values["bin_full"] is False, "CONVEYOR_INTERLOCK")
            need(all(is_number(out[k]) and abs(out[k]) <= 1 for k in ("left", "right", "conveyor")), "BAD_OUTPUT")
            need(all(type(out[k]) is int and abs(out[k]) <= 2 ** 31 for k in ("left_esc_mock", "right_esc_mock")), "BAD_OUTPUT")
            drives, locks = (out["left_wing"], out["right_wing"]), (out["left_lock"], out["right_lock"])
            need(all(type(d) is int and d in (-1, 0, 1) for d in drives), "BAD_WING_OUTPUT")
            need(all(type(k) is str and k in ("OFF", "LOCK", "UNLOCK") for k in locks), "BAD_LOCK_OUTPUT")
            need(type(s["mode"]) is str and s["mode"] in ("manual", "autonomous"), "MODE")
            need(s["wing_state"] in WING_STATES and s["conveyor_state"] in CONVEYOR_STATES, "UNKNOWN_SUBSYSTEM_STATE")
            faults = s["faults"]
            need(type(faults) is list and all(type(f) is str and f for f in faults)
                 and len(set(faults)) == len(faults), "FAULTS")
            return cls(s["timestamp_ms"], s["armed"], s["connected"], s["heartbeat_ok"], s["mode"],
                       tuple(faults), s["wing_state"], s["conveyor_state"], values["battery_v"], values["bin_full"],
                       all(w["is_open"] is True and w["locked"] is True and w["is_closed"] is False for w in wings),
                       out["left"], out["right"], out["conveyor"], drives, locks,
                       invalid, interlock, tuple(k.upper() for k in SAFETY_FLAGS if values[k] is True), s)
        except (KeyError, TypeError) as exc:
            raise ValueError(f"MISSING_OR_BAD_FIELD {exc}") from exc

    @staticmethod
    def _read_sensors(s, need) -> tuple[dict, tuple]:
        """Check each reading against its own quality record. Unusable must mean null, and null must mean unusable."""
        values, invalid = {}, []
        for name in BOOL_CHANNELS + NUMBER_CHANNELS:
            parent, _, leaf = name.rpartition(".")
            value = (s["sensors"][parent] if parent else s["sensors"])[leaf]
            q = s["sensor_quality"][name]
            stamp, age = q["timestamp_ms"], q["age_ms"]
            need(type(q["valid"]) is bool and type(q["quality"]) is str and q["quality"] in SENSOR_QUALITIES
                 and q["valid"] == (q["quality"] == "VALID"), f"SENSOR_QUALITY {name}")
            if q["valid"]:
                good = type(value) is bool if name in BOOL_CHANNELS else is_number(value) and value >= 0
                need(good and is_count(stamp) and is_count(age), f"BAD_SENSOR_VALUE {name}")
            else:
                need(value is None and all(v is None or is_count(v) for v in (stamp, age)), f"BAD_SENSOR_VALUE {name}")
                invalid.append((name, q["quality"]))
            values[name] = value
        need(type(s["sensors_valid"]) is bool and s["sensors_valid"] == (not invalid), "SENSORS_VALID")
        return values, tuple(invalid)


class ActuatorPort(Protocol):
    """What the mission manager needs from P5. send() returns None unless a well-formed reply arrived."""
    def send(self, kind: str, data: Optional[dict] = None, source: str = "system") -> Optional[Ack]: ...
    def telemetry(self) -> Optional[P5Telemetry]: ...
    def telemetry_error(self) -> Optional[str]: ...
