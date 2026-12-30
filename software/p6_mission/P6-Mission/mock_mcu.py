"""P5 side of the simulation: an adapter around Jaslim's unmodified fake MCU, plus simulated sensors.

P5Adapter is the ONLY owner of the P5 link, so there is one session and one sequence-number stream.
"""
from __future__ import annotations

from typing import Optional

from interfaces import Ack, P5Telemetry
from vendor.p5_fake_mcu import new_system


class P5Adapter:
    def __init__(self, link):
        self._link = link
        self.link_up = True             # simulated cable/radio; False means frames are lost
        self.reply_lost = False         # P5 receives the command but its answer never arrives
        self.corrupt = None             # test hook: function(status) -> status
        self.corrupt_reply = None       # test hook: function(reply) -> reply
        self._telemetry: Optional[P5Telemetry] = None
        self._error: Optional[str] = None
        self.last_ack: Optional[Ack] = None

    def send(self, kind, data=None, source="system") -> Optional[Ack]:
        if not self.link_up:
            return None
        seq = self._link.seq
        try:
            reply = self._link.send(kind, data, source)
        except (ValueError, OverflowError):
            # P5 cannot encode a status holding NaN/inf. No usable reply counts as silence.
            return None
        if self.reply_lost:
            return None
        if self.corrupt_reply:
            reply = self.corrupt_reply(reply)
        try:
            ack = Ack.parse(reply, seq, self._link.session)
            status = reply.get("status")
            self._telemetry = P5Telemetry.parse(self.corrupt(status) if self.corrupt else status)
        except ValueError as exc:
            self._error = str(exc)      # a damaged reply confirms nothing, not even the command
            return None
        self._error, self.last_ack = None, ack
        return ack

    def telemetry(self):
        return self._telemetry

    def telemetry_error(self):
        return self._error


class SimulatedActuators:
    """Moves the simulated switches, locks and currents in response to P5 outputs."""
    WING_TRAVEL_MS = 800
    LOCK_MS = 100

    def __init__(self, mcu, battery_v=13.0):
        self.mcu = mcu
        self.position = [0.0, 0.0]
        self.lock_timer = [0, 0]
        self.jam = self.wing_stuck = self.lock_failure = False
        mcu.s.battery_v = battery_v

    def update(self, dt_ms):
        s, o = self.mcu.s, self.mcu.o
        drives, locks = (o.left_wing, o.right_wing), (o.left_lock, o.right_lock)
        for i, wing in enumerate((s.left_wing, s.right_wing)):
            if not self.wing_stuck:
                self.position[i] = min(1.0, max(0.0, self.position[i] + drives[i] * dt_ms / self.WING_TRAVEL_MS))
            wing.is_open, wing.is_closed = self.position[i] >= 1, self.position[i] <= 0
            wing.current_a = 1.0 if drives[i] else 0.0
            self.lock_timer[i] = self.lock_timer[i] + dt_ms if locks[i] != "OFF" else 0
            if self.lock_timer[i] >= self.LOCK_MS:
                if locks[i] == "UNLOCK":
                    wing.locked = False
                elif not self.lock_failure:
                    wing.locked = True
        s.left_thruster_a, s.right_thruster_a = 8 * abs(o.left), 8 * abs(o.right)
        s.conveyor_a = 3.5 if self.jam else (0.8 if o.conveyor else 0.0)


def new_p5():
    clock, mcu, link = new_system()
    return clock, mcu, P5Adapter(link)
