"""Record presentation videos of the P4 -> P6 -> P5 pond simulation. SIMULATION ONLY.

    python -m integration.render_demo --p6 P6-Mission --out new_folder

Detections are mock boxes computed from P6's simulated pond; no model runs. The tracking is the real P4
code, the mission logic is Mohanad's P6 and the actuator gate is Jaslim's P5 fake MCU, all unchanged.
Every scenario is checked while it is recorded; the results go to checks.json.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from integration import run_p6_replay as runner

W, H, FPS = 1280, 720, 10
BG, PANEL, WATER = (32, 26, 22), (48, 40, 34), (110, 80, 40)
WHITE, GREY, GREEN = (245, 245, 245), (170, 165, 160), (110, 210, 90)
AMBER, RED, CYAN = (40, 180, 250), (70, 70, 230), (230, 200, 60)
STATE_COLOUR = {"IDLE": GREY, "PREFLIGHT": AMBER, "SEARCH": CYAN, "APPROACH": AMBER, "COLLECT": GREEN,
                "RETURN": CYAN, "MANUAL": AMBER, "SAFE_STOP": RED, "FAULT": RED}
CAPTION = {"IDLE": "Idle and disarmed", "PREFLIGHT": "Preflight checks; nothing moves until armed",
           "SEARCH": "Searching along the simulated route",
           "APPROACH": "Target seen in 5 frames: approaching",
           "COLLECT": "Wings open and lock, then the conveyor runs",
           "RETURN": "Returning home", "SAFE_STOP": "Safe stop", "FAULT": "Fault: outputs neutral"}


class RecordingVision(runner.PondVision):
    boxes, target = (), None

    def observe(self, boxes, width, height, stamp_ms, delay_ms=0):
        self.boxes = list(boxes)
        self.target = super().observe(boxes, width, height, stamp_ms, delay_ms)
        return self.target


def text(img, s, x, y, scale=0.55, colour=WHITE, thick=1):
    cv2.putText(img, s, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)


def panel(img, x, y, w, h, title):
    cv2.rectangle(img, (x, y), (x + w, y + h), PANEL, -1)
    text(img, title, x + 12, y + 24, 0.55, GREY)


def pond_map(img, sim, trail, route, x, y, w, h):
    panel(img, x, y, w, h, "POND MAP (simulated)")
    cv2.rectangle(img, (x + 10, y + 36), (x + w - 10, y + h - 10), WATER, -1)
    scale = min((w - 40) / 18.0, (h - 60) / 13.0)

    def at(px, py):  # world metres -> pixels, x to the right, y up
        return int(x + 30 + (px + 1.5) * scale), int(y + h - 20 - (py + 2.5) * scale)

    for px, py in route:
        cv2.drawMarker(img, at(px, py), (190, 150, 100), cv2.MARKER_CROSS, 9, 1)
    for a, b in zip(trail, trail[1:]):
        cv2.line(img, at(*a), at(*b), (200, 200, 200), 1, cv2.LINE_AA)
    for item in sim.world.items:
        cv2.circle(img, at(item.x, item.y), 7, AMBER, -1, cv2.LINE_AA)
    b = sim.world
    nose = lambda angle, r: at(b.x + r * math.cos(b.heading + angle), b.y + r * math.sin(b.heading + angle))
    cv2.fillPoly(img, [np.array([nose(0, 0.7), nose(2.5, 0.5), nose(-2.5, 0.5)])], GREEN, cv2.LINE_AA)
    text(img, "boat", at(b.x, b.y)[0] + 10, at(b.x, b.y)[1] + 22, 0.45, GREEN)


def camera(img, vision, x, y, w, h):
    panel(img, x, y, w, h, "P4 CAMERA VIEW - MOCK detections, real P4 tracker")
    vw, vh = 480, 360
    view = np.full((480, 640, 3), WATER, np.uint8)
    view[:180] = (150, 130, 110)
    cv2.line(view, (320, 0), (320, 480), (180, 180, 180), 1)
    target = vision.target
    for d in vision.boxes:
        bx, by, bw, bh = map(int, d.bbox)
        # P4 clips boxes, so compare with a tolerance rather than exactly.
        chosen = bool(target and target.valid and np.allclose(d.bbox, target.bbox_xywh, atol=0.5))
        colour = GREEN if chosen else AMBER
        cv2.rectangle(view, (bx, by), (bx + bw, by + bh), colour, 4 if chosen else 2)
        if chosen:
            text(view, f"ID {target.track_id}  {target.label} {d.confidence:.2f}", bx - 20, by - 10, 0.8, colour, 2)
    left = x + (w - vw) // 2
    img[y + 36:y + 36 + vh, left:left + vw] = cv2.resize(view, (vw, vh))
    if target and target.valid:
        line = f"target ID {target.track_id}  error {target.horizontal_error:+.2f}  ({target.status})"
    else:
        line = f"no target ({target.status if target else 'no frame yet'})"
    text(img, line, x + 12, y + 36 + vh + 28, 0.65, GREEN if target and target.valid else GREY, 1)


def bar(img, label, value, x, y, signed=True):
    text(img, label, x, y + 14, 0.55)
    cx, half = x + 250, 110
    cv2.rectangle(img, (cx - half, y), (cx + half, y + 18), (80, 70, 62), -1)
    origin = cx if signed else cx - half
    end = origin + int(value * (half if signed else 2 * half))
    if value:
        cv2.rectangle(img, (min(origin, end), y), (max(origin, end), y + 18), GREEN, -1)
    text(img, f"{value:+.2f}" if signed else f"{value:.2f}", cx + half + 12, y + 15, 0.55)


def compose(sim, vision, trail, route, title, caption, injected=""):
    img = np.full((H, W, 3), BG, np.uint8)
    m, mcu = sim.mission, sim.mcu
    state = m.state.value
    cv2.rectangle(img, (0, 0), (W, 56), (20, 16, 14), -1)
    text(img, title, 16, 36, 0.8, WHITE, 2)
    text(img, "SIMULATION - no hardware, no trained model", W - 500, 36, 0.65, AMBER, 2)
    pond_map(img, sim, trail, route, 10, 66, 500, 440)
    camera(img, vision, 520, 66, 500, 440)

    panel(img, 1030, 66, 240, 440, "P6 MISSION STATE")
    text(img, state, 1042, 134, 1.1, STATE_COLOUR[state], 2)
    steps = ("IDLE", "PREFLIGHT", "SEARCH", "APPROACH", "COLLECT", "FAULT")
    for i, name in enumerate(steps):
        on = name == state
        cv2.circle(img, (1050, 178 + 34 * i), 7, STATE_COLOUR[name] if on else (95, 85, 78), -1, cv2.LINE_AA)
        text(img, name, 1068, 184 + 34 * i, 0.55, WHITE if on else GREY, 2 if on else 1)
    text(img, f"items collected: {m.collected}", 1042, 412, 0.55)
    text(img, "(simulated intake signal)", 1042, 432, 0.45, GREY)
    text(img, f"time {sim.clock.now_ms / 1000:5.1f} s", 1042, 478, 0.65)

    panel(img, 10, 516, 500, 194, "P5 ACTUATOR OUTPUTS (fake MCU)")
    bar(img, "left thruster", mcu.o.left, 24, 552)
    bar(img, "right thruster", mcu.o.right, 24, 580)
    bar(img, "conveyor", mcu.o.conveyor, 24, 608, signed=False)
    text(img, f"wings: {mcu.wing_state}", 24, 660, 0.55)
    text(img, "ARMED" if mcu.armed else "DISARMED", 24, 692, 0.7, GREEN if mcu.armed else GREY, 2)
    faults = ", ".join(sorted(mcu.faults)) or "no latched faults"
    text(img, faults[:34], 180, 692, 0.55, RED if mcu.faults else GREY, 2 if mcu.faults else 1)

    panel(img, 520, 516, 750, 194, "EVENTS (P6 log)")
    rows = [e for e in sim.log.events if e["event"] != "CONVEYOR_STATE"][-5:]
    for i, e in enumerate(rows):
        important = any(k in e["event"] + e["detail"] for k in ("FAULT", "ESTOP", "LOST", "INJECTION", "COMM"))
        line = f"{e['t_ms'] / 1000:6.1f}s  {e['event']}  {e['detail']}"
        text(img, line[:80], 534, 560 + 24 * i, 0.5, RED if important else WHITE)
    cv2.rectangle(img, (520, 678), (1270, 710), (20, 16, 14), -1)
    text(img, injected or caption, 534, 701, 0.65, RED if injected else CYAN, 2 if injected else 1)
    return img


class Recording:
    def __init__(self, p6, out, name, title, items):
        self.sim = runner.load_p6(p6)()
        runner.attach(self.sim, RecordingVision(self.sim))
        for distance, side in items:
            self.sim.world.add_ahead(distance=distance, side=side)
        from mock_navigation import ROUTE
        self.route, self.out, self.name, self.title = ROUTE, out, name, title
        self.caption, self.injected = CAPTION["IDLE"], ""
        self.trail, self.rows, self.checks, self.violations = [(0.0, 0.0)], [], {}, []
        self.states = ["IDLE"]
        path = str(out / f"{name}.mp4")
        for codec in ("avc1", "mp4v"):
            self.writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*codec), FPS, (W, H))
            if self.writer.isOpened():
                self.codec = codec
                break
        else:
            raise RuntimeError("no usable video codec")

    @property
    def state(self):
        return self.sim.mission.state.value

    def step(self):
        sim = self.sim
        sim.step()
        o = sim.mcu.o
        now = sim.clock.now_ms
        if not sim.mcu.armed and (o.left or o.right or o.conveyor):
            self.violations.append(f"{now} ms: output while disarmed")
        if o.conveyor and not sim.mcu.wings_ready():
            self.violations.append(f"{now} ms: conveyor without open locked wings")
        if sim.mcu.faults and (o.left or o.right or o.conveyor):
            self.violations.append(f"{now} ms: output with a latched fault")
        changed = self.state != self.states[-1]
        if changed:
            self.states.append(self.state)
            self.caption = CAPTION.get(self.state, self.state)
        if now % (1000 // FPS) == 0:
            self.trail.append((sim.world.x, sim.world.y))
            self.frame(still=f"{len(self.states):02d}_{self.state}" if changed else None)
            t = sim.vision.target
            self.rows.append([now, self.state, t.track_id if t and t.valid else "",
                              f"{t.horizontal_error:.3f}" if t and t.valid else "",
                              f"{o.left:.2f}", f"{o.right:.2f}", f"{o.conveyor:.2f}", sim.mcu.wing_state,
                              int(sim.mcu.armed), "|".join(sorted(sim.mcu.faults)), sim.mission.collected])

    def frame(self, still=None):
        image = compose(self.sim, self.sim.vision, self.trail, self.route, self.title, self.caption, self.injected)
        self.writer.write(image)
        if still:
            cv2.imwrite(str(self.out / "stills" / f"{self.name}_{still}.png"), image)

    def run(self, ms):
        for _ in range(ms // self.sim.cfg.tick_ms):
            self.step()

    def until(self, state, limit_ms=30000):
        for _ in range(limit_ms // self.sim.cfg.tick_ms):
            if self.state == state:
                return True
            self.step()
        return self.state == state

    def start(self):
        self.run(500)
        self.sim.operator("start")
        for _ in range(160):
            if self.sim.mission.phase == "READY_TO_ARM":
                break
            self.step()
        self.check("preflight passes and waits, still disarmed",
                   self.sim.mission.phase == "READY_TO_ARM" and not self.sim.mcu.armed)
        self.caption = "Preflight passed; waiting for the operator to arm"
        self.run(1500)
        self.sim.operator("arm")

    def check(self, name, ok):
        self.checks[name] = bool(ok)

    def neutral(self):
        o = self.sim.mcu.o
        return (o.left, o.right, o.conveyor) == (0, 0, 0)

    def finish(self):
        for _ in range(FPS * 2):  # hold the last picture
            self.frame()
        self.writer.release()
        cv2.imwrite(str(self.out / "stills" / f"{self.name}_end.png"),
                    compose(self.sim, self.sim.vision, self.trail, self.route, self.title, self.caption,
                            self.injected))
        with (self.out / f"{self.name}_timeline.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow("t_ms state track_id horizontal_error left right conveyor wings armed faults collected".split())
            w.writerows(self.rows)
        self.sim.log.export(self.out, prefix=f"{self.name}_")
        self.check("no unsafe output on any tick", not self.violations)
        return {"title": self.title, "video": f"{self.name}.mp4", "codec": self.codec,
                "seconds_simulated": self.sim.clock.now_ms / 1000, "states": self.states,
                "collected_simulated": self.sim.mission.collected, "checks": self.checks,
                "violations": self.violations[:20]}


def normal(r):
    r.start()
    r.check("target confirmed and approached", r.until("APPROACH"))
    r.check("reaches collect", r.until("COLLECT"))
    for _ in range(600):
        if r.sim.mission.collected:
            break
        r.step()
    r.check("one item counted from the simulated intake signal", r.sim.mission.collected == 1)
    r.check("returns to search", r.until("SEARCH"))
    r.caption = "Item confirmed by simulated intake; search resumes"
    r.run(3000)


def target_loss(r):
    r.start()
    r.check("approach starts", r.until("APPROACH"))
    r.run(1500)
    r.sim.inject("target_loss")
    r.injected = "INJECTED: target hidden from the camera"
    r.run(400)
    r.check("motors neutral while the target is missing", r.neutral())
    r.check("approach cancelled back to search", r.until("SEARCH", 3000))
    r.run(1500)
    r.sim.inject("target_loss", False)
    r.injected = ""
    r.caption = "Target visible again; must be re-confirmed"
    r.check("target re-acquired", r.until("APPROACH"))
    r.run(2000)


def estop(r):
    r.start()
    r.check("reaches collect", r.until("COLLECT"))
    r.run(2000)
    r.check("conveyor running before the stop", r.sim.mcu.o.conveyor > 0)
    r.sim.inject("estop")
    r.injected = "INJECTED: emergency stop pressed"
    r.run(200)
    r.check("fault state with all outputs neutral", r.state == "FAULT" and r.neutral() and not r.sim.mcu.armed)
    r.run(2500)
    r.sim.inject("estop", False)
    r.injected = "E-STOP RELEASED: nothing restarts by itself"
    r.run(2500)
    r.check("release does not restart", r.state == "FAULT" and r.neutral())
    r.sim.operator("reset")
    r.injected = ""
    r.run(100)
    r.caption = "Operator reset: back to IDLE, still disarmed"
    r.run(2000)
    r.check("reset returns to idle, disarmed", r.state == "IDLE" and not r.sim.mcu.armed)


def comm_loss(r):
    r.start()
    r.check("approach starts", r.until("APPROACH"))
    r.run(1500)
    r.sim.inject("comm_loss")
    r.injected = "INJECTED: link between P6 and P5 is cut"
    r.run(1500)
    r.check("P5 watchdog disarms and neutralises", not r.sim.mcu.armed and r.neutral())
    r.check("P6 enters fault", r.state == "FAULT")
    r.run(2000)
    r.sim.inject("comm_loss", False)
    r.injected = "LINK RESTORED: P5 stays disarmed until reset"
    r.run(2500)
    r.check("restoring the link does not restart", not r.sim.mcu.armed and r.neutral())


SCENARIOS = (("1_normal_collection", "Normal collection", normal),
             ("2_target_loss", "Target lost during approach", target_loss),
             ("3_emergency_stop", "Emergency stop during collection", estop),
             ("4_communication_loss", "Communication loss", comm_loss))


def render(p6, out):
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"Choose a new or empty output folder: {out}")
    (out / "stills").mkdir(parents=True, exist_ok=True)
    results = {}
    for name, title, script in SCENARIOS:
        recording = Recording(p6, out, name, title, [(4.0, 0.6)])
        script(recording)
        results[name] = recording.finish()
    passed = all(all(r["checks"].values()) for r in results.values())
    summary = {"mode": "SIMULATION", "detections": "mock (from simulated pond)", "all_checks_passed": passed,
               "scenarios": results}
    (out / "checks.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--p6", help="unpacked P6-Mission folder (or set RIVA_P6_PATH)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    summary = render(a.p6, a.out)
    for name, r in summary["scenarios"].items():
        print(name, f"{sum(r['checks'].values())}/{len(r['checks'])} checks", ">".join(r["states"]))
    print("ALL PASSED" if summary["all_checks_passed"] else "SOME CHECKS FAILED")
    raise SystemExit(0 if summary["all_checks_passed"] else 1)


if __name__ == "__main__":
    main()
