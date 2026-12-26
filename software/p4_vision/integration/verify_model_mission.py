"""Drive P6 and P5 with REAL predictions from the frozen model, with and without faults. SIMULATION ONLY.

    python -m integration.verify_model_mission --p6 P6-Mission --deployment deployment.json \\
        --data <single_sets> --predictions test_predictions.json --out NEW_FOLDER

The input is a slideshow of FML test photographs, each held for one second. It is NOT video footage, the
boat cannot change what the camera sees, and "collection ready" is a scripted signal. The photographs are
deliberately chosen where the model detects something, so this checks interfaces and safety, not accuracy.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from integration import run_p6_replay as runner
from riva_vision.yolox_detector import from_deployment

SIZE, FPS, IMAGES, HOLD = (1920, 1080), 10, 25, 10


def stamp(name):
    _, _, clock, micro = Path(name).stem.split("_")
    return int(clock[:2]) * 3600 + int(clock[2:4]) * 60 + int(clock[4:]) + int(micro) / 1e6


def pick(predictions, gate):
    """The run of consecutive photographs (same date, under 2 s apart) with the most confident detections."""
    rows = sorted(predictions, key=lambda p: Path(p["image"]).name)
    best = None
    for i in range(len(rows) - IMAGES + 1):
        window = rows[i:i + IMAGES]
        names = [Path(p["image"]).name for p in window]
        if len({n.split("_")[1] for n in names}) != 1 or any(
                stamp(b) - stamp(a) > 2 for a, b in zip(names, names[1:])):
            continue
        score = sum(any(d["score"] >= gate for d in p["detections"]) for p in window)
        if best is None or score > best[0]:
            best = (score, window)
    if best is None:
        raise ValueError("no run of consecutive photographs found")
    return [p["image"] for p in best[1]]


def make_clip(images, data, path):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, SIZE)
    if not writer.isOpened():
        raise RuntimeError("could not create the clip")
    for name in images:
        frame = cv2.imread(str(data / name))
        if frame is None:
            raise FileNotFoundError(data / name)
        frame = cv2.resize(frame, SIZE)
        for _ in range(HOLD):
            writer.write(frame)
    writer.release()


def run(p6, clip, detector, folder, fault):
    sim = runner.load_p6(p6)()
    folder.mkdir(parents=True)
    vision = runner.VideoVision(sim, clip, detector, sim.cfg.min_confidence, True, folder / "annotated.mp4")
    runner.attach(sim, vision)
    runner.script_intake_signal(sim, 1500)
    violations, states, injected_at, after = [], [sim.mission.state.value], None, {}
    started = armed = False

    def neutral():
        return (sim.mcu.o.left, sim.mcu.o.right, sim.mcu.o.conveyor) == (0, 0, 0)

    while not vision.done:
        if not started and sim.clock.now_ms >= 300:
            sim.operator("start")
            started = True
        elif not armed and sim.mission.phase == "READY_TO_ARM":
            sim.operator("arm")
            armed = True
        sim.step()
        now, o, state = sim.clock.now_ms, sim.mcu.o, sim.mission.state.value
        if not sim.mcu.armed and not neutral():
            violations.append(f"{now} ms: output while disarmed")
        if o.conveyor and not sim.mcu.wings_ready():
            violations.append(f"{now} ms: conveyor without open locked wings")
        if sim.mcu.faults and not neutral():
            violations.append(f"{now} ms: output with a latched fault")
        if state != states[-1]:
            states.append(state)
        if fault and injected_at is None and state == "APPROACH":
            injected_at = now
            sim.inject(fault)
        if injected_at is not None and now - injected_at == 2000:
            after = {"state": state, "armed": sim.mcu.armed, "outputs_neutral": neutral(),
                     "faults": sorted(sim.mcu.faults)}
    vision.close()
    result = runner._save(folder, sim, vision, states, {
        "fault": fault, "injected_at_ms": injected_at, "two_seconds_after": after, "violations": violations[:20],
        "valid_observations": sum(r["valid"] for r in vision.rows),
        "detector_ms_median": round(float(np.median(vision.detector_ms)), 1) if vision.detector_ms else None,
        "detector_ms_max": round(max(vision.detector_ms), 1) if vision.detector_ms else None,
        "frames_slower_than_p6_budget": sum(ms > sim.cfg.vision_max_age_ms for ms in vision.detector_ms)})
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("p6", "deployment", "data", "predictions", "out"):
        ap.add_argument(f"--{name}", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists():
        ap.error(f"choose a new output folder: {out}")
    sim_config = runner.load_p6(a.p6)().cfg
    detector = from_deployment(a.deployment, sim_config.min_confidence)
    images = pick(json.loads(Path(a.predictions).read_text()), sim_config.min_confidence)
    out.mkdir(parents=True)
    clip = out / "test_photo_slideshow.mp4"
    make_clip(images, Path(a.data), clip)

    scenarios = {}
    for name, fault in (("1_no_fault", None), ("2_emergency_stop", "estop"),
                        ("3_communication_loss", "comm_loss"), ("4_target_hidden", "target_loss")):
        r = run(a.p6, clip, detector, out / name, fault)
        checks = {"approach reached from real predictions": "APPROACH" in r["states"],
                  "no unsafe output on any tick": not r["violations"]}
        seen = r["two_seconds_after"]
        if fault in ("estop", "comm_loss"):
            checks["disarmed with neutral outputs 2 s after the fault"] = (
                bool(seen) and not seen["armed"] and seen["outputs_neutral"])
        if fault == "target_loss":
            checks["approach abandoned 2 s after the target is hidden"] = bool(seen) and seen["state"] != "APPROACH"
        scenarios[name] = {"states": r["states"], "collected_simulated": r["collected"], "checks": checks,
                           "two_seconds_after": seen, "frames": r["frames"],
                           "valid_observations": r["valid_observations"],
                           "last_vision_rejection": r["last_vision_rejection"],
                           "detector_ms_max": r["detector_ms_max"],
                           "frames_slower_than_p6_budget": r["frames_slower_than_p6_budget"]}
        print(name, f"{sum(checks.values())}/{len(checks)}", ">".join(r["states"]))
    summary = {"mode": "SIMULATION", "detections": "real predictions from the frozen model",
               "input": "slideshow of FML test photographs (CC BY 4.0), not video footage",
               "confidence_gate": sim_config.min_confidence, "images": images,
               "all_checks_passed": all(all(s["checks"].values()) for s in scenarios.values()),
               "scenarios": scenarios}
    (out / "checks.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print("ALL PASSED" if summary["all_checks_passed"] else "SOME CHECKS FAILED")
    raise SystemExit(0 if summary["all_checks_passed"] else 1)


if __name__ == "__main__":
    main()
