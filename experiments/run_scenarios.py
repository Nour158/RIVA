#!/usr/bin/env python3
"""Run every lite-simulator scenario, save logs, metrics and plots.

Usage (from the repository root, no ROS needed):
    python3 experiments/run_scenarios.py              # all scenarios
    python3 experiments/run_scenarios.py nav_obstacle  # one scenario

Outputs go to results/lite_sim/<scenario>/ (CSV log, metrics.json, PNG plots)
and results/lite_sim/SUMMARY.md. Every number in those files comes from an
actual run of this code. They are SIMULATION results with ESTIMATED
hydrodynamics and mock sensors, not measurements of the robot.
"""
from __future__ import annotations

import csv
import json
import math
import pathlib
import platform
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
for pkg in (ROOT / "ros2_ws" / "src").iterdir():
    sys.path.insert(0, str(pkg))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from riva_navigation.navigator import NavState  # noqa: E402
from riva_simulation import metrics as M  # noqa: E402
from riva_simulation import scenarios as S  # noqa: E402

OUT = ROOT / "results" / "lite_sim"
LOC_NAMES = {0: "INIT", 1: "OK", 2: "DEGRADED", 3: "LOST"}
SRC_NAMES = {0: "NEUTRAL", 1: "AUTO", 2: "MANUAL", 3: "ESTOP"}
plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.3, "font.size": 9})


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                                       text=True).strip()
    except Exception:
        return "unknown"


def save_csv(path: pathlib.Path, a: dict[str, np.ndarray]) -> None:
    keys = list(a)
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(keys)
        for i in range(len(a["t"])):
            w.writerow([f"{a[k][i]:.5g}" for k in keys])


def deg(x):
    return np.degrees(x)


def plot_trajectory(ax, cl, a, title):
    fence = np.array(cl.sc.geofence + [cl.sc.geofence[0]])
    ax.plot(fence[:, 0], fence[:, 1], "k-", lw=1, label="geofence")
    m = cl.nav.p.geofence.margin_m
    ax.plot(a["x"], a["y"], "-", lw=1.5, label="true path")
    ax.plot(a["est_x"], a["est_y"], "--", lw=0.8, alpha=0.8, label="estimated path")
    if cl.nav.wps.waypoints:
        w = np.array(cl.nav.wps.waypoints)
        ax.plot(w[:, 0], w[:, 1], "o", ms=4, mfc="none", label="final waypoint list")
    for ox, oy, r in cl.sc.obstacles_map:
        ax.add_patch(plt.Circle((ox, oy), r, color="tab:red", alpha=0.4))
    for c, r in cl.nav.static_obstacles:
        ax.add_patch(plt.Circle(c, r, fill=False, ec="tab:red", ls=":"))
    if cl.sc.target_map:
        ax.plot(*cl.sc.target_map, "r*", ms=10, label="vision target")
    ax.plot(a["x"][0], a["y"][0], "gs", label="start")
    ax.set_aspect("equal")
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_title(title + f"  (geofence keep-in margin {m:.1f} m)")
    ax.legend(fontsize=7, loc="best")


def plot_heading(cl, a, path, title):
    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    t = a["t"]
    ax[0].plot(t, deg(a["des_heading"]), "k--", label="desired")
    ax[0].plot(t, deg(a["psi"]), label="actual (truth)")
    ax[0].plot(t, deg(a["est_psi"]), alpha=0.6, lw=0.8, label="estimated")
    ax[0].set_ylabel("heading (deg)")
    ax[0].legend(fontsize=7)
    ax[1].plot(t, deg(a["heading_error"]))
    ax[1].axhline(5, color="r", lw=0.6, ls=":")
    ax[1].axhline(-5, color="r", lw=0.6, ls=":")
    ax[1].set_ylabel("heading error (deg)")
    ax[2].plot(t, a["out_left"], label="left (port) to actuator")
    ax[2].plot(t, a["out_right"], label="right (stbd) to actuator")
    ax[2].plot(t, a["req_left"], ":", lw=0.8, label="left requested")
    ax[2].plot(t, a["req_right"], ":", lw=0.8, label="right requested")
    ax[2].set_ylabel("normalised cmd")
    ax[2].legend(fontsize=7, ncol=2)
    ax[3].plot(t, a["u"], label="surge u (m/s)")
    ax[3].plot(t, a["des_speed"], "k--", lw=0.8, label="requested speed")
    ax3b = ax[3].twinx()
    ax3b.plot(t, a["source"], "m-", lw=0.8)
    ax3b.set_yticks(list(SRC_NAMES), list(SRC_NAMES.values()))
    ax3b.set_ylim(-0.5, 3.5)
    ax[3].set_ylabel("speed (m/s)")
    ax[3].set_xlabel("time (s)")
    ax[3].legend(fontsize=7, loc="upper left")
    for tt, _lab in cl.events_log:
        for axx in ax:
            axx.axvline(tt, color="grey", lw=0.5, ls="--")
    fig.suptitle(title + " - LITE SIMULATION (estimated model)")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_localization(cl, a, path):
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    t = a["t"]
    pe = M.position_errors(a)
    he = deg(M.heading_errors(a))
    ax[0].plot(t, pe, label="|position error| (truth - estimate)")
    ax[0].plot(t, 2 * a["pos_std"], "--", label="2 x reported position std")
    ax[0].set_ylabel("m")
    ax[0].set_ylim(0, max(5.0, float(np.nanpercentile(2 * a["pos_std"], 99)) * 1.1))
    ax[0].legend(fontsize=7)
    ax[1].plot(t, he, label="heading error")
    ax[1].plot(t, 2 * deg(a["hdg_std"]), "--", label="2 x reported std")
    ax[1].plot(t, -2 * deg(a["hdg_std"]), "--", color="C1")
    ax[1].set_ylabel("deg")
    ax[1].legend(fontsize=7)
    ax[2].step(t, a["loc_state"], where="post")
    ax[2].set_yticks(list(LOC_NAMES), list(LOC_NAMES.values()))
    ax[2].set_ylabel("localization state")
    ax[2].set_xlabel("time (s)")
    for tt, _lab in cl.events_log:
        ax[2].axvline(tt, color="grey", lw=0.5, ls="--")
    for s, e in cl.sc.gnss.dropouts:
        for axx in ax:
            axx.axvspan(s, e, color="orange", alpha=0.15)
    fig.suptitle(f"{cl.sc.name}: localization vs ground truth (orange = GNSS dropout)")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_nav_states(cl, a, path):
    fig, ax = plt.subplots(2, 1, figsize=(9, 4.5), sharex=True)
    t = a["t"]
    ax[0].step(t, a["nav_state"], where="post")
    used = sorted({int(v) for v in a["nav_state"] if v >= 0})
    ax[0].set_yticks(used, [NavState(v).name for v in used])
    ax[0].set_ylabel("navigation state")
    ax[1].plot(t, a["u"], label="surge (m/s)")
    ax[1].plot(t, np.minimum(a["nearest_obstacle"], 20) / 20, label="nearest obstacle / 20 m")
    ax[1].plot(t, np.clip(a["boundary_margin"], -5, 20) / 20, label="geofence margin / 20 m")
    ax[1].legend(fontsize=7)
    ax[1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def heading_step_metrics(cl, a) -> list[dict]:
    sched = cl.sc.heading_schedule or []
    out = []
    for i in range(1, len(sched)):
        t0, h, _ = sched[i]
        if not math.isfinite(h):
            continue
        t1 = sched[i + 1][0] if i + 1 < len(sched) else a["t"][-1]
        start = sched[i - 1][1]
        r = M.step_response(a["t"], a["psi"], t0, t1, start, h)
        r.update(t_start=t0, target_deg=math.degrees(h))
        out.append(r)
    return out


def evaluate(name: str, cl, a) -> dict:
    pe = M.position_errors(a)
    he = M.heading_errors(a)
    m: dict = {"scenario": name, "seed": cl.sc.seed, "duration_s": float(a["t"][-1]),
               "final_nav_state": cl.nav_out.state.name if cl.nav_out else None,
               "final_nav_reason": cl.nav.reason if cl.sc.use_navigator else None,
               "events": cl.events_log,
               "position_rmse_m": M.rmse(pe), "position_max_err_m": float(np.nanmax(pe)),
               "heading_rmse_deg": math.degrees(M.rmse(he)),
               "time_in_loc_state_s": {LOC_NAMES[k]: round(float(np.sum(a["loc_state"] == k)) * 0.1, 1)
                                       for k in LOC_NAMES},
               "max_surge_m_s": float(np.max(a["u"])),
               "battery_used_wh_estimate": float(a["battery_wh"][0] - a["battery_wh"][-1])}
    from riva_common.geometry import signed_distance_inside
    tm = np.array([signed_distance_inside((x, y), cl.nav.fence.polygon) for x, y in zip(a["x"], a["y"])])
    m["min_true_boundary_margin_m"] = float(np.min(tm))
    m["boundary_violated"] = bool(np.min(tm) < 0)
    if cl.sc.heading_schedule:
        m["heading_steps"] = heading_step_metrics(cl, a)
        hold = ~np.isnan(a["heading_error"]) & (a["source"] == 1)
        m["abs_heading_error_mean_deg_auto"] = float(np.degrees(np.nanmean(np.abs(a["heading_error"][hold]))))
    if name.startswith("nav_waypoints"):
        pts = S.FIVE_WAYPOINTS
        m["closest_true_approach_m"] = M.min_distance_to_points(a, pts)
        m["tolerance_m"] = cl.nav.p.los.tolerance_m
        m["waypoints_within_tolerance_truth"] = sum(d <= cl.nav.p.los.tolerance_m for d in m["closest_true_approach_m"])
    for ox, oy, r in cl.sc.obstacles_map:
        m["min_clearance_to_obstacle_surface_m"] = float(np.min(np.hypot(a["x"] - ox, a["y"] - oy) - r))
        m["replans"] = cl.nav.replans
    if cl.sc.target_map:
        m["closest_approach_to_target_m"] = float(np.min(np.hypot(a["x"] - cl.sc.target_map[0],
                                                                  a["y"] - cl.sc.target_map[1])))
    if name == "control_disturbance":
        e, t = np.degrees(np.abs(a["heading_error"])), a["t"]
        m["disturbance"] = {"max_abs_err_during_deg": float(np.nanmax(e[(t >= 20) & (t < 35)])),
                            "mean_abs_err_last5s_of_pulse_deg": float(np.nanmean(e[(t >= 30) & (t < 35)])),
                            "mean_abs_err_after_deg": float(np.nanmean(e[t >= 55]))}
    if name == "safety_timeouts":
        m["safety_checks"] = safety_checks(cl, a)
    if cl.sc.use_navigator:
        ns = a["nav_state"].astype(int)
        m["time_in_nav_state_s"] = {NavState(k).name: round(float(np.sum(ns == k)) * 0.1, 1) for k in sorted(set(ns)) if k >= 0}
    return m


def safety_checks(cl, a) -> dict:
    """Time from each trigger until the actuator output is neutral (from the log, 0.1 s resolution)."""
    t = a["t"]
    neutral = (np.abs(a["out_left"]) < 1e-6) & (np.abs(a["out_right"]) < 1e-6)

    def first_after(t0, cond):
        idx = np.nonzero((t >= t0) & cond)[0]
        return float(t[idx[0]] - t0) if idx.size else math.nan
    return {
        "lost_command_to_neutral_s": first_after(10.0, neutral),
        "manual_takes_over_s": first_after(30.0, a["source"] == 2),
        "estop_to_neutral_s": first_after(50.0, neutral & (a["source"] == 3)),
        "estop_still_latched_at_58s": bool(a["source"][np.searchsorted(t, 58.0)] == 3),
        "auto_resumed_after_reset_s": first_after(62.0, a["source"] == 1),
        "heartbeat_loss_to_neutral_s": first_after(75.0, neutral),
        "note": "resolution is the 0.1 s log period; the timeout itself is 0.5 s (command) / 1.0 s (heartbeat)",
    }


def run_one(name: str) -> dict:
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    cl = S.run(name)
    a = cl.arrays()
    save_csv(d / "log.csv", a)
    m = evaluate(name, cl, a)
    m["wall_time_s"] = round(time.time() - t0, 1)
    if cl.sc.use_navigator:
        fig, ax = plt.subplots(figsize=(8, 6))
        plot_trajectory(ax, cl, a, name)
        fig.tight_layout()
        fig.savefig(d / "trajectory.png")
        plt.close(fig)
        plot_nav_states(cl, a, d / "nav_states.png")
    plot_heading(cl, a, d / "control.png", name)
    plot_localization(cl, a, d / "localization.png")
    if not cl.sc.use_navigator:
        fig, ax = plt.subplots(figsize=(7, 5))
        ax.plot(a["x"], a["y"])
        ax.set_aspect("equal")
        ax.set_title(f"{name}: true position trajectory")
        ax.set_xlabel("x east (m)")
        ax.set_ylabel("y north (m)")
        fig.tight_layout()
        fig.savefig(d / "trajectory.png")
        plt.close(fig)
    with open(d / "metrics.json", "w") as fh:
        json.dump(m, fh, indent=1, default=float)
    return m


def fmt(v, nd=2):
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def write_summary(results: dict[str, dict]) -> None:
    lines = ["# Lite simulator results", "",
             f"Generated by `experiments/run_scenarios.py` at commit `{git_commit()}` on "
             f"{time.strftime('%Y-%m-%d %H:%M')} (Python {platform.python_version()}).", "",
             "**These are results of the lightweight 3-DOF simulator with ESTIMATED hydrodynamics, a seller-claim "
             "thruster model and mock sensors. They show that the software logic works. They are not measurements "
             "of the robot, and Gazebo was not run.**", "",
             "| Scenario | Final state | Duration (s) | Pos RMSE (m) | Heading RMSE (deg) | Min boundary margin (m) | Key result |",
             "|---|---|---|---|---|---|---|"]
    for n, m in results.items():
        key = ""
        if "closest_true_approach_m" in m:
            key = (f"{m['waypoints_within_tolerance_truth']}/5 waypoints passed within {m['tolerance_m']} m (truth); "
                   f"closest approaches {', '.join(f'{d:.2f}' for d in m['closest_true_approach_m'])} m")
        elif "safety_checks" in m:
            sc = m["safety_checks"]
            key = (f"lost cmd -> neutral {fmt(sc['lost_command_to_neutral_s'],1)} s; manual takes over "
                   f"{fmt(sc['manual_takes_over_s'],1)} s; E-stop -> neutral {fmt(sc['estop_to_neutral_s'],1)} s; "
                   f"latched at 58 s {sc['estop_still_latched_at_58s']}; heartbeat loss -> neutral "
                   f"{fmt(sc['heartbeat_loss_to_neutral_s'],1)} s")
        elif "disturbance" in m:
            d = m["disturbance"]
            key = (f"2.4 N m pulse: max heading error {d['max_abs_err_during_deg']:.1f} deg, mean in last 5 s of pulse "
                   f"{d['mean_abs_err_last5s_of_pulse_deg']:.1f} deg, mean after {d['mean_abs_err_after_deg']:.1f} deg")
        elif m.get("heading_steps"):
            key = "; ".join(f"step {s['step_deg']:+.0f} deg: overshoot {fmt(s['overshoot_deg'],1)} deg, "
                            f"settle {fmt(s['settling_time_s'],1)} s, ss err {fmt(s['steady_state_error_deg'],1)} deg"
                            for s in m["heading_steps"])
        elif "safety_checks" in m:
            sc = m["safety_checks"]
            key = (f"lost cmd -> neutral {fmt(sc['lost_command_to_neutral_s'],1)} s; manual takes over "
                   f"{fmt(sc['manual_takes_over_s'],1)} s; E-stop -> neutral {fmt(sc['estop_to_neutral_s'],1)} s; "
                   f"latched at 58 s {sc['estop_still_latched_at_58s']}; heartbeat loss -> neutral "
                   f"{fmt(sc['heartbeat_loss_to_neutral_s'],1)} s")
        elif "min_clearance_to_obstacle_surface_m" in m:
            key = f"min clearance to obstacle surface {m['min_clearance_to_obstacle_surface_m']:.2f} m, A* replans {m['replans']}"
        elif "closest_approach_to_target_m" in m:
            key = f"closest approach to target {m['closest_approach_to_target_m']:.2f} m; states {m.get('time_in_nav_state_s')}"
        elif n.startswith("loc_"):
            key = f"time in localization states (s): {m['time_in_loc_state_s']}"
        if n == "nav_geofence" or n.startswith("nav_return_home") or n == "nav_coverage":
            key = (key + " " if key else "") + f"{m['final_nav_reason']}"
        lines.append(f"| {n} | {m['final_nav_state'] or '-'} | {m['duration_s']:.0f} | {fmt(m['position_rmse_m'])} | "
                     f"{fmt(m['heading_rmse_deg'],1)} | {fmt(m['min_true_boundary_margin_m'],1)} | {key} |")
    lines += ["", "Per-scenario folders hold `log.csv`, `metrics.json` and the plots."]
    (OUT / "SUMMARY.md").write_text("\n".join(lines) + "\n")


def main(argv: list[str]) -> None:
    names = argv or list(S.ALL)
    OUT.mkdir(parents=True, exist_ok=True)
    results = {}
    for n in names:
        results[n] = run_one(n)
        print(f"{n:32s} done in {results[n]['wall_time_s']:5.1f} s  final={results[n]['final_nav_state']}")
    if not argv:
        write_summary(results)
        with open(OUT / "all_metrics.json", "w") as fh:
            json.dump(results, fh, indent=1, default=float)


if __name__ == "__main__":
    main(sys.argv[1:])
