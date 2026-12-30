"""RIVA P6 dashboard. Run: streamlit run dashboard.py

It shows the simulation and forwards operator commands to the mission manager. It never commands P5 itself.
"""
from __future__ import annotations

import json
from pathlib import Path

import streamlit as st

import dashboard_views as views
from interfaces import State
from simulation import Simulation

REFRESH_S = 0.5
RESULTS = Path(__file__).with_name("results")
FAULTS = [("target_loss", "Target loss"), ("bin_full", "Full bin"), ("gps_loss", "GPS loss"),
          ("jam", "Belt jam"), ("comm_loss", "Comms loss"), ("obstacle", "Obstacle"),
          ("lock_failure", "Lock failure"), ("leak", "Leak"),
          ("bin_sensor_fault", "Bin sensor"), ("battery_sensor_fault", "Volt sensor")]

# Simulated litter for a normal session (x, y in metres). Recorded scenarios place their own.
POND_LITTER = [(5.2, .5), (10.6, -.5), (13.4, 2.4), (9, 4.5), (4.7, 6.3), (10.3, 7.6)]

st.set_page_config(page_title="RIVA mission dashboard", layout="wide",
                   page_icon=str(Path(__file__).with_name("static") / "riva_mark.png"))
ss = st.session_state


def reset_simulation(recording=None):
    ss.sim = Simulation()
    ss.sim.pending = list(recording or [])
    if not recording:
        for x, y in POND_LITTER:
            ss.sim.world.add(x, y)
    ss.running = True
    ss.pop("drawn_heading", None)
    ss.generation = ss.get("generation", 0) + 1     # gives every toggle a fresh, OFF widget


if "sim" not in ss:
    reset_simulation()


def set_running(value):
    ss.running = value


def do_step():
    ss.running = False
    ss.sim.step()


def operator(name, **args):
    ss.sim.operator(name, **args)
    if name == "start":
        ss.running = True
    if not ss.running:
        ss.sim.step()                               # commands take effect on the next mission step


def inject(name, value=True):
    ss.sim.inject(name, value)
    if not ss.running:
        ss.sim.step()


def toggle_changed(name, key):
    inject(name, ss[key])


def battery_changed(key):
    inject("battery", float(ss[key]))


def load_scenario():
    path = RESULTS / f"scenario_{ss.scenario[0]}_recording.json"
    if path.exists():
        reset_simulation(json.loads(path.read_text(encoding="utf-8"))["inputs"])
    else:
        ss.scenario_error = "Run python scenarios.py first to create the recordings."


def press_estop():
    pressed = not ss.sim.mcu.s.estop                # the simulated hardware button, read back from P5 inputs
    inject("estop", pressed)


def operator_bar():
    """One highlighted next step, then the other commands that are valid now."""
    m, state = ss.sim.mission, ss.sim.mission.state
    actions = {
        State.IDLE: [("Start preflight", "start")],
        State.PREFLIGHT: [("Arm robot", "arm"), ("Abort", "abort")],
        State.MANUAL: [("Resume autonomy", "resume_auto"), ("Abort", "abort")],
        State.SAFE_STOP: [("Reset", "reset")],
        State.FAULT: [("Reset", "reset")],
        State.RETURN: [("Manual control", "manual"), ("Abort", "abort")],
    }.get(state, [("Manual control", "manual"), ("Return home", "return_home"), ("Abort", "abort")])
    highlight = state in (State.IDLE, State.PREFLIGHT, State.MANUAL, State.SAFE_STOP, State.FAULT)
    with st.container(horizontal=True, horizontal_alignment="right"):
        for i, (label, name) in enumerate(actions):
            st.button(label, key=f"op_{name}", type="primary" if highlight and i == 0 else "secondary",
                      disabled=name == "arm" and m.phase != "READY_TO_ARM", on_click=operator, args=(name,))
        st.button("Release emergency stop" if ss.sim.mcu.s.estop else "Emergency stop", key="estop", on_click=press_estop)
    if state is State.MANUAL:
        with st.container(horizontal=True, horizontal_alignment="right"):
            for label, left, right in (("Turn left", .1, .4), ("Ahead", .4, .4), ("Turn right", .4, .1)):
                st.button(label, on_click=operator, args=("manual_drive",), kwargs={"left": left, "right": right},
                          help="Moves for one second")


def test_controls():
    g = ss.generation
    show('<div class="sec">Playback</div>')
    a, b = st.columns(2, gap="small")
    a.button("Step", key="step", width="stretch", on_click=do_step, help="Pause and advance 50 ms")
    b.button("Start over", key="reset_sim", width="stretch", on_click=reset_simulation)
    ss.speed = st.selectbox("Speed", [1, 2, 5], format_func=lambda v: f"{v}x speed", label_visibility="collapsed")
    st.selectbox("Recorded scenario", ["A: Successful mission", "B: Target lost", "C: Bin full",
                                       "D: GPS failure", "E: Emergency stop"], key="scenario")
    st.button("Replay scenario", key="replay", width="stretch", on_click=load_scenario)
    if ss.get("scenario_error"):
        st.warning(ss.pop("scenario_error"))
    show('<div class="sec">Test conditions</div>')
    a, b = st.columns(2, gap="small")
    a.button("Add waste", width="stretch", on_click=inject, args=("waste",), help="Places an item ahead of the robot")
    b.button("Item in", width="stretch", on_click=inject, args=("collection",),
             help="Collection confirmation from the simulated intake sensor. Counts only during a collection.")
    for i, (name, label) in enumerate(FAULTS):
        key = f"{name}_{g}"
        (a, b)[i % 2].toggle(label, key=key, on_change=toggle_changed, args=(name, key))
    key = f"battery_{g}"
    st.slider("Battery (V)", 11.0, 13.6, 13.0, 0.1, key=key, on_change=battery_changed, args=(key,))


def smooth_heading(radians):
    """Unwrap the angle so the drawn robot never spins the long way round."""
    degrees = views.math.degrees(radians)
    last = ss.get("drawn_heading", degrees)
    ss.drawn_heading = last + (degrees - last + 180) % 360 - 180
    return ss.drawn_heading


def show(markup):
    st.markdown(markup, unsafe_allow_html=True)


def situation():
    sim, m = ss.sim, ss.sim.mission
    t, link, cfg = m.tel, bool(m.telemetry_problem()), sim.cfg
    seen = sim.vision.latest
    item = sim.vision.item_for_track(seen.track_id) if seen and seen.valid else None
    left, right = st.columns([1.72, 1], gap="small")
    with left:
        show(views.pond(sim.world, sim.path, sim.nav.waypoint, m.state is State.RETURN, smooth_heading(sim.world.heading),
                        sim.hardware.position, item.item_id if item else None))
    with right:
        show(views.camera(seen))
        show(views.robot(sim.hardware.position, link))
        if m.state is State.PREFLIGHT:
            show(views.values([(k, "Pass" if ok else d, "good" if ok else "bad")
                               for k, (ok, d) in m.preflight_report.items()], three=True))
        elif t:
            show(views.values(status_values(m, t, link, cfg)))


def status_values(m, t, link, cfg):
    volts = "bad" if t.battery_v is None or t.battery_v <= cfg.battery_stop_v else "warn" if t.battery_v <= cfg.battery_return_v else "good"
    wing_bad, belt_bad = t.wing_state == "FAULT", t.conveyor_state in ("RECOVERY", "JAM_LOCKOUT")
    blocked = bool(m.return_blockers())
    rows = [
        ("Battery", f"{t.battery_v:.1f} V" if t.battery_v is not None else "No reading", volts),
        ("Bin", "No reading" if t.bin_full is None else "Full" if t.bin_full else "Not full",
         "" if t.bin_full is False else "warn"),
        ("Wings", views.WING_TEXT[t.wing_state], "bad" if wing_bad else ""),
        ("Conveyor", views.BELT_TEXT[t.conveyor_state], "bad" if belt_bad else "good" if t.conveyor > 0 else ""),
        ("Collected", m.collected, ""),
        ("Mission time", clock(m.mission_ms), ""),
        ("P5 link", "Lost" if link else "Connected", "bad" if link else "good"),
        ("Return home", "Not armed" if not t.armed else "Blocked" if blocked else "Allowed",
         "" if not t.armed else "warn" if blocked else "good"),
    ]
    # Without the link the other values are old, so they lose their status colours.
    return [(k, v, tone if not link or k == "P5 link" else "") for k, v, tone in rows]


def details():
    sim, m = ss.sim, ss.sim.mission
    t, n, obs, cfg = m.tel, m.nav_status, sim.vision.latest, sim.cfg
    seen = obs if obs and obs.valid else None
    located = n and n.localization_valid
    a, b = st.columns(2, gap="large")
    with a:
        show(views.section("Robot details", [
            ("Armed", ("Yes" if t and t.armed else "No") + (" (last known)" if m.telemetry_problem() else ""), "warn" if t and t.armed else ""),
            ("Control mode", t.mode.capitalize() if t else "Unknown", ""),
            ("Motors, left / right (P5 output)", f"{t.left:+.2f} / {t.right:+.2f}" if t else "Unknown", ""),
            ("Motors, left / right (navigation request)", f"{n.left_request:+.2f} / {n.right_request:+.2f}" if n else "None", ""),
            ("Alignment error", f"{seen.horizontal_error:+.3f}" if seen else "No target", ""),
            ("Last camera frame", "None yet" if not obs else views.readable(m.gate.last_rejection) if m.gate.last_rejection
             else "Accepted", "warn" if m.gate.last_rejection else ""),
            ("Steady frames", f"{m.gate.count} (needs {cfg.persistence_frames})", ""),
            ("Position and heading", f"{n.x_m:.1f}, {n.y_m:.1f} m at {views.math.degrees(n.heading_rad):.0f} deg" if located
             else "Unknown", "" if located else "bad"),
            ("Active P5 faults", ", ".join(map(views.readable, t.faults)) if t and t.faults else "None",
             "bad" if t and t.faults else ""),
            ("Unusable sensors", ", ".join(views.readable(n.replace(".", "_").upper()) for n, _ in t.invalid_sensors) or "None"
             if t else "Unknown", "bad" if t and t.invalid_sensors else ""),
            ("Return blocked by", views.plain(", ".join(m.return_blockers())) or "Nothing", ""),
        ]))
    with b:
        show(views.event_list(sim.log.events[:-10:-1]))


def clock(ms, decimals=1):
    return f"{ms // 60000}:{ms / 1000 % 60:0{3 + decimals}.{decimals}f}"


@st.fragment(run_every=REFRESH_S if ss.running else None)
def live():
    if ss.running:
        ss.sim.run(int(REFRESH_S * 1000 * ss.get("speed", 1)))
    m = ss.sim.mission
    brand, pause, tools = st.columns([5, 1, 1.15], vertical_alignment="center")
    with brand:
        show(views.header(clock(ss.sim.clock.now_ms, 1 if ss.running else 2), ss.running))   # 50 ms steps stay visible
    pause.button("Pause" if ss.running else "Run", key="run", width="stretch", on_click=set_running, args=(not ss.running,))
    open_tools = tools.toggle("Test tools", key="tools", help="Replay scenarios and inject faults")
    main, rail = st.columns([4, 1.15], gap="medium") if open_tools else (st.container(), None)
    with main:
        words, buttons = st.columns([1, 1.15], vertical_alignment="center")
        with words:
            show(views.headline(m))
        with buttons:
            operator_bar()
            if "refused" in m.last_command:
                st.caption(f"Last command {m.last_command}")
        show(views.course(m.state))
        situation()
        details()
    if rail:
        with rail:
            test_controls()
    # A fragment keeps its timer until the whole page reruns.
    if ss.running != ss.get("timer_on", False):
        ss.timer_on = ss.running
        st.rerun()


show(views.CSS)
ss.setdefault("timer_on", ss.running)
live()

with st.expander("Full event history"):
    # Outside the live area so it can be scrolled; it refreshes on the button.
    st.button("Refresh history")
    st.dataframe([{"Time (s)": f"{e['t_ms'] / 1000:.2f}", "State": e["state"], "Event": e["event"], "Detail": e["detail"]}
                  for e in reversed(ss.sim.log.events)], height=320, hide_index=True, width="stretch")
with st.expander("Export logs and view a recorded P4 video"):
    st.caption("Pause first so the exported files match the screen.")
    if st.button("Prepare exports"):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            ss.sim.log.export(folder, statistics=ss.sim.mission.statistics(), title="Dashboard session")
            ss.exports = {p.name: p.read_bytes() for p in sorted(Path(folder).iterdir())}
    for name, data in ss.get("exports", {}).items():
        st.download_button(f"Download {name}", data, name)
    video = st.file_uploader("Annotated video from Andrew's P4 demo", type=["mp4", "webm"])
    if video:
        st.warning("RECORDED VIDEO: not synchronized with this simulation and not used by the mission manager.")
        st.video(video)
