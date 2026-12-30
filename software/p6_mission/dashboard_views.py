"""Pure rendering helpers: they read values and return HTML/SVG. No mission logic and no Streamlit here."""
from __future__ import annotations

import html
import math
import re

from interfaces import State
from mock_navigation import HOME, ROUTE

PAGE, PANEL, LINE = "#14273A", "#1C3449", "#34526B"
TEAL, TEXT, MUTED, AMBER, RED = "#56CBC0", "#E6EEF4", "#A3B8C8", "#EDB95E", "#EC8079"
STATIC = "app/static"
MOVE_S = 0.5      # matches the dashboard refresh, so motion glides between updates
WING_FRAMES = 5   # rendered wing positions, stowed to open

CSS = f"""<style>
header[data-testid="stHeader"]{{display:none}}
.block-container{{padding:1rem 1.8rem 3rem;max-width:1600px}}
[data-testid="stVerticalBlock"]{{gap:.75rem}}
[data-testid="stMarkdownContainer"]{{margin-bottom:0!important}}
.top{{display:flex;align-items:center;gap:1.4rem;min-height:2.6rem}} .top img{{height:38px}}
.sim{{background:rgba(237,185,94,.16);color:{AMBER};font-weight:600;padding:.3rem .85rem;border-radius:8px}}
.clock{{color:{MUTED};font-variant-numeric:tabular-nums}}
.now{{font-size:2rem;line-height:1.15;font-weight:600}} .why{{color:{MUTED};font-size:1.05rem;margin-top:.15rem;min-height:1.6rem}}
.now.stop{{color:{AMBER}}} .now.fault{{color:{RED}}}
.course{{display:flex;gap:.4rem;flex-wrap:wrap}}
.course span{{padding:.3rem .9rem;border-radius:8px;color:{MUTED}}}
.course .on{{color:{PAGE};font-weight:600}} .course .gap{{flex:1;padding:0}}
.pic{{position:relative;border-radius:12px;overflow:hidden;background:{PANEL}}}
.pic svg,.pic img{{display:block;width:100%}}
.pic .tag{{position:absolute;left:10px;top:10px;background:rgba(20,39,58,.78);color:{TEXT};padding:.18rem .65rem;
 border-radius:7px;font-size:.88rem}}
.robot{{aspect-ratio:2.6}} .robot .tag{{top:auto;bottom:10px}} .robot img{{position:absolute;inset:0;height:100%;object-fit:cover;object-position:50% 46%;
 opacity:0;transition:opacity .35s}} .robot img.on{{opacity:1}} .old .robot img.on{{opacity:.35}}
.vals{{display:grid;grid-template-columns:repeat(4,1fr);gap:.45rem 1rem;margin-top:.3rem}}
.vals.three{{grid-template-columns:repeat(3,1fr)}}
.vals span{{display:block;color:{MUTED};font-size:.88rem}} .vals b{{font-size:1.06rem;font-weight:600}}
.good{{color:{TEAL}}} .warn{{color:{AMBER}}} .bad{{color:{RED}}}
.sec{{font-size:1.1rem;font-weight:600;margin:.35rem 0}}
.list p,.log p{{margin:0;padding:.42rem 0;border-bottom:1px solid {PANEL};font-size:.97rem}}
.list p{{display:flex;justify-content:space-between;gap:1rem}} .list p span:first-child,.log time{{color:{MUTED}}}
.log p{{display:grid;grid-template-columns:4rem 1fr}} .log time{{font-variant-numeric:tabular-nums}}
.mv{{transition:transform {MOVE_S}s linear}}
@media (prefers-reduced-motion:reduce){{.mv,.robot img{{transition:none}}}}
@media (max-width:640px){{.vals,.vals.three{{grid-template-columns:repeat(2,1fr)}} .top{{flex-wrap:wrap}}}}
.stButton button{{min-height:2.7rem;padding:0 1.15rem}} .stButton button p{{font-weight:600}}
.stButton button[kind=primary]{{color:{PAGE}}} .stButton button:disabled{{opacity:.45}}
.st-key-estop button{{background:#C9443D;border-color:#C9443D;color:#fff}}
.st-key-estop button:hover{{background:#B53A34;border-color:#fff;color:#fff}}
</style>"""

FLOW = [(State.IDLE, "Idle"), (State.PREFLIGHT, "Preflight"), (State.SEARCH, "Search"),
        (State.APPROACH, "Approach"), (State.COLLECT, "Collect"), (State.RETURN, "Return")]
SIDE = [(State.MANUAL, "Manual"), (State.SAFE_STOP, "Safe stop"), (State.FAULT, "Fault")]

PHASES = {"OPENING_WINGS": "Opening the wings", "CONFIRMING_WINGS": "Opening the wings",
          "CONFIRMING_CONVEYOR": "Starting the conveyor", "COLLECTING": "Drawing the item in",
          "CLEARING": "Item collected"}
WHY = {
    State.IDLE: "Disarmed. Start the preflight checks when ready.",
    State.SEARCH: "Following the route and watching for a steady target.",
    State.APPROACH: "Keeping the target centred until navigation reports it is at the intake.",
    State.COLLECT: "The conveyor starts only after both wing locks are confirmed.",
    State.RETURN: "Localization, propulsion, link and battery allow the return.",
    State.MANUAL: "Autonomy is off until the operator resumes it.",
}


def esc(value) -> str:
    return html.escape(str(value))


def readable(code: str) -> str:
    """BIN_FULL -> Bin full"""
    text = code.replace("_", " ")
    return text[:1] + text[1:].lower() if text.isupper() else text


def plain(detail: str) -> str:
    """Turn log codes into words for the screen; exported logs keep the codes."""
    words = re.sub(r"[A-Z]+(?:_[A-Z]+)+", lambda m: m.group().replace("_", " ").lower(), detail)
    words = words.replace("battery_v", "battery voltage").replace("_", " ")
    return words.replace("comm loss", "communication lost").replace("ESTOP", "emergency stop").replace(" -> ", " to ")


def header(clock, running) -> str:
    return (f'<div class="top"><img src="{STATIC}/riva_logo.svg" alt="RIVA"><span class="sim">SIMULATION MODE</span>'
            f'<span class="clock">{"Running" if running else "Paused"}, {clock}</span></div>')


def headline(mission) -> str:
    state, tone, why = mission.state, "", WHY.get(mission.state, "")
    text = {State.IDLE: "Ready to start", State.SEARCH: "Searching for waste", State.RETURN: "Returning home",
            State.APPROACH: f"Moving to target {mission.target_id}", State.MANUAL: "Operator in control",
            State.COLLECT: PHASES.get(mission.phase, "Collecting")}.get(state, "")
    if state is State.PREFLIGHT:
        ready = mission.phase == "READY_TO_ARM"
        text = "Ready to arm" if ready else "Checking the robot"
        why = "All checks passed. Arming is a separate step." if ready else "Every check must pass before arming."
    elif state in (State.SAFE_STOP, State.FAULT):
        tone = "stop" if state is State.SAFE_STOP else "fault"
        text = "Stopped safely" if state is State.SAFE_STOP else "Stopped by a fault"
        sentence = plain(mission.stop_reason)
        sentence = sentence[:1].upper() + sentence[1:]
        why = f"{sentence}. An operator must fix the cause, then reset."
    return f'<div class="now {tone}">{esc(text)}</div><div class="why">{esc(why)}</div>'


def course(current: State) -> str:
    """The mission sequence, with the three states outside it set apart on the right."""
    def step(state, name):
        color = RED if state is State.FAULT else AMBER if (state, name) in SIDE else TEAL
        return f'<span class="on" style="background:{color}">{name}</span>' if state is current else f"<span>{name}</span>"
    return (f'<div class="course" role="img" aria-label="Mission state: {current.value}">' + "".join(step(*s) for s in FLOW)
            + '<span class="gap"></span>' + "".join(step(*s) for s in SIDE) + "</div>")


def values(rows, three=False) -> str:
    return f'<div class="vals{" three" if three else ""}">' + "".join(
        f'<div><span>{esc(n)}</span><b class="{tone}">{esc(v)}</b></div>' for n, v, tone in rows) + "</div>"


def section(title, rows) -> str:
    return f'<div class="sec">{esc(title)}</div><div class="list">' + "".join(
        f'<p><span>{esc(k)}</span><span class="{tone}">{esc(v)}</span></p>' for k, v, tone in rows) + "</div>"


def event_list(events) -> str:
    return '<div class="sec">Latest events</div><div class="log">' + "".join(
        f'<p><time>{e["t_ms"] / 1000:.1f} s</time><span>{esc(readable(e["event"]))}: {esc(plain(e["detail"]))}</span></p>'
        for e in events) + "</div>"


def wing_frame(positions) -> int:
    return round(sum(positions) / 2 * (WING_FRAMES - 1))


# ---------------------------------------------------------------- pictures (rendered from the Rev G CAD)
def pond(world, path, waypoint, returning, heading_deg, wings, item_seen) -> str:
    k = 34      # units per metre; pond.jpg covers world x -2..15.5 and y -2.4..9.6
    px = lambda x, y: (round((x + 2) * k, 1), round((9.6 - y) * k, 1))
    line = lambda pts: " ".join(f"{a},{b}" for a, b in (px(*p) for p in pts))
    out = ['<div class="pic"><svg viewBox="0 18 595 366" role="img" aria-label="Simulated pond with route, path and robot">'
           f'<image href="{STATIC}/pond.jpg" width="595" height="408"/>'
           f'<polyline points="{line(ROUTE)}" fill="none" stroke="#fff" stroke-opacity=".5" stroke-width="1.6" '
           'stroke-dasharray="2 7" stroke-linecap="round"/>'
           f'<polyline points="{line(path[-3000:])}" fill="none" stroke="#BDF3EC" stroke-opacity=".85" stroke-width="2.6" '
           'stroke-linejoin="round" stroke-linecap="round"/>']
    for i, p in enumerate(ROUTE):
        x, y = px(*p)
        on = i == waypoint and not returning
        out.append(f'<circle cx="{x}" cy="{y}" r="9.5" fill="{"#fff" if on else PAGE}" fill-opacity="{1 if on else .55}"/>'
                   f'<text x="{x}" y="{y + 4}" text-anchor="middle" font-size="11.5" font-weight="600" '
                   f'fill="{PAGE if on else "#fff"}">{i + 1}</text>')
    hx, hy = px(*HOME)
    out.append(f'<text x="{hx - 63}" y="{hy + 50}" font-size="12.5" fill="#fff">Home</text>')
    for item in world.items:
        x, y = px(item.x, item.y)
        if item.item_id == item_seen:
            out.append(f'<circle cx="{x}" cy="{y}" r="17" fill="none" stroke="{AMBER}" stroke-width="2"/>')
        out.append(f'<image href="{STATIC}/bottle_top.png" x="{x - 11}" y="{y - 11}" width="22" height="22"/>')
    x, y = px(world.x, world.y)
    dx, dy = 6 * k * math.cos(math.radians(35)), 6 * k * math.sin(math.radians(35))
    out.append(f'<g class="mv" style="transform:translate({x}px,{y}px)"><g class="mv" style="transform:rotate({-heading_deg:.1f}deg)">'
               f'<path d="M22,0 L{dx:.0f},{-dy:.0f} A{6 * k},{6 * k} 0 0 1 {dx:.0f},{dy:.0f} Z" fill="#fff" fill-opacity=".1"/>'
               f'<image href="{STATIC}/top_{wing_frame(wings)}.png" x="-51" y="-51" width="102" height="102"/></g></g>'
               '<path d="M507,366 v5 h68 v-5" fill="none" stroke="#fff" stroke-width="1.3"/>'
               '<text x="541" y="363" text-anchor="middle" font-size="12" fill="#fff">2 m</text></svg></div>')
    return "".join(out)


def camera(obs) -> str:
    out = ['<div class="pic"><svg viewBox="0 152 640 298" role="img" aria-label="Simulated camera view">'
           f'<image href="{STATIC}/camera.jpg" width="640" height="480"/>']
    if obs and obs.valid:
        x, y, w, h = obs.bbox_xywh
        color = TEAL if obs.aligned else AMBER
        out.append(f'<image href="{STATIC}/bottle.png" x="{x:.0f}" y="{y:.0f}" width="{w:.0f}" height="{h:.0f}"/>'
                   f'<rect x="{x:.0f}" y="{y:.0f}" width="{w:.0f}" height="{h:.0f}" rx="5" fill="none" stroke="{color}" stroke-width="3"/>'
                   f'<text x="{min(max(x, 8), 400):.0f}" y="{y - 9:.0f}" font-size="19" font-weight="600" fill="#fff" '
                   f'stroke="{PAGE}" stroke-width="4" paint-order="stroke">Target {obs.track_id}, confidence {obs.confidence:.2f}</text>')
    return "".join(out) + (f'</svg><span class="tag">Simulated camera{"" if obs and obs.valid else ": no target in view"}</span></div>')


WING_TEXT = {"CLOSED": "Stowed", "OPEN_LOCKED": "Open, locked", "OPENING": "Opening", "LOCKING": "Locking",
             "CLOSING": "Closing", "UNLOCKING_OPEN": "Unlocking", "UNLOCKING_CLOSE": "Unlocking",
             "STOPPED": "Stopped", "FAULT": "Fault"}
BELT_TEXT = {"STOPPED": "Stopped", "RUNNING": "Running", "RECOVERY": "Clearing jam", "JAM_LOCKOUT": "Jammed"}


def robot(wings, link_lost) -> str:
    frame = wing_frame(wings)
    images = "".join(f'<img src="{STATIC}/robot_{i}.jpg" class="{"on" if i == frame else ""}" alt="">' for i in range(WING_FRAMES))
    note = "Link lost: values are old" if link_lost else "Robot model from Rev G CAD"
    return f'<div class="{"old" if link_lost else ""}"><div class="pic robot">{images}<span class="tag">{note}</span></div></div>'
