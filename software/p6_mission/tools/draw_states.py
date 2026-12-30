"""Draw docs/state_diagram.png from the ALLOWED table in mission_manager.py. Needs Graphviz (dot)."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from mission_manager import ALLOWED  # noqa: E402

COLOR = {"FAULT": "#FF6B6B", "SAFE_STOP": "#F5B041", "MANUAL": "#F5B041"}
# The guard that matters most on each normal-flow edge.
LABEL = {("IDLE", "PREFLIGHT"): "operator start", ("PREFLIGHT", "SEARCH"): "checks pass +\\noperator arm",
         ("PREFLIGHT", "IDLE"): "failed / timeout", ("SEARCH", "APPROACH"): "5 good frames",
         ("APPROACH", "COLLECT"): "navigation ready +\\ntarget in newest frame", ("APPROACH", "SEARCH"): "target lost /\\nobstacle / camera restart",
         ("COLLECT", "SEARCH"): "item confirmed /\\nobstacle / timeout", ("RETURN", "IDLE"): "home + disarmed",
         ("MANUAL", "SEARCH"): "operator resume", ("SAFE_STOP", "IDLE"): "operator reset", ("FAULT", "IDLE"): "operator reset",
         ("SAFE_STOP", "FAULT"): "stop not confirmed\\nin 0.5 s / P5 fault"}
lines = ["digraph { rankdir=LR; nodesep=.45; ranksep=.7; node [shape=box style=\"rounded,filled\" fontname=Helvetica];"
         " edge [color=\"#456A93\"];"]
for source, targets in ALLOWED.items():
    lines.append(f'{source.value} [fillcolor="{COLOR.get(source.value, "#2EC4B6")}"];')
    for target in sorted(targets):
        # FAULT is reachable from every state; draw it lightly to keep the mission flow readable.
        style = {"FAULT": '[color="#FF6B6B" style=dotted]', "SAFE_STOP": '[color="#D48A17" style=dashed]'}
        text = LABEL.get((source.value, target.value), "")
        lines.append(f'{source.value} -> {target.value} {style.get(target.value, "[penwidth=1.6]")[:-1]} '
                     f'label="{text}" fontname=Helvetica fontsize=10];')
subprocess.run(["dot", "-Tpng", "-Gdpi=130", "-o", str(ROOT / "docs/state_diagram.png")],
               input="\n".join(lines) + "}", text=True, check=True)
