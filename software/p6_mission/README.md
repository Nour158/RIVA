# RIVA P6: mission intelligence and dashboard

**Simulation only.** No camera, detector, ROS, ESP32 or physical robot is used.

## Run it
Python 3.11 or newer (needed by Streamlit). The mission core, tests and scenarios need no installation.

```bash
cd P6-Mission
python -m unittest discover -s tests -t . -v    # automated tests
python scenarios.py                             # discussion scenarios A-E

python -m venv .venv
source .venv/bin/activate                       # Windows: .venv\Scripts\activate
pip install -r requirements.txt
streamlit run dashboard.py
```
On macOS use `python3` if `python` is not found.

In the dashboard press **Start preflight**, then **Arm robot**. The simulated pond already has six bottles. Turn on **Test tools** to replay a scenario or inject a fault.

## Files

| File | Purpose |
|---|---|
| `mission_manager.py` | State machine, safety decisions, target filter |
| `interfaces.py`, `config.json` | Messages shared with P4, P5 and Team A; settings |
| `p4_adapter.py` | Connects Andrew's real output |
| `mock_mcu.py`, `vendor/p5_fake_mcu.py` | P5 adapter and simulated sensors; Jaslim's unmodified code |
| `mock_vision.py`, `mock_navigation.py` | Simulated P4 and Team A |
| `simulation.py`, `scenarios.py` | Shared clock, replay, scenarios |
| `dashboard.py`, `dashboard_views.py` | Dashboard and its drawing helpers |
| `static/`, `.streamlit/` | Logo, pictures, fonts (Barlow, open licence) and theme; works offline |
| `tools/render_assets.py` | Renders the pictures from the Rev G CAD (needs Blender; not needed to run) |
| `event_logger.py` | JSON and CSV logs |
| `docs/` | Interfaces, transitions, open team decisions, contribution notes |
| `CHANGELOG.md` | What changed after the independent review |
| `results/` | Real output from the runs, plus screenshots |

## Known limitations
- The water, camera and robot pictures are computer renders, not photographs. The robot shape comes from the Rev G CAD.
- No real detector is connected. P4 does not supply capture timestamps yet.
- No intake sensor exists in the design, so collection confirmation is simulated.
- Navigation is a scripted stand-in with no wind, current or inertia.
- Timing and thresholds are simulation choices, not measured performance. Battery is shown in volts because P5 reports no percentage.
- P5 is Jaslim's update of 25 December 2026, unmodified. It is a simulation, not ESP32 firmware.
- Several interface choices are not agreed yet. See `docs/TEAM_DECISIONS.md`.
- During COLLECT the boat may creep without seeing the item for up to 4 s, because the item is then under the bow.
- Obstacle handling is hold, then stop. It does not apply in MANUAL. Avoidance belongs to Team A.
- P4 exposes one selected target. An ignored target can hide another until P4 selects a new one.
- Dashboard logs are lost when its browser session ends unless exported.

Two tests need teammates' files and are otherwise skipped: set `RIVA_P4_PATH` to Andrew's `RIVA_Vision_Handoff` folder and `RIVA_P5_NOTEBOOK` to Jaslim's notebook.
