"""Mission event log with JSON and CSV export. Timestamps are simulated milliseconds."""
from __future__ import annotations

import csv
import json
from pathlib import Path


class EventLogger:
    def __init__(self, clock):
        self.clock = clock
        self.events: list[dict] = []
        self.trace: list[dict] = []

    def log(self, event: str, state: str, detail: str = "", **data) -> dict:
        row = {"seq": len(self.events), "t_ms": self.clock.now_ms, "event": event,
               "state": state, "detail": detail, "data": data}
        self.events.append(row)
        return row

    def of_type(self, *names) -> list[dict]:
        return [e for e in self.events if e["event"] in names]

    @property
    def transitions(self) -> list[dict]:
        return self.of_type("STATE_TRANSITION")

    @property
    def faults(self) -> list[dict]:
        return self.of_type("FAULT_ENTERED", "SAFE_STOP_ENTERED")

    def to_json(self, statistics=None, title="") -> str:
        return json.dumps({"mode": "SIMULATION", "time_base": "simulated milliseconds", "title": title,
                           "statistics": statistics or {}, "events": self.events}, indent=1)

    @staticmethod
    def _write_csv(path, rows, columns):
        with Path(path).open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, columns, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)

    def export(self, folder, prefix="", statistics=None, title=""):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f"{prefix}event_log.json").write_text(self.to_json(statistics, title), encoding="utf-8")
        rows = [{**e, "mode": "SIMULATION", "data": json.dumps(e["data"], sort_keys=True)} for e in self.events]
        self._write_csv(folder / f"{prefix}event_log.csv", rows,
                        ["mode", "seq", "t_ms", "event", "state", "detail", "data"])
        if self.trace:
            self._write_csv(folder / f"{prefix}mission_trace.csv", self.trace, list(self.trace[0]))
