"""Copy Jaslim's P5 classes, unmodified, from his notebook into vendor/p5_fake_mcu.py.

Usage: python tools/extract_p5.py path/to/RIVA_P5_Embedded_Safety.ipynb
Run it again whenever Jaslim releases a new version, then rerun the P6 tests.
"""
import json
import sys
from pathlib import Path

MARKERS = ("class SimClock", "def encode_frame", "class FakeMCU", "class FakeSerial")


def build(notebook_path) -> str:
    notebook = json.loads(Path(notebook_path).read_text(encoding="utf-8"))
    code = ["".join(c["source"]) for c in notebook["cells"] if c["cell_type"] == "code"]
    parts = []
    for marker in MARKERS:
        matches = [c for c in code if marker in c and "unittest" not in c]
        if len(matches) != 1:
            raise SystemExit(f"Expected exactly one cell containing {marker!r}, found {len(matches)}")
        parts.append(matches[0].rstrip())
    header = ('"""P5 fake MCU by Jaslim. Extracted verbatim from his notebook by tools/extract_p5.py.\n'
              'DO NOT EDIT: P5 owns this code. Simulation only.\n"""\n')
    return header + "\n\n\n".join(parts) + "\n"


def main():
    out = Path(__file__).resolve().parent.parent / "vendor" / "p5_fake_mcu.py"
    out.write_text(build(sys.argv[1]), encoding="utf-8")
    print("Wrote", out)


if __name__ == "__main__":
    main()
