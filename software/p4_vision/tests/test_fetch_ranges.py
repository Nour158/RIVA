import hashlib
import http.server
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path

DATA = bytes(range(256)) * 12000  # about 3 MB
SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "fetch_ranges.py"


class Handler(http.server.BaseHTTPRequestHandler):
    shift = 0  # non-zero: lie about the total size

    def do_GET(self):
        first, last = map(int, self.headers["Range"].split("=")[1].split("-"))
        self.send_response(206)
        self.send_header("Content-Range", f"bytes {first}-{last}/{len(DATA) + self.shift}")
        self.send_header("Content-Length", str(last - first + 1))
        self.end_headers()
        self.wfile.write(DATA[first:last + 1])

    def log_message(self, *args):
        pass


class FetchRangeTests(unittest.TestCase):
    def setUp(self):
        Handler.shift = 0
        self.server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.tmp = tempfile.TemporaryDirectory()
        self.out = Path(self.tmp.name) / "file.bin"
        self.url = f"http://127.0.0.1:{self.server.server_port}/f"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.tmp.cleanup()

    def run_fetch(self, sha=hashlib.sha256(DATA).hexdigest(), timeout=60):
        return subprocess.run(
            [sys.executable, str(SCRIPT), self.url, str(self.out), "--size", str(len(DATA)),
             "--piece-mb", "1", "--sha256", sha], capture_output=True, text=True, timeout=timeout)

    def test_resumes_from_prefix_and_piece(self):
        self.out.write_bytes(DATA[:1000])
        pieces = Path(str(self.out) + ".pieces")
        pieces.mkdir()
        (pieces / "2000000_500000").write_bytes(DATA[2000000:2100000])
        result = self.run_fetch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.out.read_bytes(), DATA)

    def test_wrong_hash_replaces_nothing(self):
        result = self.run_fetch(sha="0" * 64)
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.out.exists())

    def test_wrong_total_in_content_range_is_rejected(self):
        Handler.shift = 1
        with self.assertRaises(subprocess.TimeoutExpired):  # keeps retrying, accepts nothing
            self.run_fetch(timeout=8)
        self.assertFalse(self.out.exists())
        self.assertEqual(sum(p.stat().st_size for p in Path(self.tmp.name).rglob("*_*")), 0)


if __name__ == "__main__":
    unittest.main()
