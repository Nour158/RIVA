"""Resumable multi-connection download using a queue of small byte ranges.

Pieces live in OUT.pieces/ named <offset>_<length>; rerunning continues them.
An existing OUT file is kept as the finished prefix. A slow or broken
connection is dropped and its piece resumed, so one bad stream cannot stall the
whole file. Every response must answer the exact range and total size asked for.
With --sha256 the joined file is checked before it replaces anything; without it,
verify the result yourself (checksum or ZIP CRC).
"""
import argparse
import hashlib
import os
import queue
import shutil
import threading
import time
import urllib.request
from pathlib import Path


def plan(work, start, size, piece):
    """Return [(offset, length)] covering start..size, reusing piece files on disk."""
    have = sorted(tuple(map(int, p.name.split("_"))) for p in work.glob("*_*") if p.name[0].isdigit())
    ranges, pos = [], start
    for off, length in have + [(size, 0)]:
        if off < pos and length:
            raise SystemExit(f"Overlapping piece at {off}; not touching anything")
        while pos < off:
            n = min(piece, off - pos)
            ranges.append((pos, n))
            pos += n
        if length:
            ranges.append((off, length))
            pos = off + length
    return ranges


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 22), b""):
            h.update(block)
    return h.hexdigest()


def fetch(url, path, off, length, total, min_rate, window):
    have = path.stat().st_size if path.exists() else 0
    if have > length:
        raise IOError(f"{path.name} is longer than its range")
    if have == length:
        return
    first = off + have
    req = urllib.request.Request(url, headers={"Range": f"bytes={first}-{off + length - 1}"})
    with urllib.request.urlopen(req, timeout=window) as r, path.open("ab") as f:
        want = f"bytes {first}-{off + length - 1}/{total}"
        if r.status != 206 or r.headers.get("Content-Range") != want:
            raise IOError(f"expected 206 '{want}', got {r.status} '{r.headers.get('Content-Range')}'")
        mark, got = time.time(), 0
        while have < length:
            block = r.read1(65536)
            if not block:
                raise IOError("connection closed early")
            block = block[:length - have]
            f.write(block)
            have += len(block)
            got += len(block)
            if time.time() - mark > window:
                if got / (time.time() - mark) < min_rate:
                    raise IOError("too slow, reconnecting")
                mark, got = time.time(), 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("url")
    ap.add_argument("out", type=Path)
    ap.add_argument("--size", type=int, required=True)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--piece-mb", type=int, default=32)
    ap.add_argument("--sha256", help="expected digest of the finished file")
    a = ap.parse_args()

    prefix = a.out.stat().st_size if a.out.exists() else 0
    if prefix >= a.size:
        if prefix != a.size:
            raise SystemExit("ERROR: file is larger than expected")
        if a.sha256 and sha256_of(a.out) != a.sha256:
            raise SystemExit("ERROR: existing file has the wrong SHA-256")
        print("already complete")
        return
    work = Path(str(a.out) + ".pieces")
    work.mkdir(exist_ok=True)
    ranges = plan(work, prefix, a.size, a.piece_mb << 20)
    todo = queue.Queue()
    for r in ranges:
        todo.put(r)
    failed = []

    def worker():
        while True:
            try:
                off, length = todo.get_nowait()
            except queue.Empty:
                return
            path = work / f"{off}_{length}"
            for attempt in range(1, 201):
                try:
                    fetch(a.url, path, off, length, a.size, min_rate=40_000, window=45)
                    break
                except Exception as e:  # network errors of many types; all retried
                    if attempt % 20 == 0:
                        print(f"piece {off}: attempt {attempt}: {e}", flush=True)
                    time.sleep(3)
            else:
                failed.append(off)

    threads = [threading.Thread(target=worker, daemon=True) for _ in range(a.workers)]
    for t in threads:
        t.start()

    def done():
        return prefix + sum(p.stat().st_size for p in work.glob("*_*") if p.name[0].isdigit())

    last, last_time = done(), time.time()
    while any(t.is_alive() for t in threads):
        time.sleep(5)
        if time.time() - last_time >= 60:
            now = done()
            rate = (now - last) / (time.time() - last_time)
            eta = (a.size - now) / rate / 60 if rate > 0 else -1
            print(f"{now / a.size:.1%} {now} bytes {rate / 1e3:.0f} kB/s eta {eta:.0f} min", flush=True)
            last, last_time = now, time.time()
    if failed:
        raise SystemExit(f"{len(failed)} pieces failed; rerun to resume")

    joined = Path(str(a.out) + ".joined")
    with joined.open("wb") as out:
        if prefix:
            with a.out.open("rb") as f:
                shutil.copyfileobj(f, out, 1 << 22)
        for off, length in ranges:
            if out.tell() != off or (work / f"{off}_{length}").stat().st_size != length:
                raise SystemExit(f"Piece at {off} inconsistent; nothing replaced")
            with (work / f"{off}_{length}").open("rb") as f:
                shutil.copyfileobj(f, out, 1 << 22)
    if joined.stat().st_size != a.size:
        raise SystemExit("Joined size wrong; nothing replaced")
    if a.sha256 and sha256_of(joined) != a.sha256:
        raise SystemExit("SHA-256 mismatch; nothing replaced, pieces kept")
    os.replace(joined, a.out)
    shutil.rmtree(work, ignore_errors=True)  # exFAT ._ files can vanish mid-delete
    print("COMPLETE", a.size)


if __name__ == "__main__":
    main()
