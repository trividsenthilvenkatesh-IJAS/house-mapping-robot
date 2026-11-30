#!/usr/bin/env python3
"""
map_receiver.py - companion script for house_mapper.ino

Reads the robot's USB serial stream, parses MAP dumps and STATUS lines,
saves timestamped maps (+ latest copies + optional PNG) and, optionally,
commits and pushes them to GitHub.

Quick start
-----------
    pip install -r requirements.txt
    python map_receiver.py --port /dev/ttyACM0 --no-push        # Linux
    python map_receiver.py --port COM5 --no-push                # Windows
    python map_receiver.py --port /dev/cu.usbmodem14101         # macOS, with push

While it runs, type robot commands (e.g. START_MODE_FRONTIER, DUMP_MAP, STOP)
and press Enter - they are forwarded to the robot.

GitHub push (optional)
----------------------
  * --repo-dir must be a local clone of the target repo (default: this folder).
  * Auth option A: export GITHUB_TOKEN=<fine-grained token with Contents: write>
      The push URL containing the token is built at runtime, never printed,
      never written to .git/config, and scrubbed from any git error output.
  * Auth option B: no GITHUB_TOKEN -> plain `git push origin`, which uses your
      git credential helper / SSH key.
  * Owner/repo/branch: --owner/--repo/--branch or env HMR_OWNER/HMR_REPO/
      HMR_BRANCH (default trividsenthilvenkatesh-IJAS/house-mapping-robot, main).
  * --no-push saves files only.

Serial protocol (robot -> PC), one record per line
--------------------------------------------------
  MAP_BEGIN w=40 h=40 cell=15 ox=20 oy=20 rx=21 ry=20 th=12.5 seq=3
  ROW <r> <w chars>        r = 0..h-1, row 0 = TOP (max y). '?' unknown,
                           '.' free, 'o' occupied (weak), '#' occupied (strong)
  MAP_END seq=3 rows=40 chk=<sum of row-char ASCII codes mod 65536>
  STATUS key=value ...     (ms, mode, profile, x, y, th, front, bat, ram ...)
  EVT <name> [key=value]   events (MODE_START, MODE_DONE, BATTERY_LOW ...)
  DIAG / CAL / HELP / OK / ERR / READY   informational
Other lines may be interleaved between ROW lines; they are handled normally.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import os
import queue
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Iterator, Optional

import numpy as np

DEFAULT_OWNER = "trividsenthilvenkatesh-IJAS"
DEFAULT_REPO = "house-mapping-robot"
DEFAULT_BRANCH = "main"

CELL_CODES = {"?": 0, ".": 1, "o": 2, "#": 3}          # same as the sketch
CODE_COLORS = np.array([[150, 150, 150],               # unknown  - grey
                        [255, 255, 255],               # free     - white
                        [240, 160, 40],                # weak occ - orange
                        [20, 20, 20]], dtype=np.uint8)  # strong   - black


# ----------------------------------------------------------------------------
# Parsing
# ----------------------------------------------------------------------------
def parse_kv(text: str) -> dict:
    """'a=1 b=x' -> {'a': 1, 'b': 'x'} with ints/floats converted."""
    out: dict = {}
    for tok in text.split():
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        for cast in (int, float):
            try:
                out[k] = cast(v)
                break
            except ValueError:
                pass
        else:
            out[k] = v
    return out


@dataclass
class MapDump:
    meta: dict
    rows: list[str]
    checksum_ok: bool

    @property
    def grid(self) -> np.ndarray:
        """h x w uint8 array of cell codes, row 0 = top (max y)."""
        return np.array([[CELL_CODES.get(c, 0) for c in r] for r in self.rows], dtype=np.uint8)

    def counts(self) -> dict:
        g = self.grid
        return {name: int((g == code).sum())
                for name, code in (("unknown", 0), ("free", 1), ("occ_weak", 2), ("occ_strong", 3))}


@dataclass
class ProtocolParser:
    """Feed lines one at a time; returns ('map'|'status'|'evt'|'info'|'error', payload)."""
    _meta: Optional[dict] = None
    _rows: dict = field(default_factory=dict)

    def feed(self, line: str):
        line = line.strip()
        if not line:
            return None
        tag, _, rest = line.partition(" ")
        if tag == "MAP_BEGIN":
            self._meta, self._rows = parse_kv(rest), {}
            return None
        if tag == "ROW":
            if self._meta is None:
                return ("error", "ROW outside MAP_BEGIN/MAP_END")
            idx, _, chars = rest.partition(" ")
            try:
                self._rows[int(idx)] = chars
            except ValueError:
                return ("error", f"bad ROW line: {line[:40]}")
            return None
        if tag == "MAP_END":
            return self._finish_map(parse_kv(rest))
        if tag == "STATUS":
            return ("status", parse_kv(rest))
        if tag == "EVT":
            return ("evt", rest)
        return ("info", line)

    def _finish_map(self, end: dict):
        meta, rows = self._meta, self._rows
        self._meta, self._rows = None, {}
        if meta is None:
            return ("error", "MAP_END without MAP_BEGIN")
        w, h = int(meta.get("w", 0)), int(meta.get("h", 0))
        if sorted(rows) != list(range(h)) or any(len(r) != w for r in rows.values()):
            return ("error", f"incomplete map: got {len(rows)}/{h} rows")
        ordered = [rows[i] for i in range(h)]
        chk = sum(ord(c) for r in ordered for c in r) & 0xFFFF
        ok = ("chk" not in end) or (int(end["chk"]) == chk)
        meta.update({"end": end, "chk_calc": chk})
        return ("map", MapDump(meta, ordered, ok))


# ----------------------------------------------------------------------------
# Saving
# ----------------------------------------------------------------------------
def render_png(dump: MapDump, path: Path, scale: int = 10) -> bool:
    """Write a PNG (Pillow, else matplotlib). Returns False if neither exists."""
    img = CODE_COLORS[dump.grid]
    m = dump.meta
    for key_x, key_y, color in (("ox", "oy", (40, 90, 255)), ("rx", "ry", (230, 30, 30))):
        if key_x in m and key_y in m:
            cx, cy = int(m[key_x]), int(m[key_y])
            r = int(m["h"]) - 1 - cy                       # grid y -> image row
            if 0 <= r < img.shape[0] and 0 <= cx < img.shape[1]:
                img[r, cx] = color
    try:
        from PIL import Image
        Image.fromarray(img).resize((img.shape[1] * scale, img.shape[0] * scale),
                                    Image.NEAREST).save(path)
        return True
    except ImportError:
        pass
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.imsave(path, np.kron(img, np.ones((scale, scale, 1), dtype=np.uint8)))
        return True
    except ImportError:
        return False


def save_dump(dump: MapDump, status: dict, out_dir: Path, png: bool) -> list[Path]:
    """Save map_<timestamp>_seqN.{txt,json,png} plus latest.* copies."""
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = out_dir / f"map_{stamp}_seq{dump.meta.get('seq', 0)}"
    text = "\n".join(dump.rows) + "\n"
    info = {"saved_at": _dt.datetime.now().isoformat(timespec="seconds"),
            "meta": dump.meta, "checksum_ok": dump.checksum_ok,
            "counts": dump.counts(), "last_status": status}
    written = []
    for target in (base, out_dir / "latest"):
        target.with_suffix(".txt").write_text(text)
        target.with_suffix(".json").write_text(json.dumps(info, indent=2))
        written += [target.with_suffix(".txt"), target.with_suffix(".json")]
        if png and render_png(dump, target.with_suffix(".png")):
            written.append(target.with_suffix(".png"))
    return written


# ----------------------------------------------------------------------------
# Git
# ----------------------------------------------------------------------------
class GitPublisher:
    def __init__(self, repo_dir: Path, owner: str, repo: str, branch: str,
                 min_interval_s: float, enabled: bool):
        self.repo_dir, self.owner, self.repo, self.branch = repo_dir, owner, repo, branch
        self.min_interval_s, self.enabled = min_interval_s, enabled
        self._last_push = 0.0
        self._token = os.environ.get("GITHUB_TOKEN", "").strip()

    def _scrub(self, text: str) -> str:
        return text.replace(self._token, "***") if self._token else text

    def _git(self, *args: str, check: bool = True) -> subprocess.CompletedProcess:
        env = dict(os.environ, GIT_TERMINAL_PROMPT="0")
        res = subprocess.run(["git", *args], cwd=self.repo_dir, env=env,
                             capture_output=True, text=True)
        if check and res.returncode != 0:
            raise RuntimeError(self._scrub(res.stderr.strip() or res.stdout.strip()))
        return res

    def publish(self, paths: Iterable[Path], message: str) -> None:
        if not self.enabled:
            return
        if self._git("rev-parse", "--is-inside-work-tree", check=False).returncode != 0:
            print(f"[git] {self.repo_dir} is not a git clone - skipping commit/push")
            return
        rel = [str(p.resolve().relative_to(self.repo_dir.resolve())) for p in paths]
        self._git("add", "--", *rel)
        if self._git("diff", "--cached", "--quiet", check=False).returncode == 0:
            return                                         # nothing new
        self._git("commit", "-m", message)
        print(f"[git] committed: {message}")
        if time.time() - self._last_push < self.min_interval_s:
            print("[git] push deferred (rate limit); will go out with the next map")
            return
        self.push()

    def push(self) -> None:
        if self._token:
            # Built at runtime, passed only as an argument, never printed/saved.
            url = f"https://x-access-token:{self._token}@github.com/{self.owner}/{self.repo}.git"
            self._git("push", url, f"HEAD:{self.branch}")
        else:
            self._git("push", "origin", f"HEAD:{self.branch}")   # credential helper / SSH
        self._last_push = time.time()
        print(f"[git] pushed to {self.owner}/{self.repo}@{self.branch}")


# ----------------------------------------------------------------------------
# I/O
# ----------------------------------------------------------------------------
def serial_lines(port: str, baud: int, outbox: "queue.Queue[str]") -> Iterator[str]:
    import serial                                            # pyserial
    with serial.Serial(port, baud, timeout=0.2) as ser:
        time.sleep(2.0)                                      # Uno resets on open
        buf = b""
        while True:
            while not outbox.empty():
                ser.write((outbox.get() + "\n").encode("ascii", "ignore"))
            buf += ser.read(ser.in_waiting or 1)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                yield raw.decode("ascii", "replace").rstrip("\r")


def file_lines(path: Path) -> Iterator[str]:
    with open(path, encoding="ascii", errors="replace") as fh:
        for line in fh:
            yield line.rstrip("\n")


def stdin_forwarder(outbox: "queue.Queue[str]") -> None:
    for line in sys.stdin:
        cmd = line.strip()
        if cmd:
            outbox.put(cmd)


def build_args(argv=None) -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    p = argparse.ArgumentParser(description="Receive maps from house_mapper.ino")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port, e.g. /dev/ttyACM0 or COM5")
    src.add_argument("--replay", type=Path, help="parse a saved serial log instead")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--repo-dir", type=Path, default=here, help="local git clone (default: script folder)")
    p.add_argument("--out", type=Path, default=None, help="map folder (default: <repo-dir>/maps)")
    p.add_argument("--no-png", action="store_true", help="skip PNG rendering")
    p.add_argument("--no-push", action="store_true", help="save files only; no git commit/push")
    p.add_argument("--owner", default=os.environ.get("HMR_OWNER", DEFAULT_OWNER))
    p.add_argument("--repo", default=os.environ.get("HMR_REPO", DEFAULT_REPO))
    p.add_argument("--branch", default=os.environ.get("HMR_BRANCH", DEFAULT_BRANCH))
    p.add_argument("--push-interval", type=float, default=60.0, help="min seconds between pushes")
    p.add_argument("--send", action="append", default=[], help="command to send at start (repeatable)")
    p.add_argument("--log", type=Path, default=None, help="also append raw serial lines here")
    return p.parse_args(argv)


def run(args: argparse.Namespace) -> int:
    out_dir = args.out or (args.repo_dir / "maps")
    git = GitPublisher(args.repo_dir, args.owner, args.repo, args.branch,
                       args.push_interval, enabled=not args.no_push)
    parser, status, outbox = ProtocolParser(), {}, queue.Queue()
    for cmd in args.send:
        outbox.put(cmd)

    if args.port:
        threading.Thread(target=stdin_forwarder, args=(outbox,), daemon=True).start()
        lines = serial_lines(args.port, args.baud, outbox)
    else:
        lines = file_lines(args.replay)

    log = open(args.log, "a") if args.log else None
    maps_saved = 0
    try:
        for line in lines:
            if log:
                log.write(line + "\n")
            result = parser.feed(line)
            if result is None:
                continue
            kind, payload = result
            if kind == "status":
                status = payload
                print(f"[status] mode={payload.get('mode')} x={payload.get('x')} "
                      f"y={payload.get('y')} th={payload.get('th')} front={payload.get('front')} "
                      f"bat={payload.get('bat')}")
            elif kind == "map":
                files = save_dump(payload, status, out_dir, png=not args.no_png)
                maps_saved += 1
                flag = "" if payload.checksum_ok else "  (CHECKSUM MISMATCH - saved anyway)"
                print(f"[map] seq={payload.meta.get('seq')} {payload.counts()} -> {files[0].name}{flag}")
                try:
                    git.publish(files, f"Map seq {payload.meta.get('seq')} "
                                       f"({_dt.datetime.now():%Y-%m-%d %H:%M:%S})")
                except Exception as exc:                     # keep receiving maps
                    print(f"[git] failed: {exc}")
            elif kind == "evt":
                print(f"[event] {payload}")
            elif kind == "error":
                print(f"[warn] {payload}")
            else:
                print(f"[robot] {payload}")
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        if log:
            log.close()
    return 0 if (args.port or maps_saved) else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(line_buffering=True)          # show lines immediately
    sys.exit(run(build_args()))
