#!/usr/bin/env python3
"""On-device: list bookmark presses in routes (scans qlogs, falls back to rlogs).

Usage: python find_bookmarks.py <route_prefix> [<route_prefix> ...]
  e.g. /data/media/0/realdata/000002ad--0cf5ee7df1

Prints per route: wall-clock span, per-segment speed, and every
userBookmark / bookmarkButton event with segment, offset in segment and vEgo.
"""
import datetime
import glob
import os
import sys

sys.path.insert(0, "/data/openpilot")
sys.path.insert(0, "/data/openpilot/openpilot")

from tools.lib.logreader import LogReader  # noqa: E402

BOOKMARK = ("userBookmark", "bookmarkButton")


def wall(ns):
  return datetime.datetime.fromtimestamp(ns * 1e-9, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S")


def scan(route):
  segs = sorted(glob.glob(f"{route}--*"), key=lambda p: int(p.rsplit("--", 1)[-1]))
  print(f"\n=== {os.path.basename(route)} ({len(segs)} segs) ===", flush=True)
  found = []
  for sp in segs:
    seg = int(sp.rsplit("--", 1)[-1])
    path = next((os.path.join(sp, f) for f in ("qlog.zst", "rlog.zst") if os.path.exists(os.path.join(sp, f))), None)
    if path is None:
      continue
    t0 = None
    v = None
    vs = []
    lat = 0
    n_cc = 0
    wall_ns = None
    wall_mono = None
    try:
      for msg in LogReader(path):
        w = msg.which()
        t = msg.logMonoTime * 1e-9
        if w in ("initData", "sentinel"):  # stamped with route start, not segment start
          continue
        if t0 is None:
          t0 = t
        if w == "carState":
          v = msg.carState.vEgo
          vs.append(v)
        elif w == "carControl":
          n_cc += 1
          lat += 1 if msg.carControl.latActive else 0
        elif w == "clocks" and wall_ns is None:
          wall_ns = msg.clocks.wallTimeNanos
          wall_mono = t
        elif w in BOOKMARK:
          # one press is logged as both bookmarkButton and userBookmark
          if found and found[-1][0] == seg and abs(found[-1][1] - (t - t0)) < 1.0:
            continue
          found.append((seg, t - t0, v, w, wall_ns + int((t - wall_mono) * 1e9) if wall_ns else None))
    except Exception as e:  # noqa: BLE001
      print(f"  seg {seg}: READ FAIL {e}", flush=True)
      continue
    vm = sum(vs) / len(vs) * 3.6 if vs else 0.0
    vx = max(vs) * 3.6 if vs else 0.0
    ws = wall(wall_ns) if wall_ns else "?"
    print(f"  seg {seg:3d}  utc={ws}  v mean={vm:5.0f} max={vx:5.0f} km/h  latActive={lat / max(n_cc, 1):4.0%}", flush=True)
  print(f"  bookmarks: {len(found)}")
  for seg, off, v, w, wn in found:
    ws = wall(wn) if wn else "?"
    vk = f"{v * 3.6:.0f}" if v is not None else "?"
    print(f"    BOOKMARK seg {seg:3d} +{off:5.1f}s  route_t={seg * 60 + off:7.1f}s  v={vk} km/h  utc={ws}")
  return found


def main():
  for r in sys.argv[1:]:
    scan(r)


if __name__ == "__main__":
  main()
