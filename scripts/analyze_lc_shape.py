#!/usr/bin/env python3
"""Find lane changes and characterize curvature/torque shape (S vs Z)."""
import glob
import math
import os
import sys

sys.path.insert(0, "/data/openpilot")
sys.path.insert(0, "/data/openpilot/openpilot")
from tools.lib.logreader import LogReader  # noqa: E402
from cereal import log

LaneChangeState = log.LaneChangeState
# starting=1, finishing=2 typically


def load_route_segs(prefix, stride=1):
  segs = sorted(glob.glob(f"{prefix}--*"))
  return [s for i, s in enumerate(segs) if i % stride == 0]


def extract_seg(path):
  """Return time-synced samples around controls + LC state."""
  rows = []
  t0 = None
  last = {}
  last_keep = -1e9
  for msg in LogReader(path):
    w = msg.which()
    t = msg.logMonoTime * 1e-9
    if t0 is None:
      t0 = t
    if w == "modelV2":
      m = msg.modelV2.meta
      last["lc"] = int(m.laneChangeState.raw) if hasattr(m.laneChangeState, "raw") else int(m.laneChangeState)
      last["lcd"] = int(m.laneChangeDirection.raw) if hasattr(m.laneChangeDirection, "raw") else int(m.laneChangeDirection)
      last["mcurv"] = msg.modelV2.action.desiredCurvature
    elif w == "controlsState":
      last["des"] = msg.controlsState.desiredCurvature
      lat = msg.controlsState.lateralControlState
      if lat.which() == "torqueState":
        st = lat.torqueState
        last["err"] = st.error
        last["out"] = st.output
        last["dj"] = getattr(st, "desiredLateralJerk", 0.0)
    elif w == "carControl":
      last["tq"] = msg.carControl.actuators.torque
      last["lat"] = msg.carControl.latActive
    elif w == "carState":
      last["v"] = msg.carState.vEgo
      last["ang"] = msg.carState.steeringAngleDeg
      last["pressed"] = msg.carState.steeringPressed
    if w != "carState" or t - last_keep < 0.05:
      continue
    if "des" not in last or "lc" not in last or not last.get("lat"):
      continue
    last_keep = t
    rows.append({
      "t": t - t0, "v": last.get("v", 0), "ang": last.get("ang", 0),
      "des": last["des"], "mcurv": last.get("mcurv", last["des"]),
      "tq": last.get("tq", 0), "lc": last["lc"], "lcd": last.get("lcd", 0),
      "dj": last.get("dj", 0), "pressed": 1 if last.get("pressed") else 0,
    })
  return rows


def find_lane_changes(rows, min_dur=1.5):
  """Return list of LC events: start_t, end_t, direction, indices."""
  events = []
  i = 0
  while i < len(rows):
    if rows[i]["lc"] in (1, 2):  # starting or finishing
      j = i
      while j < len(rows) and rows[j]["lc"] in (1, 2):
        j += 1
      dur = rows[j - 1]["t"] - rows[i]["t"]
      if dur >= min_dur and rows[i]["v"] > 15:
        # include 2s before and 2s after for context
        t0 = rows[i]["t"]
        t1 = rows[j - 1]["t"]
        events.append({
          "i0": i, "i1": j - 1, "t0": t0, "t1": t1, "dur": dur,
          "dir": rows[i]["lcd"], "v": rows[i]["v"] * 3.6,
          "seg_t0": rows[0]["t"],
        })
      i = j
    else:
      i += 1
  return events


def curvature_rate(rows, i0, i1):
  rates = []
  for k in range(i0 + 1, i1 + 1):
    dt = rows[k]["t"] - rows[k - 1]["t"]
    if dt <= 0:
      continue
    rates.append(abs(rows[k]["des"] - rows[k - 1]["des"]) / dt)
  return rates


def shape_metrics(rows, ev, pre=2.0, post=2.0):
  """Characterize S vs Z: jerkiness of desired curvature at LC start."""
  t0, t1 = ev["t0"], ev["t1"]
  win = [r for r in rows if t0 - pre <= r["t"] <= t1 + post]
  if len(win) < 20:
    return None

  # focus on first 2.0s of LC (the "start" the user cares about)
  start = [r for r in win if t0 <= r["t"] <= t0 + 2.0]
  mid = [r for r in win if t0 + 2.0 < r["t"] <= t0 + 4.0]
  if len(start) < 10:
    return None

  def series(rs, key):
    return [r[key] for r in rs]

  def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / max(len(xs), 1))

  def rate_series(rs, key):
    out = []
    for a, b in zip(rs, rs[1:]):
      dt = b["t"] - a["t"]
      if dt > 0:
        out.append((b[key] - a[key]) / dt)
    return out

  def accel_series(rates, rs):
    # second derivative of curvature (jerk of path demand)
    out = []
    for i in range(len(rates) - 1):
      dt = rs[i + 2]["t"] - rs[i + 1]["t"] if i + 2 < len(rs) else rs[i + 1]["t"] - rs[i]["t"]
      if dt > 0:
        out.append((rates[i + 1] - rates[i]) / dt)
    return out

  des_s = series(start, "des")
  # signed peak in first 2s relative to value at LC start
  d0 = start[0]["des"]
  peak = max(des_s, key=lambda x: abs(x - d0))
  delta = peak - d0
  # time to 50% and 90% of peak delta (S should be slow at first)
  target = abs(delta)
  if target < 1e-5:
    return None
  def t_at_frac(frac):
    thr = d0 + math.copysign(frac * target, delta)
    for r in start:
      if (delta > 0 and r["des"] >= thr) or (delta < 0 and r["des"] <= thr):
        return r["t"] - t0
    return None

  t50 = t_at_frac(0.5)
  t90 = t_at_frac(0.9)

  rates = rate_series(start, "des")
  rates_mid = rate_series(mid, "des") if len(mid) > 5 else []
  accels = accel_series(rates, start) if len(rates) > 2 else []

  # Z-shape signature: high initial |dκ/dt|, then flat; S-shape: gradual rise of |dκ/dt|
  # compare mean |rate| in first 0.5s vs 0.5-1.5s
  early = [r for r in win if t0 <= r["t"] <= t0 + 0.5]
  later = [r for r in win if t0 + 0.5 < r["t"] <= t0 + 1.5]
  r_early = rate_series(early, "des")
  r_later = rate_series(later, "des")

  def mean_abs(xs):
    return sum(abs(x) for x in xs) / max(len(xs), 1)

  # torque jerk
  tq_rates = rate_series(start, "tq")
  ang_rates = rate_series(start, "ang")

  # ISO-ish: lateral jerk from curvature rate * v^2
  v = start[0]["v"]
  lat_jerk = [abs(r) * (v ** 2) for r in rates]

  return {
    "t0": t0, "dur": ev["dur"], "v": ev["v"], "dir": ev["dir"],
    "dk": delta, "t50": t50, "t90": t90,
    "rate_early": mean_abs(r_early), "rate_later": mean_abs(r_later),
    "rate_peak": max((abs(x) for x in rates), default=0),
    "rate_mid": mean_abs(rates_mid),
    "jerk_peak": max((abs(x) for x in accels), default=0),
    "lat_jerk_p95": sorted(lat_jerk)[int(0.95 * (len(lat_jerk) - 1))] if lat_jerk else 0,
    "tq_rate_p95": sorted(abs(x) for x in tq_rates)[int(0.95 * (len(tq_rates) - 1))] if tq_rates else 0,
    "ang_rate_p95": sorted(abs(x) for x in ang_rates)[int(0.95 * (len(ang_rates) - 1))] if ang_rates else 0,
    "z_ratio": (mean_abs(r_early) / max(mean_abs(r_later), 1e-9)),
  }


def print_trace(rows, ev, label):
  t0 = ev["t0"]
  print(f"\n  TRACE {label}  LC@{t0:.1f}s dur={ev['dur']:.1f}s v={ev['v']:.0f}km/h dir={ev['dir']}")
  print("    t_rel   desCurv    dκ/dt    mCurv     tq     ang   lc")
  prev = None
  for r in rows:
    if r["t"] < t0 - 1.0 or r["t"] > t0 + 5.0:
      continue
    # print ~5 Hz
    if prev and r["t"] - prev < 0.2:
      continue
    rate = 0.0
    if prev is not None:
      # find previous printed... use last sample before
      pass
    # compute rate from nearest prior row
    # simpler: store last
    prev = r["t"]
  # redo with proper rate
  last = None
  printed_t = -1e9
  for r in rows:
    if r["t"] < t0 - 1.0 or r["t"] > t0 + 5.0:
      continue
    rate = 0.0
    if last is not None:
      dt = r["t"] - last["t"]
      if dt > 0:
        rate = (r["des"] - last["des"]) / dt
    last = r
    if r["t"] - printed_t < 0.2:
      continue
    printed_t = r["t"]
    marker = " <<GO" if abs(r["t"] - t0) < 0.15 else ""
    print(f"    {r['t']-t0:+6.2f}  {r['des']:+.5f}  {rate:+.5f}  {r['mcurv']:+.5f}  "
          f"{r['tq']:+.3f}  {r['ang']:+6.2f}  {r['lc']}{marker}")


def main():
  stride = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 2
  routes = sys.argv[2:] or [
    "/data/media/0/realdata/00000001--6b3b5cf79a",
    "/data/media/0/realdata/00000002--4e73f47609",
  ]
  all_m = []
  for route in routes:
    print(f"\n=== {os.path.basename(route)} stride={stride} ===", flush=True)
    metrics = []
    traces_done = 0
    for sp in load_route_segs(route, stride):
      rlog = os.path.join(sp, "rlog.zst")
      if not os.path.exists(rlog):
        continue
      seg_i = int(os.path.basename(sp).rsplit("--", 1)[-1])
      try:
        rows = extract_seg(rlog)
      except Exception as e:
        print(f"  seg {seg_i} FAIL {e}", flush=True)
        continue
      # shift times? each seg has own t0 from logMonoTime relative — use absolute by adding seg offset
      # Actually each extract starts t at 0 for that file. For events that's fine per-seg.
      evs = find_lane_changes(rows)
      if not evs:
        continue
      print(f"  seg {seg_i}: {len(evs)} LC(s)", flush=True)
      for ev in evs:
        m = shape_metrics(rows, ev)
        if not m:
          continue
        m["seg"] = seg_i
        m["route"] = os.path.basename(route)
        metrics.append(m)
        all_m.append(m)
        # print traces for jankiest (high z_ratio or high early rate)
        if traces_done < 3 and (m["z_ratio"] > 1.3 or m["rate_early"] > 0.0008):
          print_trace(rows, ev, f"seg{seg_i}")
          traces_done += 1

    if not metrics:
      print("  no LC events found")
      continue
    metrics.sort(key=lambda x: -x["z_ratio"])
    print(f"\n  {'seg':>4} {'t0':>7} {'km/h':>5} {'dur':>4} {'Δκ':>8} {'t50':>5} {'t90':>5} "
          f"{'rEarly':>8} {'rLater':>8} {'zRat':>5} {'jLat95':>6} {'tqR95':>6}")
    for m in metrics[:20]:
      t50 = f"{m['t50']:.2f}" if m["t50"] is not None else "  - "
      t90 = f"{m['t90']:.2f}" if m["t90"] is not None else "  - "
      print(f"  {m['seg']:4d} {m['t0']:7.1f} {m['v']:5.0f} {m['dur']:4.1f} {m['dk']:+.5f} "
            f"{t50:>5} {t90:>5} {m['rate_early']:.5f} {m['rate_later']:.5f} "
            f"{m['z_ratio']:5.2f} {m['lat_jerk_p95']:6.2f} {m['tq_rate_p95']:6.2f}")
    # summary
    def avg(k):
      xs = [m[k] for m in metrics if m[k] is not None]
      return sum(xs) / len(xs) if xs else float("nan")
    print(f"  n={len(metrics)} avg z_ratio={avg('z_ratio'):.2f} "
          f"rEarly={avg('rate_early'):.5f} rLater={avg('rate_later'):.5f} "
          f"t50={avg('t50'):.2f}s t90={avg('t90'):.2f}s latJerk95={avg('lat_jerk_p95'):.2f}")

  if all_m:
    all_m.sort(key=lambda x: -x["z_ratio"])
    print("\n=== JANKIEST STARTS (high early/later rate ratio = Z-like) ===")
    for m in all_m[:8]:
      print(f"  {m['route']} seg{m['seg']} @{m['t0']:.0f}s v={m['v']:.0f} "
            f"z={m['z_ratio']:.2f} rEarly={m['rate_early']:.5f} "
            f"t50={m['t50']} Δκ={m['dk']:+.5f}")


if __name__ == "__main__":
  main()
