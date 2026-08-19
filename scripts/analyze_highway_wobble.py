#!/usr/bin/env python3
"""Scan rlogs for on-center highway steering ping-pong.

Finds high-speed, low-curvature stretches and measures steering-angle /
torque oscillation (zero-cross rate + amplitude + dominant freq).
"""
import glob
import math
import os
import sys
from collections import defaultdict

sys.path.insert(0, "/data/openpilot")
sys.path.insert(0, "/data/openpilot/openpilot")

from tools.lib.logreader import LogReader  # noqa: E402

# highway straight gates
V_MIN = 28.0          # m/s ~100 km/h
CURV_MAX = 0.0015     # 1/m (~667 m radius) — nearly straight
ANGLE_MEAN_MAX = 4.0  # deg — on-center
WIN_S = 8.0           # analysis window
STEP_S = 4.0
EPS_ANGLE = 0.05      # deg deadband for zero-cross
EPS_TQ = 0.005        # normalized torque deadband


def zcr(xs, eps):
  """Zero-crossing rate (crossings / sample), ignoring |x|<eps."""
  n = 0
  prev = 0
  for x in xs:
    s = 1 if x > eps else (-1 if x < -eps else 0)
    if s and prev and s != prev:
      n += 1
    if s:
      prev = s
  return n / max(len(xs) - 1, 1)


def rms(xs):
  if not xs:
    return 0.0
  return math.sqrt(sum(x * x for x in xs) / len(xs))


def dominant_freq(xs, dt):
  """Coarse dominant freq via undersampled DFT peak in 0.3–3 Hz."""
  # decimate to ~20 Hz for speed
  step = max(1, int(round(0.05 / dt))) if dt > 0 else 5
  ys = xs[::step]
  n = len(ys)
  dt2 = dt * step
  if n < 32 or dt2 <= 0:
    return None
  m = sum(ys) / n
  ys = [x - m for x in ys]
  best_f, best_p = None, 0.0
  kmax = min(n // 2, int(3.0 * n * dt2) + 1)
  kmin = max(1, int(0.3 * n * dt2))
  for k in range(kmin, kmax + 1):
    f = k / (n * dt2)
    re = sum(ys[i] * math.cos(2 * math.pi * k * i / n) for i in range(n))
    im = sum(ys[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
    p = re * re + im * im
    if p > best_p:
      best_p, best_f = p, f
  return best_f


def load_seg(path):
  """Return ~20 Hz samples: t,v,angle,rate,tq,des,err,out,p,i,f,pressed."""
  rows = []
  t0 = None
  last = {}
  last_keep = -1e9
  for msg in LogReader(path):
    w = msg.which()
    t = msg.logMonoTime * 1e-9
    if t0 is None:
      t0 = t
    if w == "carState":
      last["v"] = msg.carState.vEgo
      last["angle"] = msg.carState.steeringAngleDeg
      last["rate"] = msg.carState.steeringRateDeg
      last["pressed"] = msg.carState.steeringPressed
    elif w == "carControl":
      last["tq"] = msg.carControl.actuators.torque
      last["lat"] = msg.carControl.latActive
    elif w == "controlsState":
      last["des"] = msg.controlsState.desiredCurvature
      lat = msg.controlsState.lateralControlState
      if lat.which() == "torqueState":
        st = lat.torqueState
        last["err"] = st.error
        last["out"] = st.output
        last["p"] = st.p
        last["i"] = st.i
        last["f"] = st.f
    if w != "carState":
      continue
    if t - last_keep < 0.05:  # ~20 Hz
      continue
    if not (last.get("lat") and "tq" in last and "des" in last):
      continue
    last_keep = t
    rows.append((
      t - t0,
      last["v"],
      last["angle"],
      last.get("rate", 0.0),
      last["tq"],
      last["des"],
      last.get("err", 0.0),
      last.get("out", 0.0),
      last.get("p", 0.0),
      last.get("i", 0.0),
      last.get("f", 0.0),
      1.0 if last.get("pressed") else 0.0,
    ))
  return rows


def analyze_route(route_prefix, stride=1):
  segs = sorted(glob.glob(f"{route_prefix}--*"))
  segs = [s for i, s in enumerate(segs) if i % stride == 0]
  label = os.path.basename(route_prefix)
  print(f"\n=== {label} ({len(segs)} segs, stride={stride}) ===", flush=True)
  hits = []
  highway_s = 0.0
  straight_s = 0.0
  for sp in segs:
    rlog = os.path.join(sp, "rlog.zst")
    if not os.path.exists(rlog):
      continue
    seg_i = int(os.path.basename(sp).rsplit("--", 1)[-1])
    try:
      rows = load_seg(rlog)
    except Exception as e:
      print(f"  seg {seg_i}: READ FAIL {e}", flush=True)
      continue
    if len(rows) < 40:
      continue
    dt = (rows[-1][0] - rows[0][0]) / max(len(rows) - 1, 1)
    # index windows without rescanning list each time
    j0 = 0
    t_end = rows[-1][0]
    t = rows[0][0]
    while t + WIN_S <= t_end + 1e-6:
      while j0 < len(rows) and rows[j0][0] < t:
        j0 += 1
      j1 = j0
      while j1 < len(rows) and rows[j1][0] < t + WIN_S:
        j1 += 1
      win = rows[j0:j1]
      t += STEP_S
      if len(win) < 40:
        continue
      vs = [r[1] for r in win]
      vmean = sum(vs) / len(vs)
      if vmean < V_MIN:
        continue
      highway_s += STEP_S
      pressed = sum(r[11] for r in win) / len(win)
      if pressed > 0.05:
        continue
      angles = [r[2] for r in win]
      tqs = [r[4] for r in win]
      curvs = [abs(r[5]) for r in win]
      errs = [r[6] for r in win]
      outs = [r[7] for r in win]
      ps = [r[8] for r in win]
      amean = sum(angles) / len(angles)
      adev = [a - amean for a in angles]
      cmean = sum(curvs) / len(curvs)
      if cmean > CURV_MAX or abs(amean) > ANGLE_MEAN_MAX:
        continue
      straight_s += STEP_S
      az = zcr(adev, EPS_ANGLE)
      tz = zcr(tqs, EPS_TQ)
      rate_hz = az / dt / 2.0
      tq_hz = tz / dt / 2.0
      arms = rms(adev)
      trms = rms(tqs)
      er_rms = rms(errs)
      out_rms = rms(outs)
      p_rms = rms(ps)
      rates = [abs(r[3]) for r in win]
      rate_p95 = sorted(rates)[int(0.95 * (len(rates) - 1))]
      if arms < 0.08 and trms < 0.02:
        continue
      score = arms * (1.0 + min(rate_hz, 3.0))
      hits.append({
        "route": label, "seg": seg_i, "t0": t - STEP_S, "v": vmean * 3.6,
        "amean": amean, "arms": arms, "trms": trms,
        "az_hz": rate_hz, "tq_hz": tq_hz, "f": None,
        "er": er_rms, "out": out_rms, "p": p_rms,
        "curv": cmean, "rate95": rate_p95, "score": score,
        "adev": adev, "tqs": tqs, "dt": dt,
      })
    print(f"  scanned seg {seg_i} ({len(rows)} samp)", flush=True)

  # FFT only on top candidates
  hits.sort(key=lambda h: -h["score"])
  for h in hits[:30]:
    h["f"] = dominant_freq(h["adev"], h["dt"])
  for h in hits:
    h.pop("adev", None)
    h.pop("tqs", None)

  print(f"highway time ~{highway_s:.0f}s, on-center straight ~{straight_s:.0f}s, "
        f"candidate windows: {len(hits)}")
  print(f"{'seg':>4} {'t0':>6} {'km/h':>5} {'|a|':>5} {'aRMS':>5} {'tqRMS':>5} "
        f"{'aHz':>5} {'tqHz':>5} {'fFFT':>5} {'eRMS':>6} {'pRMS':>5} {'dθ95':>5} score")
  for h in hits[:25]:
    ff = f"{h['f']:.2f}" if h["f"] else "  - "
    print(f"{h['seg']:4d} {h['t0']:6.1f} {h['v']:5.0f} {abs(h['amean']):5.2f} "
          f"{h['arms']:5.3f} {h['trms']:5.3f} {h['az_hz']:5.2f} {h['tq_hz']:5.2f} "
          f"{ff:>5} {h['er']:6.4f} {h['p']:5.3f} {h['rate95']:5.1f} {h['score']:5.2f}")
  if hits:
    top = hits[: max(1, len(hits) // 4)]
    def avg(k):
      return sum(h[k] for h in top) / len(top)
    print(f"top-quartile avg: aRMS={avg('arms'):.3f}deg tqRMS={avg('trms'):.3f} "
          f"aHz={avg('az_hz'):.2f} eRMS={avg('er'):.4f} pRMS={avg('p'):.3f}")
  return hits


def main():
  # args: [stride] [route_prefix ...]
  args = sys.argv[1:]
  stride = 1
  if args and args[0].isdigit():
    stride = int(args.pop(0))
  routes = args or [
    "/data/media/0/realdata/00000001--6b3b5cf79a",
    "/data/media/0/realdata/00000002--4e73f47609",
  ]
  all_hits = []
  for rg in routes:
    all_hits.extend(analyze_route(rg, stride=stride))
  if all_hits:
    print("\n=== WORST OVERALL ===")
    all_hits.sort(key=lambda h: -h["score"])
    for h in all_hits[:10]:
      ff = f"{h['f']:.2f}Hz" if h.get("f") else "?"
      print(f"  {h['route']} seg {h['seg']} @{h['t0']:.0f}s  {h['v']:.0f}km/h  "
            f"aRMS={h['arms']:.3f}°  tqRMS={h['trms']:.3f}  "
            f"zcr~{h['az_hz']:.2f}Hz fft={ff}  lat_err={h['er']:.4f}  P={h['p']:.3f}")


if __name__ == "__main__":
  main()
