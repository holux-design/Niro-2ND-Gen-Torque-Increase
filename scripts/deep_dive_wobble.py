#!/usr/bin/env python3
"""Deep-dive one rlog segment: on-center torque chatter diagnostics."""
import math
import os
import sys

sys.path.insert(0, "/data/openpilot")
sys.path.insert(0, "/data/openpilot/openpilot")
from tools.lib.logreader import LogReader  # noqa: E402


def load(path):
  rows = []
  t0 = None
  last = {}
  last_t = -1e9
  for msg in LogReader(path):
    w = msg.which()
    t = msg.logMonoTime * 1e-9
    if t0 is None:
      t0 = t
    if w == "carState":
      cs = msg.carState
      last.update(v=cs.vEgo, ang=cs.steeringAngleDeg, rate=cs.steeringRateDeg,
                  dtor=cs.steeringTorque, pressed=cs.steeringPressed)
    elif w == "carControl":
      last.update(tq=msg.carControl.actuators.torque, lat=msg.carControl.latActive)
    elif w == "carOutput":
      last["otq"] = msg.carOutput.actuatorsOutput.torque
    elif w == "controlsState":
      c = msg.controlsState
      last["des"] = c.desiredCurvature
      lat = c.lateralControlState
      if lat.which() == "torqueState":
        st = lat.torqueState
        last.update(err=st.error, out=st.output, p=st.p, i=st.i, f=st.f, sat=st.saturated)
    elif w == "modelV2":
      last["mcurv"] = msg.modelV2.action.desiredCurvature
    elif w == "liveTorqueParameters":
      lt = msg.liveTorqueParameters
      last.update(laf=lt.latAccelFactorFiltered, fr=lt.frictionCoefficientFiltered,
                  lafR=lt.latAccelFactorRaw, frR=lt.frictionCoefficientRaw,
                  lv=lt.liveValid)
    if w != "carState" or t - last_t < 0.02:
      continue
    if not last.get("lat") or "tq" not in last:
      continue
    last_t = t
    rows.append({
      "t": t - t0, "v": last["v"], "ang": last["ang"], "rate": last.get("rate", 0),
      "tq": last["tq"], "otq": last.get("otq", last["tq"]),
      "des": last.get("des", 0), "mcurv": last.get("mcurv", last.get("des", 0)),
      "err": last.get("err", 0), "out": last.get("out", 0),
      "p": last.get("p", 0), "i": last.get("i", 0), "f": last.get("f", 0),
      "dtor": last.get("dtor", 0), "pressed": 1 if last.get("pressed") else 0,
      "laf": last.get("laf"), "fr": last.get("fr"), "lv": last.get("lv"),
    })
  return rows


def zcr(xs, eps):
  n = prev = 0
  for x in xs:
    s = 1 if x > eps else (-1 if x < -eps else 0)
    if s and prev and s != prev:
      n += 1
    if s:
      prev = s
  return n


def band_power(xs, dt, f0, f1):
  n = len(xs)
  if n < 32:
    return 0.0
  m = sum(xs) / n
  ys = [x - m for x in xs]
  # Parseval-ish sum of DFT bins in band
  p = 0.0
  for k in range(1, n // 2):
    f = k / (n * dt)
    if f < f0 or f > f1:
      continue
    re = sum(ys[i] * math.cos(2 * math.pi * k * i / n) for i in range(0, n, 1))
    im = sum(ys[i] * math.sin(2 * math.pi * k * i / n) for i in range(0, n, 1))
    p += re * re + im * im
  return p / n / n


def summarize_window(win, label):
  dt = (win[-1]["t"] - win[0]["t"]) / max(len(win) - 1, 1)
  tqs = [r["tq"] for r in win]
  angs = [r["ang"] for r in win]
  am = sum(angs) / len(angs)
  adev = [a - am for a in angs]
  errs = [r["err"] for r in win]
  fs = [r["f"] for r in win]
  ps = [r["p"] for r in win]
  des = [r["des"] for r in win]
  mcurv = [r["mcurv"] for r in win]
  rates = [abs(r["rate"]) for r in win]

  tq_sign_flips = zcr(tqs, 0.002)
  tq_hz = tq_sign_flips / (win[-1]["t"] - win[0]["t"]) / 2.0
  ang_flips = zcr(adev, 0.03)
  ang_hz = ang_flips / (win[-1]["t"] - win[0]["t"]) / 2.0

  def rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs))

  # small-torque dwell: fraction with |tq|<0.03 (on-center hunting zone)
  small = sum(1 for x in tqs if abs(x) < 0.03) / len(tqs)
  # friction-dominated: |f| > |p|+|i| roughly
  fric_dom = sum(1 for r in win if abs(r["f"]) > abs(r["p"]) + abs(r["i"]) + 1e-6) / len(win)

  print(f"\n--- {label} ---")
  print(f"  t={win[0]['t']:.1f}-{win[-1]['t']:.1f}s  v={sum(r['v'] for r in win)/len(win)*3.6:.0f} km/h  "
        f"n={len(win)} dt={dt*1000:.0f}ms")
  print(f"  angle mean={am:.2f}°  aRMS(dev)={rms(adev):.3f}°  rate p95={sorted(rates)[int(0.95*len(rates))]:.1f}°/s  "
        f"angOsc~{ang_hz:.2f}Hz")
  print(f"  torque RMS={rms(tqs):.4f}  |tq|mean={sum(abs(x) for x in tqs)/len(tqs):.4f}  "
        f"tqOsc~{tq_hz:.2f}Hz  |tq|<0.03 frac={small:.0%}")
  print(f"  latErr RMS={rms(errs):.4f}  P RMS={rms(ps):.4f}  F(friction) RMS={rms(fs):.4f}  "
        f"fricDom={fric_dom:.0%}")
  print(f"  desCurv RMS={rms(des):.6f}  modelCurv RMS={rms(mcurv):.6f}  "
        f"des-model RMS={rms([a-b for a,b in zip(des,mcurv)]):.6f}")
  # band energies (relative)
  print(f"  tq band power 0.5-1.5Hz={band_power(tqs,dt,0.5,1.5):.2e}  "
        f"1.5-3Hz={band_power(tqs,dt,1.5,3.0):.2e}  "
        f"ang 0.5-1.5Hz={band_power(adev,dt,0.5,1.5):.2e}")
  # print a few seconds of samples at 2Hz for eyeballing
  print("  sample (t, ang, tq, err, P, F, desCurv):")
  step = max(1, int(0.5 / dt))
  for r in win[::step][:16]:
    print(f"    {r['t']:7.2f}  {r['ang']:+6.2f}°  tq={r['tq']:+.3f}  err={r['err']:+.4f}  "
          f"P={r['p']:+.3f} F={r['f']:+.3f}  des={r['des']:+.5f}")


def main():
  path = sys.argv[1]
  t_lo = float(sys.argv[2]) if len(sys.argv) > 2 else 0
  t_hi = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
  rows = load(path)
  print(f"loaded {len(rows)} samples from {path}")
  if rows and rows[0].get("laf") is not None:
    # find any live torque params
    for r in rows:
      if r.get("laf") is not None:
        print(f"liveTorque: valid={r['lv']} filtered laf={r['laf']:.3f} fr={r['fr']:.3f}")
        break
  # whole requested window
  win = [r for r in rows if t_lo <= r["t"] <= t_hi and r["v"] > 28 and not r["pressed"]]
  if not win:
    win = [r for r in rows if t_lo <= r["t"] <= t_hi]
  summarize_window(win, f"window {t_lo}-{t_hi}")

  # also find quietest-curvature 12s inside segment for "true straight"
  best = None
  best_c = 1e9
  for i in range(0, len(rows) - 200, 50):
    w = rows[i:i + 240]  # ~12s at 20Hz
    if not w or sum(r["v"] for r in w) / len(w) < 28:
      continue
    if sum(r["pressed"] for r in w) > 5:
      continue
    c = sum(abs(r["des"]) for r in w) / len(w)
    if c < best_c:
      best_c = c
      best = w
  if best:
    summarize_window(best, f"straightest 12s (desCurv mean={best_c:.6f})")


if __name__ == "__main__":
  main()
