#!/usr/bin/env python3
"""Offline feasibility analysis for SCC-L (model-driven setpoint for the car's stock SCC).

openpilot already computes a full longitudinal plan on this car even with stock long
(plannerd runs unconditionally); the plan is simply discarded. This script replays rlogs
and asks three questions:

  1. Is openpilot's lead radar-backed, or vision-only?
  2. ANTICIPATION: how many seconds before the car actually decelerated did the discarded
     plan already ask for that deceleration? This is the entire value proposition.
  3. ACTUATOR FIT: ICBM moves the cluster setpoint ~1 km/h per 0.2 s (~4.7 km/h/s). What
     fraction of the setpoint trajectory SCC-L would want is faster than that ceiling?

Usage: analyze_scc_l.py <rlog.zst | route_dir> [...] [--csv out.csv]
"""
import argparse
import glob
import os
import sys

import numpy as np

# Reuse the standalone LogReader + bundled cereal schemas from the NNLC training repo,
# so this runs on a laptop without an openpilot checkout.
NNLC_REPO = os.path.expanduser("~/Projekte/DEV/niro-c4-nnlc-training")

# openpilot: ModelConstants.T_IDXS[:CONTROL_N], index_function(idx, max_val=10.0, max_idx=32)
CONTROL_N = 17
T_IDXS = np.array([10.0 * (i / 32.0) ** 2 for i in range(CONTROL_N)])

MS_TO_KPH = 3.6

# ICBM actuator ceiling: create_canfd_mock_button_messages paces presses at 0.2 s with a
# [1, 1, 0, None] counter cycle, and each press is 1 km/h in metric.
ICBM_MAX_KPH_PER_S = 1.0 / 0.21

# SCC-V's horizon for turning an accel request into a speed target (_NO_OVERSHOOT_TIME_HORIZON)
V_TARGET_HORIZON = 4.0

DECEL_TH = -0.6        # m/s^2, what counts as "the car slowed down"
DECEL_MIN_HOLD = 0.5   # s, sustained before it counts as an event
LOOKBACK = 10.0        # s, how far back to hunt for the plan's matching request
MIN_SPEED = 12.5       # m/s (45 km/h), above ICBM's 30 km/h floor with margin
PLAN_COVERAGE = 0.8    # fraction of the lookback window the plan must be asking for decel


def load_reader():
    """Reader over rlog.zst using the cereal schemas bundled in the NNLC repo.

    Deliberately not nnlc_tools.logreader: that one lets the decompressed buffer fall out
    of scope while capnp still points into it, which segfaults on a full-segment scan.
    """
    import bz2

    import capnp
    import zstandard as zstd

    cereal_dir = os.path.join(NNLC_REPO, "nnlc_tools", "cereal")
    schema = capnp.load(os.path.join(cereal_dir, "log.capnp"), imports=[cereal_dir])

    class LogReader:
        def __init__(self, fn):
            with open(fn, "rb") as f:
                dat = f.read()
            if dat[:4] == b"\x28\xB5\x2F\xFD":
                dat = zstd.ZstdDecompressor().stream_reader(dat).read()
            elif dat[:2] == b"BZ":
                dat = bz2.decompress(dat)
            self._dat = dat  # capnp reads lazily out of this; it must outlive the iterator
            self._ents = schema.Event.read_multiple_bytes(self._dat)

        def __iter__(self):
            return iter(self._ents)

    return LogReader


def iter_rows(path, LogReader):
    """Emit one row per longitudinalPlan message (20 Hz), carrying latest state."""
    st = {
        "vEgo": 0.0, "aEgo": 0.0, "cruiseEnabled": False, "cruiseSet": 0.0,
        "leadStatus": False, "leadDRel": 0.0, "leadVRel": 0.0, "leadRadar": False,
        "modelAccel": 0.0, "spVTarget": 0.0, "spSource": "cruise",
    }
    t0 = None
    for msg in LogReader(path):
        w = msg.which()
        t = msg.logMonoTime * 1e-9
        if t0 is None:
            t0 = t

        if w == "carState":
            cs = msg.carState
            st["vEgo"] = cs.vEgo
            st["aEgo"] = cs.aEgo
            st["cruiseEnabled"] = bool(cs.cruiseState.enabled)
            st["cruiseSet"] = cs.cruiseState.speed
        elif w == "radarState":
            ld = msg.radarState.leadOne
            st["leadStatus"] = bool(ld.status)
            st["leadDRel"] = ld.dRel
            st["leadVRel"] = ld.vRel
            st["leadRadar"] = bool(ld.radar)
        elif w == "modelV2":
            st["modelAccel"] = msg.modelV2.action.desiredAcceleration
        elif w == "longitudinalPlanSP":
            sp = msg.longitudinalPlanSP
            st["spVTarget"] = sp.vTarget
            st["spSource"] = str(sp.longitudinalPlanSource)
        elif w == "longitudinalPlan":
            lp = msg.longitudinalPlan
            speeds = np.array(lp.speeds)
            if len(speeds) < CONTROL_N:
                continue
            yield {
                "t": t - t0,
                "planATarget": lp.aTarget,
                # plan speed at the far end of the horizon (~2.5 s) and mid (~1 s)
                "planV_end": float(speeds[-1]),
                "planV_1s": float(np.interp(1.0, T_IDXS, speeds)),
                "shouldStop": bool(lp.shouldStop),
                "hasLead": bool(lp.hasLead),
                **st,
            }


def _lead_time(event_i, asking, dt_s=0.05):
    """How long before event_i had `asking` already been true, robustly.

    Returns the largest lookback L such that `asking` holds for >= PLAN_COVERAGE of the
    window [event_i - L, event_i]. Tolerant of the plan flickering across the threshold.
    """
    max_back = int(LOOKBACK / dt_s)
    best = 0.0
    run = 0
    for k in range(1, min(max_back, event_i) + 1):
        j = event_i - k
        run += 1 if asking[j] else 0
        if run / k >= PLAN_COVERAGE:
            best = k * dt_s
    return best


def analyze(rows, require_engaged):
    if not rows:
        return None
    d = {k: np.array([r[k] for r in rows]) for k in rows[0]}
    n = len(d["t"])

    # fast enough for ICBM to have any authority at all (its floor is a 30 km/h set speed)
    usable = d["vEgo"] > MIN_SPEED
    if require_engaged:
        usable &= d["cruiseEnabled"]

    # SCC-L candidate setpoints from the two available sources, mirroring SCC-V's
    # accel -> speed conversion (v_target = v + a * horizon)
    cand = {
        "plan": d["planATarget"],
        "model": d["modelAccel"],
    }
    v_sccl_kph = np.clip((d["vEgo"] + cand["plan"] * V_TARGET_HORIZON) * MS_TO_KPH, 30.0, 145.0)

    # required setpoint slew vs the ICBM button ceiling
    dt = np.diff(d["t"], prepend=d["t"][0])
    dt[dt <= 0] = 0.05
    slew = np.abs(np.diff(v_sccl_kph, prepend=v_sccl_kph[0])) / dt

    # anticipation: for each sustained real decel, how early did each source ask for it?
    hold = max(1, int(DECEL_MIN_HOLD / 0.05))
    real = (d["aEgo"] < DECEL_TH).astype(int)
    sustained = np.convolve(real, np.ones(hold, int), "valid") == hold

    onsets = []
    i = 0
    while i < len(sustained):
        if sustained[i] and usable[i]:
            onsets.append(i)
            while i < len(sustained) and sustained[i]:
                i += 1
            i += hold
        else:
            i += 1

    leads = {}
    for name, sig in cand.items():
        asking = sig < DECEL_TH
        lt = [_lead_time(i, asking) for i in onsets]
        leads[name] = [x for x in lt if x > 0]
        leads[name + "_missed"] = sum(1 for x in lt if x == 0)

    return {
        "n": n,
        "usable_n": int(usable.sum()),
        "engaged_n": int(d["cruiseEnabled"].sum()),
        "lead_seen": int(d["leadStatus"].sum()),
        "lead_radar": int((d["leadStatus"] & d["leadRadar"]).sum()),
        "events": len(onsets),
        "leads": leads,
        "slew": slew[usable],
        "sources": d["spSource"][usable],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--limit", type=int, default=0, help="max segments to scan")
    ap.add_argument("--require-engaged", action="store_true",
                    help="only count samples with stock cruise engaged (MADS-only logs have none)")
    args = ap.parse_args()

    LogReader = load_reader()

    segs = []
    for p in args.paths:
        if os.path.isdir(p):
            segs += sorted(glob.glob(os.path.join(p, "**", "rlog.zst"), recursive=True))
        else:
            segs.append(p)
    if args.limit:
        segs = segs[: args.limit]

    agg = {"n": 0, "usable_n": 0, "engaged_n": 0, "lead_seen": 0, "lead_radar": 0, "events": 0}
    leads = {"plan": [], "model": [], "plan_missed": 0, "model_missed": 0}
    slews, sources, bad = [], [], 0

    for k, p in enumerate(segs):
        try:
            rows = list(iter_rows(p, LogReader))
            r = analyze(rows, args.require_engaged)
        except Exception:
            bad += 1
            continue
        if r is None:
            continue
        for key in agg:
            agg[key] += r[key]
        for name in ("plan", "model"):
            leads[name] += r["leads"][name]
            leads[name + "_missed"] += r["leads"][name + "_missed"]
        slews.append(r["slew"])
        sources.append(r["sources"])
        if (k + 1) % 50 == 0:
            print(f"  ... {k + 1}/{len(segs)} segments", file=sys.stderr)

    print(f"\nsegments scanned : {len(segs) - bad} ({bad} unreadable)")
    print(f"plan samples     : {agg['n']}  ({agg['n'] * 0.05 / 60:.1f} min)")
    print(f"stock cruise on  : {agg['engaged_n']} samples")
    print(f"usable (>{MIN_SPEED * MS_TO_KPH:.0f} km/h{', engaged' if args.require_engaged else ''}) : "
          f"{agg['usable_n']} ({agg['usable_n'] * 0.05 / 60:.1f} min)")

    seen, rad = agg["lead_seen"], agg["lead_radar"]
    print("\n1) LEAD SOURCE")
    print(f"   lead tracked : {seen} samples")
    print(f"   radar-backed : {rad} ({rad / max(seen, 1):.1%})"
          f"{'   <- vision only; openpilot knows LESS about the lead than the car does' if rad == 0 else ''}")

    print(f"\n2) ANTICIPATION vs {'SCC' if args.require_engaged else 'the human driver'} "
          f"({agg['events']} sustained decel events < {DECEL_TH} m/s^2)")
    for name, label in (("plan", "MPC plan aTarget"), ("model", "modelV2 desiredAccel")):
        a = np.array(leads[name])
        miss = leads[name + "_missed"]
        if len(a):
            print(f"   {label:22s} anticipated {len(a):4d} / {len(a) + miss:4d} "
                  f"({len(a) / max(len(a) + miss, 1):5.1%})  "
                  f"lead p50 {np.percentile(a, 50):.2f}s  p90 {np.percentile(a, 90):.2f}s  max {a.max():.2f}s")
        else:
            print(f"   {label:22s} anticipated none of {miss}")

    print(f"\n3) ACTUATOR FIT (ICBM ceiling ~{ICBM_MAX_KPH_PER_S:.1f} km/h/s = 1 km/h per 0.21 s)")
    s = np.concatenate(slews) if slews else np.array([])
    s = s[np.isfinite(s)]
    if len(s):
        print(f"   setpoint slew SCC-L would want: p50 {np.percentile(s, 50):.1f}  "
              f"p90 {np.percentile(s, 90):.1f}  p99 {np.percentile(s, 99):.1f} km/h/s")
        print(f"   exceeds the button ceiling    : {(s > ICBM_MAX_KPH_PER_S).mean():.1%} of usable samples")

    src = np.concatenate(sources) if sources else np.array([])
    if len(src):
        print("\n4) CURRENT ARBITRATION WINNER (who wins min() today)")
        for name in np.unique(src):
            print(f"     {name:20s} {(src == name).mean():6.1%}")


if __name__ == "__main__":
    main()
