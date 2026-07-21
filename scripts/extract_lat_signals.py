#!/usr/bin/env python3
"""On-device: extract lateral-control signals from rlogs to a compact CSV.

Usage: python extract_lat_signals.py <out.csv> <rlog.zst> [<rlog.zst> ...]
Writes one row per signal sample: t,field,value  (streamed, low memory)
"""
import sys

sys.path.insert(0, "/data/openpilot")

from tools.lib.logreader import LogReader  # noqa: E402


def main():
  out_path = sys.argv[1]
  paths = sys.argv[2:]
  n = 0
  with open(out_path, "w") as out:
    out.write("t,field,value\n")

    def w(t, k, v):
      nonlocal n
      out.write(f"{t:.4f},{k},{v:.6f}\n")
      n += 1

    for p in paths:
      lr = LogReader(p)
      for msg in lr:
        which = msg.which()
        t = msg.logMonoTime * 1e-9
        if which == "modelV2":
          w(t, "model_desCurv", msg.modelV2.action.desiredCurvature)
        elif which == "controlsState":
          cs = msg.controlsState
          w(t, "ctrl_desCurv", cs.desiredCurvature)
          lat = cs.lateralControlState
          lw = lat.which()
          if lw == "torqueState":
            st = lat.torqueState
            w(t, "lat_output", st.output)
            w(t, "lat_error", st.error)
            w(t, "lat_p", st.p)
            w(t, "lat_i", st.i)
            w(t, "lat_f", st.f)
            w(t, "lat_version", st.version)
        elif which == "carControl":
          cc = msg.carControl
          w(t, "cc_torque", cc.actuators.torque)
          w(t, "cc_latActive", float(cc.latActive))
        elif which == "carOutput":
          w(t, "out_torque", msg.carOutput.actuatorsOutput.torque)
        elif which == "carState":
          s = msg.carState
          w(t, "angle", s.steeringAngleDeg)
          w(t, "steerRate", s.steeringRateDeg)
          w(t, "driverTorque", s.steeringTorque)
          w(t, "vEgo", s.vEgo)
          w(t, "steerPressed", float(s.steeringPressed))
        elif which == "liveDelay":
          w(t, "lateralDelay", msg.liveDelay.lateralDelay)

  print(f"wrote {n} rows to {out_path}")


if __name__ == "__main__":
  main()
