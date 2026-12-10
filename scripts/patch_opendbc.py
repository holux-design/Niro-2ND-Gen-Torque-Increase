#!/usr/bin/env python3
"""
Idempotent tune patcher for the Kia Niro EV 2023 (Hyundai CAN-FD) on sunnypilot.

Applies, all by content/block (not line numbers) so it survives sunnypilot updates,
and re-running is a no-op:
  - opendbc/car/hyundai/values.py        STEER_MAX / STEER_DELTA_UP / STEER_DELTA_DOWN /
                                         STEER_DRIVER_ALLOWANCE / STEER_THRESHOLD  (CAN-FD branch)
  - opendbc/safety/modes/hyundai_canfd.h max_torque / max_rate_up / max_rate_down / max_rt_delta
                                         (panda ceiling raised for experimental low-speed delta)
  - opendbc/car/hyundai/carcontroller.py baked low-speed STEER_DELTA 10/8 below 17 m/s (LS-DELTA)
  - opendbc/car/torque_data/override.toml self-tune seed for KIA_NIRO_EV_2ND_GEN
  - selfdrive/controls/controlsd.py      lane-change jerk smoothing via LaneChangeBehavior param
  - common/params_keys.h + params_pyx.so  LaneChangeBehavior (SunnyLink / device UI)
  - sunnylink settings_ui + lane_change_settings.py  "Lane Change Behavior" option
  - selfdrive/controls/lib/latcontrol_torque.py  baked mid-speed KP damping (settled tail, no toggle)

Usage:  python3 patch_opendbc.py [OPENPILOT_ROOT]   (default: /data/openpilot)

Change the constants below if you ever want a different tune.
"""
import importlib.util
import re, sys, os

# --- desired values -----------------------------------------------------------
STEER_MAX        = 409   # openpilot CarControllerParams (values.py, CAN-FD branch)
STEER_DELTA_UP   = 3     # highway / "off" ramp-up (static baseline in values.py)
STEER_DELTA_DOWN = 4     # highway / "off" ramp-down; 4 = 3x409/270 rounded to achievable, tuned by feel
MAX_TORQUE       = 409   # panda safety struct (hyundai_canfd.h) -- must equal STEER_MAX
# Panda is a CEILING for the experimental low-speed delta peak (10/8). Openpilot requests
# <= these every frame (3/4 on highway / off; up to 10/8 below 17 m/s when enabled).
MAX_RATE_UP      = 10    # panda rate-up ceiling (Star Pilot peak)
MAX_RATE_DOWN    = 8     # panda rate-down ceiling (matches peak option 10/8)
MAX_RT_DELTA     = 375   # panda RT window; covers rate 10 over 250ms (10*25=250) with Star Pilot margin

# Driver takeover feel (Star Pilot values; sunnypilot CAN-FD stock is 250/250).
# ALLOWANCE = how much driver torque openpilot ignores before yielding (it fully yields at
# ALLOWANCE + STEER_MAX/2). 250 made overriding need >450 units of sustained fight, which trips the
# EPS override check (MDPS_LkaFailSta -> cluster flashes "Check forward/side safety system").
# 100 = openpilot yields at a light pull, fight ends before the EPS timer -- no fault, Star Pilot feel.
# openpilot-side ONLY: panda's driver_torque_allowance stays 250 (a ceiling; lower here is strictly
# more conservative, so NO panda rebuild/reflash is needed for this).
STEER_DRIVER_ALLOWANCE = 100  # must be <= 250 (the panda ceiling)
STEER_THRESHOLD        = 100  # steeringPressed detection cutoff; keep consistent with ALLOWANCE

# Initial self-tune seed (opendbc/car/torque_data). Self-tune is OFF by default (the manual
# TorqueParamsOverride = 4.0 drives the live value), so this seed is only used IF self-tune is
# re-enabled -- set to 4.0 / 0.09 to match the manual override settled in testdrive 2026-08-05.
# Keep the middle column (MAX_LAT_ACCEL_MEASURED) untouched -- it's a physical property.
SEED_PLATFORM         = "KIA_NIRO_EV_2ND_GEN"
SEED_LAT_ACCEL_FACTOR = 4.0
SEED_FRICTION         = 0.09

# Lane-change jerk smoothing (SETTLED 2026-07-16; S-ease 2026-08-05; param 2026-08-13).
# Pre-clamp desired-curvature RATE during LC. Lateral ACCEL ceiling untouched.
# Params key LaneChangeBehavior (INT): 0=Model-native, 1=Smooth (0.12/5s), 2=Smoothest (0.12/8s).
# Default 2 preserves the prior always-on bake. SunnyLink + lane_change_settings option UI.
LC_SMOOTH_MARKER = "LC-SMOOTH"
LC_SMOOTH_PARAM = "LaneChangeBehavior"
LC_SMOOTH_DEFAULT = 2  # Smoothest
LC_SMOOTH_SHAPE = "S-ease"
LC_SMOOTH_SMOOTH = "(0.12, 5.0)"      # mode 1
LC_SMOOTH_SMOOTHEST = "(0.12, 8.0)"   # mode 2
LC_SMOOTH_SIGNATURE = (f"param {LC_SMOOTH_PARAM}; "
                       f"Smooth{LC_SMOOTH_SMOOTH}/Smoothest{LC_SMOOTH_SMOOTHEST}; {LC_SMOOTH_SHAPE}")
LC_SMOOTH_UI_MARKER = "LC-SMOOTH-UI"

# SETTLED 2026-07-21: mid-speed KP damping baked into INTERP_SPEEDS/KP_INTERP (no toggle).
# Diagnosed 2026-07-14 from rlogs: ~2 Hz stick-slip limit cycle at city speeds from high KP +
# slew lag + stiction. Settled mid tail after A/B: grid [10,15,20,30] m/s = [36,54,72,108] km/h,
# KP [2.0, 1.4, 1.1, 0.7]. Highway point @36 m/s (130 km/h): tried 0.5, settled **0.6** with
# friction deadzone (2026-08-11). Requires torque controller v1.0.
KP_DAMP_MARKER      = "KP-DAMP-BAKED"
KP_DAMP_SPEEDS      = "[1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 20, 30, 36]"
KP_DAMP_KP          = "[250, 120, 65, 30, 11.5, 5.5, 2.0, 1.4, 1.1, 0.7, 0.5]"

# Low-speed STEER_DELTA agility (Star Pilot-style split; Params-gated).
#   LowSpeedAgility ON  + v < 17: 10/8
#   else: baseline 3/4
LS_DELTA_MARKER      = "LS-DELTA"
LS_DELTA_UI_MARKER   = "LS-DELTA-UI"  # retired mici multitoggle; strip on apply
LS_DELTA_PARAM       = "LowSpeedAgility"
LS_DELTA_PARAM_DEFAULT = "1"  # enabled
LS_DELTA_SPEED_MPS   = 17.0
LS_DELTA_UP          = 10
LS_DELTA_DOWN        = 8
LS_DELTA_PEAK_UP     = LS_DELTA_UP
LS_DELTA_PEAK_DOWN   = LS_DELTA_DOWN
LS_DELTA_SIGNATURE   = (f"param {LS_DELTA_PARAM}; "
                       f"<{LS_DELTA_SPEED_MPS} m/s {LS_DELTA_UP}/{LS_DELTA_DOWN} when on; "
                       f"else baseline {STEER_DELTA_UP}/{STEER_DELTA_DOWN}")
LS_DELTA_TORQUE_UI_MARKER = "LS-AGILITY-UI"

# HIGHWAY friction on-center deadzone (>= HWY_FRICTION_DZ_MPS only; below unchanged).
# Stock path uses steeringAngleDeadzoneDeg (0.0 on Niro) → lateral_accel_deadzone for
# get_friction(). Bookmarks showed F-dominated ~1 Hz weave on Autobahn straights; turns OK.
# Do NOT set a global steeringAngleDeadzoneDeg — that would also soften <30 m/s.
# HWY-FRICTION-NOJERK: stock feeds error+JERK_GAIN*jerk into get_friction; on highway the
# jerk term punches through a small deadzone (route 40). Above HWY_FRICTION_DZ_MPS use error only.
# HWY-FRICTION-CONT: stock apply_center_deadzone zeroes the error inside the deadzone but does not
# subtract it outside. With the 1.0 deg deadzone (~0.18 m/s2 @125 km/h) next to FRICTION_THRESHOLD
# (0.2) that made friction a 0 / full on-off switch -> ~1.4 Hz wobble after highway lane changes
# (15 Nov bookmarks). Above HWY_FRICTION_DZ_MPS subtract the deadzone so friction ramps from zero.
HWY_FRICTION_DZ_MARKER = "HWY-FRICTION-DZ"
HWY_FRICTION_NOJERK_MARKER = "HWY-FRICTION-NOJERK"
HWY_FRICTION_CONT_MARKER = "HWY-FRICTION-CONT"
HWY_FRICTION_DZ_MPS    = 30.0   # ~108 km/h
HWY_FRICTION_DZ_DEG    = 1.0    # angle-equivalent deadzone fed into get_friction only

# Raised lateral-accel ceiling (Params-gated). Stock clip_curvature caps desired lat accel at
# MAX_LATERAL_ACCEL_NO_ROLL = 3.0 m/s2 (+roll) -> "Turn Exceeds Steering Limit" in right turns
# with ~10-15% torque headroom left (Nov 13-16 logs). On -> 3.4. Left turns already hit 409 torque.
LAT_ACCEL_MARKER  = "RAISED-LAT-ACCEL"
LAT_ACCEL_UI_MARKER = "RAISED-LAT-ACCEL-UI"
LAT_ACCEL_MICI_MARKER = "RAISED-LAT-ACCEL-MICI"
LAT_ACCEL_MICI_LABEL = "raised lat accel (3.4)"
LAT_ACCEL_PARAM   = "RaisedLatAccel"
LAT_ACCEL_PARAM_DEFAULT = "0"  # off = stock 3.0
LAT_ACCEL_STOCK   = 3.0
LAT_ACCEL_RAISED  = 3.4
LAT_ACCEL_TITLE   = "Raised Lat Accel"
LAT_ACCEL_DESC    = (f"Max lateral acceleration openpilot may request in turns. "
                     f"Off: {LAT_ACCEL_STOCK} m/s² (stock). On: {LAT_ACCEL_RAISED} m/s².")
LAT_ACCEL_DETAILS = (f"Raises the planner curvature clip (MAX_LATERAL_ACCEL_NO_ROLL) from {LAT_ACCEL_STOCK} to "
                     f"{LAT_ACCEL_RAISED} m/s². Follows the model's line more closely in tight turns instead of "
                     f"running wide. Does not raise steering torque (409).")
# ------------------------------------------------------------------------------

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/data/openpilot"
VALUES = os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/values.py")
CARCON = os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py")
SAFETY = os.path.join(ROOT, "opendbc_repo/opendbc/safety/modes/hyundai_canfd.h")
TORQUE_DIR = os.path.join(ROOT, "opendbc_repo/opendbc/car/torque_data")
OVERRIDE = os.path.join(TORQUE_DIR, "override.toml")
PARAMS_TOML = os.path.join(TORQUE_DIR, "params.toml")
BAK = ".orig-tune"


def _pkg_root(root):
    """Resolve the openpilot Python package root.

    Newer sunnypilot installs nest the package at <root>/openpilot/; older ones
    keep selfdrive/ directly under <root>.
    """
    nested = os.path.join(root, "openpilot")
    if os.path.isdir(os.path.join(nested, "selfdrive")):
        return nested
    return root


PKG = _pkg_root(ROOT)
CONTROLSD = os.path.join(PKG, "selfdrive/controls/controlsd.py")
LATCTRL = os.path.join(PKG, "selfdrive/controls/lib/latcontrol_torque.py")
DEVUI = os.path.join(PKG, "selfdrive/ui/mici/layouts/settings/developer.py")
TOGGLESUI = os.path.join(PKG, "selfdrive/ui/mici/layouts/settings/toggles.py")
PARAMS_KEYS = os.path.join(PKG, "common/params_keys.h")
PARAMS_PYX_SO = os.path.join(PKG, "common/params_pyx.so")
LANE_CHANGE_UI = os.path.join(PKG, "selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py")
TORQUE_SETTINGS_UI = os.path.join(PKG, "selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/torque_settings.py")
SUNNYLINK_DIR = os.path.join(PKG, "sunnypilot/sunnylink")
STEERING_YAML = os.path.join(SUNNYLINK_DIR, "settings_ui_src/pages/steering.yaml")
SETTINGS_UI_JSON = os.path.join(SUNNYLINK_DIR, "settings_ui.json")


def backup(path):
    if not os.path.exists(path + BAK):
        # binary-safe (params_pyx.so etc.)
        with open(path, "rb") as f:
            data = f.read()
        with open(path + BAK, "wb") as f:
            f.write(data)


def patch_block(text, start_re, end_re, subs, label):
    """Apply `subs` (list of (regex, replacement)) only within the block that
    begins at the line matching start_re and ends before end_re."""
    lines = text.splitlines(keepends=True)
    out, inside, changed = [], False, []
    for ln in lines:
        if not inside and re.search(start_re, ln):
            inside = True
        elif inside and re.search(end_re, ln):
            inside = False
        if inside:
            for pat, rep in subs:
                new = re.sub(pat, rep, ln)
                if new != ln:
                    changed.append((ln.strip(), new.strip()))
                    ln = new
        out.append(ln)
    return "".join(out), changed


def report(label, changed):
    if changed:
        for old, new in changed:
            print(f"  [{label}] {old}  ->  {new}")
    else:
        print(f"  [{label}] already at target (no change)")


def patch_seed():
    """Set the initial torque seed for SEED_PLATFORM in whichever torque_data toml holds it.
    Replaces LAT_ACCEL_FACTOR (index 0) and FRICTION (index 2); keeps the middle value."""
    entry = re.compile(
        r'("' + re.escape(SEED_PLATFORM) + r'"\s*=\s*\[)([\d.eE+-]+)(\s*,\s*)([\d.eE+-]+)(\s*,\s*)([\d.eE+-]+)(\s*\])')
    for path in (OVERRIDE, PARAMS_TOML):
        if not os.path.exists(path) or SEED_PLATFORM not in open(path).read():
            continue
        backup(path)
        with open(path) as f:
            txt = f.read()
        new, n = entry.subn(
            lambda m: f"{m.group(1)}{SEED_LAT_ACCEL_FACTOR}{m.group(3)}{m.group(4)}{m.group(5)}{SEED_FRICTION}{m.group(7)}",
            txt)
        if n:
            with open(path, "w") as f:
                f.write(new)
            print(f"  [{os.path.basename(path)}] {SEED_PLATFORM} seed -> "
                  f"latAccelFactor={SEED_LAT_ACCEL_FACTOR}, friction={SEED_FRICTION}")
        else:
            print(f"  [{os.path.basename(path)}] found {SEED_PLATFORM} but array format is unexpected -- set by hand")
        return
    print(f"  WARNING: {SEED_PLATFORM} not found in override.toml/params.toml -- seed NOT applied (upstream moved it?)")


def apply_personal_patches():
    """Load optional local extension module from the same directory as this script, if present."""
    personal = os.path.join(os.path.dirname(os.path.abspath(__file__)), "patch_personal.py")
    if not os.path.exists(personal):
        return False
    spec = importlib.util.spec_from_file_location("patch_personal", personal)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.apply_personal(ROOT, backup, patch_block, report, BAK)
    return True


def _lc_smooth_block():
    """Return the controlsd injection block (ends just before clip_curvature).
    Mode from Params LaneChangeBehavior: 0=off, 1=Smooth 5s, 2=Smoothest 8s."""
    return (
        "    # " + LC_SMOOTH_MARKER + ": lane-change jerk smoothing via "
        + LC_SMOOTH_PARAM + " (" + LC_SMOOTH_SIGNATURE + "; niro-tune, removable)\n"
        "    if not hasattr(self, \"_lcs\"):\n"
        "      self._lcs = {\"active\": False, \"elapsed\": 0.0, \"prev_in_lc\": False,\n"
        f"                   \"mode\": {LC_SMOOTH_DEFAULT}, \"n\": 0}}\n"
        "    _lcs = self._lcs\n"
        "    _lcs[\"n\"] += 1\n"
        "    if _lcs[\"n\"] % 50 == 1:\n"
        "      try:\n"
        f"        _lcs[\"mode\"] = int(self.params.get(\"{LC_SMOOTH_PARAM}\", return_default=True))\n"
        "      except Exception:\n"
        f"        _lcs[\"mode\"] = {LC_SMOOTH_DEFAULT}\n"
        "    _lcs_mode = _lcs[\"mode\"]\n"
        "    _lcs_in_lc = CC.latActive and model_v2.meta.laneChangeState in (LaneChangeState.laneChangeStarting,\n"
        "                                                                    LaneChangeState.laneChangeFinishing)\n"
        "    if _lcs_mode in (1, 2):\n"
        "      if _lcs_in_lc and not _lcs[\"prev_in_lc\"]:\n"
        "        _lcs[\"active\"], _lcs[\"elapsed\"] = True, 0.0\n"
        "      if _lcs[\"active\"]:\n"
        f"        _f0, _tt = {LC_SMOOTH_SMOOTH} if _lcs_mode == 1 else {LC_SMOOTH_SMOOTHEST}\n"
        "        _lcs[\"elapsed\"] = min(_lcs[\"elapsed\"] + DT_CTRL, _tt)\n"
        "        if _lcs[\"elapsed\"] >= _tt and not _lcs_in_lc:\n"
        "          _lcs[\"active\"] = False\n"
        "        _u = _lcs[\"elapsed\"] / _tt\n"
        "        _ease = _u * _u * (3.0 - 2.0 * _u)  # smoothstep " + LC_SMOOTH_SHAPE + "\n"
        "        _factor = _f0 + (1.0 - _f0) * _ease\n"
        "        if _lcs[\"active\"] and _factor < 1.0:\n"
        "          _rate = (MAX_LATERAL_JERK * _factor) / (max(CS.vEgo, 1.0) ** 2) * DT_CTRL\n"
        "          new_desired_curvature = min(max(new_desired_curvature, self.desired_curvature - _rate),\n"
        "                                      self.desired_curvature + _rate)\n"
        "    else:\n"
        "      _lcs[\"active\"] = False\n"
        "    _lcs[\"prev_in_lc\"] = _lcs_in_lc\n"
    )


def patch_lane_smooth_controlsd():
    """Param-gated lane-change jerk smoothing in controlsd (see LC_SMOOTH_*).
    Pre-clamps desired-curvature rate during lane changes before stock clip_curvature.
    Idempotent; upgrades older always-on LC-SMOOTH-BAKED / linear bake."""
    if not os.path.exists(CONTROLSD):
        print(f"  WARNING: {CONTROLSD} not found -- lane-change smoothing NOT applied")
        return
    with open(CONTROLSD) as f:
        txt = f.read()
    if (LC_SMOOTH_MARKER in txt and LC_SMOOTH_SIGNATURE in txt and LC_SMOOTH_PARAM in txt
            and "_lcs_mode" in txt):
        print(f"  [controlsd.py] lane-change smoothing already baked ({LC_SMOOTH_SIGNATURE}, no change)")
        return

    # Strip any prior LC-SMOOTH injection back to stock, then bake.
    if "LC-SMOOTH" in txt:
        if os.path.exists(CONTROLSD + BAK):
            with open(CONTROLSD + BAK) as f:
                txt = f.read()
            print(f"  [controlsd.py] prior LC-SMOOTH removed -- restored stock from backup, baking {LC_SMOOTH_SIGNATURE}")
        else:
            txt2, n = re.subn(
                r"    # LC-SMOOTH.*?\n(?:.*\n)*?    _lcs\[\"prev_in_lc\"\] = _lcs_in_lc\n",
                "",
                txt,
                count=1,
            )
            if n:
                txt = txt2
                txt = txt.replace(
                    "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_LATERAL_JERK  # LC-SMOOTH import\n",
                    "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature\n",
                    1,
                )
                print(f"  [controlsd.py] prior LC-SMOOTH stripped in-place, baking {LC_SMOOTH_SIGNATURE}")
            else:
                print("  [controlsd.py] old LC-SMOOTH found but could not strip -- upgrade by hand (see CLAUDE.md)")
                return

    imp_anchor = "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature\n"
    clip_anchor = "    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)\n"
    if imp_anchor not in txt or txt.count(clip_anchor) != 1:
        print("  [controlsd.py] anchor not found -- lane-change smoothing NOT applied (upstream refactor? see CLAUDE.md)")
        return
    backup(CONTROLSD)
    txt = txt.replace(imp_anchor,
                      "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_LATERAL_JERK  # LC-SMOOTH import\n", 1)
    txt = txt.replace(clip_anchor, _lc_smooth_block() + clip_anchor, 1)
    with open(CONTROLSD, "w") as f:
        f.write(txt)
    print(f"  [controlsd.py] lane-change jerk smoothing baked ({LC_SMOOTH_SIGNATURE})")


def patch_param_key(key, flags_type_default, marker):
    """Register a Params key in params_keys.h. flags_type_default e.g. 'PERSISTENT | BACKUP, BOOL, \"1\"'."""
    if not os.path.exists(PARAMS_KEYS):
        print(f"  WARNING: {PARAMS_KEYS} not found -- {key} NOT registered")
        return False
    with open(PARAMS_KEYS) as f:
        txt = f.read()
    entry = f'    {{"{key}", {{{flags_type_default}}}}},  // {marker}\n'
    if f'"{key}"' in txt:
        # already present — ensure default matches if marker line
        if entry.strip() in txt or f'"{key}"' in txt:
            print(f"  [params_keys.h] {key} already registered (no change)")
            return True
    anchor = '    {"AutoLaneChangeBsmDelay", {PERSISTENT | BACKUP, BOOL, "0"}},\n'
    if anchor not in txt:
        m = re.search(r'    \{"AutoLaneChangeBsmDelay", \{PERSISTENT \| BACKUP, BOOL, "[^"]*"\}\},\n', txt)
        if not m:
            # fall back: insert after LaneChangeBehavior if present, else fail
            m = re.search(rf'    \{{"{LC_SMOOTH_PARAM}", \{{[^}}]+\}}\}},.*\n', txt)
            if not m:
                print(f"  [params_keys.h] anchor not found -- {key} NOT registered")
                return False
        anchor = m.group(0)
    backup(PARAMS_KEYS)
    txt = txt.replace(anchor, anchor + entry, 1)
    with open(PARAMS_KEYS, "w") as f:
        f.write(txt)
    print(f"  [params_keys.h] registered {key} ({flags_type_default})")
    return True


def patch_lane_change_behavior_param_key():
    return patch_param_key(
        LC_SMOOTH_PARAM,
        f'PERSISTENT | BACKUP, INT, "{LC_SMOOTH_DEFAULT}"',
        LC_SMOOTH_UI_MARKER,
    )


def patch_low_speed_agility_param_key():
    return patch_param_key(
        LS_DELTA_PARAM,
        f'PERSISTENT | BACKUP, BOOL, "{LS_DELTA_PARAM_DEFAULT}"',
        LS_DELTA_TORQUE_UI_MARKER,
    )


def patch_raised_lat_accel_param_key():
    return patch_param_key(
        LAT_ACCEL_PARAM,
        f'PERSISTENT | BACKUP, BOOL, "{LAT_ACCEL_PARAM_DEFAULT}"',
        LAT_ACCEL_UI_MARKER,
    )


def rebuild_params_pyx_so():
    """Recompile/link params_pyx.so so the new params_keys.h entry is live.
    Prebuilt images lack a full SCons tree; rebuild from compile_commands.json."""
    import json
    import subprocess

    if not os.path.exists(PARAMS_KEYS):
        return False
    cc_path = os.path.join(ROOT, "compile_commands.json")
    if not os.path.exists(cc_path):
        print("  WARNING: compile_commands.json missing -- cannot rebuild params_pyx.so")
        return False
    with open(cc_path) as f:
        cc = json.load(f)
    want = (
        "common/params.cc",
        "common/params_pyx.cpp",
        "common/util.cc",
        "common/swaglog.cc",
    )
    cmds = {}
    for c in cc:
        fpath = c.get("file", "")
        for w in want:
            if fpath.endswith(w):
                cmds[w] = c["command"]
    if len(cmds) != len(want):
        print(f"  WARNING: incomplete compile_commands for params rebuild ({list(cmds)})")
        return False
    backup(PARAMS_PYX_SO)
    print("  [params_pyx.so] rebuilding (params key table)...")
    for w, cmd in cmds.items():
        print(f"    compile {w}")
        subprocess.check_call(cmd, shell=True, cwd=ROOT)
    json11 = "/usr/local/venv/lib/python3.12/site-packages/json11/install/lib"
    zmq = "/usr/local/venv/lib/python3.12/site-packages/zeromq/install/lib"
    rel_objs = [
        "openpilot/common/params_pyx.o",
        "openpilot/common/params.o",
        "openpilot/common/util.o",
        "openpilot/common/swaglog.o",
    ]
    for o in rel_objs:
        if not os.path.exists(os.path.join(ROOT, o)):
            print(f"  WARNING: missing {o} after compile")
            return False
    out_tmp = os.path.join(ROOT, "openpilot/common/params_pyx.so.new")
    link = [
        "clang++", "-shared", "-fPIC", "-o", out_tmp,
        *rel_objs,
        f"-L{json11}", "-ljson11",
        f"-L{zmq}", "-lzmq",
        f"-Wl,-rpath,{zmq}",
        "-L/usr/lib/aarch64-linux-gnu", "-lpython3.12",
        "-lstdc++", "-lm", "-lgcc_s",
    ]
    subprocess.check_call(link, cwd=ROOT)
    os.replace(out_tmp, PARAMS_PYX_SO)
    # Smoke-test in a fresh process: this interpreter may still have the old .so mapped
    # from an earlier import, so in-process re-import is unreliable.
    probe = (
        "from openpilot.common.params import Params\n"
        "import os, pwd, grp\n"
        "p = Params()\n"
        f"assert b'{LC_SMOOTH_PARAM}' in p.all_keys(), 'missing {LC_SMOOTH_PARAM}'\n"
        f"assert b'{LS_DELTA_PARAM}' in p.all_keys(), 'missing {LS_DELTA_PARAM}'\n"
        f"assert b'{LAT_ACCEL_PARAM}' in p.all_keys(), 'missing {LAT_ACCEL_PARAM}'\n"
        f"p.put('{LC_SMOOTH_PARAM}', {LC_SMOOTH_DEFAULT})\n"
        f"p.put_bool('{LS_DELTA_PARAM}', True)\n"
        "for path in ("
        f" '/data/params/d/{LC_SMOOTH_PARAM}',"
        f" '/data/params/d/{LS_DELTA_PARAM}',"
        "):\n"
        "  try:\n"
        "    uid = pwd.getpwnam('comma').pw_uid\n"
        "    gid = grp.getgrnam('comma').gr_gid\n"
        "    os.chown(path, uid, gid)\n"
        "    os.chmod(path, 0o600)\n"
        "  except Exception:\n"
        "    pass\n"
        f"print(p.get('{LC_SMOOTH_PARAM}', return_default=True), p.get_bool('{LS_DELTA_PARAM}'))\n"
    )
    env = os.environ.copy()
    env["PYTHONPATH"] = f"{ROOT}:{PKG}:" + env.get("PYTHONPATH", "")
    try:
        out = subprocess.check_output(
            ["/usr/local/venv/bin/python3", "-c", probe],
            env=env, cwd=ROOT, text=True,
        ).strip()
    except subprocess.CalledProcessError as e:
        print(f"  ERROR: rebuilt params_pyx.so but {LC_SMOOTH_PARAM} smoke test failed: {e}")
        if os.path.exists(PARAMS_PYX_SO + BAK):
            os.replace(PARAMS_PYX_SO + BAK, PARAMS_PYX_SO)
        return False
    print(f"  [params_pyx.so] rebuilt; {LC_SMOOTH_PARAM} live (value={out})")
    return True


def patch_lane_change_settings_ui():
    """Add Lane Change Behavior option after BSM delay in lane_change_settings.py."""
    if not os.path.exists(LANE_CHANGE_UI):
        print(f"  WARNING: {LANE_CHANGE_UI} not found -- device lane-change UI NOT applied")
        return
    with open(LANE_CHANGE_UI) as f:
        txt = f.read()
    if LC_SMOOTH_UI_MARKER in txt and LC_SMOOTH_PARAM in txt and "Smoothest" in txt:
        print(f"  [lane_change_settings.py] already present ({LC_SMOOTH_UI_MARKER}, no change)")
        return
    if LC_SMOOTH_UI_MARKER in txt:
        if os.path.exists(LANE_CHANGE_UI + BAK):
            with open(LANE_CHANGE_UI + BAK) as f:
                txt = f.read()
            print(f"  [lane_change_settings.py] prior {LC_SMOOTH_UI_MARKER} removed -- re-baking")
        else:
            print(f"  [lane_change_settings.py] prior {LC_SMOOTH_UI_MARKER} without backup -- upgrade by hand")
            return
    create_anchor = "    self._bsm_delay = toggle_item_sp(\n"
    if create_anchor not in txt:
        print("  [lane_change_settings.py] BSM toggle anchor not found -- UI NOT applied")
        return
    create_block = (
        f"    # {LC_SMOOTH_UI_MARKER}: Lane Change Behavior (niro-tune, removable)\n"
        f"    self._lc_behavior = option_item_sp(\n"
        f"      title=lambda: tr(\"Lane Change Behavior\"),\n"
        f"      param=\"{LC_SMOOTH_PARAM}\",\n"
        f"      description=lambda: tr(\"How aggressively sunnypilot initiates automatic lane changes. \"\n"
        f"                             \"Model-native uses the stock path. Smooth and Smoothest ease the \"\n"
        f"                             \"start of the maneuver by temporarily capping lateral jerk \"\n"
        f"                             \"(S-curve ramp). Accel limits are unchanged.\"),\n"
        f"      min_value=0,\n"
        f"      max_value=2,\n"
        f"      value_change_step=1,\n"
        f"      label_callback=(lambda x:\n"
        f"                      tr(\"Model-native\") if x == 0 else\n"
        f"                      tr(\"Smooth\") if x == 1 else\n"
        f"                      tr(\"Smoothest\")),\n"
        f"    )\n"
        f"\n"
    )
    items_anchor = "    items = [\n      self._lane_change_timer,\n      LineSeparatorSP(40),\n      self._bsm_delay,\n"
    items_new = (
        "    items = [\n"
        "      self._lane_change_timer,\n"
        "      LineSeparatorSP(40),\n"
        "      self._bsm_delay,\n"
        "      LineSeparatorSP(40),\n"
        "      self._lc_behavior,  # LC-SMOOTH-UI\n"
    )
    # Device currently may not have road-edge item; handle with or without trailing stuff
    if items_anchor not in txt:
        # try with road edge
        items_anchor2 = ("    items = [\n      self._lane_change_timer,\n      LineSeparatorSP(40),\n"
                         "      self._bsm_delay,\n      LineSeparatorSP(40),\n      self._road_edge_block,\n")
        if items_anchor2 in txt:
            items_anchor = items_anchor2
            items_new = (
                "    items = [\n"
                "      self._lane_change_timer,\n"
                "      LineSeparatorSP(40),\n"
                "      self._bsm_delay,\n"
                "      LineSeparatorSP(40),\n"
                "      self._lc_behavior,  # LC-SMOOTH-UI\n"
                "      LineSeparatorSP(40),\n"
                "      self._road_edge_block,\n"
            )
        else:
            print("  [lane_change_settings.py] items list anchor not found -- UI NOT applied")
            return
    backup(LANE_CHANGE_UI)
    txt = txt.replace(create_anchor, create_block + create_anchor, 1)
    txt = txt.replace(items_anchor, items_new, 1)
    with open(LANE_CHANGE_UI, "w") as f:
        f.write(txt)
    print(f"  [lane_change_settings.py] Lane Change Behavior option added ({LC_SMOOTH_UI_MARKER})")


def patch_sunnylink_lane_change_behavior():
    """Insert Lane Change Behavior into SunnyLink steering schema (yaml + settings_ui.json)."""
    yaml_item = f"""  - key: {LC_SMOOTH_PARAM}
    widget: option
    title: Lane Change Behavior
    description: |-
      How aggressively sunnypilot initiates automatic lane changes. Model-native uses the stock path. Smooth and Smoothest ease the start of the maneuver by temporarily capping lateral jerk (S-curve ramp). Accel limits are unchanged.
    details: |-
      Smooth ramps over 5 s; Smoothest over 8 s. Both start at 12% of the ISO lateral-jerk limit and ease to full with a smoothstep curve. Only active during laneChangeStarting / laneChangeFinishing.
    options:
    - value: 0
      label: Model-native
    - value: 1
      label: Smooth
    - value: 2
      label: Smoothest
"""
    json_item = {
        "key": LC_SMOOTH_PARAM,
        "widget": "option",
        "title": "Lane Change Behavior",
        "description": ("How aggressively sunnypilot initiates automatic lane changes. "
                        "Model-native uses the stock path. Smooth and Smoothest ease the "
                        "start of the maneuver by temporarily capping lateral jerk "
                        "(S-curve ramp). Accel limits are unchanged."),
        "details": ("Smooth ramps over 5 s; Smoothest over 8 s. Both start at 12% of the "
                    "ISO lateral-jerk limit and ease to full with a smoothstep curve. "
                    "Only active during laneChangeStarting / laneChangeFinishing."),
        "options": [
            {"value": 0, "label": "Model-native"},
            {"value": 1, "label": "Smooth"},
            {"value": 2, "label": "Smoothest"},
        ],
    }

    # YAML (authoring source; may lack pyyaml on device so we string-patch)
    if os.path.exists(STEERING_YAML):
        with open(STEERING_YAML) as f:
            ytxt = f.read()
        if LC_SMOOTH_PARAM in ytxt and "Smoothest" in ytxt:
            print(f"  [steering.yaml] {LC_SMOOTH_PARAM} already present (no change)")
        else:
            if LC_SMOOTH_PARAM in ytxt:
                # strip prior block roughly
                ytxt2, n = re.subn(
                    rf"  - key: {LC_SMOOTH_PARAM}\n(?:    .*\n)+",
                    "",
                    ytxt,
                    count=1,
                )
                if n:
                    ytxt = ytxt2
            anchor = "  - key: AutoLaneChangeBsmDelay\n"
            if anchor not in ytxt:
                print("  [steering.yaml] BSM anchor not found -- SunnyLink YAML NOT patched")
            else:
                # insert AFTER the full BSM item (through its enablement block)
                m = re.search(
                    r"  - key: AutoLaneChangeBsmDelay\n(?:    .*\n)+?(?=  - key: |\Z)",
                    ytxt,
                )
                if not m:
                    print("  [steering.yaml] could not locate full BSM item -- YAML NOT patched")
                else:
                    backup(STEERING_YAML)
                    ytxt = ytxt[: m.end()] + yaml_item + ytxt[m.end():]
                    with open(STEERING_YAML, "w") as f:
                        f.write(ytxt)
                    print(f"  [steering.yaml] inserted {LC_SMOOTH_PARAM} after BSM delay")
    else:
        print(f"  WARNING: {STEERING_YAML} not found -- YAML not patched")

    # Compiled JSON consumed by SunnyLink frontend
    if not os.path.exists(SETTINGS_UI_JSON):
        print(f"  WARNING: {SETTINGS_UI_JSON} not found -- SunnyLink JSON NOT patched")
        return
    import json
    with open(SETTINGS_UI_JSON) as f:
        data = json.load(f)

    def find_lane_change_items(obj):
        if isinstance(obj, dict):
            if obj.get("id") == "lane_change" and isinstance(obj.get("items"), list):
                return obj["items"]
            for v in obj.values():
                found = find_lane_change_items(v)
                if found is not None:
                    return found
        elif isinstance(obj, list):
            for v in obj:
                found = find_lane_change_items(v)
                if found is not None:
                    return found
        return None

    items = find_lane_change_items(data)
    if items is None:
        print("  [settings_ui.json] lane_change section not found -- SunnyLink JSON NOT patched")
        return
    existing = next((it for it in items if it.get("key") == LC_SMOOTH_PARAM), None)
    if existing == json_item:
        print(f"  [settings_ui.json] {LC_SMOOTH_PARAM} already present (no change)")
        return
    # remove prior / outdated
    items[:] = [it for it in items if it.get("key") != LC_SMOOTH_PARAM]
    idx = next((i for i, it in enumerate(items) if it.get("key") == "AutoLaneChangeBsmDelay"), None)
    if idx is None:
        items.append(json_item)
        print(f"  [settings_ui.json] appended {LC_SMOOTH_PARAM} (BSM key missing)")
    else:
        items.insert(idx + 1, json_item)
        print(f"  [settings_ui.json] inserted {LC_SMOOTH_PARAM} after BSM delay")
    backup(SETTINGS_UI_JSON)
    with open(SETTINGS_UI_JSON, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")


TUNE_TOGGLE_UI_FAMILIES = ("LC-SMOOTH-UI", "KP-DAMP-UI", "DELTA-UP-UI", "DYNAMIC-TURN-IN-UI")


def _restore_from_backup(path, label):
    if not os.path.exists(path + BAK):
        print(f"  [{label}] tune toggle UI found but no backup to restore -- upgrade by hand (see CLAUDE.md)")
        return False
    with open(path + BAK) as f:
        txt = f.read()
    with open(path, "w") as f:
        f.write(txt)
    print(f"  [{label}] tune toggle UI removed -- restored stock from backup")
    return True


def remove_tune_toggles_from_developer():
    """Strip retired tune toggles from developer settings."""
    if not os.path.exists(DEVUI):
        return
    with open(DEVUI) as f:
        txt = f.read()
    if not any(m in txt for m in TUNE_TOGGLE_UI_FAMILIES):
        return
    if not _restore_from_backup(DEVUI, "developer.py"):
        return


def remove_tune_toggles_ui():
    """Strip retired tune toggles from Toggles menu (keep LS-DELTA-UI; re-applied after)."""
    if not os.path.exists(TOGGLESUI):
        return
    with open(TOGGLESUI) as f:
        txt = f.read()
    if not any(m in txt for m in TUNE_TOGGLE_UI_FAMILIES):
        return
    _restore_from_backup(TOGGLESUI, "toggles.py")


def _ls_delta_block():
    """Inject before the per-frame steer torque apply: Params-gated speed-split STEER_DELTA."""
    return (
        f"    # {LS_DELTA_MARKER}: low-speed STEER_DELTA via {LS_DELTA_PARAM} "
        f"({LS_DELTA_SIGNATURE}; niro-tune, removable)\n"
        "    if not hasattr(self, \"_lsd\"):\n"
        "      self._lsd = {\"on\": True, \"n\": 0}\n"
        "    _lsd = self._lsd\n"
        "    _lsd[\"n\"] += 1\n"
        "    if _lsd[\"n\"] % 500 == 1:\n"
        "      try:\n"
        "        from openpilot.common.params import Params as _Params\n"
        f"        _lsd[\"on\"] = _Params().get_bool(\"{LS_DELTA_PARAM}\")\n"
        "      except Exception:\n"
        "        _lsd[\"on\"] = True\n"
        f"    if CS.out.vEgo < {LS_DELTA_SPEED_MPS} and _lsd[\"on\"]:\n"
        f"      self.params.STEER_DELTA_UP = {LS_DELTA_UP}\n"
        f"      self.params.STEER_DELTA_DOWN = {LS_DELTA_DOWN}\n"
        f"    else:\n"
        f"      self.params.STEER_DELTA_UP = {STEER_DELTA_UP}\n"
        f"      self.params.STEER_DELTA_DOWN = {STEER_DELTA_DOWN}\n"
        f"\n"
    )


def patch_ls_delta_carcontroller():
    """Params-gated low-speed STEER_DELTA 10/8. Strips retired toggle/file forms first."""
    if not os.path.exists(CARCON):
        print(f"  WARNING: {CARCON} not found -- low-speed delta NOT applied")
        return
    with open(CARCON) as f:
        txt = f.read()

    if ("DYNAMIC-TURN-IN" in txt or "DELTA-UP" in txt) and LS_DELTA_MARKER not in txt:
        if os.path.exists(CARCON + BAK):
            with open(CARCON + BAK) as f:
                txt = f.read()
            print("  [carcontroller.py] old dynamic turn-in/DELTA-UP removed -- restored stock from backup")
        else:
            print("  [carcontroller.py] old dynamic turn-in found but no backup -- upgrade by hand (see CLAUDE.md)")
            return

    if LS_DELTA_MARKER in txt:
        if (LS_DELTA_SIGNATURE in txt and LS_DELTA_PARAM in txt
                and f"STEER_DELTA_UP = {LS_DELTA_UP}" in txt and "/data/ls_steer_delta" not in txt):
            print(f"  [carcontroller.py] low-speed delta already present ({LS_DELTA_MARKER}, no change)")
            return
        if os.path.exists(CARCON + BAK):
            with open(CARCON + BAK) as f:
                txt = f.read()
            print(f"  [carcontroller.py] prior {LS_DELTA_MARKER} removed -- restoring stock, re-baking")
        else:
            txt2, n = re.subn(
                rf"    # {LS_DELTA_MARKER}:.*?\n(?:.*\n)*?"
                rf"      self\.params\.STEER_DELTA_DOWN = \d+\n\n",
                "",
                txt,
                count=1,
            )
            if not n:
                txt2, n = re.subn(
                    rf"    # {LS_DELTA_MARKER}:.*?\n(?:.*\n)*?    self\.params\.STEER_DELTA_DOWN = _dn\n\n",
                    "",
                    txt,
                    count=1,
                )
            if not n:
                print(f"  [carcontroller.py] prior {LS_DELTA_MARKER} could not strip -- upgrade by hand")
                return
            txt = txt2

    anchor = "    # steering torque\n    new_torque = int(round(actuators.torque * self.params.STEER_MAX))\n"
    if txt.count(anchor) != 1:
        print("  [carcontroller.py] steer-torque anchor not found -- low-speed delta NOT applied (see CLAUDE.md)")
        return
    backup(CARCON)
    txt = txt.replace(anchor, _ls_delta_block() + anchor, 1)
    with open(CARCON, "w") as f:
        f.write(txt)
    print(f"  [carcontroller.py] low-speed STEER_DELTA baked ({LS_DELTA_SIGNATURE})")


def remove_ls_delta_ui():
    """Remove retired low-speed STEER_DELTA multitoggle from mici Toggles."""
    if not os.path.exists(TOGGLESUI):
        return
    with open(TOGGLESUI) as f:
        txt = f.read()
    if LS_DELTA_UI_MARKER not in txt and "ls_steer_delta" not in txt and "_ls_delta_toggle" not in txt:
        print("  [toggles.py] low-speed delta UI already absent (no change)")
        return
    if os.path.exists(TOGGLESUI + BAK):
        with open(TOGGLESUI + BAK) as f:
            stock = f.read()
        with open(TOGGLESUI, "w") as f:
            f.write(stock)
        print(f"  [toggles.py] removed {LS_DELTA_UI_MARKER} -- restored stock from backup")
        return
    txt2, n = re.subn(
        rf"    # {LS_DELTA_UI_MARKER}:.*?\n(?:.*\n)*?    self\._ls_delta_toggle\.set_value\(_lsd_cur\)\n\n",
        "",
        txt,
        count=1,
    )
    if n:
        txt = txt2
    txt = txt.replace("      self._ls_delta_toggle,  # LS-DELTA-UI first\n", "")
    txt = txt.replace(
        "from openpilot.selfdrive.ui.mici.widgets.button import "
        "BigParamControl, BigMultiParamToggle, BigMultiToggle  # LS-DELTA-UI import\n",
        "from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle\n",
    )
    with open(TOGGLESUI, "w") as f:
        f.write(txt)
    print(f"  [toggles.py] stripped {LS_DELTA_UI_MARKER} in-place")


def patch_low_speed_agility_torque_ui():
    """Append Increase low-speed agility toggle to torque_settings.py."""
    if not os.path.exists(TORQUE_SETTINGS_UI):
        print(f"  WARNING: {TORQUE_SETTINGS_UI} not found -- torque UI NOT applied")
        return
    with open(TORQUE_SETTINGS_UI) as f:
        txt = f.read()
    if LS_DELTA_TORQUE_UI_MARKER in txt and LS_DELTA_PARAM in txt:
        print(f"  [torque_settings.py] already present ({LS_DELTA_TORQUE_UI_MARKER}, no change)")
        return
    if LS_DELTA_TORQUE_UI_MARKER in txt:
        if os.path.exists(TORQUE_SETTINGS_UI + BAK):
            with open(TORQUE_SETTINGS_UI + BAK) as f:
                txt = f.read()
            print(f"  [torque_settings.py] prior {LS_DELTA_TORQUE_UI_MARKER} removed -- re-baking")
        else:
            print(f"  [torque_settings.py] prior UI without backup -- upgrade by hand")
            return

    create_anchor = "    self._torque_friction = option_item_sp(\n"
    if create_anchor not in txt:
        print("  [torque_settings.py] friction option anchor not found -- UI NOT applied")
        return
    create_block = (
        f"    # {LS_DELTA_TORQUE_UI_MARKER}: Increase low-speed agility (niro-tune, removable)\n"
        f"    self._low_speed_agility = toggle_item_sp(\n"
        f"      param=\"{LS_DELTA_PARAM}\",\n"
        f"      title=lambda: tr(\"Increase low-speed agility\"),\n"
        f"      description=lambda: tr(\"Below about 60 km/h, raise steering rate limits to 10/8 for snappier \"\n"
        f"                             \"response. Off keeps the baseline 3/4 at all speeds.\"),\n"
        f"    )\n"
        f"\n"
    )
    items_anchor = (
        "    items = [\n"
        "      self._torque_control_versions,\n"
        "      self._self_tune_toggle,\n"
        "      self._relaxed_tune_toggle,\n"
        "      self._custom_tune_toggle,\n"
        "      self._torque_prams_override_toggle,\n"
        "      self._torque_lat_accel_factor,\n"
        "      self._torque_friction,\n"
        "    ]\n"
    )
    items_new = (
        "    items = [\n"
        "      self._torque_control_versions,\n"
        "      self._self_tune_toggle,\n"
        "      self._relaxed_tune_toggle,\n"
        "      self._custom_tune_toggle,\n"
        "      self._torque_prams_override_toggle,\n"
        "      self._torque_lat_accel_factor,\n"
        "      self._torque_friction,\n"
        f"      self._low_speed_agility,  # {LS_DELTA_TORQUE_UI_MARKER}\n"
        "    ]\n"
    )
    if items_anchor not in txt:
        print("  [torque_settings.py] items list anchor not found -- UI NOT applied")
        return
    backup(TORQUE_SETTINGS_UI)
    txt = txt.replace(create_anchor, create_block + create_anchor, 1)
    txt = txt.replace(items_anchor, items_new, 1)
    with open(TORQUE_SETTINGS_UI, "w") as f:
        f.write(txt)
    print(f"  [torque_settings.py] appended Increase low-speed agility ({LS_DELTA_TORQUE_UI_MARKER})")


def patch_sunnylink_low_speed_agility():
    """Append LowSpeedAgility toggle to SunnyLink torque_settings."""
    yaml_item = f"""    - key: {LS_DELTA_PARAM}
      widget: toggle
      title: Increase low-speed agility
      description: |-
        Below about 60 km/h, raise steering rate limits to 10/8 for snappier response. Off keeps the baseline 3/4 at all speeds.
      details: |-
        When enabled, STEER_DELTA is 10/8 under 17 m/s (~61 km/h) and 3/4 above. Disabled uses 3/4 at all speeds. Requires panda rate ceiling 10/8.
"""
    json_item = {
        "key": LS_DELTA_PARAM,
        "widget": "toggle",
        "title": "Increase low-speed agility",
        "description": ("Below about 60 km/h, raise steering rate limits to 10/8 for snappier "
                        "response. Off keeps the baseline 3/4 at all speeds."),
        "details": ("When enabled, STEER_DELTA is 10/8 under 17 m/s (~61 km/h) and 3/4 above. "
                    "Disabled uses 3/4 at all speeds. Requires panda rate ceiling 10/8."),
    }

    if os.path.exists(STEERING_YAML):
        with open(STEERING_YAML) as f:
            ytxt = f.read()
        if LS_DELTA_PARAM in ytxt and "Increase low-speed agility" in ytxt:
            print(f"  [steering.yaml] {LS_DELTA_PARAM} already present (no change)")
        else:
            if LS_DELTA_PARAM in ytxt:
                ytxt2, n = re.subn(rf"    - key: {LS_DELTA_PARAM}\n(?:      .*\n)+", "", ytxt, count=1)
                if n:
                    ytxt = ytxt2
            # Insert before lane_change section (end of torque_settings)
            anchor = "- id: lane_change\n"
            if anchor not in ytxt:
                print("  [steering.yaml] lane_change anchor not found -- YAML NOT patched")
            else:
                backup(STEERING_YAML)
                ytxt = ytxt.replace(anchor, yaml_item + anchor, 1)
                with open(STEERING_YAML, "w") as f:
                    f.write(ytxt)
                print(f"  [steering.yaml] appended {LS_DELTA_PARAM} to torque settings")

    if not os.path.exists(SETTINGS_UI_JSON):
        print(f"  WARNING: {SETTINGS_UI_JSON} not found -- SunnyLink JSON NOT patched")
        return
    import json
    with open(SETTINGS_UI_JSON) as f:
        data = json.load(f)

    def find_torque_items(obj):
        if isinstance(obj, dict):
            if obj.get("id") == "torque_settings" and isinstance(obj.get("items"), list):
                return obj["items"]
            for v in obj.values():
                found = find_torque_items(v)
                if found is not None:
                    return found
        elif isinstance(obj, list):
            for v in obj:
                found = find_torque_items(v)
                if found is not None:
                    return found
        return None

    items = find_torque_items(data)
    if items is None:
        print("  [settings_ui.json] torque_settings not found -- SunnyLink JSON NOT patched")
        return
    existing = next((it for it in items if it.get("key") == LS_DELTA_PARAM), None)
    if existing == json_item:
        print(f"  [settings_ui.json] {LS_DELTA_PARAM} already present (no change)")
        return
    items[:] = [it for it in items if it.get("key") != LS_DELTA_PARAM]
    items.append(json_item)
    backup(SETTINGS_UI_JSON)
    with open(SETTINGS_UI_JSON, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    print(f"  [settings_ui.json] appended {LS_DELTA_PARAM} to torque settings")


def patch_kp_damp_baked():
    """Bake settled mid-speed KP damping into INTERP_SPEEDS/KP_INTERP (see KP_DAMP_* constants).
    Replaces the runtime KP-DAMP v1-v6 injection + dev toggle. Upgrades by restoring the
    .orig-tune backup first if a runtime injection is present; also upgrades prior
    KP-DAMP-BAKED tails when KP_DAMP_* constants change."""
    if not os.path.exists(LATCTRL):
        print(f"  WARNING: {LATCTRL} not found -- KP damping NOT applied")
        return
    with open(LATCTRL) as f:
        txt = f.read()
    target_speeds = f"INTERP_SPEEDS = {KP_DAMP_SPEEDS}  # {KP_DAMP_MARKER}"
    target_kp = f"KP_INTERP = {KP_DAMP_KP}  # {KP_DAMP_MARKER}"
    if KP_DAMP_MARKER in txt and f"INTERP_SPEEDS = {KP_DAMP_SPEEDS}" in txt and f"KP_INTERP = {KP_DAMP_KP}" in txt:
        print(f"  [latcontrol_torque.py] KP damping already baked ({KP_DAMP_MARKER}, no change)")
        return
    if "KP-DAMP" in txt and "KP-DAMP-BAKED" not in txt:
        if not os.path.exists(LATCTRL + BAK):
            print("  [latcontrol_torque.py] runtime KP-DAMP found but no backup to restore -- upgrade by hand (see CLAUDE.md)")
            return
        with open(LATCTRL + BAK) as f:
            txt = f.read()
        print(f"  [latcontrol_torque.py] runtime KP-DAMP removed -- restored stock from backup, baking {KP_DAMP_MARKER}")
    backup(LATCTRL)
    # Match stock OR any prior KP-DAMP-BAKED line
    txt, n1 = re.subn(
        r"INTERP_SPEEDS = \[1, 1\.5, 2\.0, 3\.0, 5, 7\.5, 10, 15(?:, 20)?, 30(?:, 36)?\].*\n",
        target_speeds + "\n",
        txt,
        count=1,
    )
    txt, n2 = re.subn(
        r"KP_INTERP = \[250, 120, 65, 30, 11\.5, 5\.5, (?:3\.5, 2\.0, KP|2\.0, 1\.4, 1\.1, 0\.7(?:, 0\.[56])?)\].*\n",
        target_kp + "\n",
        txt,
        count=1,
    )
    if not (n1 and n2):
        print("  [latcontrol_torque.py] INTERP_SPEEDS/KP_INTERP anchor not found -- KP damping NOT applied (upstream refactor? see CLAUDE.md)")
        return
    with open(LATCTRL, "w") as f:
        f.write(txt)
    print(f"  [latcontrol_torque.py] KP damping baked into INTERP_SPEEDS/KP_INTERP ({KP_DAMP_MARKER})")


def patch_hwy_friction_dz():
    """Above HWY_FRICTION_DZ_MPS only: enlarge lateral_accel_deadzone for get_friction.
    Leaves <30 m/s (and global steeringAngleDeadzoneDeg) untouched."""
    if not os.path.exists(LATCTRL):
        print(f"  WARNING: {LATCTRL} not found -- highway friction deadzone NOT applied")
        return
    with open(LATCTRL) as f:
        txt = f.read()
    signature = f"{HWY_FRICTION_DZ_MARKER}: on-center friction deadzone only above {HWY_FRICTION_DZ_MPS}"
    want = f"math.radians({HWY_FRICTION_DZ_DEG})"
    if signature in txt and want in txt:
        print(f"  [latcontrol_torque.py] highway friction deadzone already baked ({HWY_FRICTION_DZ_MARKER}, no change)")
        return
    if HWY_FRICTION_DZ_MARKER in txt:
        txt2, n = re.subn(
            rf"    # {HWY_FRICTION_DZ_MARKER}:.*?\n    if CS\.vEgo >= .*?\n      _hwy_dz = .*?\n      lateral_accel_deadzone = max\(lateral_accel_deadzone, _hwy_dz\)\n",
            "",
            txt,
            count=1,
        )
        if not n:
            print(f"  [latcontrol_torque.py] prior {HWY_FRICTION_DZ_MARKER} could not strip -- upgrade by hand")
            return
        txt = txt2
        print(f"  [latcontrol_torque.py] prior {HWY_FRICTION_DZ_MARKER} stripped, re-baking")
    anchor = "    lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2\n"
    if txt.count(anchor) != 1:
        print("  [latcontrol_torque.py] lateral_accel_deadzone anchor not found -- highway friction deadzone NOT applied")
        return
    backup(LATCTRL)
    block = (
        f"    # {signature} m/s ({HWY_FRICTION_DZ_DEG} deg equiv; niro-tune, removable)\n"
        f"    if CS.vEgo >= {HWY_FRICTION_DZ_MPS}:\n"
        f"      _hwy_dz = abs(VM.calc_curvature(math.radians({HWY_FRICTION_DZ_DEG}), CS.vEgo, 0.0)) * CS.vEgo ** 2\n"
        f"      lateral_accel_deadzone = max(lateral_accel_deadzone, _hwy_dz)\n"
    )
    txt = txt.replace(anchor, anchor + block, 1)
    with open(LATCTRL, "w") as f:
        f.write(txt)
    print(f"  [latcontrol_torque.py] highway friction deadzone baked "
          f"(>={HWY_FRICTION_DZ_MPS} m/s, {HWY_FRICTION_DZ_DEG} deg; {HWY_FRICTION_DZ_MARKER})")


def patch_hwy_friction_nojerk():
    """Above HWY_FRICTION_DZ_MPS: get_friction(error) only — omit JERK_GAIN*jerk.
    Stock error+jerk punched through the small highway deadzone (route 40 residual weave).
    Same block: subtract the deadzone from that error (HWY-FRICTION-CONT) so friction ramps
    from zero past the deadzone instead of stepping to full."""
    if not os.path.exists(LATCTRL):
        print(f"  WARNING: {LATCTRL} not found -- highway friction no-jerk NOT applied")
        return
    with open(LATCTRL) as f:
        txt = f.read()
    signature = (f"{HWY_FRICTION_NOJERK_MARKER}: friction input = error only above "
                 f"{HWY_FRICTION_DZ_MPS}")
    stock = ("    ff += get_friction(error + JERK_GAIN * desired_lateral_jerk, "
             "lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)\n")
    cont_signature = (f"{HWY_FRICTION_CONT_MARKER}: above {HWY_FRICTION_DZ_MPS} m/s subtract the deadzone "
                      f"so friction ramps from 0 instead of stepping to full")
    patched = (
        f"    # {signature} m/s (niro-tune, removable)\n"
        f"    _fric_err = error if CS.vEgo >= {HWY_FRICTION_DZ_MPS} else "
        f"error + JERK_GAIN * desired_lateral_jerk\n"
        f"    # {cont_signature} (niro-tune, removable)\n"
        f"    _fric_dz = lateral_accel_deadzone\n"
        f"    if CS.vEgo >= {HWY_FRICTION_DZ_MPS}:\n"
        f"      _fric_err = math.copysign(max(abs(_fric_err) - lateral_accel_deadzone, 0.0), _fric_err)\n"
        f"      _fric_dz = 0.0\n"
        f"    ff += get_friction(_fric_err, _fric_dz, "
        f"FRICTION_THRESHOLD, self.torque_params)\n"
    )
    if patched in txt:
        print(f"  [latcontrol_torque.py] highway friction no-jerk + continuous deadzone already baked "
              f"({HWY_FRICTION_NOJERK_MARKER}, {HWY_FRICTION_CONT_MARKER}, no change)")
        return
    if HWY_FRICTION_NOJERK_MARKER in txt or "_fric_err =" in txt:
        # prior block (with or without the CONT lines): swap it for the current one in place
        txt2, n = re.subn(
            rf"    # {HWY_FRICTION_NOJERK_MARKER}:[^\n]*\n    _fric_err = .*?    ff \+= get_friction\(_fric_err, [^\n]*\n",
            lambda _m: patched,
            txt,
            count=1,
            flags=re.S,
        )
        if not n:
            print(f"  [latcontrol_torque.py] prior {HWY_FRICTION_NOJERK_MARKER} could not strip -- upgrade by hand")
            return
        backup(LATCTRL)
        with open(LATCTRL, "w") as f:
            f.write(txt2)
        print(f"  [latcontrol_torque.py] prior {HWY_FRICTION_NOJERK_MARKER} block upgraded "
              f"(>={HWY_FRICTION_DZ_MPS} m/s error-only + continuous deadzone; {HWY_FRICTION_CONT_MARKER})")
        return
    if stock not in txt:
        # already using a non-stock form without our marker — try generic replace
        generic, n = re.subn(
            r"    ff \+= get_friction\(error \+ JERK_GAIN \* desired_lateral_jerk, "
            r"lateral_accel_deadzone, FRICTION_THRESHOLD, self\.torque_params\)\n",
            patched,
            txt,
            count=1,
        )
        if n:
            backup(LATCTRL)
            with open(LATCTRL, "w") as f:
                f.write(generic)
            print(f"  [latcontrol_torque.py] highway friction no-jerk + continuous deadzone baked "
                  f"(>={HWY_FRICTION_DZ_MPS} m/s; {HWY_FRICTION_NOJERK_MARKER}, {HWY_FRICTION_CONT_MARKER})")
            return
        print("  [latcontrol_torque.py] get_friction(error+jerk) anchor not found -- "
              "highway friction no-jerk NOT applied")
        return
    backup(LATCTRL)
    txt = txt.replace(stock, patched, 1)
    with open(LATCTRL, "w") as f:
        f.write(txt)
    print(f"  [latcontrol_torque.py] highway friction no-jerk + continuous deadzone baked "
          f"(>={HWY_FRICTION_DZ_MPS} m/s; {HWY_FRICTION_NOJERK_MARKER}, {HWY_FRICTION_CONT_MARKER})")


def _raised_lat_accel_block():
    return (
        f"    # {LAT_ACCEL_MARKER}: {LAT_ACCEL_PARAM} -> clip_curvature lat-accel ceiling "
        f"{LAT_ACCEL_STOCK}/{LAT_ACCEL_RAISED} (niro-tune, removable)\n"
        "    if not hasattr(self, \"_rla\"):\n"
        "      import openpilot.selfdrive.controls.lib.drive_helpers as _rla_dh\n"
        "      self._rla = {\"dh\": _rla_dh, \"n\": 0}\n"
        "    self._rla[\"n\"] += 1\n"
        "    if self._rla[\"n\"] % 50 == 1:\n"
        "      try:\n"
        f"        _rla_on = self.params.get_bool(\"{LAT_ACCEL_PARAM}\")\n"
        "      except Exception:\n"
        "        _rla_on = False\n"
        "      # clip_curvature reads this module global at call time\n"
        f"      self._rla[\"dh\"].MAX_LATERAL_ACCEL_NO_ROLL = {LAT_ACCEL_RAISED} if _rla_on else {LAT_ACCEL_STOCK}\n"
    )


def patch_raised_lat_accel_controlsd():
    """Param-gated MAX_LATERAL_ACCEL_NO_ROLL (3.0 stock / 3.4 raised), set just before clip_curvature."""
    if not os.path.exists(CONTROLSD):
        print(f"  WARNING: {CONTROLSD} not found -- raised lat accel NOT applied")
        return
    with open(CONTROLSD) as f:
        txt = f.read()
    block = _raised_lat_accel_block()
    if block in txt:
        print(f"  [controlsd.py] raised lat accel already present ({LAT_ACCEL_MARKER}, no change)")
        return
    if LAT_ACCEL_MARKER in txt:
        txt2, n = re.subn(
            rf"    # {LAT_ACCEL_MARKER}:.*?\n(?:.*\n)*?      self\._rla\[\"dh\"\]\.MAX_LATERAL_ACCEL_NO_ROLL = .*\n",
            "", txt, count=1)
        if not n:
            print(f"  [controlsd.py] prior {LAT_ACCEL_MARKER} could not strip -- upgrade by hand")
            return
        txt = txt2
        print(f"  [controlsd.py] prior {LAT_ACCEL_MARKER} stripped, re-baking")
    clip_anchor = ("    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, "
                   "new_desired_curvature, lp.roll)\n")
    if txt.count(clip_anchor) != 1:
        print("  [controlsd.py] clip_curvature anchor not found -- raised lat accel NOT applied (upstream refactor?)")
        return
    backup(CONTROLSD)
    txt = txt.replace(clip_anchor, block + clip_anchor, 1)
    with open(CONTROLSD, "w") as f:
        f.write(txt)
    print(f"  [controlsd.py] raised lat accel baked ({LAT_ACCEL_PARAM}: {LAT_ACCEL_STOCK}/{LAT_ACCEL_RAISED} m/s2)")


def patch_raised_lat_accel_torque_ui():
    """Add the Raised Lat Accel toggle to the device torque settings, after low-speed agility."""
    if not os.path.exists(TORQUE_SETTINGS_UI):
        print(f"  WARNING: {TORQUE_SETTINGS_UI} not found -- {LAT_ACCEL_TITLE} UI NOT applied")
        return
    with open(TORQUE_SETTINGS_UI) as f:
        txt = f.read()
    desc = LAT_ACCEL_DESC.replace("²", "^2")  # device font has no superscript glyph
    create_block = (
        f"    # {LAT_ACCEL_UI_MARKER}: {LAT_ACCEL_TITLE} (niro-tune, removable)\n"
        f"    self._raised_lat_accel = toggle_item_sp(\n"
        f"      param=\"{LAT_ACCEL_PARAM}\",\n"
        f"      title=lambda: tr(\"{LAT_ACCEL_TITLE}\"),\n"
        f"      description=lambda: tr(\"{desc}\"),\n"
        f"    )\n"
        f"\n"
    )
    item_line = f"      self._raised_lat_accel,  # {LAT_ACCEL_UI_MARKER}\n"
    if create_block in txt and item_line in txt:
        print(f"  [torque_settings.py] {LAT_ACCEL_TITLE} already present ({LAT_ACCEL_UI_MARKER}, no change)")
        return
    if LAT_ACCEL_UI_MARKER in txt:
        txt = re.sub(rf"    # {LAT_ACCEL_UI_MARKER}:.*?\n(?:.*\n)*?    \)\n\n", "", txt, count=1)
        txt = txt.replace(item_line, "", 1)
        if LAT_ACCEL_UI_MARKER in txt:
            print(f"  [torque_settings.py] prior {LAT_ACCEL_UI_MARKER} could not strip -- upgrade by hand")
            return
    create_anchor = "    self._torque_friction = option_item_sp(\n"
    item_anchor = f"      self._low_speed_agility,  # {LS_DELTA_TORQUE_UI_MARKER}\n"
    if item_anchor not in txt:
        item_anchor = "      self._torque_friction,\n"
    if create_anchor not in txt or item_anchor not in txt:
        print(f"  [torque_settings.py] anchors not found -- {LAT_ACCEL_TITLE} UI NOT applied")
        return
    backup(TORQUE_SETTINGS_UI)
    txt = txt.replace(create_anchor, create_block + create_anchor, 1)
    txt = txt.replace(item_anchor, item_anchor + item_line, 1)
    with open(TORQUE_SETTINGS_UI, "w") as f:
        f.write(txt)
    print(f"  [torque_settings.py] appended {LAT_ACCEL_TITLE} ({LAT_ACCEL_UI_MARKER})")


def patch_raised_lat_accel_mici_ui():
    """Add the Raised Lat Accel toggle to the mici (comma 4) Toggles menu."""
    if not os.path.exists(TOGGLESUI):
        print(f"  WARNING: {TOGGLESUI} not found -- mici {LAT_ACCEL_TITLE} toggle NOT applied")
        return
    with open(TOGGLESUI) as f:
        txt = f.read()
    marker = f"  # {LAT_ACCEL_MICI_MARKER}"
    create_line = (f"    self._raised_lat_accel = BigParamControl(\"{LAT_ACCEL_MICI_LABEL}\", "
                   f"\"{LAT_ACCEL_PARAM}\"){marker}\n")
    widget_line = f"      self._raised_lat_accel,{marker}\n"
    refresh_line = f"      (\"{LAT_ACCEL_PARAM}\", self._raised_lat_accel),{marker}\n"
    if create_line in txt and widget_line in txt and refresh_line in txt:
        print(f"  [toggles.py] {LAT_ACCEL_TITLE} already present ({LAT_ACCEL_MICI_MARKER}, no change)")
        return
    txt = "".join(ln for ln in txt.splitlines(keepends=True) if LAT_ACCEL_MICI_MARKER not in ln)
    create_anchor = "    self._personality_toggle = BigMultiParamToggle("
    widget_anchor = "      self._personality_toggle,\n"
    refresh_anchor = "      (\"ExperimentalMode\", self._experimental_btn),\n"
    if not all(a in txt for a in (create_anchor, widget_anchor, refresh_anchor)):
        print(f"  [toggles.py] anchors not found -- mici {LAT_ACCEL_TITLE} toggle NOT applied")
        return
    backup(TOGGLESUI)
    txt = txt.replace(create_anchor, create_line + create_anchor, 1)
    txt = txt.replace(widget_anchor, widget_line + widget_anchor, 1)
    txt = txt.replace(refresh_anchor, refresh_anchor + refresh_line, 1)
    with open(TOGGLESUI, "w") as f:
        f.write(txt)
    print(f"  [toggles.py] added {LAT_ACCEL_TITLE} to mici Toggles ({LAT_ACCEL_MICI_MARKER})")


def patch_sunnylink_raised_lat_accel():
    """Append the RaisedLatAccel toggle to SunnyLink torque_settings (yaml source + built json)."""
    yaml_item = (f"    - key: {LAT_ACCEL_PARAM}\n"
                 f"      widget: toggle\n"
                 f"      title: {LAT_ACCEL_TITLE}\n"
                 f"      description: |-\n        {LAT_ACCEL_DESC}\n"
                 f"      details: |-\n        {LAT_ACCEL_DETAILS}\n")
    json_item = {"key": LAT_ACCEL_PARAM, "widget": "toggle", "title": LAT_ACCEL_TITLE,
                 "description": LAT_ACCEL_DESC, "details": LAT_ACCEL_DETAILS}

    if os.path.exists(STEERING_YAML):
        with open(STEERING_YAML) as f:
            ytxt = f.read()
        if yaml_item in ytxt:
            print(f"  [steering.yaml] {LAT_ACCEL_PARAM} already present (no change)")
        else:
            ytxt = re.sub(rf"    - key: {LAT_ACCEL_PARAM}\n(?:      .*\n|        .*\n)+", "", ytxt, count=1)
            anchor = "- id: lane_change\n"
            if anchor not in ytxt:
                print("  [steering.yaml] lane_change anchor not found -- YAML NOT patched")
            else:
                backup(STEERING_YAML)
                ytxt = ytxt.replace(anchor, yaml_item + anchor, 1)
                with open(STEERING_YAML, "w") as f:
                    f.write(ytxt)
                print(f"  [steering.yaml] appended {LAT_ACCEL_PARAM} to torque settings")

    if not os.path.exists(SETTINGS_UI_JSON):
        print(f"  WARNING: {SETTINGS_UI_JSON} not found -- SunnyLink JSON NOT patched")
        return
    import json
    with open(SETTINGS_UI_JSON) as f:
        data = json.load(f)

    def find_torque_items(obj):
        if isinstance(obj, dict):
            if obj.get("id") == "torque_settings" and isinstance(obj.get("items"), list):
                return obj["items"]
            children = obj.values()
        elif isinstance(obj, list):
            children = obj
        else:
            return None
        for v in children:
            found = find_torque_items(v)
            if found is not None:
                return found
        return None

    items = find_torque_items(data)
    if items is None:
        print("  [settings_ui.json] torque_settings not found -- SunnyLink JSON NOT patched")
        return
    if next((it for it in items if it.get("key") == LAT_ACCEL_PARAM), None) == json_item:
        print(f"  [settings_ui.json] {LAT_ACCEL_PARAM} already present (no change)")
        return
    items[:] = [it for it in items if it.get("key") != LAT_ACCEL_PARAM]
    items.append(json_item)
    backup(SETTINGS_UI_JSON)
    with open(SETTINGS_UI_JSON, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    print(f"  [settings_ui.json] appended {LAT_ACCEL_PARAM} to torque settings")


def main():
    for p in (VALUES, SAFETY):
        if not os.path.exists(p):
            sys.exit(f"ERROR: not found: {p}\n(Has sunnypilot moved it? Read CLAUDE.md and apply the intent by hand.)")

    # values.py -- inside `if CP.flags & HyundaiFlags.CANFD:` up to the next `elif`
    backup(VALUES)
    with open(VALUES) as f:
        txt = f.read()
    txt, ch = patch_block(
        txt,
        r"if\s+CP\.flags\s*&\s*HyundaiFlags\.CANFD\s*:",
        r"^\s*elif\b",
        [(r"(self\.STEER_MAX\s*=\s*)\d+", rf"\g<1>{STEER_MAX}"),
         (r"(self\.STEER_DELTA_UP\s*=\s*)\d+", rf"\g<1>{STEER_DELTA_UP}"),
         (r"(self\.STEER_DELTA_DOWN\s*=\s*)\d+", rf"\g<1>{STEER_DELTA_DOWN}"),
         (r"(self\.STEER_DRIVER_ALLOWANCE\s*=\s*)\d+", rf"\g<1>{STEER_DRIVER_ALLOWANCE}"),
         (r"(self\.STEER_THRESHOLD\s*=\s*)\d+", rf"\g<1>{STEER_THRESHOLD}")],
        "values.py",
    )
    with open(VALUES, "w") as f:
        f.write(txt)
    report("values.py", ch)

    # hyundai_canfd.h -- inside HYUNDAI_CANFD_STEERING_LIMITS = { ... };
    backup(SAFETY)
    with open(SAFETY) as f:
        txt = f.read()
    txt, ch = patch_block(
        txt,
        r"HYUNDAI_CANFD_STEERING_LIMITS\s*=\s*\{",
        r"^\s*\};",
        [(r"(\.max_torque\s*=\s*)\d+", rf"\g<1>{MAX_TORQUE}"),
         (r"(\.max_rate_up\s*=\s*)\d+", rf"\g<1>{MAX_RATE_UP}"),
         (r"(\.max_rate_down\s*=\s*)\d+", rf"\g<1>{MAX_RATE_DOWN}"),
         (r"(\.max_rt_delta\s*=\s*)\d+", rf"\g<1>{MAX_RT_DELTA}")],
        "hyundai_canfd.h",
    )
    with open(SAFETY, "w") as f:
        f.write(txt)
    report("hyundai_canfd.h", ch)

    # self-tune seed (initial values a fresh install starts from)
    patch_seed()

    # mid-speed KP damping (baked into latcontrol_torque INTERP_SPEEDS/KP_INTERP)
    patch_kp_damp_baked()
    # highway-only friction on-center deadzone (same file; after KP so upgrades compose)
    patch_hwy_friction_dz()
    # highway: omit jerk from get_friction input (jerk punched through DZ on route 40)
    patch_hwy_friction_nojerk()

    # lane-change behavior: Params key + rebuild so SunnyLink/device UI can write it
    key_ok = patch_lane_change_behavior_param_key()
    key_ok = patch_low_speed_agility_param_key() or key_ok
    key_ok = patch_raised_lat_accel_param_key() or key_ok
    if key_ok:
        need_rebuild = True
        try:
            out = __import__("subprocess").check_output(
                ["strings", PARAMS_PYX_SO], text=True, errors="ignore")
            need_rebuild = any(k not in out for k in (LC_SMOOTH_PARAM, LS_DELTA_PARAM, LAT_ACCEL_PARAM))
        except Exception:
            need_rebuild = True
        if need_rebuild:
            rebuild_params_pyx_so()
        else:
            print(f"  [params_pyx.so] {LC_SMOOTH_PARAM}+{LS_DELTA_PARAM} already live (no rebuild)")
    patch_lane_smooth_controlsd()
    patch_lane_change_settings_ui()
    patch_sunnylink_lane_change_behavior()
    remove_tune_toggles_from_developer()
    remove_tune_toggles_ui()

    # low-speed STEER_DELTA via LowSpeedAgility; strip retired mici toggle + mode file
    patch_ls_delta_carcontroller()
    remove_ls_delta_ui()
    patch_low_speed_agility_torque_ui()
    patch_sunnylink_low_speed_agility()

    # RaisedLatAccel: after LC-SMOOTH / LS UI so their restore-from-backup re-bakes can't drop it
    patch_raised_lat_accel_controlsd()
    patch_raised_lat_accel_torque_ui()
    patch_raised_lat_accel_mici_ui()
    patch_sunnylink_raised_lat_accel()
    try:
        os.remove("/data/ls_steer_delta")
        print("  [/data/ls_steer_delta] removed")
    except FileNotFoundError:
        pass
    except OSError as e:
        print(f"  [/data/ls_steer_delta] could not remove: {e}")

    apply_personal_patches()

    # sanity: panda torque must match; panda rates are a CEILING for the baked low-speed peak
    if STEER_MAX != MAX_TORQUE:
        sys.exit("ERROR: openpilot STEER_MAX and panda max_torque disagree -- panda would fault. Fix constants.")
    if MAX_RATE_UP < LS_DELTA_PEAK_UP or MAX_RATE_DOWN < LS_DELTA_PEAK_DOWN:
        sys.exit("ERROR: panda max_rate below baked low-speed peak -- panda would fault. Fix constants.")
    if MAX_RT_DELTA < MAX_RATE_UP * 25 * 1.25:
        sys.exit("ERROR: max_rt_delta too small for rate_up over the 250ms RT window. Fix constants.")
    # sanity: openpilot must yield to the driver no later than the panda expects (panda ceiling = 250)
    if STEER_DRIVER_ALLOWANCE > 250:
        sys.exit("ERROR: STEER_DRIVER_ALLOWANCE above the panda's driver_torque_allowance (250) -- panda would block steering.")
    msg = (f"OK: patched (torque 409, delta baseline {STEER_DELTA_UP}/{STEER_DELTA_DOWN}, "
           f"panda ceiling {MAX_RATE_UP}/{MAX_RATE_DOWN}/rt{MAX_RT_DELTA}, "
           f"{LS_DELTA_PARAM}→{LS_DELTA_UP}/{LS_DELTA_DOWN}<{LS_DELTA_SPEED_MPS}m/s, "
           f"KP@36={KP_DAMP_KP.rsplit(',', 1)[-1].strip(' ]')}, "
           f"hwy friction dz {HWY_FRICTION_DZ_DEG}deg>={HWY_FRICTION_DZ_MPS}m/s + nojerk + continuous, "
           f"LC behavior param {LC_SMOOTH_PARAM} default={LC_SMOOTH_DEFAULT}, "
           "driver allowance 100, seed).")
    print(msg)


if __name__ == "__main__":
    main()
