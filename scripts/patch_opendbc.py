#!/usr/bin/env python3
"""
Idempotent tune patcher for the Kia Niro EV 2023 (Hyundai CAN-FD) on sunnypilot.

Applies, all by content/block (not line numbers) so it survives sunnypilot updates,
and re-running is a no-op:
  - opendbc/car/hyundai/values.py        STEER_MAX / STEER_DELTA_UP / STEER_DELTA_DOWN /
                                         STEER_DRIVER_ALLOWANCE / STEER_THRESHOLD  (CAN-FD branch)
  - opendbc/safety/modes/hyundai_canfd.h max_torque / max_rate_up / max_rate_down / max_rt_delta
                                         (panda ceiling raised for experimental low-speed delta)
  - opendbc/car/hyundai/carcontroller.py experimental low-speed STEER_DELTA (LS-DELTA)
  - selfdrive/ui/mici/.../toggles.py     low-speed steer delta multitoggle (LS-DELTA-UI)
  - opendbc/car/torque_data/override.toml self-tune seed for KIA_NIRO_EV_2ND_GEN
  - selfdrive/controls/controlsd.py      baked lane-change jerk smoothing (always on)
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

# Lane-change jerk smoothing (SETTLED 2026-07-16, baked 2026-07-22; S-ease 2026-08-05).
# The model's lane-change plan demands lateral jerk up to the ISO limit (5.0 m/s^3 = 6.6 raw
# torque/frame), but the torque slew delivers only 3-4/frame -> 0.5s pinned lag -> windup ->
# overshoot ("released abruptly, then catches itself", ping-pong; confirmed in rlogs 2026-07-09).
# Fix: while a lane change is active, pre-clamp the desired-curvature RATE to a fraction of the
# ISO jerk limit. v1 used linear f0=0.30→1 over 6s (still Z-shaped / front-loaded at start;
# confirmed in highway rlogs 2026-08-05). v2: f0=0.12→1 over 8s with smoothstep ease-in so
# the rate cap itself is an S-curve (gentle initiation, still catches the plan mid-maneuver).
# Jerk-only: the lateral-ACCEL ceiling is untouched, so curve-holding can never be starved.
LC_SMOOTH_MARKER = "LC-SMOOTH-BAKED"
LC_SMOOTH_PARAMS = "(0.12, 8.0)"  # (initial factor f0, ramp seconds T)
LC_SMOOTH_SHAPE = "S-ease"       # smoothstep on the rate-cap factor
LC_SMOOTH_SIGNATURE = f"{LC_SMOOTH_PARAMS}; {LC_SMOOTH_SHAPE}"

# SETTLED 2026-07-21: mid-speed KP damping baked into INTERP_SPEEDS/KP_INTERP (no toggle).
# Diagnosed 2026-07-14 from rlogs: ~2 Hz stick-slip limit cycle at city speeds from high KP +
# slew lag + stiction. Settled tail after A/B: grid [10,15,20,30] m/s = [36,54,72,108] km/h,
# KP [2.0, 1.4, 1.1, 0.7] (v6 highway point). Requires torque controller v1.0. Replaces the
# runtime KP-DAMP v1-v6 injection + lateral-damping dev toggle (removed 2026-07-21).
KP_DAMP_MARKER      = "KP-DAMP-BAKED"
KP_DAMP_SPEEDS      = "[1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 20, 30]"
KP_DAMP_KP          = "[250, 120, 65, 30, 11.5, 5.5, 2.0, 1.4, 1.1, 0.7]"

# EXPERIMENTAL: low-speed STEER_DELTA (Star Pilot-style split; toggleable).
# Below LS_DELTA_SPEED_MPS apply the selected low-speed pair; at/above always use the
# static highway baseline (STEER_DELTA_UP/DOWN = 3/4). File-backed (/data/ls_steer_delta)
# so mid-drive A/B works without a params_keys rebuild on prebuilt images.
LS_DELTA_MARKER      = "LS-DELTA"
LS_DELTA_UI_MARKER   = "LS-DELTA-UI"
LS_DELTA_SPEED_MPS   = 17.0
LS_DELTA_FILE        = "/data/ls_steer_delta"
LS_DELTA_DEFAULT     = "default (3/4)"  # highway baseline always; also accepts legacy "off"
LS_DELTA_OPTIONS     = (LS_DELTA_DEFAULT, "4/4", "6/6", "8/8", "10/8")
LS_DELTA_PEAK_UP     = 10
LS_DELTA_PEAK_DOWN   = 8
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


def backup(path):
    if not os.path.exists(path + BAK):
        with open(path) as f:
            data = f.read()
        with open(path + BAK, "w") as f:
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
    """Return the controlsd injection block (ends just before clip_curvature)."""
    return (
        "    # " + LC_SMOOTH_MARKER + ": lane-change jerk smoothing (always on, "
        + LC_SMOOTH_SIGNATURE + "; niro-tune, removable)\n"
        "    if not hasattr(self, \"_lcs\"):\n"
        "      self._lcs = {\"active\": False, \"elapsed\": 0.0, \"prev_in_lc\": False}\n"
        "    _lcs = self._lcs\n"
        "    _lcs_in_lc = CC.latActive and model_v2.meta.laneChangeState in (LaneChangeState.laneChangeStarting,\n"
        "                                                                    LaneChangeState.laneChangeFinishing)\n"
        "    if _lcs_in_lc and not _lcs[\"prev_in_lc\"]:\n"
        "      _lcs[\"active\"], _lcs[\"elapsed\"] = True, 0.0\n"
        "    if _lcs[\"active\"]:\n"
        "      _f0, _tt = " + LC_SMOOTH_PARAMS + "\n"
        "      _lcs[\"elapsed\"] = min(_lcs[\"elapsed\"] + DT_CTRL, _tt)\n"
        "      if _lcs[\"elapsed\"] >= _tt and not _lcs_in_lc:\n"
        "        _lcs[\"active\"] = False\n"
        "      _u = _lcs[\"elapsed\"] / _tt\n"
        "      _ease = _u * _u * (3.0 - 2.0 * _u)  # smoothstep " + LC_SMOOTH_SHAPE + "\n"
        "      _factor = _f0 + (1.0 - _f0) * _ease\n"
        "      if _lcs[\"active\"] and _factor < 1.0:\n"
        "        _rate = (MAX_LATERAL_JERK * _factor) / (max(CS.vEgo, 1.0) ** 2) * DT_CTRL\n"
        "        new_desired_curvature = min(max(new_desired_curvature, self.desired_curvature - _rate),\n"
        "                                    self.desired_curvature + _rate)\n"
        "    _lcs[\"prev_in_lc\"] = _lcs_in_lc\n"
    )


def patch_lane_smooth_controlsd():
    """Bake lane-change jerk smoothing into controlsd (see LC_SMOOTH_* constants).
    Pre-clamps the desired-curvature rate during lane changes, before the stock clip_curvature
    call (which then runs unchanged -- the ISO accel ceiling is untouched). Always on.
    Idempotent via signature check; older LC-SMOOTH / v1 linear bake auto-upgrades."""
    if not os.path.exists(CONTROLSD):
        print(f"  WARNING: {CONTROLSD} not found -- lane-change smoothing NOT applied")
        return
    with open(CONTROLSD) as f:
        txt = f.read()
    if LC_SMOOTH_MARKER in txt and LC_SMOOTH_SIGNATURE in txt and "_ease =" in txt:
        print(f"  [controlsd.py] lane-change smoothing already baked ({LC_SMOOTH_SIGNATURE}, no change)")
        return

    # Strip any prior LC-SMOOTH injection (v1 linear or incomplete) back to stock, then bake.
    if "LC-SMOOTH" in txt:
        if os.path.exists(CONTROLSD + BAK):
            with open(CONTROLSD + BAK) as f:
                txt = f.read()
            print(f"  [controlsd.py] prior LC-SMOOTH removed -- restored stock from backup, baking {LC_SMOOTH_SIGNATURE}")
        else:
            # In-place: drop from marker/comment through prev_in_lc assignment
            txt2, n = re.subn(
                r"    # LC-SMOOTH.*?\n(?:.*\n)*?    _lcs\[\"prev_in_lc\"\] = _lcs_in_lc\n",
                "",
                txt,
                count=1,
            )
            if n:
                txt = txt2
                # also undo import annotate if present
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
    """Inject before the per-frame steer torque apply: speed-split STEER_DELTA from file."""
    opts = ", ".join(f'"{o}"' for o in LS_DELTA_OPTIONS if o != LS_DELTA_DEFAULT)
    return (
        f"    # {LS_DELTA_MARKER}: experimental low-speed STEER_DELTA "
        f"(<{LS_DELTA_SPEED_MPS} m/s; file {LS_DELTA_FILE}; niro-tune, removable)\n"
        "    if not hasattr(self, \"_lsd\"):\n"
        f"      self._lsd = {{\"mode\": \"{LS_DELTA_DEFAULT}\", \"n\": 0,\n"
        "                   \"base_up\": self.params.STEER_DELTA_UP,\n"
        "                   \"base_dn\": self.params.STEER_DELTA_DOWN}\n"
        "    _lsd = self._lsd\n"
        "    _lsd[\"n\"] += 1\n"
        "    if _lsd[\"n\"] % 500 == 1:\n"
        "      try:\n"
        f"        with open(\"{LS_DELTA_FILE}\") as _f:\n"
        "          _lsd[\"mode\"] = _f.read().strip()\n"
        "      except Exception:\n"
        f"        _lsd[\"mode\"] = \"{LS_DELTA_DEFAULT}\"\n"
        f"      if _lsd[\"mode\"] in (\"off\", \"\"):\n"  # legacy file value
        f"        _lsd[\"mode\"] = \"{LS_DELTA_DEFAULT}\"\n"
        "    _up, _dn = _lsd[\"base_up\"], _lsd[\"base_dn\"]\n"
        f"    if CS.out.vEgo < {LS_DELTA_SPEED_MPS} and _lsd[\"mode\"] in ({opts}):\n"
        "      try:\n"
        "        _up, _dn = (int(x) for x in _lsd[\"mode\"].split(\"/\", 1))\n"
        "      except ValueError:\n"
        "        _up, _dn = _lsd[\"base_up\"], _lsd[\"base_dn\"]\n"
        "    self.params.STEER_DELTA_UP = _up\n"
        "    self.params.STEER_DELTA_DOWN = _dn\n"
        "\n"
    )


def patch_ls_delta_carcontroller():
    """Apply experimental low-speed STEER_DELTA. Strips retired DYNAMIC-TURN-IN / DELTA-UP first."""
    if not os.path.exists(CARCON):
        print(f"  WARNING: {CARCON} not found -- low-speed delta NOT applied")
        return
    with open(CARCON) as f:
        txt = f.read()

    # Upgrade path: remove old dynamic turn-in / delta-up patches
    if ("DYNAMIC-TURN-IN" in txt or "DELTA-UP" in txt) and LS_DELTA_MARKER not in txt:
        if os.path.exists(CARCON + BAK):
            with open(CARCON + BAK) as f:
                txt = f.read()
            print("  [carcontroller.py] old dynamic turn-in/DELTA-UP removed -- restored stock from backup")
        else:
            print("  [carcontroller.py] old dynamic turn-in found but no backup -- upgrade by hand (see CLAUDE.md)")
            return

    if LS_DELTA_MARKER in txt:
        # Re-apply if option list / speed threshold / default label drifted
        signature = f"<{LS_DELTA_SPEED_MPS} m/s; file {LS_DELTA_FILE}"
        if (signature in txt and "10/8" in txt and "4/4" in txt
                and f'"{LS_DELTA_DEFAULT}"' in txt):
            print(f"  [carcontroller.py] low-speed delta already present ({LS_DELTA_MARKER}, no change)")
            return
        if os.path.exists(CARCON + BAK):
            with open(CARCON + BAK) as f:
                txt = f.read()
            print(f"  [carcontroller.py] prior {LS_DELTA_MARKER} removed -- restoring stock, re-baking")
        else:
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
    print(f"  [carcontroller.py] low-speed STEER_DELTA injected ({LS_DELTA_MARKER}, "
          f"options {', '.join(LS_DELTA_OPTIONS)}; highway {STEER_DELTA_UP}/{STEER_DELTA_DOWN})")


def patch_ls_delta_ui():
    """Add first-element BigMultiToggle in mici Toggles for low-speed STEER_DELTA."""
    if not os.path.exists(TOGGLESUI):
        print(f"  WARNING: {TOGGLESUI} not found -- low-speed delta UI NOT applied (not a mici device?)")
        return
    with open(TOGGLESUI) as f:
        txt = f.read()

    opts_lit = "[" + ", ".join(f'"{o}"' for o in LS_DELTA_OPTIONS) + "]"
    want_sig = f'{LS_DELTA_UI_MARKER}: experimental low-speed STEER_DELTA'
    if LS_DELTA_UI_MARKER in txt and opts_lit in txt and LS_DELTA_FILE in txt:
        print(f"  [toggles.py] low-speed delta toggle already present ({LS_DELTA_UI_MARKER}, no change)")
        return

    # Strip a prior LS-DELTA-UI (option list change) back to stock, then re-inject
    if LS_DELTA_UI_MARKER in txt:
        if os.path.exists(TOGGLESUI + BAK):
            with open(TOGGLESUI + BAK) as f:
                txt = f.read()
            print(f"  [toggles.py] prior {LS_DELTA_UI_MARKER} removed -- restored stock, re-baking")
        else:
            print(f"  [toggles.py] prior {LS_DELTA_UI_MARKER} without backup -- upgrade by hand")
            return

    backup(TOGGLESUI)

    # Ensure BigMultiToggle is imported (Param variant alone is not enough)
    imp = "from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle\n"
    imp_new = ("from openpilot.selfdrive.ui.mici.widgets.button import "
               "BigParamControl, BigMultiParamToggle, BigMultiToggle  # LS-DELTA-UI import\n")
    if "BigMultiToggle" not in txt:
        if imp not in txt:
            print("  [toggles.py] button import anchor not found -- low-speed delta UI NOT applied")
            return
        txt = txt.replace(imp, imp_new, 1)
    elif LS_DELTA_UI_MARKER + " import" not in txt and "BigMultiToggle" in txt:
        pass  # already imported somehow

    create_anchor = '    self._personality_toggle = BigMultiParamToggle("driving personality"'
    if create_anchor not in txt:
        print("  [toggles.py] personality toggle anchor not found -- low-speed delta UI NOT applied")
        return
    create_block = (
        f"    # {want_sig} (niro-tune, removable)\n"
        f"    _lsd_opts = {opts_lit}\n"
        "    try:\n"
        f"      _lsd_cur = open(\"{LS_DELTA_FILE}\").read().strip()\n"
        "    except Exception:\n"
        f"      _lsd_cur = \"{LS_DELTA_DEFAULT}\"\n"
        "    if _lsd_cur in (\"off\", \"\"):\n"
        f"      _lsd_cur = \"{LS_DELTA_DEFAULT}\"\n"
        "    if _lsd_cur not in _lsd_opts:\n"
        f"      _lsd_cur = \"{LS_DELTA_DEFAULT}\"\n"
        "    def _lsd_cb(v):\n"
        f"      open(\"{LS_DELTA_FILE}\", \"w\").write(v)\n"
        "    self._ls_delta_toggle = BigMultiToggle(\"low-speed steer delta\", _lsd_opts, select_callback=_lsd_cb)\n"
        "    self._ls_delta_toggle.set_value(_lsd_cur)\n"
        "\n"
    )
    txt = txt.replace(create_anchor, create_block + create_anchor, 1)

    widgets_anchor = "    self._scroller.add_widgets([\n      self._personality_toggle,\n"
    widgets_new = ("    self._scroller.add_widgets([\n"
                   "      self._ls_delta_toggle,  # LS-DELTA-UI first\n"
                   "      self._personality_toggle,\n")
    if widgets_anchor not in txt:
        print("  [toggles.py] add_widgets anchor not found -- low-speed delta UI NOT applied")
        return
    txt = txt.replace(widgets_anchor, widgets_new, 1)

    with open(TOGGLESUI, "w") as f:
        f.write(txt)
    print(f"  [toggles.py] low-speed delta multitoggle added ({LS_DELTA_UI_MARKER}, "
          f"{' / '.join(LS_DELTA_OPTIONS)})")


def patch_kp_damp_baked():
    """Bake settled mid-speed KP damping into INTERP_SPEEDS/KP_INTERP (see KP_DAMP_* constants).
    Replaces the runtime KP-DAMP v1-v6 injection + dev toggle. Upgrades by restoring the
    .orig-tune backup first if a runtime injection is present."""
    if not os.path.exists(LATCTRL):
        print(f"  WARNING: {LATCTRL} not found -- KP damping NOT applied")
        return
    with open(LATCTRL) as f:
        txt = f.read()
    target_speeds = f"INTERP_SPEEDS = {KP_DAMP_SPEEDS}  # {KP_DAMP_MARKER}"
    target_kp = f"KP_INTERP = {KP_DAMP_KP}  # {KP_DAMP_MARKER}"
    if KP_DAMP_MARKER in txt and f"INTERP_SPEEDS = {KP_DAMP_SPEEDS}" in txt:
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
    txt, n1 = re.subn(
        r"INTERP_SPEEDS = \[1, 1\.5, 2\.0, 3\.0, 5, 7\.5, 10, 15, 30\].*\n",
        target_speeds + "\n",
        txt,
        count=1,
    )
    txt, n2 = re.subn(
        r"KP_INTERP = \[250, 120, 65, 30, 11\.5, 5\.5, 3\.5, 2\.0, KP\].*\n",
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

    # lane-change jerk smoothing (baked) + strip retired tune toggles
    patch_lane_smooth_controlsd()
    remove_tune_toggles_from_developer()
    remove_tune_toggles_ui()

    # experimental low-speed STEER_DELTA (carcontroller + toggles UI; after UI strip so re-apply sticks)
    patch_ls_delta_carcontroller()
    patch_ls_delta_ui()

    apply_personal_patches()

    # sanity: panda torque must match; panda rates are a CEILING for the experimental peak
    if STEER_MAX != MAX_TORQUE:
        sys.exit("ERROR: openpilot STEER_MAX and panda max_torque disagree -- panda would fault. Fix constants.")
    if MAX_RATE_UP < LS_DELTA_PEAK_UP or MAX_RATE_DOWN < LS_DELTA_PEAK_DOWN:
        sys.exit("ERROR: panda max_rate below experimental low-speed peak -- panda would fault. Fix constants.")
    if MAX_RT_DELTA < MAX_RATE_UP * 25 * 1.25:
        sys.exit("ERROR: max_rt_delta too small for rate_up over the 250ms RT window. Fix constants.")
    # sanity: openpilot must yield to the driver no later than the panda expects (panda ceiling = 250)
    if STEER_DRIVER_ALLOWANCE > 250:
        sys.exit("ERROR: STEER_DRIVER_ALLOWANCE above the panda's driver_torque_allowance (250) -- panda would block steering.")
    msg = (f"OK: patched (torque 409, delta baseline {STEER_DELTA_UP}/{STEER_DELTA_DOWN}, "
           f"panda ceiling {MAX_RATE_UP}/{MAX_RATE_DOWN}/rt{MAX_RT_DELTA}, "
           f"LS-DELTA {'/'.join(LS_DELTA_OPTIONS)}, driver allowance 100, seed, "
           "KP damping baked, LC smoothing baked).")
    print(msg)


if __name__ == "__main__":
    main()
