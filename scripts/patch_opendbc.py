#!/usr/bin/env python3
"""
Idempotent tune patcher for the Kia Niro EV 2023 (Hyundai CAN-FD) on sunnypilot.

Applies, all by content/block (not line numbers) so it survives sunnypilot updates,
and re-running is a no-op:
  - opendbc/car/hyundai/values.py        STEER_MAX / STEER_DELTA_UP / STEER_DELTA_DOWN /
                                         STEER_DRIVER_ALLOWANCE / STEER_THRESHOLD  (CAN-FD branch)
  - opendbc/safety/modes/hyundai_canfd.h max_torque / max_rate_up / max_rate_down / max_rt_delta
  - opendbc/car/torque_data/override.toml self-tune seed for KIA_NIRO_EV_2ND_GEN
  - selfdrive/controls/controlsd.py      lane-change jerk smoothing (on/off file-driven, ON by default)
  - selfdrive/controls/lib/latcontrol_torque.py  baked mid-speed KP damping (settled tail, no toggle)
  - opendbc/car/hyundai/carcontroller.py live speed-interpolated STEER_DELTA_UP "dynamic turn-in rate" (on/off, ON by default)
  - selfdrive/ui/mici/.../toggles.py     tune toggles (dynamic turn-in, lane-change smoothing)

Usage:  python3 patch_opendbc.py [OPENPILOT_ROOT]   (default: /data/openpilot)

Change the constants below if you ever want a different tune.
"""
import importlib.util
import re, sys, os

# --- desired values -----------------------------------------------------------
STEER_MAX        = 409   # openpilot CarControllerParams (values.py, CAN-FD branch)
STEER_DELTA_UP   = 3     # ramp-up rate (turn-in) DEFAULT; live-overridable via dynamic turn-in below
STEER_DELTA_DOWN = 4     # ramp-down rate (turn-EXIT unwind); 4 = 3x409/270 rounded to achievable, tuned by feel
MAX_TORQUE       = 409   # panda safety struct (hyundai_canfd.h) -- must equal STEER_MAX
MAX_RATE_UP      = 8     # panda rate-up CEILING -- must cover max dynamic turn-in rate (6)
MAX_RATE_DOWN    = 4     # panda rate-down -- must equal STEER_DELTA_DOWN
MAX_RT_DELTA     = 280   # panda RT window; covers rate 8 over 250ms (8*25=200) with margin

# EXPERIMENTAL (2026-07-21): speed-interpolated STEER_DELTA_UP "Dynamic Turn-in Rate".
# Replaces the 4-way steer-up selector (2026-07-20). ON by default via DYNAMIC_TURN_IN_FILE
# (absent or "on" = ON; literal "off" = flat 3 everywhere). When ON, rate_up follows the same
# speed grid as KP damping: np.interp on [10,15,20,30] m/s = [6,5,4,3], clamp to 2 at/above
# 30 m/s (108 km/h). Panda max_rate_up=8 remains the CEILING -- no reflash when toggling.
DYNAMIC_TURN_IN_FILE     = "/data/dynamic_turn_in"
DYNAMIC_TURN_IN_VERSION  = "v1"
DYNAMIC_TURN_IN_GRID     = "[10, 15, 20, 30]"   # m/s; matches KP-DAMP grid
DYNAMIC_TURN_IN_RATES    = "[6, 5, 4, 3]"      # rate_up at grid points below 30 m/s
DYNAMIC_TURN_IN_HIGHWAY  = 2                     # rate_up at/above 30 m/s
DYNAMIC_TURN_IN_OFF      = 3                     # flat rate_up when toggle OFF (= settled tune)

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
# TorqueParamsOverride = 3.10 drives the live value), so this seed is only used IF self-tune is
# re-enabled -- set to 3.10 to match the manual override the user settled on. (For reference, with
# STEER_MAX=409 the learner had converged to ~3.14 = 2.05 stock x 409/270.)
# Keep the middle column (MAX_LAT_ACCEL_MEASURED) untouched -- it's a physical property.
SEED_PLATFORM         = "KIA_NIRO_EV_2ND_GEN"
SEED_LAT_ACCEL_FACTOR = 3.10
SEED_FRICTION         = 0.10

# Lane-change jerk smoothing (SETTLED 2026-07-16: simple on/off, ON by default).
# The model's lane-change plan demands lateral jerk up to the ISO limit (5.0 m/s^3 = 6.6 raw
# torque/frame), but the torque slew delivers only 3-4/frame -> 0.5s pinned lag -> windup ->
# overshoot ("released abruptly, then catches itself", ping-pong; confirmed in rlogs 2026-07-09).
# Fix: while a lane change is active, pre-clamp the desired-curvature RATE to a fraction of the
# ISO jerk limit, ramping back to 1.0 over T seconds (tightest at initiation, Star Pilot-style).
# Jerk-only: the lateral-ACCEL ceiling is untouched, so curve-holding can never be starved.
# History: started as a 4-way selector (light/medium/strong); after test-driving the user settled
# on "strong" -> v2 bakes those params in behind an on/off dev toggle. File semantics flipped for
# fresh-install defaults: /data/lane_smooth ABSENT or "on" = ON; only literal "off" disables.
LC_SMOOTH_FILE    = "/data/lane_smooth"
LC_SMOOTH_VERSION = "v2"
LC_SMOOTH_PARAMS  = "(0.30, 6.0)"  # (initial factor f0, ramp seconds T) = the old "strong"

# SETTLED 2026-07-21: mid-speed KP damping baked into INTERP_SPEEDS/KP_INTERP (no toggle).
# Diagnosed 2026-07-14 from rlogs: ~2 Hz stick-slip limit cycle at city speeds from high KP +
# slew lag + stiction. Settled tail after A/B: grid [10,15,20,30] m/s = [36,54,72,108] km/h,
# KP [2.0, 1.4, 1.1, 0.7] (v6 highway point). Requires torque controller v1.0. Replaces the
# runtime KP-DAMP v1-v6 injection + lateral-damping dev toggle (removed 2026-07-21).
KP_DAMP_MARKER      = "KP-DAMP-BAKED"
KP_DAMP_SPEEDS      = "[1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 20, 30]"
KP_DAMP_KP          = "[250, 120, 65, 30, 11.5, 5.5, 2.0, 1.4, 1.1, 0.7]"
# ------------------------------------------------------------------------------

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/data/openpilot"
VALUES = os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/values.py")
CARCON = os.path.join(ROOT, "opendbc_repo/opendbc/car/hyundai/carcontroller.py")
SAFETY = os.path.join(ROOT, "opendbc_repo/opendbc/safety/modes/hyundai_canfd.h")
TORQUE_DIR = os.path.join(ROOT, "opendbc_repo/opendbc/car/torque_data")
OVERRIDE = os.path.join(TORQUE_DIR, "override.toml")
PARAMS_TOML = os.path.join(TORQUE_DIR, "params.toml")
CONTROLSD = os.path.join(ROOT, "selfdrive/controls/controlsd.py")            # main tree
LATCTRL = os.path.join(ROOT, "selfdrive/controls/lib/latcontrol_torque.py")  # main tree
DEVUI = os.path.join(ROOT, "selfdrive/ui/mici/layouts/settings/developer.py")  # main tree (mici UI)
TOGGLESUI = os.path.join(ROOT, "selfdrive/ui/mici/layouts/settings/toggles.py")  # main tree (mici UI)
BAK = ".orig-tune"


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


def patch_lane_smooth_controlsd():
    """Lane-change jerk smoothing in controlsd (see LC_SMOOTH_* constants).
    Pre-clamps the desired-curvature rate during lane changes, before the stock clip_curvature
    call (which then runs unchanged -- the ISO accel ceiling is untouched). ON by default
    (/data/lane_smooth absent or 'on'); only literal 'off' disables. Idempotent via the versioned
    marker; any older LC-SMOOTH injection is auto-upgraded by restoring the .orig-tune backup."""
    if not os.path.exists(CONTROLSD):
        print(f"  WARNING: {CONTROLSD} not found -- lane-change smoothing NOT applied")
        return
    with open(CONTROLSD) as f:
        txt = f.read()
    marker = f"LC-SMOOTH {LC_SMOOTH_VERSION}"
    if marker in txt:
        print(f"  [controlsd.py] lane-change smoothing {LC_SMOOTH_VERSION} already present (no change)")
        return
    if "LC-SMOOTH" in txt:  # older version -> upgrade: start over from the pristine backup
        if not os.path.exists(CONTROLSD + BAK):
            print("  [controlsd.py] old LC-SMOOTH found but no backup to restore -- upgrade by hand (see CLAUDE.md)")
            return
        with open(CONTROLSD + BAK) as f:
            txt = f.read()
        print(f"  [controlsd.py] old LC-SMOOTH found -- restored stock from backup, upgrading to {LC_SMOOTH_VERSION}")
    imp_anchor = "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature\n"
    clip_anchor = "    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)\n"
    if imp_anchor not in txt or txt.count(clip_anchor) != 1:
        print("  [controlsd.py] anchor not found -- lane-change smoothing NOT applied (upstream refactor? see CLAUDE.md)")
        return
    backup(CONTROLSD)
    txt = txt.replace(imp_anchor,
                      "from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_LATERAL_JERK  # LC-SMOOTH import\n", 1)
    block = (
        "    # LC-SMOOTH " + LC_SMOOTH_VERSION + ": lane-change jerk smoothing (on/off via " + LC_SMOOTH_FILE + ", default ON; niro-tune, removable)\n"
        "    if not hasattr(self, \"_lcs\"):\n"
        "      self._lcs = {\"active\": False, \"elapsed\": 0.0, \"level\": None, \"frame\": 0, \"prev_in_lc\": False}\n"
        "    _lcs = self._lcs\n"
        "    _lcs[\"frame\"] += 1\n"
        "    _lcs_in_lc = CC.latActive and model_v2.meta.laneChangeState in (LaneChangeState.laneChangeStarting,\n"
        "                                                                    LaneChangeState.laneChangeFinishing)\n"
        "    if not _lcs_in_lc and not _lcs[\"active\"] and _lcs[\"frame\"] % 500 == 1:  # re-read only between maneuvers\n"
        "      _lcs_on = True  # absent file = ON (default)\n"
        "      try:\n"
        "        with open(\"" + LC_SMOOTH_FILE + "\") as _f:\n"
        "          _lcs_on = _f.read().strip() != \"off\"\n"
        "      except OSError:\n"
        "        pass\n"
        "      _lcs[\"level\"] = " + LC_SMOOTH_PARAMS + " if _lcs_on else None\n"
        "    if _lcs[\"level\"] is not None:\n"
        "      if _lcs_in_lc and not _lcs[\"prev_in_lc\"]:\n"
        "        _lcs[\"active\"], _lcs[\"elapsed\"] = True, 0.0  # latch at each maneuver start\n"
        "      if _lcs[\"active\"]:\n"
        "        _f0, _tt = _lcs[\"level\"]\n"
        "        _lcs[\"elapsed\"] = min(_lcs[\"elapsed\"] + DT_CTRL, _tt)\n"
        "        if _lcs[\"elapsed\"] >= _tt and not _lcs_in_lc:\n"
        "          _lcs[\"active\"] = False  # ramp complete and maneuver over\n"
        "        _factor = _f0 + (1.0 - _f0) * (_lcs[\"elapsed\"] / _tt)\n"
        "        if _lcs[\"active\"] and _factor < 1.0:\n"
        "          _rate = (MAX_LATERAL_JERK * _factor) / (max(CS.vEgo, 1.0) ** 2) * DT_CTRL\n"
        "          new_desired_curvature = min(max(new_desired_curvature, self.desired_curvature - _rate),\n"
        "                                      self.desired_curvature + _rate)\n"
        "    else:\n"
        "      _lcs[\"active\"] = False\n"
        "    _lcs[\"prev_in_lc\"] = _lcs_in_lc\n"
    )
    txt = txt.replace(clip_anchor, block + clip_anchor, 1)
    with open(CONTROLSD, "w") as f:
        f.write(txt)
    print(f"  [controlsd.py] lane-change jerk smoothing {LC_SMOOTH_VERSION} added (ON by default, {LC_SMOOTH_PARAMS})")


TUNE_TOGGLE_UI_MARKERS = ("LC-SMOOTH-UI v5", "DYNAMIC-TURN-IN-UI v2")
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
    """Strip tune toggles from developer settings (moved to toggles.py in v5/v2)."""
    if not os.path.exists(DEVUI):
        return
    with open(DEVUI) as f:
        txt = f.read()
    if not any(m in txt for m in TUNE_TOGGLE_UI_FAMILIES):
        return
    if not _restore_from_backup(DEVUI, "developer.py"):
        return


def _togglesui_load_for_upgrade():
    """Read toggles.py; restore the pristine backup if an outdated tune-toggle injection is present."""
    with open(TOGGLESUI) as f:
        txt = f.read()
    outdated = any(
        m in txt and not any(cm in txt for cm in TUNE_TOGGLE_UI_MARKERS if cm.startswith(m))
        for m in TUNE_TOGGLE_UI_FAMILIES
    )
    if outdated and not _restore_from_backup(TOGGLESUI, "toggles.py"):
        return None
    if outdated:
        with open(TOGGLESUI) as f:
            txt = f.read()
    return txt


def patch_tune_toggles_ui():
    """Add dynamic turn-in + lane-change smoothing as the first toggles in TogglesLayoutMici."""
    if not os.path.exists(TOGGLESUI):
        print(f"  WARNING: {TOGGLESUI} not found -- tune toggles UI NOT applied (not a mici device?)")
        return
    remove_tune_toggles_from_developer()
    txt = _togglesui_load_for_upgrade()
    if txt is None:
        return
    if all(m in txt for m in TUNE_TOGGLE_UI_MARKERS):
        print("  [toggles.py] tune toggles already present (no change)")
        return
    import_anchor = "from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle\n"
    import_with_toggle = "from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle, BigToggle\n"
    make_anchor = '    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"])\n'
    list_anchor = "    self._scroller.add_widgets([\n      self._personality_toggle,\n"
    if make_anchor not in txt or list_anchor not in txt:
        print("  [toggles.py] anchor not found -- tune toggles UI NOT applied (upstream refactor? see CLAUDE.md)")
        return
    backup(TOGGLESUI)
    if import_with_toggle not in txt and import_anchor in txt:
        txt = txt.replace(import_anchor, import_with_toggle, 1)
    elif "BigToggle" not in txt:
        print("  [toggles.py] BigToggle import anchor not found -- tune toggles UI NOT applied (upstream refactor? see CLAUDE.md)")
        return
    make = (
        f'    try: _dtiv = open("{DYNAMIC_TURN_IN_FILE}").read().strip()\n'
        f'    except Exception: _dtiv = "on"\n'
        f'    self._dynamic_turn_in_toggle = BigToggle("Dynamic Turn-in Rate", initial_state=_dtiv != "off",  # DYNAMIC-TURN-IN-UI v2\n'
        f'                                              toggle_callback=lambda on: open("{DYNAMIC_TURN_IN_FILE}", "w").write("on" if on else "off"))\n'
        f'    try: _lsv = open("{LC_SMOOTH_FILE}").read().strip()\n'
        f'    except Exception: _lsv = "on"\n'
        f'    self._lane_smooth_toggle = BigToggle("lane change smoothing", initial_state=_lsv != "off",  # LC-SMOOTH-UI v5\n'
        f'                                         toggle_callback=lambda on: open("{LC_SMOOTH_FILE}", "w").write("on" if on else "off"))\n'
    )
    txt = txt.replace(make_anchor, make + make_anchor, 1)
    txt = txt.replace(
        list_anchor,
        "    self._scroller.add_widgets([\n"
        "      self._dynamic_turn_in_toggle,\n"
        "      self._lane_smooth_toggle,\n"
        "      self._personality_toggle,\n",
        1,
    )
    with open(TOGGLESUI, "w") as f:
        f.write(txt)
    print("  [toggles.py] dynamic turn-in + lane-change smoothing toggles added (first in list)")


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


def patch_dynamic_turn_in_carcontroller():
    """Speed-interpolated STEER_DELTA_UP in carcontroller (see DYNAMIC_TURN_IN_* constants).
    Re-reads the toggle file and CS.vEgo every 50 frames. ON = interp [6,5,4,3] on the KP grid,
    highway clamp 2; OFF = flat 3. Idempotent via versioned marker; older DELTA-UP injections
    auto-upgrade by restoring the .orig-tune backup."""
    if not os.path.exists(CARCON):
        print(f"  WARNING: {CARCON} not found -- dynamic turn-in (carcontroller) NOT applied")
        return
    with open(CARCON) as f:
        txt = f.read()
    marker = f"DYNAMIC-TURN-IN {DYNAMIC_TURN_IN_VERSION}"
    if marker in txt:
        print(f"  [carcontroller.py] dynamic turn-in {DYNAMIC_TURN_IN_VERSION} already present (no change)")
        return
    if "DELTA-UP" in txt or "DYNAMIC-TURN-IN" in txt:
        if not os.path.exists(CARCON + BAK):
            print("  [carcontroller.py] old turn-in patch found but no backup to restore -- upgrade by hand (see CLAUDE.md)")
            return
        with open(CARCON + BAK) as f:
            txt = f.read()
        print(f"  [carcontroller.py] old turn-in patch found -- restored stock from backup, upgrading to {DYNAMIC_TURN_IN_VERSION}")
    upd_anchor = "    new_torque = int(round(actuators.torque * self.params.STEER_MAX))\n"
    if txt.count(upd_anchor) != 1:
        print("  [carcontroller.py] anchor not found -- dynamic turn-in NOT applied (upstream refactor? see CLAUDE.md)")
        return
    backup(CARCON)
    block = (
        "    if self.frame % 50 == 0:  # DYNAMIC-TURN-IN " + DYNAMIC_TURN_IN_VERSION + ": speed-interpolated STEER_DELTA_UP (niro-tune, removable)\n"
        "      _dti_on = True  # absent file = ON (default)\n"
        "      try:\n"
        "        with open(\"" + DYNAMIC_TURN_IN_FILE + "\") as _f:\n"
        "          _dti_on = _f.read().strip() != \"off\"\n"
        "      except OSError:\n"
        "        pass\n"
        "      if _dti_on:\n"
        "        if CS.vEgo >= 30.0:\n"
        "          self.params.STEER_DELTA_UP = " + str(DYNAMIC_TURN_IN_HIGHWAY) + "\n"
        "        else:\n"
        "          self.params.STEER_DELTA_UP = int(round(float(np.interp(CS.vEgo, " + DYNAMIC_TURN_IN_GRID + ", " + DYNAMIC_TURN_IN_RATES + "))))\n"
        "      else:\n"
        "        self.params.STEER_DELTA_UP = " + str(DYNAMIC_TURN_IN_OFF) + "\n"
    )
    txt = txt.replace(upd_anchor, block + upd_anchor, 1)
    with open(CARCON, "w") as f:
        f.write(txt)
    print(f"  [carcontroller.py] dynamic turn-in {DYNAMIC_TURN_IN_VERSION} added (ON by default, grid {DYNAMIC_TURN_IN_RATES} -> highway {DYNAMIC_TURN_IN_HIGHWAY})")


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
         (r"(\.max_rate_down\s*=\s*)\d+", rf"\g<1>{MAX_RATE_DOWN}"),   # ceiling for the unwind toggle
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

    # lane-change jerk smoothing + tune toggles in mici Toggles menu (ON by default)
    patch_lane_smooth_controlsd()

    # EXPERIMENTAL: speed-interpolated STEER_DELTA_UP "Dynamic Turn-in Rate" (ON by default)
    patch_dynamic_turn_in_carcontroller()
    patch_tune_toggles_ui()

    apply_personal_patches()

    # sanity: panda limits must equal (torque, rate-down) or ceil (rate-up) the openpilot side,
    # or the panda rejects steering and the car faults
    if (STEER_MAX, STEER_DELTA_DOWN) != (MAX_TORQUE, MAX_RATE_DOWN):
        sys.exit("ERROR: openpilot and panda torque/rate-down limits disagree -- panda would fault. Fix constants.")
    if MAX_RATE_UP < 6:
        sys.exit("ERROR: panda max_rate_up must cover the max dynamic turn-in rate (6) -- panda would fault. Fix constants.")
    if MAX_RT_DELTA < MAX_RATE_UP * 25 * 1.25:
        sys.exit("ERROR: max_rt_delta too small for the largest selectable rate over the 250ms RT window. Fix constants.")
    # sanity: openpilot must yield to the driver no later than the panda expects (panda ceiling = 250)
    if STEER_DRIVER_ALLOWANCE > 250:
        sys.exit("ERROR: STEER_DRIVER_ALLOWANCE above the panda's driver_torque_allowance (250) -- panda would block steering.")
    msg = ("OK: patched (torque 409, delta 3(dynamic turn-in)/4, driver allowance 100, seed, "
           "KP damping baked, LC smoothing [ON by default], dynamic turn-in [ON by default]).")
    print(msg)


if __name__ == "__main__":
    main()
