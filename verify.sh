#!/usr/bin/env bash
# Report the live torque state on the connected sunnypilot device. Read-only.
set -euo pipefail
OP=/data/openpilot
VENV=/usr/local/venv
PYPATH="$OP:$OP/opendbc_repo"
dev(){ adb shell "$@"; }
adb get-state >/dev/null 2>&1 || { echo "No adb device."; exit 1; }

echo -n "openpilot CarControllerParams (Niro EV CAN-FD): "
dev "cd $OP && PYTHONPATH=$PYPATH $VENV/bin/python3 -c \"
from opendbc.car.hyundai.values import CarControllerParams, HyundaiFlags
from opendbc.car.structs import CarParams
CP=CarParams(); CP.flags=int(HyundaiFlags.CANFD|HyundaiFlags.EV)
p=CarControllerParams(CP)
print(f'STEER_MAX={p.STEER_MAX} DELTA_UP={p.STEER_DELTA_UP} DELTA_DOWN={p.STEER_DELTA_DOWN} DRIVER_ALLOWANCE={p.STEER_DRIVER_ALLOWANCE} THRESHOLD={p.STEER_THRESHOLD}')\" 2>/dev/null"

echo -n "panda safety struct (source):                   "
dev "grep -A6 'HYUNDAI_CANFD_STEERING_LIMITS = {' $OP/opendbc_repo/opendbc/safety/modes/hyundai_canfd.h | grep -oE 'max_torque = [0-9]+|max_rate_up = [0-9]+|max_rate_down = [0-9]+|max_rt_delta = [0-9]+' | tr '\n' ' '"; echo

echo -n "panda firmware FILE signature (what pandad flashes): "
dev "cd $OP && PYTHONPATH=$PYPATH $VENV/bin/python3 -c \"from panda import Panda,FW_PATH,McuType; import os; print(Panda.get_signature_from_firmware(os.path.join(FW_PATH,McuType.H7.config.app_fn)).hex()[:16])\" 2>/dev/null"

echo -n "panda RUNNING firmware (live, from swaglog):     "
dev "grep -hs 'connected, version' /data/log/swaglog.* 2>/dev/null | grep -o 'signature [0-9a-f]*, expected [0-9a-f]*' | tail -1" || echo "(no line yet)"

# Newer sunnypilot nests the Python package under openpilot/; older keeps selfdrive at root.
PKG="$OP"
if [ "$(dev "test -d $OP/openpilot/selfdrive && echo yes || echo no" | tr -d '[:space:]')" = "yes" ]; then
  PKG="$OP/openpilot"
fi

echo -n "lateral damping (baked kp …/0.7/0.5 @130):  "
dev "grep -q 'KP-DAMP-BAKED' $PKG/selfdrive/controls/lib/latcontrol_torque.py && grep -q ', 36]' $PKG/selfdrive/controls/lib/latcontrol_torque.py && grep -q '0.5]' $PKG/selfdrive/controls/lib/latcontrol_torque.py && echo 'baked in latcontrol_torque.py (incl. 36 m/s→0.5)' || echo 'NOT baked / outdated'"
echo -n "highway friction deadzone (>=30 m/s):         "
dev "grep -q 'HWY-FRICTION-DZ' $PKG/selfdrive/controls/lib/latcontrol_torque.py && grep -q 'math.radians(1.0)' $PKG/selfdrive/controls/lib/latcontrol_torque.py && echo 'baked (1.0 deg equiv, get_friction only)' || echo 'NOT baked'"
echo -n "highway friction no-jerk (>=30 m/s):           "
dev "grep -q 'HWY-FRICTION-NOJERK' $PKG/selfdrive/controls/lib/latcontrol_torque.py && grep -q '_fric_err' $PKG/selfdrive/controls/lib/latcontrol_torque.py && echo 'baked (error-only into get_friction)' || echo 'NOT baked'"
echo -n "highway friction continuous dz (>=30 m/s):     "
dev "grep -q 'HWY-FRICTION-CONT' $PKG/selfdrive/controls/lib/latcontrol_torque.py && grep -q '_fric_dz = 0.0' $PKG/selfdrive/controls/lib/latcontrol_torque.py && echo 'baked (deadzone subtracted, friction ramps from 0)' || echo 'NOT baked'"
echo -n "lane-change behavior (param + UI):            "
dev "grep -q 'LC-SMOOTH' $PKG/selfdrive/controls/controlsd.py && grep -q 'LaneChangeBehavior' $PKG/selfdrive/controls/controlsd.py && grep -q 'Smoothest' $PKG/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/lane_change_settings.py && grep -q 'LaneChangeBehavior' $PKG/sunnypilot/sunnylink/settings_ui.json && echo 'controlsd+UI+SunnyLink (Model-native/Smooth/Smoothest)' || echo 'NOT complete / outdated'"
echo -n "LaneChangeBehavior param:                      "
dev "PYTHONPATH=$OP:$PKG /usr/local/venv/bin/python3 -c \"from openpilot.common.params import Params; p=Params(); print(p.get('LaneChangeBehavior'))\" 2>/dev/null || echo 'UNKNOWN (params_pyx rebuild failed?)'"
echo -n "low-speed STEER_DELTA (LowSpeedAgility):       "
dev "grep -q 'LowSpeedAgility' $OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py && grep -q 'STEER_DELTA_UP = 10' $OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py && echo 'param-gated (<17 10/8 when on)' || echo 'NOT patched / outdated'"
echo -n "low-speed agility SunnyLink/UI:                "
dev "grep -q 'LowSpeedAgility' $PKG/sunnypilot/sunnylink/settings_ui.json && grep -q 'Increase low-speed agility' $PKG/selfdrive/ui/sunnypilot/layouts/settings/steering_sub_layouts/torque_settings.py && echo 'torque settings + SunnyLink' || echo 'NOT complete'"
echo -n "LowSpeedAgility param:                         "
dev "PYTHONPATH=$OP:$PKG /usr/local/venv/bin/python3 -c \"from openpilot.common.params import Params; print(Params().get_bool('LowSpeedAgility'))\" 2>/dev/null || echo 'UNKNOWN'"
echo -n "raised lat accel (controlsd):                  "
dev "grep -q 'RAISED-LAT-ACCEL' $PKG/selfdrive/controls/controlsd.py && grep -q 'MAX_LATERAL_ACCEL_NO_ROLL = 3.4' $PKG/selfdrive/controls/controlsd.py && echo 'baked (RaisedLatAccel: 3.0 stock / 3.4 raised)' || echo 'NOT baked'"
echo -n "RaisedLatAccel param:                          "
dev "PYTHONPATH=$OP:$PKG /usr/local/venv/bin/python3 -c \"from openpilot.common.params import Params; print(Params().get_bool('RaisedLatAccel'))\" 2>/dev/null || echo 'UNKNOWN'"
echo -n "low-speed delta UI (must be gone):             "
dev "grep -qE 'LS-DELTA-UI|_ls_delta_toggle|ls_steer_delta' $PKG/selfdrive/ui/mici/layouts/settings/toggles.py && echo 'REMOVE: toggle still present' || echo 'removed (ok)'"
echo -n "low-speed delta mode file (must be gone):      "
dev "test -f /data/ls_steer_delta && echo 'REMOVE: /data/ls_steer_delta still present' || echo 'absent (ok)'"
echo -n "old dynamic turn-in (must be gone):            "
dev "grep -qE 'DYNAMIC-TURN-IN|DELTA-UP' $OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py && echo 'REMOVE: old patch still present' || echo 'removed (ok)'"

echo -n "persistence: overlay swap pending?              "
dev "test -f $OP/.overlay_init && echo 'RISK: .overlay_init present' || echo 'safe (.overlay_init absent)'"
echo    "note: 'running' == 'expected' == the file signature means the tune is LIVE."
echo    "note: LowSpeedAgility ON → <17 m/s 10/8; OFF/≥17 → 3/4; panda ceiling 10/8."
