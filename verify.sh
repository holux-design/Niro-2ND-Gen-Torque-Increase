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

echo -n "lateral damping (baked kp 2.0/1.4/1.1/0.7):  "
dev "grep -q 'KP-DAMP-BAKED' $PKG/selfdrive/controls/lib/latcontrol_torque.py && echo 'baked in latcontrol_torque.py' || echo 'NOT baked / outdated'"
echo -n "lane-change smoothing (baked 0.12/8.0s S-ease): "
dev "grep -q 'LC-SMOOTH-BAKED' $PKG/selfdrive/controls/controlsd.py && grep -q '(0.12, 8.0)' $PKG/selfdrive/controls/controlsd.py && grep -q 'S-ease' $PKG/selfdrive/controls/controlsd.py && echo 'baked in controlsd.py (S-ease)' || echo 'NOT baked / outdated'"
echo -n "dynamic turn-in:                               "
dev "grep -qE 'DYNAMIC-TURN-IN|DELTA-UP' $OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py && echo 'REMOVE: old patch still present' || echo 'removed (stock carcontroller)'"

echo -n "persistence: overlay swap pending?              "
dev "test -f $OP/.overlay_init && echo 'RISK: .overlay_init present' || echo 'safe (.overlay_init absent)'"
echo    "note: 'running' == 'expected' == the file signature means the tune is LIVE."
