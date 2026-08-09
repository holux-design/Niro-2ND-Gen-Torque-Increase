#!/usr/bin/env bash
# Restore stock steering limits from the backups apply.sh made (*.orig-tune).
# Reboot afterwards so pandad reflashes the stock panda firmware.
set -euo pipefail
OP=/data/openpilot
dev(){ adb shell "$@"; }
adb get-state >/dev/null 2>&1 || { echo "No adb device."; exit 1; }

restore(){ dev "test -f '$1.orig-tune' && cp '$1.orig-tune' '$1' && echo 'restored $1' || echo 'no backup for $1 (skipped)'"; }
restore "$OP/opendbc_repo/opendbc/car/hyundai/values.py"
restore "$OP/opendbc_repo/opendbc/safety/modes/hyundai_canfd.h"
restore "$OP/opendbc_repo/opendbc/car/torque_data/override.toml"
restore "$OP/selfdrive/controls/controlsd.py"
restore "$OP/selfdrive/controls/lib/latcontrol_torque.py"
restore "$OP/selfdrive/ui/mici/layouts/settings/toggles.py"
restore "$OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py"
restore "$OP/selfdrive/selfdrived/events.py"
restore "$OP/selfdrive/monitoring/policy.py"
restore "$OP/selfdrive/ui/mici/layouts/settings/developer.py"
restore "$OP/panda/board/obj/panda_h7.bin.signed"
dev 'rm -f /data/dynamic_turn_in /data/lane_smooth /data/steer_unwind /data/fast_unwind /data/ls_steer_delta /data/kp_damp 2>/dev/null || true'
dev "chown comma:comma $OP/panda/board/obj/panda_h7.bin.signed 2>/dev/null || true"

echo
echo ">>> Stock files restored. Reboot to reflash the stock panda:  adb reboot"
echo ">>> Then ./verify.sh should show STEER_MAX=270 and the running signature back to stock."
