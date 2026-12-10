#!/usr/bin/env bash
# Apply the Niro EV torque tune to a sunnypilot device over ADB.
# Run from this repo's root with the comma device connected via USB.
#
#   ./apply.sh            # patch + rebuild panda + verify (does NOT reboot)
#   ./apply.sh --reboot   # also reboot and verify the panda reflash
#
# Safe to re-run: every step is idempotent.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OP=/data/openpilot
VENV=/usr/local/venv
PYPATH="$OP:$OP/opendbc_repo"
PERSONAL="$HERE/scripts/patch_personal.py"

say(){ printf '\n\033[1m== %s ==\033[0m\n' "$1"; }
dev(){ adb shell "$@"; }

say "0. device check"
adb get-state >/dev/null 2>&1 || { echo "No adb device. Plug in the comma and retry."; exit 1; }
dev "test -d $OP" || { echo "$OP not found on device."; exit 1; }
echo "device: $(adb get-serialno)"

say "1. push panda build glue (prebuilt images strip these)"
adb push "$HERE/panda-build-glue/SConstruct" "$OP/panda/SConstruct" >/dev/null
adb push "$HERE/panda-build-glue/SConscript" "$OP/panda/SConscript" >/dev/null
echo "pushed SConstruct + SConscript"

say "2. back up + patch source"
dev "cp -n $OP/panda/board/obj/panda_h7.bin.signed $OP/panda/board/obj/panda_h7.bin.signed.orig-tune 2>/dev/null || true"
adb push "$HERE/scripts/patch_opendbc.py" /tmp/patch_opendbc.py >/dev/null
if [ -f "$PERSONAL" ]; then
  adb push "$PERSONAL" /tmp/patch_personal.py >/dev/null
else
  dev "rm -f /tmp/patch_personal.py 2>/dev/null || true"
fi
dev "$VENV/bin/python3 /tmp/patch_opendbc.py $OP"
# params_pyx rebuild smoke test writes params as root; manager (comma) must read them or boot fails
dev "chown -R comma:comma /data/params && echo 'param ownership -> comma:comma'"
if [ -f "$PERSONAL" ]; then
  POST=$(python3 -c "import sys; sys.path.insert(0, '$HERE/scripts'); import patch_personal; print(patch_personal.post_apply_shell_commands())")
  [ -n "$POST" ] && dev "$POST"
fi

say "2b. static verification of patched python (BEFORE reboot -- a bad UI file = stuck comma logo)"
# Newer sunnypilot nests the Python package under openpilot/; older keeps selfdrive at root.
PKG="$OP"
dev "test -d $OP/openpilot/selfdrive" >/dev/null 2>&1 && PKG="$OP/openpilot"
PYFILES="$PKG/selfdrive/controls/controlsd.py \
  $PKG/selfdrive/controls/lib/latcontrol_torque.py \
  $OP/opendbc_repo/opendbc/car/hyundai/carcontroller.py"
# toggles.py is optional (may not exist / may have moved)
dev "test -f $PKG/selfdrive/ui/mici/layouts/settings/toggles.py" >/dev/null 2>&1 \
  && PYFILES="$PYFILES $PKG/selfdrive/ui/mici/layouts/settings/toggles.py"
if [ -f "$PERSONAL" ]; then
  PYFILES="$PYFILES $PKG/selfdrive/selfdrived/events.py $PKG/selfdrive/monitoring/policy.py"
fi
dev "$VENV/bin/python3 -m py_compile $PYFILES && echo 'py_compile OK'"

say "3. rebuild panda firmware from the device's own source"
dev "cd $OP/panda && PATH=$VENV/bin:\$PATH PYTHONPATH=$PYPATH $VENV/bin/scons -j4 board/obj/panda_h7.bin.signed" | tail -3
dev "chown comma:comma $OP/panda/board/obj/panda_h7.bin.signed && chmod 644 $OP/panda/board/obj/panda_h7.bin.signed"

say "4. verify"
"$HERE/verify.sh"
[ -f "$HERE/scripts/verify_personal.sh" ] && "$HERE/scripts/verify_personal.sh" || true

say "5. persistence guard (stop the overlay-update swap from clobbering this)"
if [ "$(dev 'test -d /data/safe_staging/finalized && echo yes || echo no' | tr -d '[:space:]')" = "yes" ]; then
  echo "!! /data/safe_staging/finalized exists -- a pending update COULD clobber this on reboot."
  echo "   (launch also skips the swap while /data/safe_staging/old_openpilot exists -- see CLAUDE.md)"
else
  echo "no pending finalized update (good)"
fi
dev "touch $OP/.git $OP/.git/HEAD 2>/dev/null || true"
echo "touched .git (marks tree as locally-modified so launch skips the swap)"

if [[ "${1:-}" == "--reboot" ]]; then
  say "6. reboot + verify reflash"
  adb reboot; echo "waiting for device..."; adb wait-for-device
  echo "device back; pandad will reflash the panda within ~1-2 min."
  echo "run ./verify.sh in a minute to confirm the running signature flipped."
else
  echo
  echo ">>> Done. Panda firmware rebuilt but NOT yet flashed."
  echo ">>> Reboot to flash:   adb reboot     then:   ./verify.sh"
fi
echo ">>> Fresh install? also restore torque params:   ./restore_settings.sh"
