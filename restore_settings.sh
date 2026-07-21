#!/usr/bin/env bash
# Restore sunnypilot params onto the device.
# Uses settings/params-backup.local.json if present (personal full snapshot, gitignored),
# otherwise the curated settings/params-backup.json shipped with this repo.
# OVERWRITES matching settings. Run after ./apply.sh on a fresh install.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
VENV=/usr/local/venv
LOCAL="$HERE/settings/params-backup.local.json"
SNAP="$HERE/settings/params-backup.json"
adb get-state >/dev/null 2>&1 || { echo "No adb device."; exit 1; }
if [ -f "$LOCAL" ]; then
  SNAP="$LOCAL"
  echo ">>> Using personal snapshot: $LOCAL"
fi
[ -f "$SNAP" ] || { echo "No params backup found at $SNAP"; exit 1; }
echo ">>> Overwriting current settings from $(basename "$SNAP") ($(grep -c ':' "$SNAP") entries)."
adb push "$SNAP" /tmp/params-backup.json >/dev/null
adb push "$HERE/scripts/restore_settings.py" /tmp/restore_settings.py >/dev/null
adb shell "PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo $VENV/bin/python3 /tmp/restore_settings.py /tmp/params-backup.json"
adb shell 'chown -R comma:comma /data/params && echo "  fixed param ownership -> comma:comma"'
echo ">>> Reboot the device for all settings to take effect:  adb reboot"
