#!/usr/bin/env bash
# Save the device's CURRENT sunnypilot settings (BACKUP-flagged params) locally.
# Writes to settings/params-backup.local.json (gitignored — do NOT commit).
# The repo ships a minimal curated settings/params-backup.json for public restore.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
VENV=/usr/local/venv
OUT="$HERE/settings/params-backup.local.json"
adb get-state >/dev/null 2>&1 || { echo "No adb device."; exit 1; }
mkdir -p "$HERE/settings"
adb push "$HERE/scripts/snapshot_settings.py" /tmp/snapshot_settings.py >/dev/null
adb shell "PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo $VENV/bin/python3 /tmp/snapshot_settings.py /tmp/params-backup.json"
adb pull /tmp/params-backup.json "$OUT" >/dev/null
echo "saved -> $OUT  (gitignored; personal snapshot only)"
