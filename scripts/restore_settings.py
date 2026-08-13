#!/usr/bin/env python3
"""
Restore sunnypilot user settings from a snapshot JSON (run ON the device).

OVERWRITES each saved param, using sunnypilot's own type-aware write helper (so BOOL/INT/
etc. params are converted correctly, not force-written as raw bytes). Only restores keys
still flagged BACKUP in the installed version (mirrors sunnypilot's restore safety), plus a
small allowlist of known PERSISTENT curated keys (e.g. active driving model).

Usage:  python3 restore_settings.py [IN.json]   (default: /tmp/params-backup.json)
"""
import json, sys
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.sunnypilot.sunnylink.utils import save_param_from_base64_encoded_string

# Model selection is PERSISTENT but not BACKUP upstream; still ship it in the curated tune.
FORCE_KEYS = {
    "ModelManager_ActiveBundle",
}

in_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/params-backup.json"

p = Params()
backupable = {k.decode() for k in p.all_keys(ParamKeyFlag.BACKUP)}
known = {k.decode() for k in p.all_keys()}
with open(in_path) as f:
    data = json.load(f)

restored = skipped = failed = 0
for k, b64 in sorted(data.items()):
    if k not in backupable and k not in FORCE_KEYS:
        print(f"  skip {k} (not backupable in this version)")
        skipped += 1
        continue
    if k not in known:
        print(f"  skip {k} (unknown param key on this install)")
        skipped += 1
        continue
    try:
        save_param_from_base64_encoded_string(k, b64)
        restored += 1
    except Exception as e:
        print(f"  FAILED {k}: {e}")
        failed += 1
print(f"restored {restored} settings ({skipped} skipped, {failed} failed). Reboot for all to take effect.")
