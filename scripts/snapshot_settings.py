#!/usr/bin/env python3
"""
Snapshot sunnypilot user settings into a JSON file (run ON the device).

Captures exactly the params sunnypilot flags as BACKUP -- its own definition of user
settings (excludes tokens, calibration, dongle id, the learned-torque cache, etc.) --
using sunnypilot's own read helper so it round-trips identically to its cloud backup.
Values are base64-encoded so binary/typed params survive.

Usage:  python3 snapshot_settings.py [OUT.json]   (default: /tmp/params-backup.json)
"""
import base64, json, sys
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.sunnypilot.sunnylink.utils import get_param_as_byte

out_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/params-backup.json"

p = Params()
data = {}
for kb in p.all_keys(ParamKeyFlag.BACKUP):
    k = kb.decode()
    v = get_param_as_byte(k, params=p)
    if v is None:
        continue  # unset -> let it default on restore
    data[k] = base64.b64encode(v).decode()

with open(out_path, "w") as f:
    json.dump(data, f, indent=2, sort_keys=True)
print(f"snapshot: {len(data)} settings -> {out_path}")
