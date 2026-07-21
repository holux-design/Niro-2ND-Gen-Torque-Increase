# Runbook: re-apply the Niro EV torque tune to sunnypilot

**Audience: Claude (or any AI/human) re-applying this after a fresh sunnypilot install or update.**
This repo is NOT a fork. sunnypilot is installed normally; this re-applies a small custom tune on top.

**Platform: `KIA_NIRO_EV_2ND_GEN` only** (Kia Niro EV 2nd gen, Hyundai CAN-FD + EV flag).

## TL;DR
Device connected via USB, then from the repo root:
```bash
./apply.sh --reboot     # patch + rebuild panda + reboot
./restore_settings.sh   # torque params (3.1/0.1/v1) + DisableUpdates
./verify.sh             # confirm it's live (run ~1-2 min after reboot)
```
If `apply.sh` fails because sunnypilot refactored a file, apply the *intent* below by hand.

## What this does (the tune)
Raise steering to Star Pilot levels: **STEER_MAX 270→409**, **STEER_DELTA_UP/DOWN 2/3→3/4** (base;
dynamic turn-in overrides rate_up live), and Star Pilot driver takeover feel
(**STEER_DRIVER_ALLOWANCE / STEER_THRESHOLD 250→100**).

Steering is capped in **two layers that MUST match**, or the panda rejects steering and the car faults;
a third seeds the self-tuner; lateral refinements are baked/toggled separately:

| What | File | Change |
|---|---|---|
| openpilot `CarControllerParams`, CAN-FD branch | `opendbc_repo/opendbc/car/hyundai/values.py` | `STEER_MAX=409`, `STEER_DELTA_UP=3`, `STEER_DELTA_DOWN=4`, `STEER_DRIVER_ALLOWANCE=100`, `STEER_THRESHOLD=100` |
| panda safety `HYUNDAI_CANFD_STEERING_LIMITS` | `opendbc_repo/opendbc/safety/modes/hyundai_canfd.h` | `max_torque=409`, `max_rate_up=8` (CEILING for dynamic turn-in), `max_rate_down=4`, `max_rt_delta=280` |
| baked mid-speed KP damping | `selfdrive/controls/lib/latcontrol_torque.py` | `INTERP_SPEEDS` tail +20 m/s; `KP_INTERP` tail **[2.0, 1.4, 1.1, 0.7]** @ [36,54,72,108] km/h (`KP-DAMP-BAKED`) |
| live speed-interpolated `STEER_DELTA_UP` | `opendbc_repo/opendbc/car/hyundai/carcontroller.py` | re-read `/data/dynamic_turn_in` + `CS.vEgo` every 50 frames → ON: interp [6,5,4,3] on [10,15,20,30] m/s, clamp 2 ≥30 m/s; OFF: flat 3 |
| self-tune seed for `KIA_NIRO_EV_2ND_GEN` | `opendbc_repo/opendbc/car/torque_data/override.toml` | `[2.05, 2.5, 0.14]` → `[3.10, 2.5, 0.10]` |
| tune toggles (dynamic turn-in, LC smooth) | `selfdrive/ui/mici/layouts/settings/toggles.py` | first two items in Toggles menu |

Panda torque/rate-down stay exactly matched to openpilot (409 / 4); panda `max_rate_up=8` is a
CEILING so dynamic turn-in can vary openpilot's rate without reflashing.

`scripts/patch_opendbc.py` makes all edits idempotently (targets the block/entry, not line numbers).

**Driver takeover / EPS override fault (`STEER_DRIVER_ALLOWANCE`/`STEER_THRESHOLD` 250→100):**
holding the wheel against openpilot at stock allowance can flash
"Sicherheitssystem vorne/seitlich prüfen" on the cluster. Mechanism: sustained driver torque opposing
an active steer request trips the EPS override check. Star Pilot's 100/100
(github.com/firestar5683/StarPilot) makes openpilot yield at a light pull. **openpilot-side only** —
panda's `driver_torque_allowance = 250` is a CEILING; never set openpilot allowance above 250.

**Why the seed:** self-tune is OFF (`LiveTorqueParamsToggle=False`; manual override 3.1/0.1 drives live
values). Seed **3.10 / 0.10** in `override.toml` only matters IF self-tune is re-enabled. Update
`SEED_*` in `patch_opendbc.py` if you re-tune and re-measure.

## Mid-speed KP damping (baked in, no toggle)
Diagnosed from rlogs: ~2 Hz stick-slip limit cycle at city/mid speeds from high KP + slew lag.
Settled tail **[2.0, 1.4, 1.1, 0.7]** at **[10, 15, 20, 30] m/s = [36, 54, 72, 108] km/h** — baked
into `INTERP_SPEEDS`/`KP_INTERP` (`KP-DAMP-BAKED`). Requires torque controller **v1.0**
(`EnforceTorqueControl=1` + `TorqueControlTune=1.0` via `restore_settings.sh`).

## Lane-change jerk smoothing (toggle, ON by default)
Caps desired-curvature **rate** during lane changes: factor 0.30 → 1.0 over 6.0 s (`LC-SMOOTH v2`).
**ON by default:** `/data/lane_smooth` absent or `"on"`; only `"off"` disables.
UI: Settings → Toggles → *lane change smoothing* (`LC-SMOOTH-UI v5`).

## Dynamic Turn-in Rate (toggle, ON by default)
Speed-interpolated `STEER_DELTA_UP`: **[6,5,4,3]** on **[10,15,20,30] m/s**, clamp **2** at ≥30 m/s.
OFF = flat **3**. UI: Settings → Toggles → *Dynamic Turn-in Rate* (`DYNAMIC-TURN-IN-UI v2`, first in list).

## Settings persistence
`restore_settings.sh` writes the curated `settings/params-backup.json`:
torque v1 + manual override **3.1 / 0.1** + **`DisableUpdates=1`**. Prefer
`settings/params-backup.local.json` if present (from `./snapshot.sh`, gitignored personal snapshot).

Fresh-install order: `./apply.sh --reboot` → `./restore_settings.sh` → reboot.

## Why a panda rebuild is required
The `.h` change is C compiled into panda firmware. Rebuild `panda/board/obj/panda_h7.bin.signed`,
reboot → `pandad` auto-flashes when signature differs.

Prebuilt images strip `panda/SConstruct` + `SConscript` — push from `panda-build-glue/` and build on-device:
```bash
cd /data/openpilot/panda && PATH=/usr/local/venv/bin:$PATH \
  PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo \
  /usr/local/venv/bin/scons -j4 board/obj/panda_h7.bin.signed
```

## The persistence gotcha
On boot, sunnypilot may swap in `/data/safe_staging/finalized`, wiping patches. Guard:
- `apply.sh` touches `/data/openpilot/.git`
- **`DisableUpdates=1`** via `restore_settings.sh`
- Confirm no `.overlay_init` / no pending `finalized` before reboot

## Recovery if something goes wrong
1. `./revert.sh` + reboot (restore stock steering code)
2. Re-flash at **[flash.comma.ai](https://flash.comma.ai)** for a clean sunnypilot install, then re-apply

## What "done and verified" looks like (`./verify.sh`)
- `CarControllerParams` → `STEER_MAX=409 DELTA_UP=3 DELTA_DOWN=4 DRIVER_ALLOWANCE=100 THRESHOLD=100`
- panda source → `max_torque=409 max_rate_up=8 max_rate_down=4 max_rt_delta=280`
- firmware signature **`af06f44e3e83b969`** (409/8-ceiling/4/280); running == expected == file
- KP-DAMP-BAKED, LC-SMOOTH v2, DYNAMIC-TURN-IN v1, toggles UI v5/v2 present
- `.overlay_init` absent

## Troubleshooting
- **Anchor not found** → sunnypilot refactored; apply intent by hand from table above.
- **Tune gone after reboot** → overlay swap; check `old_openpilot`, re-run `apply.sh`, confirm `DisableUpdates`.
- **scons fails** → refresh `panda-build-glue/` from github.com/sunnypilot/panda.

## Facts to re-derive if unsure
Device: codename `mici` (Comma 3X/4). Root: `/data/openpilot`. Backups: `*.orig-tune` next to each patched file.
