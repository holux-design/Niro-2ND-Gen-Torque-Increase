# Runbook: re-apply the Niro EV torque tune to sunnypilot

**Audience: Claude (or any AI/human) re-applying this after a fresh sunnypilot install or update.**
This repo is NOT a fork. sunnypilot is installed normally; this re-applies a small custom tune on top.

**Platform: `KIA_NIRO_EV_2ND_GEN` only** (Kia Niro EV 2nd gen, Hyundai CAN-FD + EV flag).

## TL;DR
Device connected via USB, then from the repo root:
```bash
./apply.sh --reboot     # patch + rebuild panda + reboot
./restore_settings.sh   # torque params (4.0/0.09/v1) + DisableUpdates
./verify.sh             # confirm it's live (run ~1-2 min after reboot)
```
If `apply.sh` fails because sunnypilot refactored a file, apply the *intent* below by hand.

## What this does (the tune)
Raise steering to Star Pilot levels: **STEER_MAX 270→409**, **STEER_DELTA_UP/DOWN 2/3→3/4**, and Star Pilot driver takeover feel
(**STEER_DRIVER_ALLOWANCE / STEER_THRESHOLD 250→100**).

Steering is capped in **two layers**; panda is a **ceiling** (≥ peak openpilot request) or the panda
rejects steering and the car faults. A third seeds the self-tuner; lateral refinements are baked /
optionally toggled:

| What | File | Change |
|---|---|---|
| openpilot `CarControllerParams`, CAN-FD branch | `opendbc_repo/opendbc/car/hyundai/values.py` | `STEER_MAX=409`, `STEER_DELTA_UP=3`, `STEER_DELTA_DOWN=4`, `STEER_DRIVER_ALLOWANCE=100`, `STEER_THRESHOLD=100` |
| panda safety `HYUNDAI_CANFD_STEERING_LIMITS` | `opendbc_repo/opendbc/safety/modes/hyundai_canfd.h` | `max_torque=409`, `max_rate_up=10`, `max_rate_down=8`, `max_rt_delta=375` (ceiling for LS-DELTA peak) |
| low-speed STEER_DELTA agility | `carcontroller.py` + SunnyLink torque | Params **`LowSpeedAgility`** (default ON): `<17 m/s` → **10/8**, else **3/4**; OFF → always **3/4** (`LS-DELTA`) |
| baked mid-speed KP damping | `selfdrive/controls/lib/latcontrol_torque.py` | `INTERP_SPEEDS` tail +20/+36 m/s; `KP_INTERP` tail **[2.0, 1.4, 1.1, 0.7, 0.5]** @ [36,54,72,108,130] km/h (`KP-DAMP-BAKED`) |
| highway friction deadzone | `selfdrive/controls/lib/latcontrol_torque.py` | `≥30 m/s` only: **1.0°** equiv into `get_friction` (`HWY-FRICTION-DZ`); below 30 unchanged |
| highway friction no-jerk | `selfdrive/controls/lib/latcontrol_torque.py` | `≥30 m/s`: `get_friction(error)` only — omit `JERK_GAIN*jerk` (`HWY-FRICTION-NOJERK`) |
| highway friction continuous deadzone | `selfdrive/controls/lib/latcontrol_torque.py` | `≥30 m/s`: deadzone is **subtracted** from the friction error, so friction ramps from 0 past the deadzone (`HWY-FRICTION-CONT`) |
| raised lat-accel ceiling | `selfdrive/controls/controlsd.py` + SunnyLink torque + mici Toggles | Params **`RaisedLatAccel`** (default OFF): `MAX_LATERAL_ACCEL_NO_ROLL` **3.0 → 3.4 m/s²** before `clip_curvature` (`RAISED-LAT-ACCEL`) |
| baked lane-change jerk smoothing | `selfdrive/controls/controlsd.py` + SunnyLink | **Lane Change Behavior** param: Model-native / Smooth (0.12/5s) / Smoothest (0.12/8s) S-ease (`LC-SMOOTH`); default Smoothest |
| self-tune seed for `KIA_NIRO_EV_2ND_GEN` | `opendbc_repo/opendbc/car/torque_data/override.toml` | `[2.05, 2.5, 0.14]` → `[4.0, 2.5, 0.09]` |

Panda torque matches openpilot (409). Panda rates are a ceiling for the experimental peak (10/8), not
a flat match to the highway 3/4 baseline.

`scripts/patch_opendbc.py` makes all edits idempotently (targets the block/entry, not line numbers).

**Driver takeover / EPS override fault (`STEER_DRIVER_ALLOWANCE`/`STEER_THRESHOLD` 250→100):**
holding the wheel against openpilot at stock allowance can flash
"Sicherheitssystem vorne/seitlich prüfen" on the cluster. Mechanism: sustained driver torque opposing
an active steer request trips the EPS override check. Star Pilot's 100/100
(github.com/firestar5683/StarPilot) makes openpilot yield at a light pull. **openpilot-side only** —
panda's `driver_torque_allowance = 250` is a CEILING; never set openpilot allowance above 250.

**Why the seed:** self-tune is OFF (`LiveTorqueParamsToggle=False`; manual override 4.0/0.09 drives live
values). Seed **4.0 / 0.09** in `override.toml` only matters IF self-tune is re-enabled. Update
`SEED_*` in `patch_opendbc.py` if you re-tune and re-measure.

## Mid-speed KP damping (baked in)
Diagnosed from rlogs: ~2 Hz stick-slip limit cycle at city/mid speeds from high KP + slew lag.
Settled mid tail **[2.0, 1.4, 1.1, 0.7]** at **[10, 15, 20, 30] m/s = [36, 54, 72, 108] km/h**, plus
highway point **0.5 @ 36 m/s (130 km/h)** — baked into `INTERP_SPEEDS`/`KP_INTERP`
(`KP-DAMP-BAKED`). Requires torque controller **v1.0**
(`EnforceTorqueControl=1` + `TorqueControlTune=1.0` via `restore_settings.sh`).

## Highway friction on-center deadzone (baked, ≥30 m/s only)
Niro ships `steeringAngleDeadzoneDeg=0`, so stock `get_friction` has no on-center deadzone and
Autobahn straights F-hunt (~1 Hz). We enlarge `lateral_accel_deadzone` with a **1.0°** equivalent
**only when `vEgo ≥ 30 m/s`** (`HWY-FRICTION-DZ`). Below 30 m/s is untouched (do not set a global
`steeringAngleDeadzoneDeg` — that would soften city/mid too). Same gate: friction sees **error
only** (`HWY-FRICTION-NOJERK`) — stock `error + JERK_GAIN*jerk` let path jerk punch through the
small deadzone (route 40 residual weave). Bumped 0.40→1.0 after route `6c` bookmark: real VM
deadzone at 0.40° was only ~0.08 m/s² @132 km/h (~30% of errors still punched through).

**Continuous deadzone (`HWY-FRICTION-CONT`):** stock `apply_center_deadzone` zeroes the error
inside the deadzone but does not subtract it outside. At 1.0° the deadzone is ~0.18 m/s² @125 km/h,
next to `FRICTION_THRESHOLD` (0.2), so friction was 0 below 0.18 and the full ±0.378 m/s²
(±37/409 torque) above it. Three bookmarks on 15 Nov (routes `2ad`, `2ae`) showed that switch
sustaining a ~1.4 Hz wobble for 6–8 s after highway lane changes. Above 30 m/s the deadzone is now
subtracted from the friction error, so friction is 0 at 0.18 and reaches full at ~0.38. Not yet
confirmed on the road. `scripts/find_bookmarks.py` lists bookmark presses per route.

## Lane-change behavior (param + SunnyLink)
Caps desired-curvature **rate** during lane changes via Params `LaneChangeBehavior`:
- **0 Model-native** — stock path only
- **1 Smooth** — factor **0.12 → 1.0 over 5.0 s**, smoothstep S-ease
- **2 Smoothest** (default) — factor **0.12 → 1.0 over 8.0 s**, smoothstep S-ease

Shown in SunnyLink under **Steering → Lane Change** (and device `lane_change_settings.py`). Softens Z-shaped / front-loaded LC starts. Accel ceiling untouched.

## Raised lat accel (`RaisedLatAccel`)
Stock `clip_curvature` caps desired lateral accel at **3.0 m/s²** (+roll). Nov 13–16 logs showed
"Turn Exceeds Steering Limit" in right turns with ~10–15% torque headroom left (left turns already
hit 409). Toggle **ON** → ceiling **3.4 m/s²**; **OFF** (default) → stock 3.0. Exposed in SunnyLink
torque settings ("Raised Lat Accel") and the mici Toggles screen.

## Low-speed STEER_DELTA (`LowSpeedAgility`)
SunnyLink **Steering → Torque Settings → Increase low-speed agility** (default ON):
- **ON** + **&lt; 17 m/s**: **10/8**
- **OFF** or **≥ 17 m/s**: baseline **3/4**

Panda ceiling **10/8 / rt 375** required. Restored via `restore_settings.sh` (`LowSpeedAgility=True`).

## Settings persistence
`restore_settings.sh` writes the curated `settings/params-backup.json`:
torque v1 + manual override **4.2 / 0.09**, Nudgeless ALC + BSM delay, LaneChangeBehavior=Smoothest,
LaneTurnDesire, metric, Rebellious Hope Model, + **`DisableUpdates=1`**. Prefer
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
- panda source → `max_torque=409 max_rate_up=10 max_rate_down=8 max_rt_delta=375`
- firmware signature matches rebuilt panda (409/10/8/375); running == expected == file
- KP-DAMP-BAKED (…/0.5 @36), HWY-FRICTION-DZ + NOJERK + CONT, LC-SMOOTH (`LaneChangeBehavior`), `LowSpeedAgility` + LS-DELTA; LS-DELTA-UI / highway 2/3 / DYNAMIC-TURN-IN absent
- `.overlay_init` absent

## Troubleshooting
- **Anchor not found** → sunnypilot refactored; apply intent by hand from table above.
- **Tune gone after reboot** → overlay swap; check `old_openpilot`, re-run `apply.sh`, confirm `DisableUpdates`.
- **scons fails** → refresh `panda-build-glue/` from github.com/sunnypilot/panda.

## Facts to re-derive if unsure
Device: codename `mici` (Comma 3X/4). Root: `/data/openpilot`. Backups: `*.orig-tune` next to each patched file.
