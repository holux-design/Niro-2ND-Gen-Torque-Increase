> ## ⚠️ USE AT YOUR OWN RISK
>
> This patch raises steering torque limits and changes lateral control behavior **beyond stock sunnypilot settings**. It modifies source code on your device and **reflashing the panda firmware**. Comma, sunnypilot, and Kia/Hyundai do not support or endorse this.
>
> **You are solely responsible** for how you use this software, for staying attentive and in control of the vehicle, and for any consequences. Test carefully on safe roads before relying on it.

A re-appliable steering tune for **`KIA_NIRO_EV_2ND_GEN`** (Kia Niro EV 2nd gen, Hyundai CAN-FD) on **sunnypilot**. This is **not** a fork — sunnypilot is installed normally; this repo patches a small set of files back onto the device after installs or updates.

## Apply with Claude Code, Cursor, or other AI agents

**You do not need to run the shell commands yourself.** This repo is designed to be handed to an AI coding agent:

1. Clone or open this repository
2. Connect your Comma device via USB (ADB)
3. Ask the agent, for example:

> *"Read this repo and [`CLAUDE.md`](CLAUDE.md), then apply the Niro EV torque tune to my connected sunnypilot device."*

The agent should run `./apply.sh --reboot`, `./restore_settings.sh`, and `./verify.sh` for you. [`CLAUDE.md`](CLAUDE.md) is the full runbook — every file changed, every gotcha, and troubleshooting steps — written so Claude Code, Cursor, Codex, or similar tools can re-apply the tune after a fresh install or sunnypilot update without you maintaining a fork.

Works best with an agent that can run terminal commands and talk to your device over ADB.

---

## Vehicle compatibility

**This tune is specifically for `KIA_NIRO_EV_2ND_GEN`.**

Typical match: **Kia Niro EV 2023+** with Highway Driving Assist II, fingerprinted and working on stock sunnypilot. Other Hyundai/Kia CAN-FD platforms share similar code paths but **have not been tested** — do not assume this patch is safe or correct for them.

---

## Prerequisites

| Requirement | Details |
|---|---|
| **Device** | Comma **3X / Comma 4** (codename `mici`) |
| **Software** | [sunnypilot](https://github.com/sunnypilot/sunnypilot) installed at `/data/openpilot` |
| **Car** | **`KIA_NIRO_EV_2ND_GEN`** — must fingerprint and drive on stock sunnypilot first |
| **Host** | macOS or Linux with **ADB** (`adb devices` shows the comma over USB) |

**Not supported:** Comma 2/3 (non-mici UI), stock openpilot without sunnypilot, non-CAN-FD Hyundais, ICE Niro.

---

## Quick start

**Option A — AI agent (recommended):** clone this repo, plug in the comma, and ask your agent to follow [`CLAUDE.md`](CLAUDE.md) and apply the tune.

**Option B — manual:** connect the comma via USB, then from this repo:

```bash
./apply.sh --reboot       # patch source, rebuild panda, reboot to flash
./restore_settings.sh     # torque params + disable updates (see below)
./verify.sh               # confirm tune is live (~1 min after reboot)
```

To undo:

```bash
./revert.sh               # restore stock files from *.orig-tune backups
adb reboot
./verify.sh               # should show STEER_MAX=270
```

---

## Settings restored by `./restore_settings.sh`

The repo ships a **minimal** `settings/params-backup.json` (safe to commit). It sets:

| Param | Value | Why |
|---|---|---|
| `EnforceTorqueControl` | ON | Torque controller **v1** (required for KP damping) |
| `TorqueControlTune` | 1.0 | Selects v1.0 specifically |
| `TorqueParamsOverrideEnabled` | ON | Enables manual latAccel / friction override |
| `TorqueParamsOverrideLatAccelFactor` | **4.2** | Live steering gain at 409 torque scale |
| `TorqueParamsOverrideFriction` | **0.09** | Live friction at 409 torque scale |
| `CustomTorqueParams` | ON | Enables custom torque param UI |
| `LiveTorqueParamsToggle` | OFF | Self-tune off; manual values drive behavior |
| `AutoLaneChangeTimer` | **Nudgeless** (`1`) | Auto lane change without steering nudge |
| `AutoLaneChangeBsmDelay` | ON | Delay ALC when BSM sees a vehicle |
| `LaneChangeBehavior` | **Smoothest** (`2`) | 0.12→1.0 over 8s S-ease LC jerk cap |
| `LaneTurnDesire` | ON | Use lane turn desires |
| `IsMetric` | ON | Metric units |
| `ModelManager_ActiveBundle` | **Rebellious Hope Model** | Active driving model (force-restored; not BACKUP upstream) |
| **`DisableUpdates`** | **ON** | **Stops sunnypilot auto-updates that would overwrite this patch** |

> **Important:** sunnypilot's overlay-update system can replace `/data/openpilot` on reboot and wipe these patches. **`DisableUpdates=1` is set intentionally** while running this tune. Re-enable updates only after reverting.

If you maintain a personal full snapshot, `./snapshot.sh` saves to `settings/params-backup.local.json` (gitignored). `./restore_settings.sh` prefers that file when present.

The self-tune **seed** in `override.toml` is also set to **latAccel 4.0 / friction 0.09** by the patcher — used only if self-tune is re-enabled later.

---

## All changes and their effects

### Core steering limits (requires panda reflash)

| Change | Stock → Tune | Effect |
|---|---|---|
| **`STEER_MAX`** | 270 → **409** | ~50% higher max steering torque. Stronger turn-in and curve holding; may saturate in very tight turns. |
| **`STEER_DELTA_UP`** | 2 → **3** | Highway / off baseline ramp into steering. |
| **`STEER_DELTA_DOWN`** | 3 → **4** | Highway / off baseline ramp out of steering on turn exit. |
| **Panda rate ceiling** | matched peak | `max_torque 409`, `max_rate_up 10`, `max_rate_down 8`, `max_rt_delta 375`. Ceiling for experimental low-speed delta; openpilot must stay ≤ these every frame. |

### Low-speed agility (SunnyLink torque settings)

| Change | Effect |
|---|---|
| **`LowSpeedAgility`** (default ON) | ON: `<17 m/s` → **10/8**, else **3/4**. OFF: always **3/4**. |

### Driver takeover feel (openpilot only — no panda reflash)

| Change | Stock → Tune | Effect |
|---|---|---|
| **`STEER_DRIVER_ALLOWANCE` / `STEER_THRESHOLD`** | 250 → **100** | openpilot yields to a light pull on the wheel sooner. Reduces EPS override fights and the cluster flash *"Check forward/side safety system"* when holding the wheel against openpilot. |

### Mid-speed KP damping (always on)

| Change | Effect |
|---|---|
| **`latcontrol_torque.py`** KP tail | At 36–130 km/h, proportional gain reduced (**2.0 → 1.4 → 1.1 → 0.7 → 0.5**). Cuts city stick-slip and Autobahn weave. Requires torque controller **v1.0**. |

### Highway friction deadzone (≥30 m/s only)

| Change | Effect |
|---|---|
| **`latcontrol_torque.py`** `HWY-FRICTION-DZ` | Above **108 km/h**, **1.0°** equiv deadzone into `get_friction` — kills on-center F-hunt on straights. Below 30 m/s unchanged. |
| **`latcontrol_torque.py`** `HWY-FRICTION-NOJERK` | Above **108 km/h**, friction uses **error only** (no `JERK_GAIN*jerk`) so path jerk cannot reopen F through the deadzone. |
| **`latcontrol_torque.py`** `HWY-FRICTION-CONT` | Above **108 km/h**, the deadzone is subtracted from the friction error, so friction ramps up from zero past the deadzone instead of switching to full — targets a ~1.4 Hz wobble after highway lane changes. |

### Lane Change Behavior (SunnyLink + device)

| Change | Effect |
|---|---|
| **`LaneChangeBehavior`** | **Model-native** / **Smooth** (0.12→1 over 5s S-ease) / **Smoothest** (0.12→1 over 8s S-ease, default). Caps lateral jerk only during lane changes. |

### What this does **not** change

- Stock sunnypilot **driver monitoring** and **alert behavior** (unchanged by the public patcher)

---

## If something goes wrong — recover your comma

**You can always restore your device.** A bad patch or reboot does not permanently brick a Comma.

1. **Revert the tune** (keeps sunnypilot, restores stock steering code):
   ```bash
   ./revert.sh
   adb reboot
   ```

2. **Re-flash sunnypilot** for a clean install:
   - Go to **[flash.comma.ai](https://flash.comma.ai)**
   - Follow the instructions to flash your Comma 3X / Comma 4 over USB
   - This reinstalls sunnypilot from scratch and clears local modifications
   - To re-apply the tune afterward: `./apply.sh --reboot` → `./restore_settings.sh` → reboot

Re-flashing is straightforward and is the reliable fallback if patched Python won't compile or the UI won't start.

---

## Repository layout

| Path | Purpose |
|---|---|
| `apply.sh` | Patch → py_compile → panda rebuild → verify → persistence guard |
| `verify.sh` | Read-only live-state check |
| `revert.sh` | Restore stock from `*.orig-tune` backups |
| `restore_settings.sh` | Restore curated torque params (+ `DisableUpdates`) |
| `snapshot.sh` | Save personal full param snapshot locally (gitignored) |
| `scripts/patch_opendbc.py` | Idempotent public patcher |
| `settings/params-backup.json` | Minimal public params (torque + disable updates) |
| `panda-build-glue/` | On-device panda build files stripped from prebuilt images |
| `CLAUDE.md` | Full runbook for humans and AI agents |
| `LICENSE` | MIT + disclaimer |

---

## Customizing the tune

Edit constants at the top of `scripts/patch_opendbc.py`, then `./apply.sh --reboot`.

Keep: `STEER_MAX` == `MAX_TORQUE`, panda `MAX_RATE_*` ≥ experimental peak (`LS_DELTA_PEAK_*`), `STEER_DRIVER_ALLOWANCE` ≤ 250.

Changing panda-side values changes the firmware signature and triggers a reflash on reboot.

---

## Important notes

- **Not automatic** — re-run `apply.sh` after sunnypilot updates or overlay swaps wipe the patch.
- **Updates disabled by default** after `restore_settings.sh` — intentional; see above.
- **latAccel 4.0 / friction 0.09** were tuned on a 2023 Niro EV @ 409 scale — yours may differ slightly; adjust in sunnypilot torque settings if needed.
- **Driver monitoring remains enabled** — stay attentive; this tune does not disable safety nags.
- Verified on **Kia Niro EV 2023**, **`KIA_NIRO_EV_2ND_GEN`**, sunnypilot **mici**.

---

## Disclaimer

This software is provided **as-is** with **no warranty**. Modifying vehicle control software may affect safety, warranty, and insurance. **Use at your own risk.** See [LICENSE](LICENSE).
