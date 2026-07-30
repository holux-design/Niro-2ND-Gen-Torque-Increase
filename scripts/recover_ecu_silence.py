#!/usr/bin/env python3
"""
One-shot recovery: re-enable Hyundai ECUs that may have been left silenced by the
failed blinker-probe experiment (UDS 0x28 CommunicationControl ENABLE).

WHY: CANFD_ENABLE_BLINKERS called disable_ecu(0x7B1). After we removed that flag,
deinit no longer sent ENABLE to 0x7B1. A silenced SPAS ECU only shows up once the
panda relay engages (sunnypilot "ready") — stock pass-through looks fine until then.

USAGE (car ON / READY, comma USB connected):
  adb push scripts/recover_ecu_silence.py /tmp/recover_ecu_silence.py
  adb shell 'cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo \
    /usr/local/venv/bin/python3 /tmp/recover_ecu_silence.py'
  adb reboot
"""
import sys
import time

from opendbc.car.structs import CarParams
from opendbc.car.disable_ecu import EXT_DIAG_REQUEST, EXT_DIAG_RESPONSE, COM_CONT_RESPONSE
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery
from panda import Panda

# UDS CommunicationControl, suppress-pos-response | ENABLE_RX_ENABLE_TX, NORMAL
ENABLE_COM = b"\x28\x80\x01"
ENABLE_COM_PLAIN = b"\x28\x00\x01"

# (addr, bus, label) — ECAN is bus 1 on this Niro (LKA steer)
TARGETS = [
    (0x7B1, 1, "SPAS / blinker ECU (primary)"),
    (0x7B1, 0, "SPAS / blinker ECU bus0"),
    (0x730, 1, "ADAS ECU 0x730"),
    (0x7D0, 1, "radar/SCC 0x7D0"),
]


def main():
    p = Panda()
    print(f"panda {p.get_serial()} health={p.health()}")
    ign = bool(p.health().get("ignition_line") or p.health().get("ignition_can"))
    if not ign:
        print("WARNING: panda sees ignition OFF — ECU may not respond. Turn car to ON/READY.")
    p.set_safety_mode(CarParams.SafetyModel.allOutput)

    def can_send(msgs):
        for addr, dat, bus in msgs:
            p.can_send(addr, dat, bus)

    def can_recv(_wait=False):
        out = []
        for _ in range(20):
            for item in p.can_recv():
                # panda returns (addr, _, dat, bus) or similar
                if len(item) >= 4:
                    addr, dat, bus = item[0], item[2], item[3]
                    out.append((addr, dat, bus))
            if out:
                break
            time.sleep(0.01)
        return out

    any_ok = False
    for addr, bus, label in TARGETS:
        print(f"\n=== {label}  0x{addr:X} bus={bus} ===")
        for payload in (ENABLE_COM, ENABLE_COM_PLAIN):
            try:
                q = IsoTpParallelQuery(
                    can_send, can_recv, bus, [(addr, None)],
                    [EXT_DIAG_REQUEST], [EXT_DIAG_RESPONSE],
                )
                got = q.get_data(0.3)
                if not got:
                    print(f"  no diag response ({payload.hex()})")
                    continue
                print(f"  diag OK → sending ENABLE {payload.hex()}")
                q2 = IsoTpParallelQuery(
                    can_send, can_recv, bus, [(addr, None)],
                    [payload], [COM_CONT_RESPONSE],
                )
                q2.get_data(0.3)
                print("  ENABLE sent")
                any_ok = True
                break
            except Exception as e:
                print(f"  error: {type(e).__name__}: {e}")

    p.close()
    if any_ok:
        print("\nOK: at least one ENABLE landed. Reboot the comma, then cycle the car OFF→ON.")
        return 0
    print("\nFAILED: no ECU answered. Car must be ON/READY (not just accessory in some trims).")
    return 1


if __name__ == "__main__":
    sys.exit(main())
