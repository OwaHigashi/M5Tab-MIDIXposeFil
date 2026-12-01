"""Bench check of the USB foot-pedal switch layout (one pedal / two pedals).

Drives the Tab5 over USB serial with `PEDAL L1..R3 [LONG]` and
`PEDAL DUAL ON|OFF|AUTO` and checks every `OK PEDAL ...` reply against the
expected transpose value / red frame / SEQUENCE position. No pedal has to be
plugged in: DUAL OFF / ON force the one- / two-pedal layout.

Keeps ONE port session from start to verdict: closing and reopening the
Tab5 port resets it.

    python -X utf8 scripts/pedal_layout_check.py --port COM4

Note: R1 / R2 in two-pedal SEQUENCE edit the current step of the pattern in
RAM (+1 then -1, so it ends unchanged unless it sat at +12 / -12); nothing is
saved to SD.
"""
import argparse
import re
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="Tab5 USB-serial port, e.g. COM4")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.2)
    fails = 0

    def cmd(text, wait=1.5):
        ser.write((text + "\n").encode())
        end = time.time() + wait
        buf = b""
        while time.time() < end:
            chunk = ser.read(4096)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.decode("utf-8", "replace").rstrip("\r")
                if s.startswith("OK ") or s.startswith("ERR"):
                    return s
        return None

    def kv(line):
        return dict(re.findall(r"(\w+)=(\S+)", line or ""))

    def check(label, line, **want):
        nonlocal fails
        got = kv(line)
        bad = {k: (v, got.get(k)) for k, v in want.items() if str(v) != got.get(k)}
        if line is None or not line.startswith("OK") or bad:
            fails += 1
            print(f"FAIL {label}: {bad}  <- {line}")
        else:
            print(f"ok   {label}: " + " ".join(f"{k}={got.get(k)}" for k in want))

    st = None
    end = time.time() + 20.0  # the unit may be rebooting (splash, SD scan)
    while st is None and time.time() < end:
        st = cmd("STATUS", wait=2.0)
    if st is None:
        print("no STATUS reply — wrong port, or the device did not come up")
        return 2
    pedals = int(kv(st).get("hid_pedals", "0"))
    print(f"pedals mounted: {pedals}  L port={kv(st).get('hid_l_port')}  "
          f"R port={kv(st).get('hid_r_port')}  swap={kv(st).get('pedal_swap')}")

    # DIRECT ring is -5..+6 with the default range, so value 0 = item 5.
    print("\n== one pedal, DIRECT ==")
    cmd("PEDAL DUAL OFF")
    cmd("MODE DIRECT")
    cmd("SET TRANSPOSE 0")
    cmd("PEDAL EXIT")
    check("L1 = PREV", cmd("PEDAL L1"), transpose=-1, presel=0, dual=0)
    check("L2 = NEXT", cmd("PEDAL L2"), transpose=0, presel=0)
    check("L3 raises red on current", cmd("PEDAL L3"), transpose=0, presel=1, presel_idx=5)
    cmd("PEDAL L2")
    cmd("PEDAL L2")
    check("L2 x3 moves red only", cmd("PEDAL L2"), transpose=0, presel=1, presel_idx=8)
    check("L1 moves red back", cmd("PEDAL L1"), transpose=0, presel=1, presel_idx=7)
    check("L3 jumps, old green turns red", cmd("PEDAL L3"), transpose=2, presel=1, presel_idx=5)
    check("L3 jumps back (A/B)", cmd("PEDAL L3"), transpose=0, presel=1, presel_idx=7)
    check("L3 long = jump, then red off", cmd("PEDAL L3 LONG"), transpose=2, presel=0)
    r = cmd("PEDAL R1")
    if r is None or not r.startswith("ERR"):
        fails += 1
        print(f"FAIL R1 must be refused in the one-pedal layout <- {r}")
    else:
        print(f"ok   R1 refused: {r}")

    print("\n== one pedal, SEQUENCE ==")
    cmd("MODE SEQUENCE")
    s = int(kv(cmd("STATUS", wait=2.0))["seq_step"])  # 1-based
    check("L2 = next step", cmd("PEDAL L2"), mode="SEQUENCE", presel=0, seq_step=(s % 6) + 1)
    check("L3 raises red on that step", cmd("PEDAL L3"), presel=1, presel_idx=s % 6)
    check("L1 moves red only", cmd("PEDAL L1"), presel=1, presel_idx=(s - 1) % 6,
          seq_step=(s % 6) + 1)
    check("L3 jumps + swaps", cmd("PEDAL L3"), presel=1, presel_idx=s % 6,
          seq_step=((s - 1) % 6) + 1)
    cmd("PEDAL EXIT")

    print("\n== two pedals, DIRECT ==")
    cmd("PEDAL DUAL ON")
    cmd("MODE DIRECT")
    cmd("SET TRANSPOSE 0")
    cmd("PEDAL EXIT")
    check("R1 = NEXT", cmd("PEDAL R1"), transpose=1, presel=0, dual=1)
    check("L1 = PREV", cmd("PEDAL L1"), transpose=0, presel=0)
    check("R2 raises red one NEXT", cmd("PEDAL R2"), transpose=0, presel=1, presel_idx=6)
    check("R2 again", cmd("PEDAL R2"), transpose=0, presel=1, presel_idx=7)
    check("L2 red PREV", cmd("PEDAL L2"), transpose=0, presel=1, presel_idx=6)
    check("L1 transposes, red stays", cmd("PEDAL L1"), transpose=-1, presel=1, presel_idx=6)
    check("L3 jumps + swaps", cmd("PEDAL L3"), transpose=1, presel=1, presel_idx=4)
    check("L3 back", cmd("PEDAL L3"), transpose=-1, presel=1, presel_idx=6)
    check("L3 long = jump, then red off", cmd("PEDAL L3 LONG"), transpose=1, presel=0)
    check("L3 raises red when none", cmd("PEDAL L3"), transpose=1, presel=1, presel_idx=6)
    check("R3 -> KEY, red follows", cmd("PEDAL R3"), mode="KEY", presel=1)
    check("R3 -> INSTANT", cmd("PEDAL R3"), mode="INSTANT", presel=1)
    check("R3 -> SEQUENCE, red dropped", cmd("PEDAL R3"), mode="SEQUENCE", presel=0)

    print("\n== two pedals, SEQUENCE ==")
    st = kv(cmd("STATUS", wait=2.0))
    pat, step = int(st["seq_pattern"]), int(st["seq_step"])  # 1-based
    check("L2 = step right", cmd("PEDAL L2"), seq_step=(step % 6) + 1, seq_pattern=pat)
    check("L1 = step left", cmd("PEDAL L1"), seq_step=step, seq_pattern=pat)
    t0 = int(kv(cmd("STATUS", wait=2.0))["transpose"])
    up = min(t0 + 1, 12)
    check("R1 = value up", cmd("PEDAL R1"), transpose=up, seq_step=step)
    check("R2 = value down", cmd("PEDAL R2"), transpose=max(up - 1, -12), seq_step=step)
    prev_pat = 16 if pat == 1 else pat - 1
    check("L3 = pattern left", cmd("PEDAL L3"), seq_pattern=prev_pat, seq_step=1, mode="SEQUENCE")
    check("R3 tap = pattern right", cmd("PEDAL R3"), seq_pattern=pat, seq_step=1, mode="SEQUENCE")
    check("L2 never raises red here", cmd("PEDAL L2"), presel=0)
    check("R3 long = back to DIRECT, pattern kept", cmd("PEDAL R3 LONG"),
          mode="DIRECT", seq_pattern=pat)

    check("DUAL AUTO", cmd("PEDAL DUAL AUTO"))
    check("AUTO follows the pedals mounted", cmd("STATUS", wait=2.0),
          pedal_dual=1 if pedals >= 2 else 0)
    cmd("SET TRANSPOSE 0")

    print(f"\n{'ALL OK' if fails == 0 else f'{fails} FAILURE(S)'}")
    ser.close()
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
