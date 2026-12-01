#!/usr/bin/env python3
"""Read-only check for R1 in debug mode. Sends NO motor commands.

Usage:
    python3 test_debug_mode.py enp4s0      # real robot
    python3 test_debug_mode.py lo          # simulator
    python3 test_debug_mode.py eth10 --buttons   # guided test of every remote button
    python3 test_debug_mode.py eth10 --monitor   # watch while r1_ctrl is running

Checks:
  1. rt/lowstate arrives (robot connected, data rate)
  2. Nobody is publishing rt/lowcmd (factory controller is off)
  3. Joint angles, IMU and remote buttons/sticks look sane (live view, Ctrl+C to quit)
"""
import struct
import sys
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

NUM_JOINTS = 27  # joints used in config.yaml
BUTTONS = ["R1", "L1", "start", "select", "R2", "L2", "F1", "F2",
           "A", "B", "X", "Y", "up", "right", "down", "left"]

state = {"msg": None, "count": 0}
lowcmd = {"count": 0}


def on_state(msg):
    state["msg"] = msg
    state["count"] += 1


def on_cmd(msg):
    lowcmd["count"] += 1


def parse_remote(raw):
    data = bytes(raw)
    keys = struct.unpack_from("<H", data, 2)[0]
    lx, rx, ry, _l2, ly = struct.unpack_from("<5f", data, 4)
    pressed = [name for i, name in enumerate(BUTTONS) if keys >> i & 1]
    return pressed, lx, ly, rx, ry


def wait_released(timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        pressed, *_ = parse_remote(state["msg"].wireless_remote)
        if not pressed:
            return True
        time.sleep(0.02)
    return False


def button_test():
    """Ask for each button in turn and check that exactly that one is seen."""
    print("[4] Button test. Press each button when asked (10 s each, Ctrl+C to stop).")
    print("    Release all buttons first.")
    wait_released()
    results = {}
    for name in BUTTONS:
        print(f"    Press {name:7s} ... ", end="", flush=True)
        t0, seen = time.time(), None
        while time.time() - t0 < 10:
            pressed, *_ = parse_remote(state["msg"].wireless_remote)
            if pressed:
                seen = pressed
                break
            time.sleep(0.02)
        if seen is None:
            results[name] = "TIMEOUT"
            print("TIMEOUT (nothing pressed)")
        elif seen == [name]:
            results[name] = "OK"
            print("OK")
        else:
            results[name] = "WRONG: " + "+".join(seen)
            print(f"WRONG: saw {'+'.join(seen)}")
        if not wait_released():
            print("    Button still held, stopping.")
            break

    print("\n    Stick test: push LEFT stick fully UP and hold ...", end="", flush=True)
    t0 = time.time()
    ly = 0.0
    while time.time() - t0 < 10:
        _, lx, ly, rx, ry = parse_remote(state["msg"].wireless_remote)
        if ly > 0.8:
            break
        time.sleep(0.02)
    print(" OK" if ly > 0.8 else f" FAIL (ly={ly:.2f}, need > 0.8)")

    ok = sum(v == "OK" for v in results.values())
    print(f"\n    Buttons OK: {ok}/{len(BUTTONS)}")
    for name, r in results.items():
        if r != "OK":
            print(f"      {name}: {r}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) != 1:
        print(__doc__)
        sys.exit(1)
    ChannelFactoryInitialize(0, args[0])

    sub_state = ChannelSubscriber("rt/lowstate", LowState_)
    sub_state.Init(on_state, 10)
    sub_cmd = ChannelSubscriber("rt/lowcmd", LowCmd_)
    sub_cmd.Init(on_cmd, 10)

    # 1. lowstate
    print("[1] Waiting for rt/lowstate ...")
    t0 = time.time()
    while state["msg"] is None and time.time() - t0 < 5:
        time.sleep(0.05)
    if state["msg"] is None:
        print("    FAIL: no lowstate in 5 s. Check cable, IP, interface name.")
        sys.exit(1)
    n0 = state["count"]
    time.sleep(1.0)
    rate = state["count"] - n0
    print(f"    OK: connected, {rate} msg/s, mode_machine={state['msg'].mode_machine}")

    # 2. lowcmd must be silent
    print("[2] Listening on rt/lowcmd for 2 s ...")
    lowcmd["count"] = 0
    time.sleep(2.0)
    if lowcmd["count"] > 0 and "--monitor" in sys.argv:
        print(f"    INFO: {lowcmd['count']} lowcmd messages seen (expected: r1_ctrl is running). Continuing.")
    elif lowcmd["count"] > 0:
        print(f"    FAIL: {lowcmd['count']} lowcmd messages seen. Another controller is running")
        print("          (factory controller not off, or r1_ctrl still open). Do NOT run r1_ctrl.")
        sys.exit(1)
    else:
        print("    OK: no one is commanding the motors.")

    if "--buttons" in sys.argv:
        try:
            button_test()
        except KeyboardInterrupt:
            print("\nStopped.")
        return

    # 3. live view
    print("[3] Live view. Move joints by hand, tilt robot, press remote buttons. Ctrl+C to quit.\n")
    last_n, last_t, hz = state["count"], time.time(), 0.0
    try:
        while True:
            now = time.time()
            if now - last_t >= 1.0:
                hz = (state["count"] - last_n) / (now - last_t)
                last_n, last_t = state["count"], now
            m = state["msg"]
            q = [m.motor_state[i].q for i in range(NUM_JOINTS)]
            temp = max(max(m.motor_state[i].temperature) for i in range(NUM_JOINTS))
            rpy = m.imu_state.rpy
            pressed, lx, ly, rx, ry = parse_remote(m.wireless_remote)
            sys.stdout.write("\033[H\033[J")
            print(f"lowstate #{state['count']}   rate: {hz:.0f} Hz   lowcmd seen: {lowcmd['count']}")
            print(f"IMU roll/pitch/yaw (deg): {rpy[0]*57.3:6.1f} {rpy[1]*57.3:6.1f} {rpy[2]*57.3:6.1f}")
            print(f"Max motor temp: {temp} C")
            print("Joint q (rad):")
            for i in range(0, NUM_JOINTS, 6):
                print("  " + "  ".join(f"{i+j:2d}:{q[i+j]:6.2f}" for j in range(min(6, NUM_JOINTS - i))))
            print("Remote buttons ([X] = pressed):")
            for row in (BUTTONS[0:8], BUTTONS[8:16]):
                print("  " + "  ".join(f"{b}[{'X' if b in pressed else ' '}]" for b in row))
            raw = bytes(m.wireless_remote)
            print(f"Raw remote bytes 0-23: {raw[:24].hex(' ')}")
            if not any(raw):
                print("  (all zero: robot is not sending remote data)")
            print(f"Left stick  lx={lx:5.2f} ly={ly:5.2f}   (push up -> ly > 0 = walk forward)")
            print(f"Right stick rx={rx:5.2f} ry={ry:5.2f}")
            if lowcmd["count"] and "--monitor" not in sys.argv:
                print("\nWARNING: something started publishing lowcmd!")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nDone.")


if __name__ == "__main__":
    main()
