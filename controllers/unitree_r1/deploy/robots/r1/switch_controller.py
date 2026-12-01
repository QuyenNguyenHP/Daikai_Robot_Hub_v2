#!/usr/bin/env python3
"""Space: Unitree ai <-> an owned r1_ctrl with remote Stand/policy control.

For a robot fully supported by a gantry, initially in Zero Torque/Damping.
Q/Ctrl+C stops the owned controller and attempts to return to ai.
No robot communication occurs on import or with --help.
"""

import argparse
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty


class Switcher:
    def __init__(self, msc, binary, timeout, passive_only=False):
        self.msc, self.binary, self.timeout = msc, binary, timeout
        self.process = None
        self.ready = threading.Event()
        self.passive_ack = threading.Event()
        self.fsm_state = "UNKNOWN"
        self.passive_only = passive_only
        self.return_pending = False
        self.lock = threading.Lock()
        self.last_cmd = self.last_state = 0.0

    def on_cmd(self, _):
        with self.lock:
            self.last_cmd = time.monotonic()

    def on_state(self, _):
        with self.lock:
            self.last_state = time.monotonic()

    def mode(self):
        code, result = self.msc.CheckMode()
        if code != 0 or not isinstance(result, dict) or "name" not in result:
            raise RuntimeError(f"CheckMode: code={code}, result={result}")
        return result["name"]

    def status(self):
        try:
            name = self.mode()
            alive = self.process is not None and self.process.poll() is None
            if alive and name == "" and self.ready.is_set():
                with self.lock:
                    state = self.fsm_state
                label = f"R1_CTRL / {state}"
            elif alive:
                label = f"CONFLICT/UNCONFIRMED: owned r1_ctrl + mode={name!r}"
            elif name == "ai":
                label = "FIRMWARE / ai (not a confirmation of Stand/Zero Torque)"
            elif name == "":
                label = "RELEASED / no owned r1_ctrl"
            else:
                label = f"OTHER FIRMWARE MODE / {name!r}"
            print(f"\n[STATE] {label}", flush=True)
        except Exception as exc:
            print(f"\n[STATE] UNKNOWN: {exc}", flush=True)

    def wait_mode(self, target):
        deadline = time.monotonic() + self.timeout
        last = "no result"
        while time.monotonic() < deadline:
            try:
                name = self.mode()
                if name == target:
                    return
                last = repr(name)
            except RuntimeError as exc:
                last = str(exc)
            time.sleep(0.2)
        raise RuntimeError(f"Mode {target!r} not confirmed: {last}")

    def quiet_channel(self):
        # Demand a continuous quiet interval, with fresh robot telemetry.
        start = time.monotonic()
        deadline = start + self.timeout
        while time.monotonic() < deadline:
            now = time.monotonic()
            with self.lock:
                cmd, state = self.last_cmd, self.last_state
            if now - state > 1.0:
                raise RuntimeError("No fresh lowstate; handover blocked.")
            if now - max(start, cmd) >= 1.0:
                return
            time.sleep(0.05)
        raise RuntimeError("rt/lowcmd is still active; handover blocked.")

    def read_output(self, process):
        for line in process.stdout:
            print("[r1_ctrl] " + line.rstrip(), flush=True)
            self.handle_output(line.strip())

    def handle_output(self, line):
        if line == "R1_CONTROLLER_READY":
            self.ready.set()
        elif line.startswith("R1_FSM_STATE:"):
            state = line.split(":", 1)[1]
            with self.lock:
                self.fsm_state = state
            print(f"\n[STATE] R1_CTRL / {state}", flush=True)
        elif line == "R1_HANDOVER_PASSIVE_READY":
            with self.lock:
                self.fsm_state = "Passive"
            self.passive_ack.set()

    def prepare_passive(self, process):
        self.passive_ack.clear()
        try:
            process.stdin.write("HANDOVER_PASSIVE\n")
            process.stdin.flush()
        except (BrokenPipeError, OSError, ValueError) as exc:
            raise RuntimeError("Cannot request Passive; controller NOT stopped.") from exc
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Controller exited before Passive acknowledgment.")
            if self.passive_ack.wait(timeout=0.05):
                # Ack follows a Passive publish; the FSM is now latched Passive.
                with self.lock:
                    state_time = self.last_state
                if time.monotonic() - state_time > 1.0:
                    raise RuntimeError("No fresh lowstate; firmware return blocked.")
                return
        raise RuntimeError("Passive not acknowledged; controller NOT stopped.")

    def stop_owned(self):
        process = self.process
        if process is None:
            return
        if process.poll() is None:
            self.prepare_passive(process)
            # Terminate only after a published, latched Passive acknowledgment.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                raise RuntimeError("r1_ctrl did not stop; will NOT select firmware.")
        self.process = None
        self.ready.clear()
        self.passive_ack.clear()
        with self.lock:
            self.fsm_state = "UNKNOWN"

    def firmware(self):
        print("\n[SWITCH] Returning to firmware...", flush=True)
        self.return_pending = True
        self.stop_owned()
        name = self.mode()
        if name not in ("", "ai"):
            raise RuntimeError(f"Unexpected mode {name!r}; no selection sent.")
        if name != "ai":
            self.quiet_channel()
            code, _ = self.msc.SelectMode("ai")
            print(f"[RPC] SelectMode('ai'): {code}", flush=True)
            if code not in (0, 3104):
                raise RuntimeError(f"SelectMode failed: {code}")
            # 3104 is ambiguous: verify state without resending selection.
            self.wait_mode("ai")
        self.return_pending = False

    def takeover(self, interface):
        name = self.mode()
        if name not in ("ai", ""):
            raise RuntimeError(f"Unexpected mode {name!r}; takeover blocked.")
        print("\n[SWITCH] Taking over into Passive...", flush=True)
        if name == "ai":
            code, _ = self.msc.ReleaseMode()
            print(f"[RPC] ReleaseMode: {code}", flush=True)
            if code not in (0, 3104):
                raise RuntimeError(f"ReleaseMode failed: {code}")
        self.wait_mode("")
        self.quiet_channel()
        self.ready.clear()
        self.passive_ack.clear()
        with self.lock:
            self.fsm_state = "UNKNOWN"
        command = [str(self.binary), "--network", interface, "--log", "--handover-stdin"]
        if self.passive_only:
            command.append("--passive-only")
        self.process = subprocess.Popen(
            command,
            cwd=self.binary.parent.parent,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        process = self.process
        threading.Thread(target=self.read_output, args=(process,), daemon=True).start()
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f"r1_ctrl exited: {process.returncode}")
            if self.ready.is_set():
                with self.lock:
                    cmd, state = self.last_cmd, self.last_state
                now = time.monotonic()
                if now - state < 1.0 and cmd > 0 and now - cmd < 0.5:
                    if self.mode() != "":
                        raise RuntimeError("Firmware mode changed during takeover.")
                    return
            time.sleep(0.05)
        raise RuntimeError("r1_ctrl readiness/lowcmd not confirmed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--network", required=True, help="Robot interface, e.g. enp4s0")
    parser.add_argument("--binary", type=Path,
                        default=Path(__file__).resolve().parent / "build/r1_ctrl")
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--passive-only", action="store_true",
                        help="Optional: disable remote Stand/policy transitions")
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    if not sys.stdin.isatty():
        parser.error("Run in an interactive terminal")
    binary = args.binary.resolve()
    # --help exits before robot initialization; reject an old binary.
    check = subprocess.run([str(binary), "--help"], capture_output=True, text=True,
                           timeout=5.0, check=True)
    if "--handover-stdin" not in check.stdout:
        parser.error("Rebuild r1_ctrl: --handover-stdin is missing")

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

    ChannelFactoryInitialize(0, args.network)
    msc = MotionSwitcherClient()
    msc.SetTimeout(3.0)
    msc.Init()
    switcher = Switcher(msc, binary, args.timeout, args.passive_only)
    state_sub = ChannelSubscriber("rt/lowstate", LowState_)
    cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    state_sub.Init(switcher.on_state, 10)
    cmd_sub.Init(switcher.on_cmd, 10)
    time.sleep(1.0)
    print("Robot must be fully supported; firmware must be in Zero Torque/Damping.")
    print("Space: switch | s: read status | q/Ctrl+C: return to ai and quit")
    print("Do not start another controller. Support robot before every handover.")
    if args.passive_only:
        print("Passive ONLY: remote Stand/policy transitions disabled.")
    else:
        print("Remote enabled: L2+Up Stand; RT+A Velocity; RB+A OneLeg; L2+B Passive.")
        print("Space return first requests and confirms Passive, then selects firmware.")
    switcher.status()

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            try:
                readable = select.select([fd], [], [], 0.2)[0]
            except KeyboardInterrupt:
                readable = True
                key = b"q"
            else:
                key = os.read(fd, 1) if readable else None
            if not readable:
                if switcher.process is not None and switcher.process.poll() is not None:
                    print("\n[ERROR] Owned r1_ctrl exited unexpectedly.", flush=True)
                    switcher.status()
                    break
                continue
            if key in (b"q", b"Q", b"\x04"):
                try:
                    if switcher.process is not None or switcher.return_pending:
                        switcher.firmware()
                except Exception as exc:
                    print(f"\n[ERROR] {exc}; staying open for retry.", flush=True)
                    switcher.status()
                    continue
                break
            if key in (b"s", b"S"):
                switcher.status()
            elif key == b" ":
                try:
                    if switcher.process is not None or switcher.return_pending:
                        switcher.firmware()
                    else:
                        switcher.takeover(args.network)
                except Exception as exc:
                    print(f"\n[ERROR] {exc}", flush=True)
                    # Leave an owned controller alive if Passive cannot be
                    # confirmed. Another Space/Q can retry after inspection.
                finally:
                    # Discard repeated Space presses queued during a transition.
                    termios.tcflush(fd, termios.TCIFLUSH)
                    switcher.status()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        try:
            # Only stop/select for a process this script actually owns.
            if switcher.process is not None or switcher.return_pending:
                switcher.firmware()
        except Exception as exc:
            print(f"[EXIT ERROR] {exc}; keep robot supported, inspect status.")
        switcher.status()


if __name__ == "__main__":
    main()
