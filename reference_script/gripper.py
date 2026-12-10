#!/usr/bin/env python3
"""Kiểm tra và điều khiển gripper Feetech ST3215 trên cùng bus serial.

  python3 gripper.py scan
  python3 gripper.py --both status       # ID 4 và 6, chỉ đọc
  python3 gripper.py --both monitor      # Ctrl+C để dừng theo dõi
  python3 gripper.py open                # mặc định ID 6
  python3 gripper.py --id 4 limits      # giới hạn đã lưu trong servo
  python3 gripper.py --id 6 goto 1200    # vị trí tuyệt đối
  python3 gripper.py --both torque off
  python3 gripper.py --both              # chế độ tương tác

Đo riêng hai đầu hành trình cho mỗi gripper. Lưu vào CALIBRATION hoặc
truyền --calibration ID:OPEN:CLOSE trước khi dùng open/close.
"""
import argparse
from pathlib import Path
import sys
import time

import serial

PORT, BAUD, SERVO_ID = "/dev/ttyACM0", 1_000_000, 6
GRIPPER_IDS = (4, 6)
OPEN_POS, CLOSE_POS = 1640, 690
CALIBRATION = {
    4: (1514, 889),
    SERVO_ID: (OPEN_POS, CLOSE_POS),
}
SPEED, ACC = 1500, 50
LOAD_LIMIT = 600
MOVE_TIMEOUT = 5.0

R_ID, R_MIN_POS, R_MODE = 5, 9, 33
R_TORQUE, R_ACC, R_GOAL, R_POS = 40, 41, 42, 56
PING, READ, WRITE = 1, 2, 3
HEADER = b"\xff\xff"
COMMANDS = "scan | status | monitor | limits | open | close | goto <pos> | torque on/off"


class STS:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.1, exclusive=True)

    def _tx(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        self.ser.reset_input_buffer()
        self.ser.write(HEADER + body + bytes([(~sum(body)) & 0xFF]))
        self.ser.flush()

    def _rx(self, sid, size):
        buf = bytearray()
        deadline = time.monotonic() + self.ser.timeout
        while True:
            start = buf.find(HEADER)
            if start < 0:
                del buf[:max(0, len(buf) - 1)]
            else:
                del buf[:start]
                if len(buf) >= 4:
                    if buf[2] != sid or buf[3] != size + 2:
                        del buf[0]
                        continue
                    if len(buf) >= size + 6:
                        packet = buf[:size + 6]
                        if (~sum(packet[2:-1])) & 0xFF == packet[-1]:
                            return packet[4], bytes(packet[5:-1])
                        del buf[0]
                        continue
            if time.monotonic() >= deadline:
                return None
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                return None
            buf.extend(data)

    def ping(self, sid):
        self._tx(sid, PING)
        return self._rx(sid, 0) is not None

    def read(self, sid, addr, n):
        self._tx(sid, READ, [addr, n])
        reply = self._rx(sid, n)
        if reply is None:
            raise IOError(f"Servo {sid}: không có phản hồi hợp lệ khi đọc thanh ghi {addr}")
        return reply[1]

    def write(self, sid, addr, data):
        payload = bytes(data)
        self._tx(sid, WRITE, bytes([addr]) + payload)
        reply = self._rx(sid, 0)
        if reply is None:
            # Status return level 0 omits write ACKs. Verify by reading back.
            if self.read(sid, addr, len(payload)) != payload:
                raise IOError(f"Servo {sid}: không xác nhận được lệnh ghi thanh ghi {addr}")
        elif reply[0]:
            raise IOError(f"Servo {sid}: lỗi khi ghi thanh ghi {addr} (0x{reply[0]:02x})")


def s16(v, signbit=15):
    return -(v & ~(1 << signbit)) if v & (1 << signbit) else v


def status(bus, sid):
    d = bus.read(sid, R_POS, 15)
    u16 = lambda offset: int.from_bytes(d[offset:offset + 2], "little")
    return {
        "position": u16(0),
        "speed": s16(u16(2)),
        "load_%": s16(u16(4), 10) / 10,
        "voltage_V": d[6] / 10,
        "temp_C": d[7],
        "error": d[9],
        "moving": bool(d[10]),
        "current_mA": round(s16(u16(13)) * 6.5, 1),
        "torque": bool(bus.read(sid, R_TORQUE, 1)[0]),
    }


def print_status(st, sid=None):
    names = ("Áp", "Cảm biến", "Nhiệt", "Dòng", "?", "Quá tải", "Bit 6", "Bit 7")
    errs = [name for bit, name in enumerate(names) if st["error"] >> bit & 1]
    prefix = f"ID {sid} | " if sid is not None else ""
    print(f"{prefix}Vị trí {st['position']:4d} ({st['position'] * 360 / 4096:6.1f}°) | "
          f"tốc độ {st['speed']:5d} | tải {st['load_%']:6.1f}% | {st['voltage_V']:.1f}V | "
          f"{st['temp_C']}°C | {st['current_mA']}mA | torque {'ON' if st['torque'] else 'OFF'} | "
          f"{'đang chạy' if st['moving'] else 'đứng yên'} | lỗi: {', '.join(errs) or 'không'}")


def position_limits(bus, sid):
    data = bus.read(sid, R_MIN_POS, 4)
    return int.from_bytes(data[:2], "little"), int.from_bytes(data[2:], "little")


def hold(bus, sid, pos):
    bus.write(sid, R_GOAL, pos.to_bytes(2, "little"))


def move(bus, targets, wait=True, guard=False):
    pending = {}
    try:
        for sid, pos in targets.items():
            pending[sid] = pos
            # A goal write enables torque on ST3215 without reactivating an old goal first.
            bus.write(sid, R_ACC, bytes([ACC]) + pos.to_bytes(2, "little")
                      + b"\x00\x00" + SPEED.to_bytes(2, "little"))
        if not wait:
            return
        deadline = time.monotonic() + MOVE_TIMEOUT
        time.sleep(0.05)
        while pending and time.monotonic() < deadline:
            for sid, pos in list(pending.items()):
                st = status(bus, sid)
                if st["error"]:
                    raise IOError(f"Servo {sid}: lỗi phần cứng 0x{st['error']:02x}")
                if guard and abs(st["load_%"]) * 10 >= LOAD_LIMIT:
                    hold(bus, sid, st["position"])
                    print(f"ID {sid} | Đã kẹp vật (tải {st['load_%']}%), giữ tại {st['position']}")
                elif st["moving"] or abs(st["position"] - pos) >= 20:
                    continue
                del pending[sid]
                print_status(st, sid)
            if pending:
                time.sleep(0.05)
        if pending:
            raise IOError(f"Hết thời gian chờ servo {', '.join(map(str, pending))}")
    except (OSError, KeyboardInterrupt):
        for sid in pending:
            try:
                hold(bus, sid, int.from_bytes(bus.read(sid, R_POS, 2), "little"))
            except OSError as exc:
                print(f"ID {sid} | Không giữ được vị trí ({exc})", file=sys.stderr)
        raise


def goto(bus, sid, pos, wait=True, guard=False):
    """Single-servo API used by the keyboard controller."""
    pos = max(0, min(4095, int(pos)))
    move(bus, {sid: pos}, wait=wait, guard=guard)


def report(bus, ids, cmd, args):
    failed = False
    for sid in ids:
        try:
            if cmd == "limits":
                low, high = position_limits(bus, sid)
                print(f"ID {sid} | Giới hạn servo {low}..{high}")
                continue
            if cmd == "torque":
                bus.write(sid, R_TORQUE, [int(args[0] == "on")])
            print_status(status(bus, sid), sid)
        except OSError as exc:
            print(f"ID {sid} | Lỗi {exc}", file=sys.stderr)
            failed = True
    return int(failed)


def run(bus, ids, cmd, args, calibration=None):
    calibration = CALIBRATION if calibration is None else calibration
    if cmd == "goto":
        if len(args) != 1:
            raise ValueError("Dùng goto <vị trí 0..4095>")
        pos = int(args[0])
        if not 0 <= pos <= 4095:
            raise ValueError("Vị trí phải nằm trong 0..4095")
    elif cmd == "torque":
        if args not in (["on"], ["off"]):
            raise ValueError("Dùng torque on hoặc torque off")
    elif args:
        raise ValueError(f"Lệnh {cmd} không nhận thêm tham số")

    if cmd == "scan":
        found = [sid for sid in range(254) if bus.ping(sid)]
        print("Servo tìm thấy:", found or "không có")
    elif cmd == "monitor":
        while True:
            report(bus, ids, "status", [])
            time.sleep(0.2)
    elif cmd in ("status", "limits", "torque"):
        return report(bus, ids, cmd, args)
    elif cmd in ("open", "close", "goto"):
        targets = {}
        for sid in ids:
            if cmd == "goto":
                target = pos
            else:
                if sid not in calibration:
                    raise ValueError(f"Servo {sid}: cần --calibration {sid}:OPEN:CLOSE")
                target = calibration[sid][0 if cmd == "open" else 1]
            targets[sid] = target

        # Check every selected servo before sending the first motion command.
        for sid, target in targets.items():
            low, high = position_limits(bus, sid)
            if bus.read(sid, R_MODE, 1) != b"\x00" or low >= high:
                raise IOError(f"Servo {sid}: cần chế độ vị trí một vòng có giới hạn")
            if not low <= target <= high:
                raise ValueError(f"Servo {sid}: vị trí {target} ngoài giới hạn {low}..{high}")
            st = status(bus, sid)
            if st["error"]:
                raise IOError(f"Servo {sid}: lỗi phần cứng 0x{st['error']:02x}")
        move(bus, targets, guard=(cmd == "close"))
    elif cmd == "help":
        print(f"Lệnh {COMMANDS} | quit")
    else:
        raise ValueError(f"Lệnh không hợp lệ. Dùng {COMMANDS}")


def servo_id(value):
    sid = int(value)
    if not 0 <= sid <= 253:
        raise argparse.ArgumentTypeError("ID phải nằm trong 0..253")
    return sid


def calibration_arg(value):
    try:
        raw_id, raw_open, raw_close = value.split(":")
        sid = servo_id(raw_id)
        opened, closed = int(raw_open), int(raw_close)
        if opened == closed or not all(0 <= pos <= 4095 for pos in (opened, closed)):
            raise ValueError
    except (ValueError, argparse.ArgumentTypeError):
        raise argparse.ArgumentTypeError("Dùng ID:OPEN:CLOSE với hai vị trí khác nhau trong 0..4095") from None
    return sid, (opened, closed)


def default_port():
    adapters = sorted(Path("/dev/serial/by-id").glob("usb-1a86_*"))
    if len(adapters) == 1:
        return str(adapters[0])
    if len(adapters) > 1:
        raise ValueError("Có nhiều adapter USB serial. Chọn một adapter bằng --port.")
    return PORT


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?")
    ap.add_argument("args", nargs="*")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=BAUD)
    selection = ap.add_mutually_exclusive_group()
    selection.add_argument("--id", type=servo_id, action="append",
                           help="chọn một ID, có thể lặp lại")
    selection.add_argument("--both", action="store_true", help="chọn cả ID 4 và 6")
    ap.add_argument("--calibration", type=calibration_arg, action="append",
                    metavar="ID:OPEN:CLOSE", default=[])
    a = ap.parse_intermixed_args()
    ids = GRIPPER_IDS if a.both else tuple(a.id or (SERVO_ID,))
    if len(set(ids)) != len(ids):
        ap.error("Mỗi ID chỉ được chọn một lần")
    calibration = CALIBRATION.copy()
    calibration.update(a.calibration)
    if a.cmd == "help":
        print(f"Lệnh {COMMANDS}")
        return
    bus = STS(a.port or default_port(), a.baud)
    try:
        if a.cmd:
            return run(bus, ids, a.cmd, a.args, calibration)
        print(f"Chế độ tương tác, ID {', '.join(map(str, ids))}. Gõ 'help' để xem lệnh.")
        while True:
            try:
                line = input("gripper> ").split()
            except (EOFError, KeyboardInterrupt):
                break
            if not line:
                continue
            if line[0] in ("quit", "exit", "q"):
                break
            try:
                run(bus, ids, line[0], line[1:], calibration)
            except KeyboardInterrupt:
                print()
            except (OSError, ValueError) as exc:
                print(f"Lỗi: {exc}", file=sys.stderr)
    finally:
        bus.ser.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError) as exc:
        sys.exit(f"Lỗi: {exc}")
