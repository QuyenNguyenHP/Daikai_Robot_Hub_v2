#!/usr/bin/env python3
"""Kiểm tra trạng thái & điều khiển gripper dùng servo Feetech ST3215
qua Bus Servo Adapter (Waveshare/Seeed, chip CH343 -> /dev/ttyACM0).

Chỉ cần pyserial. Ví dụ:
  python3 gripper.py scan                 # tìm servo trên bus
  python3 gripper.py status               # đọc trạng thái
  python3 gripper.py monitor              # theo dõi liên tục (Ctrl+C dừng)
  python3 gripper.py open | close         # mở / đóng
  python3 gripper.py goto 2048            # tới vị trí 0..4095
  python3 gripper.py torque off           # nhả lực để chỉnh tay, rồi 'status' đọc vị trí
  python3 gripper.py                      # chế độ tương tác
Chỉnh OPEN_POS / CLOSE_POS bên dưới theo cơ khí gripper của bạn.
"""
import argparse, sys, time
import serial

# ---- Cấu hình ----
PORT, BAUD, SERVO_ID = "/dev/ttyACM0", 1_000_000, 6
OPEN_POS, CLOSE_POS = 1640, 690     # đo thực tế: mở hết 1669, đóng hết 683
SPEED, ACC = 1500, 50                # bước/s, gia tốc
LOAD_LIMIT = 600                     # ngưỡng tải (0..1000 = 0..100%) để dừng khi kẹp vật

# ---- Thanh ghi STS/ST3215 ----
R_ID, R_TORQUE, R_ACC, R_GOAL = 5, 40, 41, 42
R_POS, R_SPEED, R_LOAD, R_VOLT, R_TEMP, R_STATUS, R_MOVING, R_CURRENT = 56, 58, 60, 62, 63, 65, 66, 69
PING, READ, WRITE = 1, 2, 3


class STS:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)

    def _tx(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()

    def _rx(self):
        buf = self.ser.read(6)
        i = buf.find(b"\xff\xff")
        if i < 0:
            return None
        buf = buf[i:]
        while len(buf) < 4:
            more = self.ser.read(1)
            if not more:
                return None
            buf += more
        need = 4 + buf[3]
        if len(buf) < need:
            buf += self.ser.read(need - len(buf))
        if len(buf) < need:
            return None
        pkt = buf[:need]
        if (~sum(pkt[2:-1])) & 0xFF != pkt[-1]:
            return None
        return pkt[4], pkt[5:-1]   # (error byte, params)

    def ping(self, sid):
        self._tx(sid, PING)
        return self._rx() is not None

    def read(self, sid, addr, n):
        self._tx(sid, READ, [addr, n])
        r = self._rx()
        if r is None:
            raise IOError(f"Servo {sid} không phản hồi")
        return r[1]

    def write(self, sid, addr, data):
        self._tx(sid, WRITE, bytes([addr]) + bytes(data))
        self._rx()


def s16(v, signbit=15):
    return -(v & ~(1 << signbit)) if v & (1 << signbit) else v


def status(bus, sid):
    d = bus.read(sid, R_POS, 15)            # 56..70
    u16 = lambda o: d[o] | (d[o + 1] << 8)
    st = {
        "position": u16(0),
        "speed": s16(u16(2)),
        "load_%": s16(u16(4), 10) / 10,
        "voltage_V": d[6] / 10,
        "temp_C": d[7],
        "error": d[9],
        "moving": bool(d[10]),
        "current_mA": round(s16(u16(13)) * 6.5, 1),
    }
    st["torque"] = bool(bus.read(sid, R_TORQUE, 1)[0])
    return st


def print_status(st):
    errs = [n for b, n in enumerate(["Áp", "Cảm biến", "Nhiệt", "Dòng", "?", "Quá tải"]) if st["error"] >> b & 1]
    print(f"Vị trí {st['position']:4d} ({st['position']*360/4096:6.1f}°) | tốc độ {st['speed']:5d} | "
          f"tải {st['load_%']:6.1f}% | {st['voltage_V']:.1f}V | {st['temp_C']}°C | "
          f"{st['current_mA']}mA | torque {'ON' if st['torque'] else 'OFF'} | "
          f"{'đang chạy' if st['moving'] else 'đứng yên'} | lỗi: {', '.join(errs) or 'không'}")


def goto(bus, sid, pos, wait=True, guard=False):
    pos = max(0, min(4095, int(pos)))
    bus.write(sid, R_TORQUE, [1])
    bus.write(sid, R_ACC, [ACC, pos & 0xFF, pos >> 8, 0, 0, SPEED & 0xFF, SPEED >> 8])
    if not wait:
        return
    t0 = time.time()
    time.sleep(0.05)
    while time.time() - t0 < 5:
        st = status(bus, sid)
        if guard and abs(st["load_%"]) * 10 > LOAD_LIMIT:
            # Kẹp trúng vật: giữ tại vị trí hiện tại để tránh quá tải
            p = st["position"]
            bus.write(sid, R_GOAL, [p & 0xFF, p >> 8])
            print(f"Đã kẹp vật (tải {st['load_%']}%), giữ tại {p}")
            break
        if not st["moving"] and abs(st["position"] - pos) < 20:
            break
        time.sleep(0.05)
    print_status(status(bus, sid))


def run(bus, sid, cmd, args):
    if cmd == "scan":
        found = [i for i in range(0, 254) if bus.ping(i)]
        print("Servo tìm thấy:", found or "không có")
    elif cmd == "status":
        print_status(status(bus, sid))
    elif cmd == "monitor":
        try:
            while True:
                print_status(status(bus, sid)); time.sleep(0.2)
        except KeyboardInterrupt:
            pass
    elif cmd == "open":
        goto(bus, sid, OPEN_POS)
    elif cmd == "close":
        goto(bus, sid, CLOSE_POS, guard=True)
    elif cmd == "goto":
        goto(bus, sid, int(args[0]))
    elif cmd == "torque":
        bus.write(sid, R_TORQUE, [1 if args and args[0] == "on" else 0])
        print_status(status(bus, sid))
    else:
        print("Lệnh: scan | status | monitor | open | close | goto <pos> | torque on/off | quit")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", nargs="?"); ap.add_argument("args", nargs="*")
    ap.add_argument("--port", default=PORT); ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--id", type=int, default=SERVO_ID)
    a = ap.parse_args()
    bus = STS(a.port, a.baud)
    if a.cmd:
        return run(bus, a.id, a.cmd, a.args)
    print("Chế độ tương tác. Gõ 'help' để xem lệnh.")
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
            run(bus, a.id, line[0], line[1:])
        except Exception as e:
            print("Lỗi:", e)


if __name__ == "__main__":
    try:
        main()
    except (IOError, serial.SerialException) as e:
        sys.exit(f"Lỗi: {e}")
