#!/usr/bin/env python3
"""Kiểm tra trạng thái & điều khiển gripper dùng servo Feetech ST3215
qua Bus Servo Adapter (Waveshare/Seeed, chip CH343: /dev/ttyCH343USB0 với driver
WCH trên Jetson, /dev/ttyACM0 với cdc_acm trên PC; biến GRIPPER_PORT ghi đè).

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
import logging
import os
import threading
import time

_LOG = logging.getLogger(__name__)

# ---- Cấu hình ----
BAUD, SERVO_ID = 1_000_000, 6
PORTS = ("/dev/ttyCH343USB0", "/dev/ttyACM0")   # Jetson CH343 vendor driver, PC cdc_acm


def default_port():
    """GRIPPER_PORT, else the first adapter port that exists."""
    if os.getenv("GRIPPER_PORT"):
        return os.environ["GRIPPER_PORT"]
    return next((p for p in PORTS if os.path.exists(p)), PORTS[-1])
OPEN_POS, CLOSE_POS = 1640, 690     # Original calibration for the displayed 0–100% scale.
MAX_OPENING_PERCENT = 50.0
SPEED, ACC = 1500, 50                # bước/s, gia tốc
LOAD_LIMIT = 600                     # ngưỡng tải (0..1000 = 0..100%) để dừng khi kẹp vật

# ---- Thanh ghi STS/ST3215 ----
R_ID, R_TORQUE, R_ACC, R_GOAL = 5, 40, 41, 42
R_POS, R_SPEED, R_LOAD, R_VOLT, R_TEMP, R_STATUS, R_MOVING, R_CURRENT = 56, 58, 60, 62, 63, 65, 66, 69
PING, READ, WRITE = 1, 2, 3


class STS:
    def __init__(self, port, baud):
        import serial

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
            raise IOError(f"Servo {sid} did not respond")
        self.response_error = getattr(self, "response_error", 0) | r[0]
        # A valid payload can accompany an overload warning. Keep it available
        # to the load guard, as the reference script does.
        if r[0] & ~0x20:
            raise IOError(
                f"Servo {sid} reported error byte 0x{r[0]:02X} "
                f"while reading register {addr}. Motion has not been retried."
            )
        if len(r[1]) != n:
            raise IOError(
                f"Servo {sid} response length mismatch at register {addr}: "
                f"expected {n} bytes, received {len(r[1])}."
            )
        return r[1]

    def write(self, sid, addr, data):
        self._tx(sid, WRITE, bytes([addr]) + bytes(data))
        response = self._rx()
        if response is None:
            _LOG.error("Gripper write outcome unknown: servo=%s register=%s; no acknowledgement", sid, addr)
            raise IOError("Gripper write outcome unknown; no acknowledgement. Motion was not retried.")
        self.response_error = getattr(self, "response_error", 0) | response[0]
        if response[0] & ~0x20:
            raise IOError(
                f"Servo {sid} reported error byte 0x{response[0]:02X} while writing "
                f"register {addr}. Motion outcome is unknown; not retried."
            )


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
    st["opening_percent"] = round(max(0.0, min(100.0,
        (st["position"] - CLOSE_POS) * 100.0 / (OPEN_POS - CLOSE_POS))), 1)
    st["torque"] = bool(bus.read(sid, R_TORQUE, 1)[0])
    st["error"] |= getattr(bus, "response_error", 0) if isinstance(
        getattr(bus, "response_error", 0), int) else 0
    return st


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
        if st.get("error", 0) & ~0x20:
            _LOG.error("Gripper status fault during motion: %s", st)
            raise IOError(
                f"Gripper status error 0x{st['error']:02X} during motion. "
                "Servo may still retain its last target; stop testing and inspect it. No retry sent."
            )
        if guard and (abs(st["load_%"]) * 10 > LOAD_LIMIT or st.get("error", 0) & 0x20):
            # Kẹp trúng vật: giữ tại vị trí hiện tại để tránh quá tải
            p = st["position"]
            bus.write(sid, R_GOAL, [p & 0xFF, p >> 8])
            print(f"Load limit reached ({st['load_%']}%); holding at {p}")
            break
        if not st["moving"] and abs(st["position"] - pos) < 20:
            break
        time.sleep(0.05)
    else:
        st = status(bus, sid)
        p = st["position"]
        bus.write(sid, R_GOAL, [p & 0xFF, p >> 8])
        raise IOError("Gripper timed out; holding measured position. Check status before retrying.")
    return status(bus, sid)


# Serialize complete transactions, including overload monitoring.
_LOCK = threading.Lock()

def opening_position(percent):
    import math
    if not math.isfinite(percent) or not 0 <= percent <= MAX_OPENING_PERCENT:
        raise ValueError(f"Opening must be between 0 and {MAX_OPENING_PERCENT:g} percent")
    return round(CLOSE_POS + (OPEN_POS - CLOSE_POS) * percent / 100)


def command(action, opening_percent=MAX_OPENING_PERCENT):
    if action not in {"open", "close", "status", "set"}:
        raise ValueError("Unknown gripper action")
    target = opening_position(opening_percent) if action == "set" else (
        opening_position(MAX_OPENING_PERCENT) if action == "open" else CLOSE_POS)
    if not _LOCK.acquire(blocking=False):
        raise RuntimeError("Gripper is busy")
    bus = None
    try:
        bus = STS(default_port(), BAUD)
        if action == "status":
            return status(bus, SERVO_ID)
        # Protect closing, including partial targets; allow opening to release a load.
        current = status(bus, SERVO_ID)
        if current.get("error", 0) & ~0x20:
            _LOG.error("Gripper motion blocked by status fault: %s", current)
            raise IOError(
                f"Gripper status error 0x{current['error']:02X}; motion blocked. "
                "Inspect the servo before resuming."
            )
        closing = target < current["position"]
        if closing and (current.get("error", 0) & 0x20
                        or abs(current.get("load_%", 0)) * 10 > LOAD_LIMIT):
            # Do not drive further into an object already detected at preflight.
            p = current["position"]
            bus.write(SERVO_ID, R_GOAL, [p & 0xFF, p >> 8])
            current["stop_reason"] = "load_limit"
            return current
        return goto(bus, SERVO_ID, target, guard=closing)
    finally:
        if bus is not None:
            bus.ser.close()
        _LOCK.release()
