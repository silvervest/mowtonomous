"""VESC UART protocol subset spoken by the lks32-hoverboard wheel firmware.

Frame: 0x02, len, payload, CRC16-XMODEM (big-endian), 0x03.
The three commands OpenMower's xesc_mini driver uses, plus SET_CURRENT 0 and
SET_HANDBRAKE. SET_DUTY carries the wheel's target speed in m/s (x 100000), not a
duty cycle; zero stops the wheel and then holds a dynamic brake. SET_CURRENT 0
releases the motor so the wheel freewheels. SET_HANDBRAKE holds it in place.
"""
import struct

COMM_FW_VERSION = 0
COMM_GET_VALUES = 4
COMM_SET_DUTY = 5
COMM_SET_CURRENT = 6   # only 0 is supported: release the motor (freewheel)
COMM_SET_HANDBRAKE = 10  # active hold at the current position (value ignored)

POLE_PAIRS = 15
WHEEL_DIAMETER_M = 0.203  # must match MOTOR_WHEEL_DIAMETER_MM in the wheel firmware

FAULTS = {0: "none", 1: "OVERVOLT", 2: "UNDERVOLT", 4: "OVERCURRENT", 100: "TIMEOUT",
          101: "HALL", 102: "OVERSPEED", 103: "BAD_CMD", 104: "ADC", 105: "SUPPLY"}

MAX_PAYLOAD = 255


def crc16(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def frame(payload: bytes) -> bytes:
    if not 0 < len(payload) <= MAX_PAYLOAD:
        raise ValueError("payload length out of range")
    return bytes([2, len(payload)]) + payload + struct.pack(">H", crc16(payload)) + b"\x03"


def set_duty(mps: float) -> bytes:
    return frame(struct.pack(">Bi", COMM_SET_DUTY, int(round(mps * 100000))))


def release() -> bytes:
    """SET_CURRENT 0: outputs off, the wheel freewheels (still a keepalive)."""
    return frame(struct.pack(">Bi", COMM_SET_CURRENT, 0))


def hold() -> bytes:
    """SET_HANDBRAKE: hold the wheel where it is (still a keepalive)."""
    return frame(struct.pack(">Bi", COMM_SET_HANDBRAKE, 0))


def get_values() -> bytes:
    return frame(bytes([COMM_GET_VALUES]))


def get_fw_version() -> bytes:
    return frame(bytes([COMM_FW_VERSION]))


class Parser:
    """Accumulates received bytes and yields valid payloads. Skips garbage."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(2)
            if i < 0:
                self.buf.clear()
                break
            del self.buf[:i]
            if len(self.buf) < 2:
                break
            n = self.buf[1]
            if n == 0:
                del self.buf[:1]
                continue
            if len(self.buf) < n + 5:
                break
            payload = bytes(self.buf[2:2 + n])
            crc = struct.unpack(">H", self.buf[2 + n:4 + n])[0]
            if self.buf[4 + n] != 3 or crc != crc16(payload):
                self.bad_frames += 1
                del self.buf[:1]
                continue
            del self.buf[:n + 5]
            out.append(payload)
        return out


def decode_values(p: bytes) -> dict:
    """Decode a COMM_GET_VALUES reply payload (p[0] == COMM_GET_VALUES)."""
    if len(p) < 54 or p[0] != COMM_GET_VALUES:
        raise ValueError("not a GET_VALUES reply")
    g16 = lambda o: struct.unpack(">h", p[o:o + 2])[0]
    g32 = lambda o: struct.unpack(">i", p[o:o + 4])[0]
    rpm = g32(23) / POLE_PAIRS
    return {
        "amps": g32(9) / 100.0,
        "duty": g16(21) / 1000.0,
        "rpm": rpm,
        "mps": rpm / 60.0 * 3.14159265 * WHEEL_DIAMETER_M,
        "volts": g16(27) / 10.0,
        "tacho": g32(45),
        "tacho_abs": g32(49) & 0xFFFFFFFF,
        "fault": FAULTS.get(p[53], str(p[53])),
    }
