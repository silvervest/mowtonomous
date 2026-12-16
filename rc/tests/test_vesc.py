import struct
import unittest

from mower_rc import vesc


def values_payload(erpm=0, amps=0.0, volts=24.0, tacho=0, tacho_abs=0, fault=0):
    p = bytearray(54)
    p[0] = vesc.COMM_GET_VALUES
    struct.pack_into(">i", p, 9, int(amps * 100))
    struct.pack_into(">i", p, 23, erpm)
    struct.pack_into(">h", p, 27, int(volts * 10))
    struct.pack_into(">i", p, 45, tacho)
    struct.pack_into(">i", p, 49, tacho_abs)
    p[53] = fault
    return bytes(p)


class TestVesc(unittest.TestCase):
    def test_crc_known_value(self):
        # CRC-16/XMODEM check value for "123456789"
        self.assertEqual(vesc.crc16(b"123456789"), 0x31C3)

    def test_set_duty_encoding(self):
        f = vesc.set_duty(0.3)
        self.assertEqual(f[0], 2)
        self.assertEqual(f[1], 5)
        self.assertEqual(f[2], vesc.COMM_SET_DUTY)
        self.assertEqual(struct.unpack(">i", f[3:7])[0], 30000)
        self.assertEqual(f[-1], 3)

    def test_release_encoding(self):
        f = vesc.release()
        self.assertEqual(f[2], vesc.COMM_SET_CURRENT)
        self.assertEqual(struct.unpack(">i", f[3:7])[0], 0)

    def test_hold_encoding(self):
        f = vesc.hold()
        self.assertEqual(f[2], vesc.COMM_SET_HANDBRAKE)
        self.assertEqual(len(f), 10)

    def test_parser_roundtrip_with_garbage_and_split(self):
        payload = values_payload(erpm=15 * 28, volts=23.9, fault=100)
        data = b"\x00\xff\x02" + vesc.frame(payload) + b"\x55"
        p = vesc.Parser()
        out = p.feed(data[:10]) + p.feed(data[10:])
        self.assertEqual(out, [payload])

    def test_parser_rejects_bad_crc(self):
        f = bytearray(vesc.frame(values_payload()))
        f[-2] ^= 0xFF
        p = vesc.Parser()
        self.assertEqual(p.feed(bytes(f)), [])
        self.assertGreaterEqual(p.bad_frames, 1)

    def test_decode_values(self):
        v = vesc.decode_values(values_payload(erpm=15 * 28, amps=1.25, volts=23.9,
                                              tacho=-7, tacho_abs=300, fault=100))
        self.assertAlmostEqual(v["rpm"], 28.0)
        self.assertAlmostEqual(v["mps"], 28.0 / 60 * 3.14159265 * 0.203, places=4)
        self.assertAlmostEqual(v["amps"], 1.25)
        self.assertAlmostEqual(v["volts"], 23.9)
        self.assertEqual(v["tacho"], -7)
        self.assertEqual(v["tacho_abs"], 300)
        self.assertEqual(v["fault"], "TIMEOUT")


if __name__ == "__main__":
    unittest.main()
