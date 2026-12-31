"""Wire-level CRSF tests. No ROS, serial port or receiver required."""

import random
import unittest

from crsf_ros.protocol import Parser, crc8, decode_channels, link_quality


RC = bytes.fromhex("c8 18 16 ac 00 df c4 01 f0 ff 00 00 d0 ff 02 78 c0 0f fe f0 8f ff a0 8f e3 c3")
CHANNELS = (172, 992, 1811, 0, 2047, 1, 1024, 2046, 2, 15, 63, 127, 255, 511, 1000, 1820)
LINK = bytes.fromhex("c8 0c 14 43 45 5a 08 01 02 03 4b 64 06 55")


class ProtocolTests(unittest.TestCase):
    def test_known_vectors(self):
        self.assertEqual(crc8(b"123456789"), 0xBC)
        self.assertEqual(crc8(RC[2:-1]), 0xC3)
        self.assertEqual(decode_channels(RC[3:-1]), CHANNELS)
        self.assertEqual(decode_channels(RC[3:-1] + b"\xff"), CHANNELS)
        self.assertEqual(link_quality(LINK[3:-1] + b"\xff"), 90)

    def test_payload_bounds(self):
        with self.assertRaises(ValueError):
            decode_channels(bytes(21))
        with self.assertRaises(ValueError):
            link_quality(bytes(9))
        for quality in (0, 100):
            self.assertEqual(link_quality(bytes([1, 2, quality]) + bytes(7)), quality)
        with self.assertRaises(ValueError):
            link_quality(bytes([1, 2, 101]) + bytes(7))

    def test_every_split_and_concatenation(self):
        stream = b"\xff\x11" + LINK + RC + b"\x00" + LINK[1:]
        expected = [(0x14, LINK[3:-1]), (0x16, RC[3:-1]), (0x14, LINK[3:-1])]
        for split in range(len(stream) + 1):
            parser = Parser()
            self.assertEqual(parser.feed(stream[:split]) + parser.feed(stream[split:]), expected)
        parser = Parser()
        self.assertEqual([f for b in stream for f in parser.feed(bytes([b]))], expected)

    def test_frame_size_limits_and_address_filter(self):
        small = bytes.fromhex("c8 02 42 e2")
        large = bytes.fromhex("c8 3e 42") + bytes(range(60)) + b"\xfa"
        oversized = bytes.fromhex("c8 3f 42") + bytes(range(61)) + b"\xf3"
        noise = bytes.fromhex("c8 00 c8 01 00 c8 ff") + oversized
        self.assertEqual(Parser().feed(noise + small + large), [(0x42, b""), (0x42, bytes(range(60)))])
        other = b"\xea" + LINK[1:]
        self.assertEqual(Parser().feed(other), [])
        self.assertEqual(Parser(addresses=(0xEA,)).feed(LINK + other), [(0x14, LINK[3:-1])])

    def test_bad_crc_and_truncated_frame_recovery(self):
        for offset in range(2, len(RC)):  # type, payload, CRC
            damaged = bytearray(RC)
            damaged[offset] ^= 1
            self.assertEqual(Parser().feed(bytes(damaged) + LINK), [(0x14, LINK[3:-1])])
        parser = Parser()
        self.assertEqual(parser.feed(b"\xc8\x3e\x16\xaa" + RC[:5]), [])
        self.assertEqual(parser.feed(RC[5:]), [(0x16, RC[3:-1])])

    def test_reset_drops_partial_frame(self):
        parser = Parser()
        self.assertEqual(parser.feed(LINK[:7]), [])
        parser.reset()
        self.assertEqual(parser.feed(LINK[7:]), [])
        self.assertEqual(parser.feed(LINK), [(0x14, LINK[3:-1])])

    def test_split_stop_frame_with_accidental_internal_crc(self):
        # 00 02 42 e2 is itself a valid short frame, inside channels 10-13.
        stop = bytes.fromhex(
            "c8 18 16 e0 03 1f f8 c0 c7 0a f0 81 0f 7c e0 03 1f f8 00 02 42 e2 81 0f 7c 3e")
        for split in range(1, len(stop)):
            parser = Parser()
            self.assertEqual(parser.feed(stop[:split]), [])
            self.assertEqual(parser.feed(stop[split:]), [(0x16, stop[3:-1])])
        self.assertEqual(decode_channels(stop[3:-1])[4], 172)

    def test_random_channels_packed_bit_by_bit(self):
        rng = random.Random(42)
        for _ in range(128):
            channels = tuple(rng.randrange(2048) for _ in range(16))
            payload = bytearray(22)
            for i in range(176):
                bit = (channels[i // 11] >> (i % 11)) & 1
                payload[i // 8] |= bit << (i % 8)
            self.assertEqual(decode_channels(bytes(payload)), channels)
