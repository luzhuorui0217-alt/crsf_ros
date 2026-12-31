"""Incremental CRSF UART decoder. No ROS or serial dependencies."""

from typing import List, Tuple

RC_CHANNELS = 0x16
LINK_STATISTICS = 0x14
Frame = Tuple[int, bytes]


def _crc_entry(value: int) -> int:
    for _ in range(8):
        value = ((value << 1) ^ (0xD5 if value & 0x80 else 0)) & 0xFF
    return value


_CRC_TABLE = tuple(_crc_entry(i) for i in range(256))


def crc8(data: bytes) -> int:
    """CRC-8/DVB-S2 over type and payload, excluding address and length."""
    result = 0
    for byte in data:
        result = _CRC_TABLE[result ^ byte]
    return result


def decode_channels(payload: bytes) -> Tuple[int, ...]:
    """Decode the first 176 bits of 0x16. Extra status bytes are optional."""
    if len(payload) < 22:
        raise ValueError("short RC_CHANNELS_PACKED payload")
    bits = int.from_bytes(payload[:22], byteorder="little")
    return tuple((bits >> (11 * i)) & 0x7FF for i in range(16))


def link_quality(payload: bytes) -> int:
    """Uplink (transmitter to receiver) packet success rate in percent."""
    if len(payload) < 10 or payload[2] > 100:
        raise ValueError("invalid LINK_STATISTICS payload")
    return payload[2]


class Parser:
    """Recover complete frames even if an earlier length byte was corrupted."""

    def __init__(self, addresses=(0xC8, 0x00)):
        self.addresses = frozenset(addresses)
        if not self.addresses or any(type(a) is not int or not 0 <= a <= 255
                                     for a in self.addresses):
            raise ValueError("addresses must contain one or more byte values")
        self._buf = bytearray()

    def reset(self):
        self._buf.clear()

    def feed(self, chunk: bytes) -> List[Frame]:
        buf = self._buf
        buf.extend(chunk)
        frames = []
        pos = 0
        partial = None
        while pos < len(buf):
            if buf[pos] not in self.addresses:
                pos += 1
                continue
            if pos + 1 < len(buf):
                length = buf[pos + 1]  # type + payload + CRC
                if not 2 <= length <= 62:
                    pos += 1
                    continue
                end = pos + 2 + length
                if end <= len(buf):
                    # A split RC frame may contain the bytes of a complete
                    # short frame by chance. Only resync ahead of an unfinished
                    # candidate for usable channel or link messages.
                    kind = buf[pos + 2]
                    if partial is not None and not (
                        (kind == RC_CHANNELS and length >= 24)
                        or (kind == LINK_STATISTICS and length >= 12)
                    ):
                        pos += 1
                        continue
                    if crc8(buf[pos + 2:end - 1]) == buf[end - 1]:
                        frames.append((kind, bytes(buf[pos + 3:end - 1])))
                        pos = end
                        partial = None
                    else:
                        pos += 1
                    continue
            # Keep the earliest unfinished candidate, but look for another
            # complete, CRC-valid frame behind it before waiting for more data.
            if partial is None:
                partial = pos
            pos += 1
        del buf[:pos if partial is None else partial]  # retain at most 63 bytes
        return frames
