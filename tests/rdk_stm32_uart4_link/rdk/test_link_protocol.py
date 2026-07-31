import unittest

from link_protocol import (
    COMMAND_PING,
    FRAME_LENGTH,
    LinkFrame,
    StreamParser,
    crc8,
    decode_frame,
    encode_frame,
)


class LinkProtocolTests(unittest.TestCase):
    def test_crc_standard_check_value(self) -> None:
        self.assertEqual(crc8(b"123456789"), 0xF4)

    def test_frame_round_trip(self) -> None:
        payload = b"RDKX5!!"
        encoded = encode_frame(42, COMMAND_PING, payload)
        self.assertEqual(len(encoded), FRAME_LENGTH)
        self.assertEqual(decode_frame(encoded), LinkFrame(42, COMMAND_PING, payload))

    def test_corrupt_crc_is_rejected(self) -> None:
        encoded = bytearray(encode_frame(1, COMMAND_PING, b"PAYLOAD"))
        encoded[5] ^= 0x01
        with self.assertRaises(ValueError):
            decode_frame(bytes(encoded))

    def test_stream_parser_resynchronizes_after_noise_and_bad_frame(self) -> None:
        bad = bytearray(encode_frame(1, COMMAND_PING, b"BADFRAM"))
        bad[-1] ^= 0xFF
        good = encode_frame(2, COMMAND_PING, b"GOODFRM")
        parser = StreamParser()

        frames = []
        frames.extend(parser.feed(b"\x00\x99\xA5"))
        frames.extend(parser.feed(b"\x00" + bytes(bad) + good[:5]))
        frames.extend(parser.feed(good[5:]))

        self.assertEqual(frames, [LinkFrame(2, COMMAND_PING, b"GOODFRM")])
        self.assertGreaterEqual(parser.rejected_candidates, 1)

    def test_payload_length_is_fixed(self) -> None:
        with self.assertRaises(ValueError):
            encode_frame(0, COMMAND_PING, b"short")


if __name__ == "__main__":
    unittest.main()
