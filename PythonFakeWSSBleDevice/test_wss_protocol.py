import unittest
from unittest.mock import Mock

from wss_ble import Subscription, serve_commands
from wss_protocol import WssSimulator, encode_frame


def request(payload: bytes) -> bytes:
    return encode_frame(b"\x00\x81" + payload)


def response(payload: bytes) -> bytes:
    return encode_frame(b"\x81\x00" + payload)


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.stimulation_changes = []
        self.simulator = WssSimulator(self.stimulation_changes.append)

    def test_escaped_input_split_inside_escape_and_consecutive_commands(self):
        # Uno wire fixture for an echo containing both reserved SLIP bytes.
        wire = bytes.fromhex("00 81 07 02 db dc db dd d8 c0")
        echo = bytes.fromhex("81 00 07 02 db dc db dd d8 c0")
        clear = b"\x40\x01\x00"
        self.assertEqual(self.simulator.receive(wire[:5]), [])
        self.assertEqual(self.simulator.receive(wire[5:] + request(clear)), [echo, response(clear)])

    def test_bad_checksum_and_oversized_frame_recover_at_next_delimiter(self):
        clear = request(b"\x40\x01\x00")
        bad_checksum = clear[:-2] + bytes((clear[-2] ^ 1, clear[-1]))
        oversized = b"\x00" * 257 + clear
        self.assertEqual(
            self.simulator.receive(bad_checksum + oversized + clear),
            [response(b"\x40\x01\x00")],
        )

    def test_setup_and_stimulation_switch_acknowledgments(self):
        for opcode in (0x42, 0x44, 0x46, 0x49, 0x4A):
            with self.subTest(opcode=opcode):
                payload = bytes((opcode, 3, 0xDB, 1, 2))
                self.assertEqual(self.simulator.receive(request(payload)), [response(bytes((opcode, 1, 0xDB)))])
        for control, ack in ((3, 1), (4, 0), (9, 9)):
            self.assertEqual(
                self.simulator.receive(request(bytes((0x0B, 1, control)))),
                [response(bytes((0x0B, 1, ack)))],
            )
        self.assertEqual(self.stimulation_changes, [])

    def test_module_query_settings(self):
        for flags in (0, 2, 4, 6):
            with self.subTest(flags=flags):
                simulator = WssSimulator(self.stimulation_changes.append, lambda: flags | 0xF9)
                settings = bytes((1, *([0] * 9), flags, 0, 50, 1, 10 if flags & 2 else 72, 0xFF))
                self.assertEqual(
                    simulator.receive(request(b"\x01\x01\x01")),
                    [response(b"\x02\x10" + settings)],
                )

    def test_streaming_opcodes_indicate_stimulation_without_replies(self):
        for opcode in range(0x30, 0x34):
            with self.subTest(opcode=opcode):
                on = bytes((opcode, 9, 0, 20, 0, 0, 50, 0, 0, 0, 0))
                off = bytes((opcode, 20, 0, 0, 0, 50, 0))
                self.assertEqual(self.simulator.receive(request(on) * 2 + request(off)), [])
        self.assertEqual(self.stimulation_changes, [True, False] * 4)

    def test_disconnect_clears_partial_write_and_stimulation_state(self):
        stream = request(bytes((0x30, 6, 1, 0, 0, 2, 0, 0)))
        clear = request(b"\x40\x01\x00")
        self.simulator.receive(stream + clear[:3])
        self.simulator.reset()
        self.assertEqual(self.simulator.receive(clear[3:] + clear), [response(b"\x40\x01\x00")])
        self.assertEqual(self.stimulation_changes, [True, False])

    def test_notify_only_while_subscribed_and_chunk_long_replies(self):
        module = request(b"\x01\x01\x01")
        clear = request(b"\x40\x01\x00")
        notifications = []
        events = Mock()
        events.get.side_effect = [
            clear,
            Subscription.ENABLED,
            module + clear[:2],
            Subscription.ENDED,
            Subscription.ENABLED,
            clear,
            KeyboardInterrupt,
        ]
        simulator = WssSimulator(self.stimulation_changes.append, lambda: 0)
        expected_module = response(b"\x02\x10\x01" + bytes(11) + bytes((50, 1, 72, 0xFF)))
        self.assertGreater(len(expected_module), 20)
        with self.assertRaises(KeyboardInterrupt):
            serve_commands(events, notifications.append, simulator)
        self.assertEqual(notifications, [expected_module[:20], expected_module[20:], response(b"\x40\x01\x00")])


if __name__ == "__main__":
    unittest.main()
