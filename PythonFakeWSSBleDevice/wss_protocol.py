"""WSS wire behavior shared by the Uno and HUZZAH32 simulators."""

from collections.abc import Callable
from random import getrandbits


END = 0xC0
ESC = 0xDB
ESCAPED_BYTES = {0xDC: END, 0xDD: ESC}
ESCAPE_BYTES = {byte: bytes((ESC, code)) for code, byte in ESCAPED_BYTES.items()}
SETUP_ACKS = {0x42, 0x44, 0x46, 0x49, 0x4A}
MAX_FRAME_BYTES = 256


def checksum(data: bytes | bytearray) -> int:
    total = sum(data)
    return (~((total & 0xFF) + (total >> 8))) & 0xFF


def encode_frame(data: bytes | bytearray) -> bytes:
    encoded = bytearray()
    for byte in (*data, checksum(data)):
        if byte in ESCAPE_BYTES:
            encoded.extend(ESCAPE_BYTES[byte])
        else:
            encoded.append(byte)
    encoded.append(END)
    return bytes(encoded)


def decode_frame(data: bytearray) -> bytearray:
    decoded = bytearray()
    incoming = iter(data)
    for byte in incoming:
        if byte == ESC:
            following = next(incoming, ESC)
            byte = ESCAPED_BYTES.get(following, following)
        decoded.append(byte)
    return decoded


class WssSimulator:
    def __init__(
        self,
        stimulation_changed: Callable[[bool], None],
        random_byte: Callable[[], int] = lambda: getrandbits(8),
    ):
        self._request = bytearray()
        self._overflow = False
        self._active = False
        self._stimulation_changed = stimulation_changed
        self._random_byte = random_byte

    def reset(self) -> None:
        self._request.clear()
        self._overflow = False
        self._set_stimulation(False)

    def receive(self, data: bytes) -> list[bytes]:
        replies = []
        for byte in data:
            if byte == END:
                if self._request and not self._overflow:
                    reply = self._handle_frame(decode_frame(self._request))
                    if reply is not None:
                        replies.append(reply)
                self._request.clear()
                self._overflow = False
            elif len(self._request) == MAX_FRAME_BYTES:
                self._overflow = True
            else:
                self._request.append(byte)
        return replies

    def _handle_frame(self, frame: bytearray) -> bytes | None:
        if len(frame) < 5 or checksum(frame[:-1]) != frame[-1]:
            return None

        sender, target = frame[:2]
        payload = frame[2:-1]
        command = payload[0]
        if 0x30 <= command <= 0x33:
            self._update_stimulation(payload)
            return None

        if command == 0x01:
            flags = self._random_byte() & 0x06
            settings = bytearray(16)
            settings[0] = 1
            settings[10] = flags
            settings[12:16] = bytes((50, 1, 10 if flags & 0x02 else 72, 0xFF))
            payload = bytes((0x02, len(settings))) + settings
        elif len(payload) >= 3:
            if command in SETUP_ACKS:
                payload = bytes((command, 1, payload[2]))
            elif command == 0x0B:
                payload[2] = {0x03: 0x01, 0x04: 0x00}.get(payload[2], payload[2])

        return encode_frame(bytes((target, sender)) + payload)

    def _update_stimulation(self, payload: bytearray) -> None:
        # Keep the firmware's support for streaming commands with or without a length byte.
        start = 2 if 6 <= payload[1] <= len(payload) - 2 else 1
        if len(payload) - start >= 6:
            amplitude = payload[start:start + 3]
            pulse_width = payload[start + 3:start + 6]
            self._set_stimulation(any(pa and pw for pa, pw in zip(amplitude, pulse_width)))

    def _set_stimulation(self, active: bool) -> None:
        if active != self._active:
            self._active = active
            self._stimulation_changed(active)
