"""Advertise a fake WSS peripheral over the computer's Bluetooth adapter."""

from argparse import ArgumentParser
from collections.abc import Callable
from enum import Enum, auto
from queue import Empty, SimpleQueue
import sys

from wss_protocol import WssSimulator


DEVICE_NAME = "WSS"
SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NOTIFICATION_BYTES = 20  # ATT MTU 23 minus the notification header.


class Subscription(Enum):
    ENABLED = auto()
    ENDED = auto()


def serve_commands(
    events: SimpleQueue[bytes | Subscription],
    notify: Callable[[bytes], None],
    simulator: WssSimulator,
) -> None:
    subscribed = False
    while True:
        try:
            event = events.get(timeout=0.25)
        except Empty:
            continue

        if event is Subscription.ENABLED:
            subscribed = True
        elif event is Subscription.ENDED:
            subscribed = False
            simulator.reset()
        else:
            for reply in simulator.receive(event):
                if subscribed:
                    for start in range(0, len(reply), NOTIFICATION_BYTES):
                        notify(reply[start:start + NOTIFICATION_BYTES])


def run(ble, adapter_key: str | None) -> None:
    adapters = ble.Backend.get_native().adapters()
    if not adapters:
        raise RuntimeError("No Bluetooth adapter found by the operating system.")
    if adapter_key is None:
        adapter = next((item for item in adapters if item.is_powered()), adapters[0])
    else:
        adapter = next(
            (item for item in adapters
             if adapter_key.casefold() in (item.identifier().casefold(), item.address().casefold())),
            None,
        )
        if adapter is None:
            choices = ", ".join(f"{item.identifier()} ({item.address()})" for item in adapters)
            raise RuntimeError(f"Bluetooth adapter {adapter_key!r} not found. Available: {choices}.")
    if not adapter.is_powered():
        raise RuntimeError(f"Turn on Bluetooth for {adapter.identifier()} and try again.")

    peripheral = adapter.create_local_peripheral()
    peripheral.add_advertised_service(SERVICE_UUID)
    advertised_name = DEVICE_NAME
    if sys.platform == "linux":
        ble.advanced.linux.set_advertisement_local_name(peripheral, DEVICE_NAME)
    elif sys.platform == "darwin":
        ble.advanced.macos.set_advertisement_local_name(peripheral, DEVICE_NAME)
    else:
        advertised_name = "Windows Bluetooth name (select by service)"

    capability = ble.LocalCharacteristicCapability
    service = peripheral.add_service(SERVICE_UUID)
    rx = service.add_characteristic(RX_UUID, [capability.WRITE_REQUEST, capability.WRITE_COMMAND])
    tx = service.add_characteristic(TX_UUID, [capability.NOTIFY])

    # Keep radio callbacks short. Handle framing and send replies in order on the main thread.
    events: SimpleQueue[bytes | Subscription] = SimpleQueue()
    rx.set_callback_on_write(events.put)
    tx.set_callback_on_subscribed(lambda: events.put(Subscription.ENABLED))
    tx.set_callback_on_unsubscribed(lambda: events.put(Subscription.ENDED))
    peripheral.set_callback_on_client_disconnected(lambda _: events.put(Subscription.ENDED))

    def show_stimulation(active: bool) -> None:
        print("Simulated stimulation ON" if active else "Simulated stimulation OFF", flush=True)

    simulator = WssSimulator(show_stimulation)
    peripheral.start()
    try:
        print(f"Advertising {advertised_name} on {adapter.identifier()}. Press Ctrl+C to stop.", flush=True)
        serve_commands(events, tx.set_value, simulator)
    finally:
        rx.set_callback_on_write(None)
        tx.set_callback_on_subscribed(None)
        tx.set_callback_on_unsubscribed(None)
        peripheral.set_callback_on_client_disconnected(None)
        peripheral.stop()
        simulator.reset()


def main() -> int:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--adapter", help="Bluetooth adapter name or address")
    args = parser.parse_args()

    try:
        import simplepyble
    except ImportError as error:
        print(f"Could not load SimplePyBLE ({error}). Install requirements.txt for this Python.", file=sys.stderr)
        return 1

    try:
        run(simplepyble, args.adapter)
    except KeyboardInterrupt:
        return 0
    except RuntimeError as error:
        print(f"WSS BLE simulator: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
