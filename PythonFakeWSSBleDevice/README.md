# Python WSS BLE simulator

Run this on one computer and connect to it from a WSS client on another. It uses the same Nordic UART Service, command framing, and simulated replies as the [HUZZAH32 firmware](../Huzzah32FakeWSSBleDevice/README.md). Streaming commands print `Simulated stimulation ON` or `OFF` when the state changes, matching the firmware's LED behavior.

## Run the simulator

Use CPython 3.10–3.14 and a Bluetooth adapter with BLE peripheral and advertising support. Turn on Bluetooth before starting the simulator. The project uses [SimplePyBLE 1.4.0](https://pypi.org/project/simplepyble/1.4.0/), which has its own [Business Source License](https://docs.simpleble.org/licensing).

- On **Linux**, run on a desktop with BlueZ running and access to its system D-Bus. The simulator advertises as `WSS`.
- On **macOS 15 or later**, allow Bluetooth access if macOS prompts for it. The simulator advertises as `WSS`.
- On **Windows**, use an adapter and driver that support the BLE peripheral role. Windows controls the advertised name. Use WSS BLE auto-selection or select the computer by its Bluetooth name or ID. [Platform requirements](https://docs.simpleble.org/simpleble/platform_notes)

On Linux and macOS, set up and run the simulator from this folder.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python wss_ble.py
```

Use these commands on Windows.

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe wss_ble.py
```

The program uses the first powered native adapter by default. Pass `--adapter` followed by a Bluetooth adapter name or address to select one. Press Ctrl+C to stop advertising.

## Verify from another computer

Use one WSS client at a time. From the C# WSS CLI checkout, select a Linux or macOS simulator host by name.

```sh
dotnet run --project src/CLI_CSharp_WSS_Application.csproj -- --transport=ble --ble-device-name=WSS
```

For a Windows simulator host, use its Bluetooth name or ID. You can also try `--ble-auto` with the simulator as the only compatible BLE peripheral nearby.

1. Enter `status` and wait for `Ready=True` or `Started=True`. The CLI can start automatically as part of setup.
2. If the CLI reports `Ready=True` without `Started=True`, enter `start`. Once started, enter `analog ch1 50 3 10`. The simulator should print `Simulated stimulation ON`.
3. Enter `analog ch1 0 3 10`. The simulator should print `Simulated stimulation OFF`.
4. Enter `quit` and reconnect to verify the next session starts cleanly.

Run `python -m unittest -v` from this folder for protocol checks without Bluetooth. A Linux computer connected over BLE to a Raspberry Pi 5 running the simulator on Ubuntu 24.04. Discovery, writes with and without response, notification chunking, simulated stimulation on and off, and reconnect all passed.

The C# WSS CLI completed setup and streamed stimulation using `--ble-device-name=WSS`. The CLI's `--ble-auto` check did not complete within 30 seconds on that Linux host. Hardware checks on macOS and Windows are pending.
