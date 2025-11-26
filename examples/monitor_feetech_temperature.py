#!/usr/bin/env python
"""
Simple Feetech temperature monitor.

Usage:
    PYTHONPATH=./src python examples/monitor_feetech_temperature.py

Adjust the `PORTS` list below to match your setup. The script will:
1. Scan each port to discover connected IDs and their models.
2. Connect to the port.
3. Poll `Present_Temperature` once per second and print per-ID.

Press Ctrl+C to stop.
"""

import time
from pprint import pformat

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

# Edit these to your ports
PORTS = [
    "/dev/tty.usbmodem5A460838061",  # Left Follower
    "/dev/tty.usbmodem5A460856121",  # Right Follower
    "/dev/tty.usbmodem59700732671",  # Left Leader
    "/dev/tty.usbmodem5A460844901",  # Right Leader
]


def build_bus(port: str, ids: list[int]) -> FeetechMotorsBus:
    """Create a bus with minimal motor definitions based on discovered IDs."""
    motors = {}
    for id_ in ids:
        # Default to sts3215 unless you know the exact model; works for temperature reads on STS series.
        motors[f"id{id_}"] = Motor(id_, "sts3215", MotorNormMode.RANGE_M100_100)
    return FeetechMotorsBus(port=port, motors=motors, calibration={})


def scan_and_monitor(port: str, interval: float = 1.0) -> None:
    print(f"\n=== {port} ===")
    ids_by_baud = FeetechMotorsBus.scan_port(port)
    if not ids_by_baud:
        print("No motors found on this port.")
        return

    print(f"Found motors (baud -> IDs):\n{pformat(ids_by_baud)}")
    # Pick the first baudrate that responded
    baudrate, ids = next(iter(ids_by_baud.items()))
    print(f"Using baudrate {baudrate} with IDs {ids}")

    bus = build_bus(port, ids)
    bus.connect()
    try:
        models = bus._read_model_number(ids)  # noqa: SLF001
        if models:
            print(f"Model numbers: {models}")
    except Exception:
        pass

    try:
        while True:
            temps = {}
            for name in bus.motors:
                try:
                    temps[name] = bus.read("Present_Temperature", name, normalize=False)
                except Exception as e:  # noqa: BLE001
                    temps[name] = f"err:{e}"
            print(f"Temperatures: {temps}")
            time.sleep(interval)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass


if __name__ == "__main__":
    for port in PORTS:
        try:
            scan_and_monitor(port)
        except Exception as e:  # noqa: BLE001
            print(f"{port}: failed -> {e}")
