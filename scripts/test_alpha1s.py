#!/usr/bin/env python3
"""
Standalone test for Alpha 1S — no ROS required.

Usage:
  python test_alpha1s.py --address AA:BB:CC:DD:EE:FF
  python test_alpha1s.py --scan                        # discover nearby robots
  python test_alpha1s.py --address AA:BB:CC:DD:EE:FF --wave   # wave hello

Requires: pybluez2 (pip install pybluez2) and libbluetooth-dev
"""

import argparse
import asyncio
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from alpha1s_sdk import Alpha1S, RFCOMMTransport, HOME_POSE, ServoIndex


async def scan():
    print("Scanning for Alpha 1S robots...")
    devices = await RFCOMMTransport.discover(timeout=10)
    if not devices:
        print("No Alpha 1S found. Make sure the robot is on and discoverable.")
        return
    for addr, name in devices:
        print(f"  Found: {name}  [{addr}]")


async def test_connection(address: str):
    robot = Alpha1S()
    print(f"Connecting to {address}...")
    name = await robot.connect(address)
    print(f"Connected: {name}")

    # Read info
    sw = await robot.read_sw_version()
    hw = await robot.read_hw_version()
    bat = await robot.read_battery()
    print(f"  SW version: {sw}")
    print(f"  HW version: {hw}")
    if bat:
        print(f"  Battery: {bat.voltage_mv}mV, {bat.capacity_pct}%, "
              f"charging={'yes' if bat.charging == 1 else 'no'}")

    # Go home
    print("Sending home pose...")
    await robot.go_home(run_time=100)
    await asyncio.sleep(2)

    print("Done. Disconnecting.")
    await robot.disconnect()


async def wave_hello(address: str):
    robot = Alpha1S()
    name = await robot.connect(address)
    print(f"Connected: {name}")

    # Home first
    await robot.go_home(run_time=80)
    await asyncio.sleep(1.5)

    # Wave right arm (servos 1, 2, 3)
    for _ in range(3):
        await robot.set_servo(1, 150, run_time=30)  # shoulder up
        await asyncio.sleep(0.3)
        await robot.set_servo(3, 40, run_time=20)   # forearm wave
        await asyncio.sleep(0.25)
        await robot.set_servo(3, 140, run_time=20)
        await asyncio.sleep(0.25)

    await robot.go_home(run_time=80)
    await asyncio.sleep(1)
    await robot.disconnect()
    print("Wave complete!")


def main():
    parser = argparse.ArgumentParser(description="Alpha 1S standalone test")
    parser.add_argument("--address", type=str, default=None, help="BT MAC address")
    parser.add_argument("--scan", action="store_true", help="Scan for robots")
    parser.add_argument("--wave", action="store_true", help="Wave hello animation")
    args = parser.parse_args()

    if args.scan:
        asyncio.run(scan())
    elif args.address and args.wave:
        asyncio.run(wave_hello(args.address))
    elif args.address:
        asyncio.run(test_connection(args.address))
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
