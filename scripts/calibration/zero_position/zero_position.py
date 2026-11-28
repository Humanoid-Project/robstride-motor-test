#!/usr/bin/env python3
import argparse
import math
import os
import struct
import sys
import time

import can

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from motor_selection import (
    SELECTOR_HELP,
    BusOpenError,
    SelectionError,
    required_variant,
    open_bus,
    resolve_motors,
    variant_motors,
    variant_summary,
)
from robonex_common.joints import ALL_MOTORS
from robonex_common.protocol import (
    COMM_PARAMETER_READ,
    COMM_PARAMETER_WRITE,
    COMM_SAVE,
    COMM_SET_ZERO,
    COMM_STOP,
    DEFAULT_INTERFACE,
    HOST_ID,
    MECHANICAL_POSITION_INDEX,
    RUN_MODE_INDEX,
    RUN_MODE_OPERATION,
    ZERO_STATUS_INDEX,
    build_arbitration_id,
    parse_arbitration_id,
)
from robonex_common.joints import channel_for_motor_id as channel_for_id

SAVE_PAYLOAD = bytes([0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08])
TWO_PI = 2.0 * math.pi
ZERO_TOLERANCE = 0.05
JOINT_MAP = {joint.motor_id: joint.hardware_name for joint in ALL_MOTORS}

def joint_name(motor_id):
    return JOINT_MAP.get(motor_id, f"ID{motor_id}")


def read_mech_position(bus, host_id, motor_id, timeout=0.2):
    data = bytearray(8)
    struct.pack_into("<H", data, 0, MECHANICAL_POSITION_INDEX)
    bus.send(can.Message(
        arbitration_id=build_arbitration_id(COMM_PARAMETER_READ, host_id, motor_id),
        data=bytes(data), is_extended_id=True))

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=max(0.0, deadline - time.monotonic()))
        if msg is None or not msg.is_extended_id:
            continue
        comm_type, data16, destination = parse_arbitration_id(msg.arbitration_id)
        if comm_type != COMM_PARAMETER_READ or destination != host_id or (data16 & 0xFF) != motor_id:
            continue
        payload = bytes(msg.data)
        if len(payload) < 8 or int.from_bytes(payload[0:2], "little") != MECHANICAL_POSITION_INDEX:
            continue
        if data16 >> 8:
            return None
        return struct.unpack_from("<f", payload, 4)[0]
    return None


def read_mech_position_retry(bus, host_id, motor_id, attempts=5, timeout=0.2):
    for _ in range(attempts):
        position = read_mech_position(bus, host_id, motor_id, timeout=timeout)
        if position is not None:
            return position
    return None


def stop_motor(bus, host_id, motor_id):
    bus.send(can.Message(
        arbitration_id=build_arbitration_id(COMM_STOP, host_id, motor_id),
        data=bytes(8), is_extended_id=True))
    time.sleep(0.02)


def set_mechanical_zero(bus, host_id, motor_id):
    data = bytearray(8)
    data[0] = 1
    bus.send(can.Message(
        arbitration_id=build_arbitration_id(COMM_SET_ZERO, host_id, motor_id),
        data=bytes(data), is_extended_id=True))
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        if bus.recv(timeout=max(0.0, deadline - time.monotonic())) is None:
            break


def write_uint8_parameter(bus, host_id, motor_id, index, value):
    data = bytearray(8)
    struct.pack_into("<H", data, 0, index)
    data[4] = value & 0xFF
    bus.send(can.Message(
        arbitration_id=build_arbitration_id(COMM_PARAMETER_WRITE, host_id, motor_id),
        data=bytes(data), is_extended_id=True))
    time.sleep(0.05)


def save_parameters(bus, host_id, motor_id):
    bus.send(can.Message(
        arbitration_id=build_arbitration_id(COMM_SAVE, host_id, motor_id),
        data=SAVE_PAYLOAD, is_extended_id=True))
    time.sleep(0.3)


def fmt(rad):
    return f"{rad:+8.4f} rad ({math.degrees(rad):+8.2f} deg)"


def at_zero(position, pos_range):
    if pos_range == 1:
        return abs(position) <= ZERO_TOLERANCE
    return abs(position) <= ZERO_TOLERANCE or abs(position - TWO_PI) <= ZERO_TOLERANCE


def parse_args():
    parser = argparse.ArgumentParser(
        description="Set the current position of the RoboNex motors as mechanical zero.")
    parser.add_argument("--ids", nargs="+", default=None, metavar="SEL",
                        help=f"Motors to zero: {SELECTOR_HELP}, e.g. 4,10 or head "
                             "(default: every motor of the attached robot; a robot identity file is required)")
    parser.add_argument("--pos-range", type=int, choices=[0, 1], default=1,
                        help="Set power-on position wrapping: 0=0..2pi, 1=-pi..pi")
    parser.add_argument("--save", action="store_true",
                        help="Persist the zero position and position range to flash")
    args = parser.parse_args()
    try:
        args.variant = required_variant()
        args.joints = resolve_motors(args.ids, args.variant)
    except SelectionError as error:
        parser.error(str(error))
    return args


def main():
    args = parse_args()
    if not sys.stdin.isatty():
        print("This command requires an interactive terminal for confirmation.")
        return 1

    print(variant_summary(args.variant, variant_motors(args.variant)))
    active_ids = [joint.motor_id for joint in args.joints]

    buses = {}
    try:
        for channel in sorted({channel_for_id(motor_id) for motor_id in active_ids}):
            buses[channel] = open_bus(channel, DEFAULT_INTERFACE)

        before = {}
        missing = []
        for motor_id in active_ids:
            channel = channel_for_id(motor_id)
            bus = buses[channel]
            position = read_mech_position_retry(bus, HOST_ID, motor_id)
            if position is None:
                missing.append(motor_id)
                continue
            before[motor_id] = position

        if missing:
            print(f"WARNING: No position (no reply, or the read failed) from IDs {', '.join(str(i) for i in missing)}; skipped.")

        if not before:
            print("No motors available. Stopping.")
            return 1

        position_range = "-pi to pi" if args.pos_range == 1 else "0 to 2pi"
        print(f"Found {len(before)}/{len(active_ids)} motors: IDs {', '.join(str(i) for i in sorted(before))}; "
              f"position range {position_range}.")
        if args.save:
            print("WARNING: Motors will be disabled, zeroed at their current positions, and saved.")
        else:
            print("WARNING: Motors will be disabled and zeroed at their current positions without saving.")

        answer = input("Press Enter to continue or Ctrl-C to cancel: ")
        del answer

        ok_count = 0
        for motor_id in sorted(before):
            channel = channel_for_id(motor_id)
            bus = buses[channel]

            stop_motor(bus, HOST_ID, motor_id)

            write_uint8_parameter(bus, HOST_ID, motor_id, RUN_MODE_INDEX, RUN_MODE_OPERATION)

            write_uint8_parameter(bus, HOST_ID, motor_id, ZERO_STATUS_INDEX, args.pos_range)

            set_mechanical_zero(bus, HOST_ID, motor_id)

            if args.save:
                save_parameters(bus, HOST_ID, motor_id)

            after = read_mech_position_retry(bus, HOST_ID, motor_id)
            if after is None:
                print(f"ID {motor_id} ({channel}, {joint_name(motor_id)}): FAILED - no position read back")
                continue

            success = at_zero(after, args.pos_range)
            if success:
                ok_count += 1
            result = "OK" if success else "WARNING - not at zero"
            print(f"ID {motor_id} ({channel}, {joint_name(motor_id)}): {result}, {fmt(after)}")

        print(f"Result: {ok_count}/{len(active_ids)} motors zeroed.")
        return 0 if not missing and ok_count == len(before) else 1
    except BusOpenError as error:
        print(f"ERROR: {error}")
        return 1
    except (can.CanError, OSError) as error:
        print(f"ERROR: CAN send/receive failed ({error}); check the result of every motor with read_joint_values.py")
        return 1
    except KeyboardInterrupt:
        print("\nCancelled.")
        return 130
    finally:
        for bus in buses.values():
            bus.shutdown()


if __name__ == "__main__":
    sys.exit(main())
