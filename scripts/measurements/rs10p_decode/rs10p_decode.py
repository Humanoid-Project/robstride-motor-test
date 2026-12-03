#!/usr/bin/env python3
"""Check that one RS10P decodes the MIT kp/kd fields with the range the SDK encodes them with.

The frames encode kp/kd with the SDK's RS10P range at fixed low gains. With the flange near zero the motor runs a baseline
(kp 0, kd 0), a hold at the start position and four 0.1 rad target steps, while type-0x02 feedback and the q-axis
current (iqf, 0x701A) are logged to CSV at 100 Hz. analyze_rs10p_decode.py fits the effective kp from the reported
torque and from iq * Kt: about 1x the command means the motor uses the SDK range, about 10x a ten times wider one. The run stops on torque,
speed, travel, temperature, fault, mode, feedback timeout, total time, Ctrl-C or SIGTERM/SIGHUP. Only IDs 17 and 22
are accepted, on a loose motor with nothing attached.
"""

import argparse
import os
import signal
import struct
import sys
import time
from datetime import datetime

import can

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common import (
    SPECS, HOST_ID, DEFAULT_INTERFACE, MOTOR_MODEL, RUN_MODE_INDEX, RUN_MODE_OPERATION, FAULT_STA_INDEX,
    MECH_POS_INDEX, CAN_TIMEOUT_INDEX, CAN_TIMEOUT_COUNTS_PER_MS,
    channel_for_id, fault_word_text, finite_float, disarm_can_watchdog, install_stop_signals,
)
from robonex_sdk_py.robstride.protocol import (
    COMM_ENABLE, COMM_FEEDBACK, COMM_OPERATION, COMM_PARAMETER_READ, COMM_PARAMETER_WRITE, COMM_STOP,
    build_arbitration_id, float_to_uint, parse_arbitration_id, uint_to_float,
)

MODEL = "rs10p"
ALLOWED_IDS = (17, 22)
ENCODE_KP_MAX = SPECS[MODEL].kp_max
ENCODE_KD_MAX = SPECS[MODEL].kd_max
HOLD_KP = 1e-4 * ENCODE_KP_MAX
HOLD_KD = 2e-3 * ENCODE_KD_MAX
STEP_KP = 1e-3 * ENCODE_KP_MAX
STEP_KD = 4e-3 * ENCODE_KD_MAX
CYCLE_HZ = 100.0
IQF_INDEX = 0x701A
KT_NM_PER_ARMS = 3.73
WATCHDOG_MS = 200
STOP_TORQUE_NM = 1.0
STOP_SPEED_RAD_S = 3.0
STOP_TRAVEL_RAD = 0.4
STOP_TEMP_C = 45.0
FEEDBACK_TIMEOUT_S = 0.1
MAX_RUN_S = 15.0
MAX_START_RAD = 0.2
HOLD_TORQUE_NM = 0.1
AMBIENT_WARN_C = 3.0
ENABLE_WAIT_S = 0.3
STOP_REPEATS = 5
MODE_RUNNING = 2
STEP_RAD = 0.1
CLEANUP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
PHASES = (
    ("baseline", 1.0, 0.0, 0.0, 0.0),
    ("hold", 1.0, HOLD_KP, HOLD_KD, 0.0),
    ("step_up", 1.5, STEP_KP, STEP_KD, STEP_RAD),
    ("step_back", 1.5, STEP_KP, STEP_KD, 0.0),
    ("step_down", 1.5, STEP_KP, STEP_KD, -STEP_RAD),
    ("step_return", 1.5, STEP_KP, STEP_KD, 0.0),
)
KD_HAND_PHASES = (
    ("baseline", 1.0, 0.0, 0.0, 0.0),
    ("kd_hand", 8.0, 0.0, STEP_KD, 0.0),
)
FAULT_NAMES = ("undervoltage", "overcurrent", "overtemperature", "magnetic encoder fault", "stall overload",
               "uncalibrated")
COLUMNS = ["t_s", "phase", "target_rad", "pos_rad", "vel_rad_s", "torque_nm", "iq_a", "temp_c", "fault_flags",
           "mode", "kp_cmd", "kd_cmd"]

DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
ANALYZE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "analyze_rs10p_decode.py")


def encoded_gain(value, upper):
    return uint_to_float(float_to_uint(value, 0.0, upper, 16), 0.0, upper, 16)


class DecodeMotor:
    def __init__(self, bus, motor_id, host_id=HOST_ID):
        self.bus = bus
        self.motor_id = motor_id
        self.host_id = host_id
        self.spec = SPECS[MODEL]
        self.can_watchdog_armed = False
        self.last_position = None
        self.last_velocity = 0.0
        self.last_torque = 0.0
        self.last_temp = 0.0
        self.last_fault = 0
        self.last_mode_status = 0
        self.last_feedback_time = None
        self.last_iq = None
        self.pre_position = None
        self.pre_mech_position = None

    def _send(self, comm_type, data16, data):
        self.bus.send(can.Message(arbitration_id=build_arbitration_id(comm_type, data16, self.motor_id),
                                  data=bytes(data), is_extended_id=True))

    def enable(self):
        self._send(COMM_ENABLE, self.host_id, bytes(8))

    def stop(self):
        self._send(COMM_STOP, self.host_id, bytes(8))

    def write_u8(self, index, value):
        data = bytearray(8)
        struct.pack_into("<H", data, 0, index)
        data[4] = value & 0xFF
        self._send(COMM_PARAMETER_WRITE, self.host_id, data)

    def write_u32(self, index, value):
        data = bytearray(8)
        struct.pack_into("<H", data, 0, index)
        struct.pack_into("<I", data, 4, value)
        self._send(COMM_PARAMETER_WRITE, self.host_id, data)

    def control(self, pos, kp, kd):
        s = self.spec
        data = struct.pack(">HHHH", float_to_uint(pos, s.p_min, s.p_max, 16), float_to_uint(0.0, s.v_min, s.v_max, 16),
                           float_to_uint(kp, 0.0, ENCODE_KP_MAX, 16), float_to_uint(kd, 0.0, ENCODE_KD_MAX, 16))
        self._send(COMM_OPERATION, float_to_uint(0.0, s.t_min, s.t_max, 16), data)

    def request_param(self, index):
        data = bytearray(8)
        struct.pack_into("<H", data, 0, index)
        self._send(COMM_PARAMETER_READ, self.host_id, data)

    def handle(self, msg):
        if msg is None or not msg.is_extended_id:
            return None
        comm_type, data16, destination = parse_arbitration_id(msg.arbitration_id)
        if destination != self.host_id or (data16 & 0xFF) != self.motor_id:
            return None
        payload = bytes(msg.data)
        if len(payload) < 8:
            return None
        if comm_type == COMM_FEEDBACK:
            s = self.spec
            raw_pos, raw_vel, raw_torque, raw_temp = struct.unpack(">HHHH", payload)
            self.last_position = uint_to_float(raw_pos, s.p_min, s.p_max, 16)
            self.last_velocity = uint_to_float(raw_vel, s.v_min, s.v_max, 16)
            self.last_torque = uint_to_float(raw_torque, s.t_min, s.t_max, 16)
            self.last_temp = raw_temp / 10.0
            self.last_fault = (data16 >> 8) & 0x3F
            self.last_mode_status = (data16 >> 14) & 0x03
            self.last_feedback_time = time.monotonic()
            return "feedback"
        if comm_type == COMM_PARAMETER_READ:
            index = int.from_bytes(payload[0:2], "little")
            value = None if data16 >> 8 else payload[4:8]
            if index == IQF_INDEX:
                self.last_iq = None if value is None else struct.unpack("<f", value)[0]
            return ("param", index, value)
        return None

    def pump(self, until, want=None):
        while True:
            remaining = until - time.monotonic()
            msg = self.bus.recv(timeout=max(0.0, remaining))
            got = self.handle(msg)
            if want is not None and want(got):
                return got
            if time.monotonic() >= until:
                return None

    def read_param(self, index, fmt="<f", timeout=0.2):
        self.request_param(index)
        got = self.pump(time.monotonic() + timeout,
                        want=lambda g: isinstance(g, tuple) and g[0] == "param" and g[1] == index)
        if got is None or got[2] is None:
            return None
        return struct.unpack(fmt, got[2])[0]

    def wait_feedback(self, timeout):
        return self.pump(time.monotonic() + timeout, want=lambda g: g == "feedback")


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Bench test: which MIT kp/kd decode range one RS10P uses (fixed low "
                                            "gains, 0.1 rad steps, about 8 s).", allow_abbrev=False)
    p.add_argument("--motor-id", type=lambda v: int(v, 0), required=True, help="17 or 22 only")
    p.add_argument("--model", choices=list(SPECS.keys()), required=True, help="Must be rs10p")
    p.add_argument("--channel", default=None, help="CAN channel of the bench adapter (default: the bus map's)")
    p.add_argument("--ambient-c", type=finite_float, default=None,
                   help=f"Room temperature in deg C; warns when the motor differs by more than {AMBIENT_WARN_C:g}")
    p.add_argument("--kd-hand", action="store_true",
                   help=f"kd-only run: 1 s baseline, then 8 s at kp 0 / kd {STEP_KD:g} while you swing the joint by hand "
                        "(about 0.5 to 1.5 rad/s); the motor only damps")
    p.set_defaults(interface=DEFAULT_INTERFACE, host_id=HOST_ID)
    args = p.parse_args(argv)
    args.phases = KD_HAND_PHASES if args.kd_hand else PHASES
    return args


def argument_problems(args):
    problems = []
    if args.motor_id not in ALLOWED_IDS:
        problems.append(f"--motor-id {args.motor_id} is not an RS10P (only {', '.join(map(str, ALLOWED_IDS))})")
    elif MOTOR_MODEL.get(args.motor_id) != MODEL:
        problems.append(f"ID {args.motor_id} is registered as {MOTOR_MODEL.get(args.motor_id)}, not {MODEL}")
    if args.model != MODEL:
        problems.append(f"--model {args.model} is not {MODEL}")
    return problems


def confirm(args):
    print(f"Motor: ID {args.motor_id}, RS10P, {args.channel}, on the bench with the flange free and nothing attached")
    print(f"Frames: kp/kd encoded with the SDK range 0-{ENCODE_KP_MAX:g} / 0-{ENCODE_KD_MAX:g}; "
          + "; ".join(f"{name} {dur:g} s kp {kp:g} kd {kd:g} target start{off:+g} rad"
                      for name, dur, kp, kd, off in args.phases))
    if args.kd_hand:
        print("kd-only run: after the baseline, swing the joint by hand, back and forth, until the run ends.")
    print(f"Stops: |torque| > {STOP_TORQUE_NM:g} N*m, |speed| > {STOP_SPEED_RAD_S:g} rad/s, "
          f"|pos - start| > {STOP_TRAVEL_RAD:g} rad, temp >= {STOP_TEMP_C:g} C, any fault, mode not running, "
          f"no feedback {FEEDBACK_TIMEOUT_S:g} s, {MAX_RUN_S:g} s total, hold torque > {HOLD_TORQUE_NM:g} N*m, "
          f"Ctrl-C; CAN watchdog {WATCHDOG_MS} ms")
    print(f"Start: refused unless |position| <= {MAX_START_RAD:g} rad")
    print("WARNING: Keep hands clear of the flange and keep the E-stop in reach.")
    if not sys.stdin.isatty():
        print("ERROR: Run this command in an interactive terminal.")
        return False
    try:
        input("Press Enter to start, or Ctrl-C to cancel: ")
    except (KeyboardInterrupt, EOFError):
        print("\nCancelled.")
        return False
    return True


def open_bus(args):
    return can.interface.Bus(channel=args.channel, interface=args.interface)


def fault_names(flags):
    return [name for bit, name in enumerate(FAULT_NAMES) if flags & (1 << bit)]


def number_text(value):
    return "nan" if value is None else f"{value:.6f}"


class CsvLog:
    def __init__(self, path, args, start, motor):
        self.rows = 0
        self.fh = open(path, "x")
        self.fh.write(f"# motor_id,{args.motor_id},model,{MODEL},encode_kp_max,{ENCODE_KP_MAX:g},encode_kd_max,"
                      f"{ENCODE_KD_MAX:g},kt_nm_per_arms,{KT_NM_PER_ARMS},start_rad,{start:.6f},start,"
                      f"{datetime.now().isoformat(timespec='seconds')},pre_pos_rad,{number_text(motor.pre_position)},"
                      f"pre_mech_pos_rad,{number_text(motor.pre_mech_position)}\n")
        self.fh.write(",".join(COLUMNS) + "\n")
        self.fh.flush()

    def write(self, t_s, phase, target, motor, kp_cmd, kd_cmd):
        iq = "" if motor.last_iq is None else f"{motor.last_iq:.4f}"
        self.fh.write(f"{t_s:.3f},{phase},{target:.6f},{motor.last_position:.6f},{motor.last_velocity:.5f},"
                      f"{motor.last_torque:.4f},{iq},{motor.last_temp:.1f},{motor.last_fault:02X},"
                      f"{motor.last_mode_status},{kp_cmd:.6f},{kd_cmd:.6f}\n")
        self.fh.flush()
        self.rows += 1

    def trailer(self, end_position, end_mech_position, reason):
        self.fh.write(f"# end_pos_rad,{number_text(end_position)},end_mech_pos_rad,{number_text(end_mech_position)}\n")
        self.fh.write(f"# ended,{reason}\n")
        self.fh.flush()

    def close(self):
        self.fh.close()


def feedback_problem(motor, start, phase, baseline):
    if motor.last_fault:
        return "fault", f"fault flags 0x{motor.last_fault:02X} ({', '.join(fault_names(motor.last_fault))})"
    if motor.last_mode_status != MODE_RUNNING:
        return "mode", f"motor left run mode (mode {motor.last_mode_status})"
    if motor.last_temp >= STOP_TEMP_C:
        return "temp", f"temperature {motor.last_temp:.1f} C reached {STOP_TEMP_C:g} C"
    if abs(motor.last_torque) > STOP_TORQUE_NM:
        return "torque", f"torque {motor.last_torque:+.3f} N*m above {STOP_TORQUE_NM:g}"
    if abs(motor.last_velocity) > STOP_SPEED_RAD_S:
        return "speed", f"speed {motor.last_velocity:+.2f} rad/s above {STOP_SPEED_RAD_S:g}"
    if abs(motor.last_position - start) > STOP_TRAVEL_RAD:
        return "travel", f"position {motor.last_position - start:+.3f} rad from start, above {STOP_TRAVEL_RAD:g}"
    if phase == "hold" and baseline is not None and abs(motor.last_torque - baseline) > HOLD_TORQUE_NM:
        return "hold_torque", (f"hold torque {motor.last_torque - baseline:+.3f} N*m from baseline, above "
                               f"{HOLD_TORQUE_NM:g} (the position field may decode differently)")
    return None


def mech_position_text(position, mech):
    if mech is None:
        return "0x7019 unread"
    text = f"0x7019 {mech:+.4f} rad, type-0x02 {position:+.4f} rad"
    if abs(position) > 0.05:
        text += f", ratio {mech / position:.3f}"
    return text


def pre_enable(motor):
    motor.stop()
    if motor.wait_feedback(0.3) is None:
        return None, ("no_feedback", "no type-0x02 reply to the stop frame")
    fault_reg = motor.read_param(FAULT_STA_INDEX, fmt="<I", timeout=0.3)
    print(f"Fault word 0x3022: {fault_word_text(fault_reg, MODEL)}")
    if fault_reg is None:
        print("WARNING: the 0x3022 fault word could not be read; continuing on the type-0x02 fault bits.")
    elif fault_reg:
        return None, ("start", f"fault word 0x3022 is 0x{fault_reg:08X} before enable")
    motor.pre_position = motor.last_position
    motor.pre_mech_position = motor.read_param(MECH_POS_INDEX, fmt="<f", timeout=0.3)
    print(f"Start position: {mech_position_text(motor.pre_position, motor.pre_mech_position)} (compared only)")
    start = motor.last_position
    if abs(start) > MAX_START_RAD:
        return None, ("start", f"start position {start:+.3f} rad is outside +/-{MAX_START_RAD:g} rad; turn the "
                               "flange near zero first")
    if motor.last_fault:
        return None, ("start", f"fault flags 0x{motor.last_fault:02X} before enable")
    if motor.last_temp >= STOP_TEMP_C:
        return None, ("start", f"motor already at {motor.last_temp:.1f} C")
    return start, None


def arm_watchdog(motor):
    counts = WATCHDOG_MS * CAN_TIMEOUT_COUNTS_PER_MS
    motor.write_u32(CAN_TIMEOUT_INDEX, counts)
    motor.can_watchdog_armed = True
    time.sleep(0.01)
    readback = motor.read_param(CAN_TIMEOUT_INDEX, fmt="<I", timeout=0.3)
    if readback != counts:
        return f"CAN watchdog 0x7028 read back {readback} after writing {counts}; nothing was enabled"
    print(f"CAN watchdog: {WATCHDOG_MS} ms (0x7028 = {counts}, not saved)")
    return None


def start_motor(motor, args):
    start, problem = pre_enable(motor)
    if problem:
        return None, problem
    if args.ambient_c is not None and abs(motor.last_temp - args.ambient_c) > AMBIENT_WARN_C:
        print(f"WARNING: motor {motor.last_temp:.1f} C differs from the ambient {args.ambient_c:g} C.")
    problem = arm_watchdog(motor)
    if problem:
        return None, ("watchdog", problem)
    motor.write_u8(RUN_MODE_INDEX, RUN_MODE_OPERATION)
    time.sleep(0.01)
    motor.enable()
    deadline = time.monotonic() + ENABLE_WAIT_S
    while time.monotonic() < deadline:
        motor.control(start, 0.0, 0.0)
        if motor.wait_feedback(1.0 / CYCLE_HZ) is not None and motor.last_mode_status == MODE_RUNNING:
            break
    if motor.last_mode_status != MODE_RUNNING:
        return None, ("mode", f"motor is not running after enable (mode {motor.last_mode_status})")
    if abs(motor.last_position - start) > MAX_START_RAD:
        return None, ("start", f"position moved to {motor.last_position:+.3f} rad on enable")
    return motor.last_position, None


def run_phases(motor, args, log_factory):
    start, problem = start_motor(motor, args)
    if problem:
        return problem, None
    log = log_factory(start)
    period = 1.0 / CYCLE_HZ
    t0 = time.monotonic()
    baseline = []
    for name, duration, kp, kd, offset in args.phases:
        target = start + offset
        kp_cmd = encoded_gain(kp, ENCODE_KP_MAX)
        kd_cmd = encoded_gain(kd, ENCODE_KD_MAX)
        phase_end = time.monotonic() + duration
        base = sum(baseline) / len(baseline) if baseline else None
        print(f"  {name}: target {target:+.3f} rad, kp {kp_cmd:.4f}, kd {kd_cmd:.4f}")
        while time.monotonic() < phase_end:
            tick = time.monotonic()
            if tick - t0 > MAX_RUN_S:
                return ("max_time", f"{MAX_RUN_S:g} s total reached"), log
            motor.control(target, kp, kd)
            motor.request_param(IQF_INDEX)
            motor.wait_feedback(period * 0.6)
            motor.pump(tick + period)
            now = time.monotonic()
            if now - max(motor.last_feedback_time, t0) > FEEDBACK_TIMEOUT_S:
                return ("feedback_timeout", f"no feedback for more than {FEEDBACK_TIMEOUT_S:g} s"), log
            log.write(now - t0, name, target, motor, kp_cmd, kd_cmd)
            if name == "baseline":
                baseline.append(motor.last_torque)
            problem = feedback_problem(motor, start, name, base)
            if problem:
                return problem, log
    return ("done", "all phases finished"), log


def guarded(label, action):
    try:
        return action()
    except BaseException as error:
        print(f"{label} failed: {error!r}")
        return None


def stop_motor(motor):
    sent = False
    for _ in range(STOP_REPEATS):
        if guarded("Stop frame", lambda: (motor.stop(), True)[1]):
            sent = True
        guarded("Stop wait", lambda: time.sleep(0.01))
    return sent


def ignore_cleanup_signals():
    saved = {}
    for signum in CLEANUP_SIGNALS:
        try:
            saved[signum] = signal.signal(signum, signal.SIG_IGN)
        except BaseException:
            pass
    return saved


def restore_signals(saved):
    for signum, handler in saved.items():
        if handler is not None:
            signal.signal(signum, handler)


def cleanup(motor, bus, log, reason):
    saved = ignore_cleanup_signals()
    try:
        stopped = stop_motor(motor)
        if log is not None:
            mech = guarded("0x7019 read", lambda: motor.read_param(MECH_POS_INDEX, fmt="<f", timeout=0.3))
            guarded("CSV trailer", lambda: log.trailer(motor.last_position, mech, reason[0]))
            print(f"End position: {mech_position_text(motor.last_position, mech)} (compared only)")
        if stopped:
            guarded("CAN watchdog reset", lambda: disarm_can_watchdog(motor))
        else:
            print("No stop frame was sent; the CAN watchdog stays armed so the motor stops by itself.")
        guarded("Bus shutdown", bus.shutdown)
        if log is not None:
            guarded("CSV close", log.close)
    finally:
        restore_signals(saved)


def main(argv=None):
    args = parse_args(argv)
    install_stop_signals()
    problems = argument_problems(args)
    if problems:
        print("Refused; nothing was sent:")
        for problem in problems:
            print(f"  {problem}")
        return 1
    args.channel = args.channel or channel_for_id(args.motor_id)
    if not confirm(args):
        return 1
    os.makedirs(DATA_DIR, exist_ok=True)
    out = os.path.join(DATA_DIR, f"id{args.motor_id}_{MODEL}_{datetime.now().strftime('%Y%m%dT%H%M%S')}.csv")
    if os.path.exists(out):
        print(f"ERROR: {out} already exists.")
        return 1
    bus = open_bus(args)
    motor = DecodeMotor(bus, args.motor_id, host_id=args.host_id)
    logs = []
    reason = ("setup", "not started")

    def open_log(start):
        logs.append(CsvLog(out, args, start, motor))
        return logs[-1]

    try:
        try:
            reason, _ = run_phases(motor, args, open_log)
        except KeyboardInterrupt:
            print()
            reason = ("interrupted", "Ctrl-C or stop signal")
        except Exception as error:
            reason = ("error", f"{error!r}")
            raise
    finally:
        cleanup(motor, bus, logs[-1] if logs else None, reason)
    print(f"Ended: {reason[1]}")
    if logs:
        print(f"Saved: {out} ({logs[-1].rows} rows)")
        print(f"Analyze: python3 {ANALYZE} {out}")
    return 0 if reason[0] == "done" else 1


if __name__ == "__main__":
    sys.exit(main())
