import contextlib
import math
import signal
import time
from pathlib import Path

import can

from common import (
    DEFAULT_INTERFACE,
    HOST_ID,
    JOINT_LIMITS_RAD,
    RUN_MODE_INDEX,
    RUN_MODE_OPERATION,
    SPECS,
    FeedbackHub,
    Motor,
    active_brake,
    arm_can_watchdog,
    channel_for_id,
)
from motor_selection import ROBOT_MOTORS
from robonex_sdk_py.robstride.motor import drain
from robonex_sdk_py.robstride.protocol import (
    COMM_ENABLE,
    COMM_OPERATION,
    COMM_PARAMETER_READ,
    COMM_PARAMETER_WRITE,
    COMM_SET_CAN_ID,
    COMM_SET_ZERO,
    COMM_STOP,
    parse_arbitration_id,
)

MODE_RUNNING = 2
SYS_NET = Path("/sys/class/net")
FOREIGN_TRAFFIC_WAIT_S = 0.5
FOREIGN_HAND_CHECK = "ps -eo pid,lstart,tty,args | grep -E 'python|candump|cansend' | grep -v grep"
FOREIGN_CONTROL_TYPES = {
    COMM_OPERATION: "MIT",
    COMM_ENABLE: "enable",
    COMM_STOP: "stop",
    COMM_SET_ZERO: "set zero",
    COMM_SET_CAN_ID: "set ID",
    COMM_PARAMETER_WRITE: "parameter write",
}
CLEANUP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
ENABLE_FEEDBACK_TIMEOUT_S = 0.3


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def safe_limits(motor_ids, margin_rad, limits=JOINT_LIMITS_RAD):
    result = {}
    for mid in motor_ids:
        lower, upper = limits[mid]
        inner = (lower + margin_rad, upper - margin_rad)
        if inner[0] >= inner[1]:
            raise ValueError(f"ID {mid}: limit margin is larger than the joint range")
        result[mid] = inner
    return result


def add_foreign_readers_option(parser):
    parser.add_argument("--allow-foreign-readers", action="store_true",
                        help="Start even when the CAN channel already carries traffic from another program; "
                             "warn instead of refusing")


def channel_packets(channel, sys_net=SYS_NET):
    statistics = Path(sys_net) / channel / "statistics"
    return tuple(int((statistics / name).read_text().strip()) for name in ("tx_packets", "rx_packets"))


def foreign_traffic_lines(motor_ids, interface=DEFAULT_INTERFACE, sys_net=SYS_NET, wait_s=FOREIGN_TRAFFIC_WAIT_S,
                          sleep=time.sleep):
    if interface != "socketcan":
        return []
    channels = sorted({channel_for_id(mid) for mid in motor_ids})
    channels = [channel for channel in channels if (Path(sys_net) / channel).exists()]
    if not channels:
        return []
    before = {}
    lines = []
    for channel in channels:
        try:
            before[channel] = channel_packets(channel, sys_net)
        except (OSError, ValueError) as error:
            lines.append(f"{channel}: cannot read tx/rx packet counters ({error})")
    sleep(wait_s)
    for channel, (tx0, rx0) in before.items():
        try:
            tx1, rx1 = channel_packets(channel, sys_net)
        except (OSError, ValueError) as error:
            lines.append(f"{channel}: cannot read tx/rx packet counters ({error})")
            continue
        if tx1 != tx0 or rx1 != rx0:
            lines.append(
                f"{channel}: {(tx1 - tx0) / wait_s:.0f} tx/s, {(rx1 - rx0) / wait_s:.0f} rx/s "
                "while this program has not opened it"
            )
    return lines


def check_foreign_traffic(motor_ids, interface=DEFAULT_INTERFACE, allow=False, sys_net=SYS_NET,
                          wait_s=FOREIGN_TRAFFIC_WAIT_S, sleep=time.sleep):
    lines = foreign_traffic_lines(motor_ids, interface, sys_net, wait_s, sleep)
    if not lines:
        return []
    text = (
        "CAN traffic before this program opened the bus (another program is using it):\n  "
        + "\n  ".join(lines)
        + f"\n  Find it by hand: {FOREIGN_HAND_CHECK}"
    )
    if not allow:
        raise RuntimeError(
            text + "\n  Stop that program first; --allow-foreign-readers runs anyway (bench use only)."
        )
    print("Warning: " + text + "\n  Continuing because of --allow-foreign-readers.")
    return lines


def idle_motor_ids(active_ids, pool=ROBOT_MOTORS):
    channels = {channel_for_id(mid) for mid in active_ids}
    return [joint.motor_id for joint in pool if joint.channel in channels and joint.motor_id not in active_ids]


def stop_idle_motors(buses, active_ids, host_id=HOST_ID, pool=ROBOT_MOTORS):
    stopped = []
    for joint in pool:
        if joint.motor_id in active_ids or joint.channel not in buses:
            continue
        Motor(buses[joint.channel], joint.motor_id, SPECS[joint.motor_model], host_id=host_id).stop()
        stopped.append(joint.motor_id)
    return stopped


class TimestampedFeedbackHub(FeedbackHub):
    last_pump_frames = 0
    total_frames = 0

    def __init__(self, bus, motors, host_id=HOST_ID, channel=None):
        super().__init__(bus, motors, host_id)
        self.channel = channel
        self.foreign_frames = {"reads": 0, "control": 0, "other": 0}
        self.foreign_control = None
        self.reader_warned = False

    def route(self, msg, now=None):
        motor = super().route(msg, now)
        if motor is None:
            self.classify_foreign(msg)
        return motor

    def classify_foreign(self, msg):
        if not msg.is_extended_id or getattr(msg, "is_error_frame", False):
            self.foreign_frames["other"] += 1
            return
        comm_type, _, target_id = parse_arbitration_id(msg.arbitration_id)
        motor = self.motors.get(target_id)
        if motor is not None and comm_type in FOREIGN_CONTROL_TYPES:
            self.foreign_frames["control"] += 1
            reason = (
                f"foreign {FOREIGN_CONTROL_TYPES[comm_type]} frame (comm type 0x{comm_type:02x}) to motor ID "
                f"{target_id} on {self.channel}: another program is commanding this motor"
            )
            if self.foreign_control is None:
                self.foreign_control = reason
            if getattr(motor, "foreign_control", None) is None:
                motor.foreign_control = reason
        elif motor is not None and comm_type == COMM_PARAMETER_READ:
            self.foreign_frames["reads"] += 1
            if not self.reader_warned:
                self.reader_warned = True
                print(
                    f"\nWarning: foreign parameter read (comm type 0x{comm_type:02x}) to motor ID {target_id} on "
                    f"{self.channel}: another program is polling the motors; the run continues"
                )
        else:
            self.foreign_frames["other"] += 1

    def pump(self, max_frames=512):
        now = time.monotonic()
        received = 0
        try:
            for _ in range(max_frames):
                msg = self.bus.recv(timeout=0.0)
                if msg is None:
                    return
                received += 1
                motor = self.route(msg, now)
                if motor is not None and getattr(motor, "last_feedback_time", None) == now:
                    motor.last_rx_kernel_time = msg.timestamp
        finally:
            self.last_pump_frames = received
            self.total_frames += received


def _enable_error(message, enabled_ids):
    error = RuntimeError(message)
    error.enabled_ids = enabled_ids
    return error


def enable_checked(motors, hubs, kp, kd, limits, can_timeout_ms, enabled_out=None):
    enabled_ids = enabled_out if enabled_out is not None else []
    starts = {}
    stop_errors = []
    for mid, motor in motors.items():
        try:
            motor.stop()
        except (OSError, can.CanError) as error:
            stop_errors.append(f"ID {mid}: {error}")
    if stop_errors:
        raise RuntimeError("Preflight stop failed: " + "; ".join(stop_errors))
    time.sleep(0.05)
    for hub in hubs.values():
        drain(hub.bus)

    for mid in sorted(motors):
        motor = motors[mid]
        hub = hubs[channel_for_id(mid)]
        if not arm_can_watchdog(motor, can_timeout_ms):
            raise RuntimeError(f"ID {mid}: CAN watchdog not armed")
        motor.write_param_u8(RUN_MODE_INDEX, RUN_MODE_OPERATION)
        time.sleep(0.005)
        motor.enable()
        enabled_ids.append(mid)
        start = hub.wait_for(mid, timeout=ENABLE_FEEDBACK_TIMEOUT_S)
        if start is None:
            raise _enable_error(f"ID {mid} has no type-0x02 feedback after enable", enabled_ids)
        lower, upper = limits[mid]
        if math.isfinite(start) and abs(start) > math.pi:
            raise _enable_error(
                f"ID {mid} type-0x02 position {math.degrees(start):+.3f}deg is outside "
                "-180..+180 deg; set zero_sta=1 (0x7029) on this motor",
                enabled_ids,
            )
        wrapped = wrap_to_pi(start) if math.isfinite(start) else start
        if not math.isfinite(start) or not lower <= wrapped <= upper:
            raise _enable_error(
                f"ID {mid} feedback is non-finite or outside the safe range after enable: "
                f"{math.degrees(start):+.3f}deg (wrap {math.degrees(wrapped):+.3f}deg)",
                enabled_ids,
            )
        starts[mid] = start
        motor.control(pos=start, vel=0.0, kp=kp[mid], kd=kd[mid], torque=0.0)
        deadline = time.monotonic() + ENABLE_FEEDBACK_TIMEOUT_S
        while motor.last_mode_status != MODE_RUNNING and time.monotonic() < deadline:
            if hub.wait_for(mid, timeout=max(0.0, deadline - time.monotonic())) is None:
                break
        if motor.last_mode_status != MODE_RUNNING:
            raise _enable_error(
                f"ID {mid} is not running after enable (mode {motor.last_mode_status}, expected {MODE_RUNNING})",
                enabled_ids,
            )
    return starts


def runtime_stop_reason(motors, commands, limits, now, stops):
    for mid, motor in motors.items():
        foreign = getattr(motor, "foreign_control", None)
        if foreign:
            return foreign
        if motor.last_feedback_time <= 0.0 or motor.last_position is None:
            return f"ID {mid} never received type-0x02 feedback"
        age = now - motor.last_feedback_time
        if age > stops.feedback_timeout:
            return f"ID {mid} feedback timeout ({age:.3f} s > {stops.feedback_timeout:.3f} s)"
        if motor.last_mode_status != MODE_RUNNING:
            return f"ID {mid} left run mode (mode {motor.last_mode_status})"
        if not all(math.isfinite(v) for v in (
            motor.last_position, motor.last_velocity, motor.last_torque, motor.last_temp
        )):
            return f"ID {mid} feedback contains NaN or infinity"
        if abs(motor.last_velocity) > stops.overspeed:
            return f"ID {mid} overspeed ({motor.last_velocity:+.3f} rad/s)"
        if motor.last_temp >= stops.max_temp:
            return f"ID {mid} overtemperature ({motor.last_temp:.1f} degC)"
        lower, upper = limits[mid]
        wrapped = wrap_to_pi(motor.last_position)
        if not lower <= wrapped <= upper:
            return (
                f"ID {mid} left the safe joint range ("
                f"{math.degrees(motor.last_position):+.2f}deg "
                f"wrap {math.degrees(wrapped):+.2f}deg, "
                f"allowed {math.degrees(lower):+.2f}..{math.degrees(upper):+.2f} deg)"
            )
        if mid in commands:
            error = wrap_to_pi(commands[mid] - motor.last_position)
            if abs(error) > math.radians(stops.max_error_deg):
                return f"ID {mid} tracking error is too large ({math.degrees(error):+.2f} deg)"
        if motor.last_fault:
            return f"ID {mid} reports fault flags 0x{int(motor.last_fault):02x} in its type-0x02 feedback"
    return None


@contextlib.contextmanager
def cleanup_signals_masked():
    previous = {signum: signal.signal(signum, signal.SIG_IGN) for signum in CLEANUP_SIGNALS}
    try:
        yield
    finally:
        for signum, handler in previous.items():
            if handler is not None:
                signal.signal(signum, handler)


def masked_brake(kd, duration=0.3):
    def brake(motor):
        with cleanup_signals_masked():
            active_brake(motor, duration=duration, kd=min(kd, motor.spec.kd_max))

    return brake
