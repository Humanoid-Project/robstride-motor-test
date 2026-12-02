import can

from robonex_sdk_py.robot.buses import DEFAULT_BUS_MAP, BusMapError, bus_map, bus_map_path
from robonex_sdk_py.robot.joints import GROUP_ID_RANGES, MOTOR_BY_HARDWARE_NAME, MOTOR_BY_ID
from robonex_sdk_py.robot.robots import get_robot

try:
    bus_map()
except BusMapError as error:
    raise SystemExit(f"ERROR: {error}") from None

ROBOT = get_robot("ver3")
ROBOT_MOTORS = tuple(MOTOR_BY_ID[motor_id] for motor_id in ROBOT.motor_ids)
GROUP_ALIASES = {
    "legs": ("left_leg", "right_leg"),
    "arms": ("left_arm", "right_arm"),
}
SELECTOR_NAMES = tuple(GROUP_ID_RANGES) + tuple(GROUP_ALIASES) + ("all",)
MOTOR_BY_NAME = {name: joint for name, joint in MOTOR_BY_HARDWARE_NAME.items() if joint in ROBOT_MOTORS}
SELECTOR_HELP = (
    "motor IDs, group names (" + ", ".join(SELECTOR_NAMES) + ") or joint names "
    "such as left_knee_pitch; space- or comma-separated"
)


class SelectionError(ValueError):
    pass


class BusOpenError(RuntimeError):
    def __init__(self, channel, reason):
        self.channel = channel
        self.reason = reason
        self.hint = ip_link_hint(channel)
        super().__init__(f"{channel}: open failed ({reason}); bring it up with: {self.hint}")


def format_ids(motor_ids):
    ids = sorted(motor_ids)
    runs = []
    for motor_id in ids:
        if runs and motor_id == runs[-1][1] + 1:
            runs[-1][1] = motor_id
        else:
            runs.append([motor_id, motor_id])
    return ", ".join(str(lo) if lo == hi else f"{lo}-{hi}" for lo, hi in runs)


def pool_label(pool=ROBOT_MOTORS):
    return f"{ROBOT.name} (IDs {format_ids(joint.motor_id for joint in pool)})"


def split_selectors(tokens):
    return [part.strip() for raw in tokens for part in str(raw).split(",") if part.strip()]


def parse_int(token):
    for base in (10, 0):
        try:
            return int(token, base)
        except ValueError:
            pass
    return None


def match_selector(token, pool):
    if token == "all":
        return tuple(pool)
    if token in GROUP_ALIASES or token in GROUP_ID_RANGES:
        groups = GROUP_ALIASES.get(token, (token,))
        matches = tuple(joint for joint in pool if joint.group in groups)
        if not matches:
            raise SelectionError(f"{token!r} has no motors on {pool_label(pool)}")
        return matches
    motor_id = parse_int(token)
    if motor_id is not None:
        joint = MOTOR_BY_ID.get(motor_id)
        if joint is None:
            raise SelectionError(f"ID {token} is not a registered RoboNex motor (known IDs {format_ids(MOTOR_BY_ID)})")
    else:
        joint = MOTOR_BY_NAME.get(token)
        if joint is None:
            raise SelectionError(f"unknown motor {token!r}; use {SELECTOR_HELP}")
    if joint not in pool:
        raise SelectionError(
            f"ID {joint.motor_id} ({joint.hardware_name}) is not part of {pool_label(pool)}"
        )
    return (joint,)


def resolve_motors(tokens):
    pool = ROBOT_MOTORS
    if not tokens:
        return tuple(pool)
    selected = {}
    for token in split_selectors(tokens):
        for joint in match_selector(token, pool):
            selected[joint.motor_id] = joint
    if not selected:
        raise SelectionError("no motors selected")
    return tuple(selected[motor_id] for motor_id in sorted(selected))


def motors_by_channel(motors):
    channels = {}
    for joint in sorted(motors, key=lambda joint: joint.motor_id):
        channels.setdefault(joint.channel, []).append(joint)
    return {channel: tuple(joints) for channel, joints in channels.items()}


def channel_groups(channel):
    return [group for group, mapped in bus_map().items() if mapped == channel]


def bus_map_summary():
    mapping = bus_map()
    overrides = {group: channel for group, channel in mapping.items() if DEFAULT_BUS_MAP.get(group) != channel}
    if not overrides:
        return "bus map : defaults (" + ", ".join(f"{g} {c}" for g, c in mapping.items()) + ")"
    changes = ", ".join(f"{group} -> {channel}" for group, channel in overrides.items())
    return f"bus map : {bus_map_path()} overrides {changes}"


def robot_summary():
    return f"robot   : {ROBOT.name}, IDs {format_ids(joint.motor_id for joint in ROBOT_MOTORS)}"


def ip_link_hint(channel):
    return f"sudo ip link set {channel} up type can bitrate 1000000"


def open_bus(channel, interface):
    try:
        return can.Bus(channel=channel, interface=interface)
    except (OSError, can.CanError) as error:
        raise BusOpenError(channel, error) from error
