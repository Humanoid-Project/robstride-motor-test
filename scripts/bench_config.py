from robonex_sdk_py.robot.joints import MOTOR_BY_ID

JOINT_CONTROL_GAINS = {
    "hip_yaw": (100.0, 2.0),
    "hip_pitch": (100.0, 2.0),
    "hip_roll": (100.0, 2.0),
    "knee_pitch": (150.0, 4.0),
    "ankle_upper": (40.0, 2.0),
    "ankle_lower": (40.0, 2.0),
    "neck_pitch": (20.0, 1.0),
    "neck_yaw": (20.0, 1.0),
    "shoulder_pitch": (40.0, 2.0),
    "shoulder_roll": (40.0, 2.0),
    "shoulder_yaw": (40.0, 2.0),
    "elbow": (40.0, 2.0),
    "wrist_yaw": (10.0, 0.5),
}
DEFAULT_JOINT_POS = {
    1: 0.0,
    2: 0.13,
    3: 0.0,
    4: -0.23648024059811287,
    5: 0.23962121825843782,
    6: -0.22908552614940247,
    7: 0.0,
    8: -0.13,
    9: 0.0,
    10: 0.23648024059811287,
    11: -0.23962121825843782,
    12: 0.22908552614940247,
}
ARMATURE = {"rs02": 0.0042, "rs03": 0.02, "rs00": 0.001, "rs05": 0.0007, "rs10p": 0.00625}


def joint_type(motor_id):
    name = MOTOR_BY_ID[motor_id].hardware_name
    for side in ("left_", "right_"):
        if name.startswith(side):
            return name[len(side):]
    return name


def control_gains(motor_id):
    return JOINT_CONTROL_GAINS[joint_type(motor_id)]
