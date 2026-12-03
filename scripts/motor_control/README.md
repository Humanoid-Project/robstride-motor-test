# motor_control

## Structure

```text
motor_control/
├── README.md
├── set_motor_pose.py
└── set_motor_zero_pose.py
```

<br>

## motor_control

### `set_motor_pose.py`

| Command | Option | Default | Description |
| --- | --- | --- | --- |
| - | `--ids` | `legs` | Motors to move: IDs, groups or joint names; leg motors go to the policy default pose, head and arm motors to 0 rad; the two ankle motors of a leg only together |
| - | `--target-deg` | - | Per-motor target override in degrees, `ID=DEG`, inside that joint's limits |
| - | `--can-timeout-ms` | `1000` | Motor CAN watchdog (0x7028, not saved); `0` disables, at most `5000` |

```bash
# Example
python3 scripts/motor_control/set_motor_pose.py
python3 scripts/motor_control/set_motor_pose.py --ids left_leg
python3 scripts/motor_control/set_motor_pose.py --ids head
python3 scripts/motor_control/set_motor_pose.py --ids 26 --target-deg 26=-1.18
```

<br>

### `set_motor_zero_pose.py`

Same as `set_motor_pose.py`, but every selected motor goes to 0 rad and holds there.

| Command | Option | Default | Description |
| --- | --- | --- | --- |
| - | `--ids` | `legs` | Motors to move to 0 rad: IDs, groups or joint names |
| - | `--can-timeout-ms` | `1000` | Motor CAN watchdog (0x7028, not saved); `0` disables, at most `5000` |

```bash
# Example
python3 scripts/motor_control/set_motor_zero_pose.py --ids 1,3,4,7,9,10
python3 scripts/motor_control/set_motor_zero_pose.py --ids left_leg
```
