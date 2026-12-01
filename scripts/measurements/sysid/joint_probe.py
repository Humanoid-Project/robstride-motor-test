#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import can

THIS_FILE = Path(__file__).resolve()
DATA_DIR = THIS_FILE.parent / "data"
sys.path.insert(0, str(THIS_FILE.parents[1]))

from common import (
    DEFAULT_INTERFACE,
    HOST_ID,
    MOTOR_BY_ID,
    RATED_TORQUE,
    SPECS,
    Motor,
    add_can_timeout_option,
    can_timeout_problem,
    gain_problems,
    install_stop_signals,
    shutdown_motor,
)
from bench_config import control_gains
from motor_selection import ROBOT, ROBOT_MOTORS, format_ids, open_bus, pool_label
from motion_guard import (
    TimestampedFeedbackHub,
    add_foreign_readers_option,
    check_foreign_traffic,
    enable_checked,
    idle_motor_ids,
    masked_brake,
    runtime_stop_reason,
    safe_limits,
    stop_idle_motors,
    wrap_to_pi,
)

MAX_AMPLITUDE_RAD = 0.15
MAX_TARGET_SPEED = 3.0
MAX_DURATION_S = 120.0
LIMIT_MARGIN_RAD = math.radians(3.0)
BRAKE_S = 0.3
ROBOT_IDS = frozenset(joint.motor_id for joint in ROBOT_MOTORS)


def profile_offset(args, t):
    a = args.amplitude
    if args.profile == "step":
        cycle = 4.0 * args.hold
        phase = (t % cycle) / args.hold
        return (a, 0.0, -a, 0.0)[int(phase) % 4]
    if args.profile == "triangle":
        phase = (t / args.period + 0.25) % 1.0
        return a * (4.0 * phase - 1.0 if phase < 0.5 else 3.0 - 4.0 * phase)
    k = math.log(args.f1 / args.f0) / args.duration
    phase = 2.0 * math.pi * args.f0 * (math.exp(k * t) - 1.0) / k
    return a * math.sin(phase)


def peak_target_speed(args):
    if args.profile == "step":
        return 0.0
    if args.profile == "triangle":
        return 4.0 * args.amplitude / args.period
    return 2.0 * math.pi * args.f1 * args.amplitude


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Drive ONE motor of a hung robot through a small step, triangle or chirp around its "
                    "current position and log feedback at the command rate (system identification)."
    )
    parser.add_argument("--motor-id", type=lambda v: int(v, 0), required=True)
    parser.add_argument("--profile", choices=("step", "triangle", "chirp"), required=True)
    parser.add_argument("--amplitude", type=float, default=0.05, help="rad, at most %.2f" % MAX_AMPLITUDE_RAD)
    parser.add_argument("--duration", type=float, default=20.0, help="seconds, at most %.0f" % MAX_DURATION_S)
    parser.add_argument("--hold", type=float, default=1.0, help="step: seconds per level")
    parser.add_argument("--period", type=float, default=10.0, help="triangle: seconds per cycle")
    parser.add_argument("--f0", type=float, default=0.2, help="chirp: start frequency (Hz)")
    parser.add_argument("--f1", type=float, default=5.0, help="chirp: end frequency (Hz)")
    parser.add_argument("--rate", type=float, default=200.0, help="command/feedback rate (Hz), 50..250")
    parser.add_argument("--gain-scale", type=float, default=1.0,
                        help="fraction of the per-joint walking gains (kp, kd) from bench_config.py")
    parser.add_argument("--output", type=Path,
                        help="CSV path; default sysid/data/id<ID>_<model>_<profile>_<timestamp>.csv")
    add_foreign_readers_option(parser)
    add_can_timeout_option(parser)
    args = parser.parse_args(argv)
    if args.motor_id not in ROBOT_IDS:
        parser.error(f"unknown motor id {args.motor_id}; {pool_label()}")
    try:
        control_gains(args.motor_id)
    except KeyError:
        parser.error(f"motor id {args.motor_id} ({MOTOR_BY_ID[args.motor_id].hardware_name}) has no entry in "
                     "bench_config.JOINT_CONTROL_GAINS; add one first")
    for name in ("amplitude", "duration", "hold", "period", "f0", "f1", "rate", "gain_scale"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    if args.amplitude > MAX_AMPLITUDE_RAD:
        parser.error(f"--amplitude is capped at {MAX_AMPLITUDE_RAD} rad")
    if args.duration > MAX_DURATION_S:
        parser.error(f"--duration is capped at {MAX_DURATION_S:.0f} s")
    if args.gain_scale > 1.0:
        parser.error("--gain-scale must be at most 1.0")
    if args.f1 <= args.f0:
        parser.error("--f1 must be above --f0")
    if not 50.0 <= args.rate <= 250.0:
        parser.error("--rate must be 50..250 Hz (the measured per-motor CAN ceiling is ~250 Hz)")
    if args.profile == "step" and args.hold < 0.2:
        parser.error("--hold must be at least 0.2 s so each step settles before the next")
    if peak_target_speed(args) > MAX_TARGET_SPEED:
        parser.error(
            f"the profile's peak target speed {peak_target_speed(args):.2f} rad/s exceeds {MAX_TARGET_SPEED} rad/s; "
            "lower the amplitude or the frequency"
        )
    problem = can_timeout_problem(args)
    if problem:
        parser.error(problem)
    if not sys.stdin.isatty():
        parser.error("needs an interactive terminal for the confirmation")
    if args.output is None:
        stamp = datetime.now().strftime("%Y%m%dT%H%M%S")
        model = MOTOR_BY_ID[args.motor_id].motor_model
        args.output = DATA_DIR / f"id{args.motor_id}_{model}_{args.profile}_{stamp}.csv"
    args.output = args.output.expanduser().resolve()
    if args.output.exists():
        parser.error(f"{args.output} exists; recordings are never overwritten")
    args.feedback_timeout = 0.30
    args.overspeed = 4.0
    args.max_error_deg = 15.0
    args.max_temp = 70.0
    return args


def run(args):
    mid = args.motor_id
    joint = MOTOR_BY_ID[mid]
    model = joint.motor_model
    kp_full, kd_full = control_gains(mid)
    kp, kd = kp_full * args.gain_scale, kd_full * args.gain_scale
    step_torque = kp * args.amplitude
    limit = RATED_TORQUE[model]
    if step_torque > limit:
        raise SystemExit(
            f"kp {kp:g} x amplitude {args.amplitude:g} rad can demand {step_torque:.1f} N·m, above the "
            f"{model.upper()} continuous {limit:g} N·m; lower --amplitude or --gain-scale"
        )
    problems = gain_problems(SimpleNamespace(kp=kp, kd=kd), model)
    if problems:
        raise SystemExit("; ".join(problems))
    limits = safe_limits([mid], LIMIT_MARGIN_RAD)
    channel = joint.channel
    print(f"\nSystem-identification probe: ONE motor, ID {mid} ({joint.hardware_name}, {model.upper()}, {channel}).")
    print(f"  profile {args.profile}, amplitude {args.amplitude:.3f} rad ({math.degrees(args.amplitude):.1f} deg) "
          f"around the position at enable, {args.duration:.1f} s, {args.rate:.0f} Hz, kp {kp:g} kd {kd:g}")
    print(f"  worst-case PD torque demand {step_torque:.1f} N·m (continuous rating {limit:g} N·m)")
    print("  The robot must hang so that this joint moves freely; all other motors stay disabled.")
    print(f"  Stop frame first to the other {ROBOT.name} motors on {channel}: {format_ids(idle_motor_ids([mid]))}")
    print("  Ctrl-C brakes and stops. Keep the emergency stop within reach.")

    bus = motor = None
    enabled = []
    rows = []
    status = "aborted by an unexpected error"
    try:
        input("Press Enter to enable the motor and start, or Ctrl-C to cancel: ")
        check_foreign_traffic([mid], DEFAULT_INTERFACE, allow=args.allow_foreign_readers)
        bus = open_bus(channel, DEFAULT_INTERFACE)
        motor = Motor(bus, mid, SPECS[model], host_id=HOST_ID)
        hub = TimestampedFeedbackHub(bus, [motor], HOST_ID, channel=channel)
        stop_idle_motors({channel: bus}, [mid], HOST_ID)
        starts = enable_checked({mid: motor}, {channel: hub}, {mid: kp}, {mid: kd}, limits, args.can_timeout_ms,
                                enabled_out=enabled)
        center = starts[mid]
        lower, upper = limits[mid]
        if not (lower <= wrap_to_pi(center) - args.amplitude and wrap_to_pi(center) + args.amplitude <= upper):
            raise RuntimeError("the probe range around the current position leaves the safe joint range")
        period = 1.0 / args.rate
        started = time.monotonic()
        next_tick = started
        last_rx = None
        while True:
            now = time.monotonic()
            t = now - started
            if t >= args.duration:
                break
            hub.pump()
            target = center + profile_offset(args, t)
            reason = runtime_stop_reason({mid: motor}, {mid: target}, limits, now, args)
            if reason:
                raise RuntimeError("Safety stop: " + reason)
            rx = getattr(motor, "last_rx_kernel_time", None)
            wall = time.time()
            motor.control(pos=target, vel=0.0, kp=kp, kd=kd, torque=0.0)
            sent = time.monotonic()
            rows.append([round(t, 6), round(wall, 6), round((sent - now) * 1000.0, 3), round(target, 6),
                         motor.last_position, motor.last_velocity, motor.last_torque, motor.last_temp,
                         motor.last_fault, "" if rx is None else round(rx, 6), int(rx is not None and rx != last_rx)])
            last_rx = rx
            next_tick += period
            sleep = next_tick - time.monotonic()
            if sleep > 0.0:
                time.sleep(sleep)
            elif time.monotonic() - next_tick > period:
                next_tick = time.monotonic()
        status = "completed"
    except (KeyboardInterrupt, EOFError):
        status = "stopped by operator"
        print("\nStop requested.")
    except (RuntimeError, OSError, can.CanError) as error:
        status = str(error)
        print(f"\nStopped: {error}")
    finally:
        if bus is not None:
            stop_error = shutdown_motor(motor, bus, (masked_brake(kd_full, BRAKE_S),) if enabled else ())
            if motor is not None and stop_error is None:
                print(f"Stop frame sent to ID {mid}. The motor does not acknowledge it, so delivery is unconfirmed.")
            elif motor is not None:
                status = f"stop frame failed: ID {mid}: {stop_error}"
                print(f"WARNING: the stop frame failed for ID {mid}. The motor may still be enabled. "
                      "Cut power at the supply before approaching the robot.")
        if rows:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(["t_s", "wall_time", "send_ms", "target", "pos", "vel", "torque", "temp",
                                 "fault", "rx_kernel_time", "new_frame"])
                writer.writerows(rows)
            meta = {key: (str(value) if isinstance(value, Path) else value) for key, value in vars(args).items()}
            meta.update({"joint": joint.hardware_name, "model": model, "kp": kp, "kd": kd, "status": status,
                         "rows": len(rows)})
            args.output.with_name(args.output.stem + "_meta.json").write_text(json.dumps(meta, indent=2) + "\n")
            print(f"Wrote {len(rows)} rows to {args.output}")
    return 0 if status == "completed" else 1


def main(argv=None):
    args = parse_args(argv)
    install_stop_signals()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
