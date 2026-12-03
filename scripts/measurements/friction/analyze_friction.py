#!/usr/bin/env python3


import argparse
import glob
import os
import sys
from collections import defaultdict


def load_meta(path):
    meta = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            if not line.startswith("#"):
                break
            key, _, val = line[1:].partition(":")
            meta[key.strip()] = val.strip()
    return meta


def main():
    p = argparse.ArgumentParser(description="Summarize breakaway measurements.")
    p.add_argument("csv_files", nargs="+", help="CSV paths or glob patterns")
    args = p.parse_args()

    paths = []
    for pattern in args.csv_files:
        matched = sorted(glob.glob(pattern))
        paths.extend(matched if matched else [pattern])
    paths = list(dict.fromkeys(paths))

    groups = defaultdict(list)
    skipped = []
    for path in paths:
        if not os.path.isfile(path):
            skipped.append((path, "file not found"))
            continue
        meta = load_meta(path)
        if meta.get("stop_reason") != "movement_detected" or not meta.get("breakaway_mid_Nm"):
            skipped.append((path, f"stop_reason={meta.get('stop_reason', '?')}"))
            continue
        pose = meta.get("pose") or "current"
        if meta.get("hold_ids"):
            pose += f" hold {meta['hold_ids']}"
        key = (meta.get("motor_id"), meta.get("model"), pose, meta.get("sign"))
        groups[key].append({
            "path": path,
            "low": float(meta["breakaway_low_Nm"]),
            "high": float(meta["breakaway_high_Nm"]),
            "mid": float(meta["breakaway_mid_Nm"]),
        })

    if skipped:
        for path, reason in skipped:
            print(f"Skipped {os.path.basename(path)}: {reason}")

    if not groups:
        print("ERROR: No valid breakaway results.")
        return 1

    print(f"{'motor_id':>8} {'model':>6} {'pose':>16} {'sign':>5} {'n':>3} {'mean':>12} {'std':>10} "
          f"{'bracket range':>20}")
    summary = {}
    for (motor_id, model, pose, sign), entries in sorted(groups.items()):
        mids = [e["mid"] for e in entries]
        mean = sum(mids) / len(mids)
        std = (sum((m - mean) ** 2 for m in mids) / (len(mids) - 1)) ** 0.5 if len(mids) > 1 else 0.0
        lo = min(min(e["low"], e["high"]) for e in entries)
        hi = max(max(e["low"], e["high"]) for e in entries)
        summary[(motor_id, model, pose, sign)] = mean
        print(f"{motor_id:>8} {model:>6} {pose:>16} {sign:>5} {len(entries):>3} {mean:>+12.4f} {std:>10.4f} "
              f"[{lo:>+.3f}, {hi:>+.3f}]")
        for e in (entries if len(entries) > 1 else ()):
            print(f"    - {os.path.basename(e['path'])}: mid={e['mid']:+.4f}  "
                  f"bracket=[{min(e['low'], e['high']):+.3f}, {max(e['low'], e['high']):+.3f}]")

    if len({k[0] for k in summary}) > 1:
        print("Motor comparison by model, pose and sign:")
        by_model_sign = defaultdict(dict)
        for (motor_id, model, pose, sign), mean in summary.items():
            by_model_sign[(model, pose, sign)][motor_id] = mean
        for (model, pose, sign), per_motor in sorted(by_model_sign.items()):
            if len(per_motor) > 1:
                vals = list(per_motor.items())
                desc = ", ".join(f"ID{mid}={v:+.4f}" for mid, v in vals)
                spread = max(v for _, v in vals) - min(v for _, v in vals)
                print(f"  {model} {pose} sign={sign}: {desc} (range {spread:.4f} N*m)")

    by_motor = defaultdict(dict)
    for (motor_id, model, pose, sign), mean in summary.items():
        by_motor[(motor_id, pose)][sign] = mean
    for (motor_id, pose), per_sign in sorted(by_motor.items()):
        if "1" in per_sign and "-1" in per_sign:
            pos_v, neg_v = per_sign["1"], per_sign["-1"]
            asym = abs(abs(pos_v) - abs(neg_v))
            print(f"ID{motor_id} {pose} direction: positive={pos_v:+.4f}, negative={neg_v:+.4f}, "
                  f"magnitude difference={asym:.4f} N*m")

    return 0


if __name__ == "__main__":
    sys.exit(main())
