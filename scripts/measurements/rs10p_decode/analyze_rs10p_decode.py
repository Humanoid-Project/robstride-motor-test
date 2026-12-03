#!/usr/bin/env python3
"""Fit the effective kp (and kd when the flange moved) of an rs10p_decode.py log and name the RS10P decode range.

kp_eff comes from two torque sources: the type-0x02 torque field, and iq (0x701A) * Kt. Kt is 3.73 N*m/Arms; whether
iqf is an RMS or a peak value is not known, so the iq ratio is printed with Kt and with Kt / sqrt(2). A ratio
kp_eff / kp_cmd near 1 means 0-500 / 0-5, near 10 means 0-5000 / 0-100, anything else is inconclusive.
"""

import argparse
import csv
import math
import sys

import numpy as np

STEP_PHASES = ("step_up", "step_back", "step_down", "step_return")
LOW_BAND = (0.5, 2.0)
HIGH_BAND = (5.0, 20.0)
KD_LOW_BAND = (0.5, 2.0)
KD_HIGH_BAND = (10.0, 40.0)
MIN_ERROR_RAD = 0.02
MOVED_SPREAD_RAD = 0.01
MOVED_PERCENTILES = (2.0, 98.0)
DEFAULT_KT = 3.73
BLOCK_ROWS = 20
KD_HAND_PHASE = "kd_hand"
KD_HAND_MIN_VEL_RMS = 0.2
BOOTSTRAP_DRAWS = 2000
CI_PERCENTILES = (0.5, 99.5)
SCALE_CHECK_RAD = 0.05
SCALE_TOLERANCE = 0.1
TURN_TOLERANCE_RAD = 0.05
VERDICT_LOW = "as encoded"
VERDICT_HIGH = "10x kp / 20x kd"
VERDICT_NONE = "inconclusive"
UNRESOLVED = "unresolved"
KD_TEXT = {VERDICT_LOW: "~1 (as encoded)", VERDICT_HIGH: "~20 (20x the encoded range)", VERDICT_NONE: "outside both bands",
           UNRESOLVED: "unresolved"}


def load(path):
    meta = {}
    rows = []
    with open(path) as fh:
        lines = [line for line in fh if line.strip()]
    for line in lines:
        if line.startswith("#"):
            parts = line[1:].strip().split(",")
            meta.update(dict(zip(parts[0::2], parts[1::2])))
    reader = csv.DictReader(line for line in lines if not line.startswith("#"))
    for row in reader:
        rows.append(row)
    return meta, rows


def column(rows, name):
    return np.array([float(r[name]) if r[name] != "" else math.nan for r in rows])


def meta_float(meta, key):
    try:
        value = float(meta[key])
    except (KeyError, ValueError):
        return None
    return value if math.isfinite(value) else None


def interval_class(ci, low, high):
    if ci is None:
        return UNRESOLVED
    lo, hi = ci
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo <= 0.0 <= hi:
        return UNRESOLVED
    a, b = sorted((abs(lo), abs(hi)))
    for name, (band_lo, band_hi) in ((VERDICT_LOW, low), (VERDICT_HIGH, high)):
        if band_lo <= a and b <= band_hi:
            return name
    if all(b < band_lo or a > band_hi for band_lo, band_hi in (low, high)):
        return VERDICT_NONE
    return UNRESOLVED


def phase_blocks(phases):
    blocks = []
    start = 0
    for i in range(1, len(phases) + 1):
        if i == len(phases) or phases[i] != phases[start]:
            for b in range(start, i, BLOCK_ROWS):
                blocks.append((phases[start], b, min(i, b + BLOCK_ROWS)))
            start = i
    return blocks


def bootstrap(a, y, phases, draws=BOOTSTRAP_DRAWS, seed=0):
    blocks = phase_blocks(phases)
    xtx = np.array([a[s:e].T @ a[s:e] for _, s, e in blocks])
    xty = np.array([a[s:e].T @ y[s:e] for _, s, e in blocks])
    rng = np.random.default_rng(seed)
    weights = np.zeros((draws, len(blocks)))
    for phase in dict.fromkeys(p for p, _, _ in blocks):
        members = [i for i, (p, _, _) in enumerate(blocks) if p == phase]
        picks = rng.integers(0, len(members), size=(draws, len(members)))
        for column_index, member in enumerate(members):
            weights[:, member] = (picks == column_index).sum(axis=1)
    lhs = np.einsum("dn,nij->dij", weights, xtx)
    rhs = np.einsum("dn,ni->di", weights, xty)
    ok = np.abs(np.linalg.det(lhs)) > 1e-12 * np.abs(np.linalg.det(xtx.sum(axis=0)))
    coef = np.linalg.solve(lhs[ok], rhs[ok][..., None])[..., 0]
    return coef


def fit(tau, kp_err, kd_vel, with_kd, phases):
    mask = np.isfinite(tau) & np.isfinite(kp_err) & np.isfinite(kd_vel)
    tau, kp_err, kd_vel, phases = tau[mask], kp_err[mask], kd_vel[mask], phases[mask]
    if len(tau) < 10:
        return None
    columns = [kp_err, -kd_vel] if with_kd else [kp_err]
    a = np.column_stack(columns + [np.ones_like(tau)])
    coef, *_ = np.linalg.lstsq(a, tau, rcond=None)
    pred = a @ coef
    ss_tot = float(np.sum((tau - tau.mean()) ** 2))
    r2 = 1.0 - float(np.sum((tau - pred) ** 2)) / ss_tot if ss_tot > 0 else math.nan
    draws = bootstrap(a, tau, list(phases))
    if len(draws) < BOOTSTRAP_DRAWS // 2:
        kp_ci = kd_ci = None
    else:
        kp_ci = tuple(float(v) for v in np.percentile(draws[:, 0], CI_PERCENTILES))
        kd_ci = tuple(float(v) for v in np.percentile(draws[:, 1], CI_PERCENTILES)) if with_kd else None
    return {"kp_ratio": float(coef[0]), "kd_ratio": float(coef[1]) if with_kd else None, "r2": r2,
            "n": int(len(tau)), "kp_ci": kp_ci, "kd_ci": kd_ci}


def scaled(f, factor):
    if f is None:
        return None
    out = dict(f)
    out["kp_ratio"] = f["kp_ratio"] * factor
    out["kp_ci"] = None if f["kp_ci"] is None else tuple(v * factor for v in f["kp_ci"])
    if f["kd_ratio"] is not None:
        out["kd_ratio"] = f["kd_ratio"] * factor
        out["kd_ci"] = None if f["kd_ci"] is None else tuple(v * factor for v in f["kd_ci"])
    return out


def kp_class(f):
    return UNRESOLVED if f is None else interval_class(f["kp_ci"], LOW_BAND, HIGH_BAND)


def moved_test(step_rows):
    spreads = []
    for phase in STEP_PHASES:
        pos = column([r for r in step_rows if r["phase"] == phase], "pos_rad")
        pos = pos[np.isfinite(pos)]
        if len(pos):
            lo, hi = np.percentile(pos, MOVED_PERCENTILES)
            spreads.append(float(hi - lo))
    spread = max(spreads) if spreads else 0.0
    return spread >= MOVED_SPREAD_RAD, spread


def position_scale(meta):
    checks = []
    for label, pos_key, mech_key in (("start", "pre_pos_rad", "pre_mech_pos_rad"),
                                     ("end", "end_pos_rad", "end_mech_pos_rad")):
        pos, mech = meta_float(meta, pos_key), meta_float(meta, mech_key)
        if pos is None or mech is None:
            checks.append((label, None, "not logged"))
            continue
        turns = round((mech - pos) / (2.0 * math.pi))
        offset = turns * 2.0 * math.pi
        if turns and abs(mech - offset - pos) > TURN_TOLERANCE_RAD:
            offset, turns = 0.0, 0
        if abs(pos) <= SCALE_CHECK_RAD:
            checks.append((label, None, f"not checked (|pos| {abs(pos):.3f} <= {SCALE_CHECK_RAD} rad)"))
            continue
        ratio = (mech - offset) / pos
        mismatch = abs(ratio - 1.0) > SCALE_TOLERANCE
        text = f"0x7019 / type-0x02 = {ratio:.3f}" + (f" after {turns:+d} turn(s)" if turns else "")
        checks.append((label, mismatch, text + (" -> SCALE MISMATCH" if mismatch else " (ok)")))
    return checks


def analyze_kd_hand(path):
    meta, rows = load(path)
    base_rows = [r for r in rows if r["phase"] == "baseline"]
    hand_rows = [r for r in rows if r["phase"] == KD_HAND_PHASE]
    result = {"meta": meta, "rows": len(rows), "ended": meta.get("ended"), "kd_ratio": None, "kd_ci": None,
              "r2": math.nan, "n": len(hand_rows), "vel_rms": 0.0, "verdict": UNRESOLVED, "note": ""}
    tau = column(hand_rows, "torque_nm")
    vel = column(hand_rows, "vel_rad_s")
    kd_vel = column(hand_rows, "kd_cmd") * vel
    mask = np.isfinite(tau) & np.isfinite(kd_vel)
    tau, vel, kd_vel = tau[mask], vel[mask], kd_vel[mask]
    if len(tau) < 10:
        result["note"] = "too few kd_hand rows"
        return result
    result["vel_rms"] = float(np.sqrt(np.mean(vel ** 2)))
    tau0 = float(np.nanmean(column(base_rows, "torque_nm"))) if base_rows else 0.0
    a = np.column_stack([-kd_vel, np.ones_like(tau)])
    y = tau - tau0
    coef, *_ = np.linalg.lstsq(a, y, rcond=None)
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    result["r2"] = 1.0 - float(np.sum((y - a @ coef) ** 2)) / ss_tot if ss_tot > 0 else math.nan
    result["kd_ratio"] = float(coef[0])
    draws = bootstrap(a, y, [KD_HAND_PHASE] * len(y))
    if len(draws) >= BOOTSTRAP_DRAWS // 2:
        result["kd_ci"] = tuple(float(v) for v in np.percentile(draws[:, 0], CI_PERCENTILES))
    if result["vel_rms"] < KD_HAND_MIN_VEL_RMS:
        result["note"] = (f"speed rms {result['vel_rms']:.2f} rad/s is below {KD_HAND_MIN_VEL_RMS:g}; "
                          "swing the joint faster")
        return result
    result["verdict"] = interval_class(result["kd_ci"], KD_LOW_BAND, KD_HIGH_BAND)
    if result["ended"] not in (None, "done"):
        result["note"] = f"run ended early ({result['ended']})"
    return result


def report_kd_hand(path):
    r = analyze_kd_hand(path)
    meta = r["meta"]
    print(f"File: {path} ({r['rows']} rows), motor ID {meta.get('motor_id', '?')}, kd-only run, "
          f"ended {r['ended'] or 'not recorded'}")
    print(f"Hand motion: {r['n']} rows, speed rms {r['vel_rms']:.2f} rad/s")
    if r["kd_ratio"] is not None:
        print(f"  type-0x02 torque: kd_eff/kd_cmd {r['kd_ratio']:.2f} 99% {ci_text(r['kd_ci'])} (R^2 {r['r2']:.3f})")
    print(f"Bands on |ratio| (whole 99 % interval inside): kd {KD_LOW_BAND[0]:g}-{KD_LOW_BAND[1]:g} -> as encoded, "
          f"{KD_HIGH_BAND[0]:g}-{KD_HIGH_BAND[1]:g} -> 20x the encoded range")
    print(f"KD VERDICT: {KD_TEXT[r['verdict']]}" + (f" ({r['note']})" if r["note"] else ""))
    return 0


def analyze(path, kt=DEFAULT_KT):
    meta, rows = load(path)
    base_rows = [r for r in rows if r["phase"] == "baseline"]
    step_rows = [r for r in rows if r["phase"] in STEP_PHASES]
    result = {"meta": meta, "rows": len(rows), "torque": None, "iq": None, "iq_peak": None, "moved": False,
              "spread": 0.0, "verdict": VERDICT_NONE, "kd": "not tested", "note": "", "scale": position_scale(meta),
              "ended": meta.get("ended")}
    if not step_rows:
        result["note"] = "no step rows (the run stopped before the steps)"
        return result
    tau = column(step_rows, "torque_nm")
    iq = column(step_rows, "iq_a")
    err = column(step_rows, "target_rad") - column(step_rows, "pos_rad")
    vel = column(step_rows, "vel_rad_s")
    kp_err = column(step_rows, "kp_cmd") * err
    kd_vel = column(step_rows, "kd_cmd") * vel
    phases = np.array([r["phase"] for r in step_rows])
    if np.nanmax(np.abs(err)) < MIN_ERROR_RAD:
        result["note"] = f"position error stayed below {MIN_ERROR_RAD} rad; too little excitation"
        return result
    moved, spread = moved_test(step_rows)
    result["moved"], result["spread"] = moved, spread
    tau0 = float(np.nanmean(column(base_rows, "torque_nm"))) if base_rows else 0.0
    iq_base = column(base_rows, "iq_a") if base_rows else np.array([])
    iq0 = float(np.nanmean(iq_base)) if np.isfinite(iq_base).any() else 0.0
    result["torque"] = fit(tau - tau0, kp_err, kd_vel, moved, phases)
    if np.isfinite(iq).sum() >= 10:
        result["iq"] = fit(kt * (iq - iq0), kp_err, kd_vel, moved, phases)
        result["iq_peak"] = scaled(result["iq"], 1.0 / math.sqrt(2.0))
    notes = []
    if result["ended"] is None:
        notes.append("end reason not recorded")
    elif result["ended"] != "done":
        notes.append(f"run ended early ({result['ended']})")
    if any(mismatch for _, mismatch, _ in result["scale"]):
        result["note"] = "; ".join(notes + ["position scale mismatch between 0x7019 and type 0x02"])
        return result
    t_verdict = kp_class(result["torque"])
    if t_verdict not in (VERDICT_LOW, VERDICT_HIGH):
        result["note"] = "; ".join(notes + [f"torque-field kp interval is {t_verdict}"])
        return result
    i_classes = [kp_class(result["iq"]), kp_class(result["iq_peak"])]
    bands = {c for c in i_classes if c in (VERDICT_LOW, VERDICT_HIGH)}
    if len(bands) == 1:
        i_verdict = bands.pop()
    elif bands or VERDICT_NONE in i_classes:
        i_verdict = VERDICT_NONE
    else:
        i_verdict = UNRESOLVED
    if result["iq"] is None:
        notes.append("torque field only (no iq rows)")
    elif i_verdict == UNRESOLVED:
        notes.append("torque field only (iq interval too wide)")
    elif i_verdict != t_verdict:
        result["note"] = "; ".join(notes + [f"torque field says {t_verdict}, iq says {i_verdict}"])
        return result
    if moved and result["torque"]["kd_ci"] is not None:
        kd_class = interval_class(result["torque"]["kd_ci"], KD_LOW_BAND, KD_HIGH_BAND)
        result["kd"] = KD_TEXT[kd_class]
        if kd_class in (VERDICT_LOW, VERDICT_HIGH) and kd_class != t_verdict:
            result["note"] = "; ".join(notes + [f"kp says {t_verdict}, kd says {kd_class} (mixed decode?)"])
            return result
    else:
        result["kd"] = "not tested (the flange did not move)"
    result["verdict"] = t_verdict
    result["note"] = "; ".join(notes)
    return result


def ci_text(ci):
    return "-" if ci is None else f"[{ci[0]:.2f}, {ci[1]:.2f}]"


def fmt_fit(label, f):
    if f is None:
        return f"  {label}: no fit"
    sign = "+" if f["kp_ratio"] >= 0 else "-"
    kd = "" if f["kd_ratio"] is None else f", kd_eff/kd_cmd {f['kd_ratio']:.2f} 99% {ci_text(f['kd_ci'])}"
    return (f"  {label}: kp_eff/kp_cmd {f['kp_ratio']:.2f} 99% {ci_text(f['kp_ci'])} (sign {sign}){kd} "
            f"(R^2 {f['r2']:.3f}, n {f['n']})")


def main(argv=None):
    p = argparse.ArgumentParser(description="Name the RS10P kp/kd decode range from an rs10p_decode.py CSV.",
                                allow_abbrev=False)
    p.add_argument("csv")
    p.add_argument("--kt", type=float, default=DEFAULT_KT, help="Torque constant in N*m/Arms at the output")
    args = p.parse_args(argv)
    if any(row["phase"] == KD_HAND_PHASE for row in load(args.csv)[1]):
        return report_kd_hand(args.csv)
    r = analyze(args.csv, args.kt)
    meta = r["meta"]
    print(f"File: {args.csv} ({r['rows']} rows), motor ID {meta.get('motor_id', '?')}, "
          f"start {meta.get('start_rad', '?')} rad, ended {r['ended'] or 'not recorded'}")
    for label, _, text in r["scale"]:
        print(f"Position scale at {label}: {text}")
    print(f"Flange moved: {'yes' if r['moved'] else 'no'} (largest 2-98 % position spread in a step phase "
          f"{r['spread']:.4f} rad; kd fitted only when it moved)")
    print(fmt_fit("type-0x02 torque", r["torque"]))
    print(fmt_fit(f"iq * Kt ({args.kt:g}, iq as RMS)", r["iq"]))
    print(fmt_fit(f"iq * Kt/sqrt(2) ({args.kt / math.sqrt(2):.2f}, iq as peak)", r["iq_peak"]))
    print(f"Bands on |ratio| (whole 99 % interval inside): kp {LOW_BAND[0]:g}-{LOW_BAND[1]:g} -> {VERDICT_LOW}, "
          f"{HIGH_BAND[0]:g}-{HIGH_BAND[1]:g} -> {VERDICT_HIGH}; kd {KD_LOW_BAND[0]:g}-{KD_LOW_BAND[1]:g} or "
          f"{KD_HIGH_BAND[0]:g}-{KD_HIGH_BAND[1]:g}")
    print(f"KD: {r['kd']}")
    print(f"VERDICT: {r['verdict']}" + (f" ({r['note']})" if r["note"] else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
