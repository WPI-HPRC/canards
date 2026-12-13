#!/usr/bin/env python3
"""Multi-point +-15 deg actuator characterization & repeatability suite over COM5.

Runs:
  1. 10-amplitude simultaneous sweep (1.5 .. 15.0 deg -> 20 +- points + 0)
  2. 4 extra simultaneous +-15 deg repeats (5 total simultaneous +-15 deg runs)
  3. 1 solo +-15 deg step per channel (CH1..CH4) to isolate concurrent vs solo
"""
import argparse
import csv
import math
import statistics
import sys
import time
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import serial
import servo_step_individual as s


def linfit(xs: list[float], ys: list[float]) -> tuple[float, float, float, float]:
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx if sxx > 0 else 0.0
    intercept = my - slope * mx
    resids = [y - (slope * x + intercept) for x, y in zip(xs, ys)]
    sst = sum((y - my) ** 2 for y in ys)
    r2 = 1.0 - (sum(r * r for r in resids) / sst) if sst > 0 else 1.0
    max_err = max(abs(r) for r in resids)
    return slope, intercept, r2, max_err

# VehicleConfig::kServoConfig nominal calibration (for pulse width & slope ref)
NOMINAL_CFG = {
    1: {"zero": 106.803, "center_us": 1477.3, "us_per_deg": -18.59},
    2: {"zero": 33.530, "center_us": 1386.3, "us_per_deg": -18.98},
    3: {"zero": 286.039, "center_us": 1451.3, "us_per_deg": -20.13},
    4: {"zero": 342.923, "center_us": 1487.3, "us_per_deg": -20.06},
}


def run_step(ser: serial.Serial, deg: float, ch: int = 0) -> list[str]:
    ser.reset_input_buffer()
    cmd = f"servostep {deg:g}\n" if ch == 0 else f"servostep {deg:g} {ch}\n"
    ser.write(cmd.encode("ascii"))
    ser.flush()

    lines: list[str] = []
    t_end = time.monotonic() + 8.0
    started = False
    while time.monotonic() < t_end:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        lines.append(line)
        if line.startswith("#STEPSTART"):
            started = True
        elif line.startswith("#STEPDONE"):
            break
    if not started or not any(l.startswith("#STEPDONE") for l in lines):
        raise RuntimeError(f"Incomplete servostep {deg} ch={ch} ({len(lines)} lines)")
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--out-dir", default="canards/logs/char_15deg")
    ap.add_argument("--repeats-15", type=int, default=5)
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    amps = [1.5, 3.0, 4.5, 6.0, 7.5, 9.0, 10.5, 12.0, 13.3, 15.0]
    sweep_points = []  # (ch, run_tag, cmd_deg, pulse_us, meas_abs_deg, meas_rel_deg, valid)

    sim_15_metrics = {ch: [] for ch in [1, 2, 3, 4]}
    solo_15_metrics = {}

    with serial.Serial(args.port, 115200, timeout=0.2) as ser:
        boot = s.wait_for_flight_ready(ser)
        print(f"Connected {args.port} @ 115200 ({len(boot)} boot lines)")

        # 1. 10-amplitude simultaneous sweep (+-1.5 .. +-15.0 deg = 20 non-zero points)
        for amp in amps:
            tag = f"sim_{amp:.1f}deg".replace(".", "p")
            lines = run_step(ser, amp, ch=0)
            (out_dir / f"{tag}.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
            for ch in [1, 2, 3, 4]:
                res = s.analyze_capture(lines, ch)
                cfg = NOMINAL_CFG[ch]
                sweep_points.append((ch, tag, +amp, cfg["center_us"] + amp * cfg["us_per_deg"],
                                     res["base_deg"] + res["pos_ss_deg"], res["pos_ss_deg"],
                                     res["valid_rows"] == res["total_rows"]))
                sweep_points.append((ch, tag, -amp, cfg["center_us"] - amp * cfg["us_per_deg"],
                                     res["base_deg"] + res["neg_ss_deg"], res["neg_ss_deg"],
                                     res["valid_rows"] == res["total_rows"]))
                if amp == 15.0:
                    sim_15_metrics[ch].append(res)
            print(f"  sweep +- {amp:4.1f} deg done")
            time.sleep(0.25)

        # 2. Extra simultaneous +-15 deg repeats
        for rep in range(2, args.repeats_15 + 1):
            tag = f"sim_15p0deg_rep{rep}"
            lines = run_step(ser, 15.0, ch=0)
            (out_dir / f"{tag}.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
            for ch in [1, 2, 3, 4]:
                sim_15_metrics[ch].append(s.analyze_capture(lines, ch))
            print(f"  simultaneous +-15.0 deg repeat {rep}/{args.repeats_15} done")
            time.sleep(0.25)

        # 3. Solo +-15 deg for each channel
        for ch in [1, 2, 3, 4]:
            tag = f"solo_15p0deg_ch{ch}"
            lines = run_step(ser, 15.0, ch=ch)
            (out_dir / f"{tag}.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
            solo_15_metrics[ch] = s.analyze_capture(lines, ch)
            print(f"  solo CH{ch} +-15.0 deg done")
            time.sleep(0.25)

    # Save 20-point calibration CSV
    csv_path = out_dir / "calibration_20pt.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["ch", "run_tag", "cmd_deg", "pulse_us", "meas_abs_deg", "meas_rel_deg", "all_valid"])
        for row in sweep_points:
            w.writerow(row)

    print("\n=== 20-Point Sweep Calibration Fit ([-15, +15] deg, simultaneous) ===")
    for ch in [1, 2, 3, 4]:
        pts = [r for r in sweep_points if r[0] == ch]
        xs = [float(r[2]) for r in pts]
        ys = [float(r[5]) for r in pts]
        abs_ys = [float(r[4]) for r in pts]
        pus = [float(r[3]) for r in pts]
        # Fit meas_rel_deg = gain * cmd_deg + intercept
        gain, offset, r2, max_err = linfit(xs, ys)
        # Fit pulse_us vs abs_deg -> true us_per_deg and zeroAngle
        slope_us_per_deg, intercept_us, _, _ = linfit(abs_ys, pus)
        true_zero_deg = (NOMINAL_CFG[ch]["center_us"] - intercept_us) / slope_us_per_deg
        print(
            f"CH{ch}: meas={gain:.4f}*cmd {offset:+.3f} deg | R^2={r2:.6f} max_err={max_err:.3f} deg | "
            f"fit zero={true_zero_deg:.3f} deg (cfg {NOMINAL_CFG[ch]['zero']:.3f}), "
            f"fit us/deg={slope_us_per_deg:.2f} (cfg {NOMINAL_CFG[ch]['us_per_deg']:.2f})"
        )
        line_str = "   points (cmd -> rel): " + ", ".join(
            f"{c:+.1f}->{m:+.2f}" for c, m in sorted(zip(xs, ys))
        )
        print(line_str)

    print(f"\n=== Simultaneous +-15 deg Repeatability (N={args.repeats_15}) vs Solo +-15 deg ===")
    for ch in [1, 2, 3, 4]:
        runs = sim_15_metrics[ch]
        pos = [r["pos_ss_deg"] for r in runs]
        neg = [r["neg_ss_deg"] for r in runs]
        ret = [r["end_zero_deg"] for r in runs]
        d_p = [r["edge_pos"]["dead_10_ms"] for r in runs if r["edge_pos"] and r["edge_pos"]["dead_10_ms"] is not None]
        d_n = [r["edge_neg"]["dead_10_ms"] for r in runs if r["edge_neg"] and r["edge_neg"]["dead_10_ms"] is not None]
        tau_p = [r["edge_pos"]["tau_ms"] for r in runs if r["edge_pos"] and r["edge_pos"]["tau_ms"] is not None]
        tau_n = [r["edge_neg"]["tau_ms"] for r in runs if r["edge_neg"] and r["edge_neg"]["tau_ms"] is not None]
        slew_p = [r["edge_pos"]["peak_slew_dps"] for r in runs if r["edge_pos"]]
        slew_n = [r["edge_neg"]["peak_slew_dps"] for r in runs if r["edge_neg"]]

        sr = solo_15_metrics[ch]
        se_p = sr["edge_pos"] or {}
        se_n = sr["edge_neg"] or {}
        print(
            f"CH{ch} sim(N={len(runs)}): +15={statistics.mean(pos):+.2f}+/-{statistics.stdev(pos):.2f} deg, "
            f"-15={statistics.mean(neg):+.2f}+/-{statistics.stdev(neg):.2f} deg, "
            f"zero={statistics.mean(ret):+.3f} deg | "
            f"dead10 +{statistics.mean(d_p):.1f}/-{statistics.mean(d_n):.1f} ms | "
            f"tau +{statistics.mean(tau_p):.1f}/-{statistics.mean(tau_n):.1f} ms | "
            f"slew +{statistics.mean(slew_p):.0f}/-{statistics.mean(slew_n):.0f} deg/s"
        )
        print(
            f"CH{ch} solo(N=1): +15={sr['pos_ss_deg']:+.2f} deg, -15={sr['neg_ss_deg']:+.2f} deg, "
            f"zero={sr['end_zero_deg']:+.3f} deg | "
            f"dead10 +{se_p.get('dead_10_ms', 0):.1f}/-{se_n.get('dead_10_ms', 0):.1f} ms | "
            f"tau +{se_p.get('tau_ms', 0):.1f}/-{se_n.get('tau_ms', 0):.1f} ms | "
            f"slew +{se_p.get('peak_slew_dps', 0):.0f}/-{se_n.get('peak_slew_dps', 0):.0f} deg/s"
        )


if __name__ == "__main__":
    main()
