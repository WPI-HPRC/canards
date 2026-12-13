#!/usr/bin/env python3
"""Run per-channel `servostep <deg> <1..4>` captures over COM5 at 115200 baud
and compare single-servo vs simultaneous actuator travel, dead-time, tau, slew,
and return hysteresis.
"""
import argparse
import sys
import time
from pathlib import Path

PIO_SITE = Path.home() / ".platformio" / "penv" / "Lib" / "site-packages"
if PIO_SITE.exists() and str(PIO_SITE) not in sys.path:
    sys.path.append(str(PIO_SITE))

import serial


def wrap180(delta: float) -> float:
    return (delta + 180.0) % 360.0 - 180.0


def wait_for_flight_ready(ser: serial.Serial, timeout_s: float = 15.0) -> list[str]:
    boot_lines: list[str] = []
    t_end = time.monotonic() + timeout_s
    last_rx = time.monotonic()
    saw_mode = False
    while time.monotonic() < t_end:
        raw = ser.readline()
        if raw:
            line = raw.decode("utf-8", errors="replace").strip()
            last_rx = time.monotonic()
            if line:
                boot_lines.append(line)
            if line == "mode: flight":
                saw_mode = True
                break
            if line.startswith("$D,"):
                # Already booted and streaming $D lines in Flight mode.
                saw_mode = True
                break
        else:
            if saw_mode and (time.monotonic() - last_rx) > 0.5:
                break
            # Probe gently with an empty newline after 2s in case board booted earlier
            if len(boot_lines) == 0 and (time.monotonic() - last_rx) > 2.0:
                break
    return boot_lines


def run_single_channel(ser: serial.Serial, deg: float, ch: int, log_path: Path) -> list[str]:
    ser.reset_input_buffer()
    cmd = f"servostep {deg:g} {ch}\n"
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
        raise RuntimeError(f"CH{ch}: incomplete servostep capture ({len(lines)} lines)")
    log_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return lines


def analyze_capture(lines: list[str], ch: int) -> dict:
    # Format: #STEP,<t_us>,<cmd_deg>,<enc_mask>,<enc0>,<enc1>,<enc2>,<enc3>,<cyc_us>
    rows = []
    for line in lines:
        if not line.startswith("#STEP,"):
            continue
        parts = line.split(",")
        if len(parts) < 9:
            continue
        t_us = int(parts[1])
        cmd_deg = float(parts[2])
        mask = int(parts[3])
        encs = [float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])]
        cyc_us = int(parts[8])
        rows.append((t_us, cmd_deg, mask, encs[ch - 1], cyc_us))

    if not rows:
        return {"ch": ch, "error": "no #STEP rows"}

    bit = 1 << (ch - 1)
    valid_count = sum(1 for r in rows if (r[2] & bit) != 0)
    if valid_count == 0:
        return {"ch": ch, "valid_rows": 0, "total_rows": len(rows), "error": "encoder invalid (mask bit 0)"}

    # Unwrap time relative to first sample (32-bit micros wraps every ~71 min)
    t0 = rows[0][0]
    ts_ms = [((r[0] - t0) & 0xFFFFFFFF) * 1e-3 for r in rows]
    cmds = [r[1] for r in rows]
    raw_angs = [r[3] for r in rows]

    # Baseline from initial phase where cmd ~ 0 (first 40 rows)
    init_angs = [a for c, a in zip(cmds[:60], raw_angs[:60]) if abs(c) < 1e-3]
    base_ang = init_angs[0] if init_angs else raw_angs[0]
    if init_angs:
        # Mean via wrap180 around first sample
        base_ang = init_angs[0] + sum(wrap180(a - init_angs[0]) for a in init_angs) / len(init_angs)

    angs = [wrap180(a - base_ang) for a in raw_angs]

    # Identify segments by command sign
    pos_cmd = max(cmds)
    neg_cmd = min(cmds)
    pos_idxs = [i for i, c in enumerate(cmds) if c > 0.5 * pos_cmd]
    neg_idxs = [i for i, c in enumerate(cmds) if c < 0.5 * neg_cmd]

    # Try both signs in case servo polarity flips direction vs encoder
    pos_vals = [angs[i] for i in pos_idxs]
    neg_vals = [angs[i] for i in neg_idxs]
    pos_peak = max(pos_vals, key=abs) if pos_vals else 0.0
    neg_peak = max(neg_vals, key=abs) if neg_vals else 0.0

    # Steady-state plateau (last 20 samples of +cmd and -cmd phases)
    pos_ss = sum(pos_vals[-20:]) / len(pos_vals[-20:]) if len(pos_vals) >= 20 else pos_peak
    neg_ss = sum(neg_vals[-20:]) / len(neg_vals[-20:]) if len(neg_vals) >= 20 else neg_peak

    # Final return-to-zero resting offset (last 20 samples)
    end_zero = sum(angs[-20:]) / len(angs[-20:])

    # Edge 0: 0 -> +cmd
    def edge_metrics(start_idx: int, end_idx: int, start_val: float, target_val: float):
        span = target_val - start_val
        if abs(span) < 0.5 or start_idx >= end_idx:
            return None
        t_cmd = ts_ms[start_idx]
        t_10 = t_63 = t_90 = None
        for i in range(start_idx, end_idx):
            frac = (angs[i] - start_val) / span
            if t_10 is None and frac >= 0.10:
                t_10 = ts_ms[i] - t_cmd
            if t_63 is None and frac >= 0.632:
                t_63 = ts_ms[i] - t_cmd
            if t_90 is None and frac >= 0.90:
                t_90 = ts_ms[i] - t_cmd
        max_rate = 0.0
        for i in range(start_idx + 1, end_idx):
            dt_s = (ts_ms[i] - ts_ms[i - 1]) * 1e-3
            if dt_s > 0:
                rate = abs(angs[i] - angs[i - 1]) / dt_s
                if rate > max_rate:
                    max_rate = rate
        return {
            "dead_10_ms": t_10,
            "t_63_ms": t_63,
            "tau_ms": (t_63 - t_10) if (t_63 is not None and t_10 is not None) else None,
            "t_90_ms": t_90,
            "peak_slew_dps": max_rate,
        }

    e0 = None
    if pos_idxs:
        s0 = pos_idxs[0]
        e0_end = pos_idxs[-1] + 1
        start_val = sum(angs[max(0, s0 - 10):s0]) / max(1, min(10, s0))
        e0 = edge_metrics(s0, e0_end, start_val, pos_ss)

    e2 = None
    if neg_idxs:
        s2 = neg_idxs[0]
        e2_end = neg_idxs[-1] + 1
        start_val = sum(angs[max(0, s2 - 10):s2]) / max(1, min(10, s2))
        e2 = edge_metrics(s2, e2_end, start_val, neg_ss)

    return {
        "ch": ch,
        "valid_rows": valid_count,
        "total_rows": len(rows),
        "base_deg": base_ang,
        "pos_ss_deg": pos_ss,
        "pos_peak_deg": pos_peak,
        "neg_ss_deg": neg_ss,
        "neg_peak_deg": neg_peak,
        "end_zero_deg": end_zero,
        "edge_pos": e0,
        "edge_neg": e2,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--deg", type=float, default=10.0)
    ap.add_argument("--channels", type=int, nargs="+", default=[1, 2, 3, 4])
    ap.add_argument("--out-dir", default="canards/logs")
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    with serial.Serial(args.port, 115200, timeout=0.2) as ser:
        boot = wait_for_flight_ready(ser)
        print(f"Connected {args.port} @ 115200 ({len(boot)} boot lines; tail={boot[-2:] if boot else []})")

        results = []
        for ch in args.channels:
            log_path = out_dir / f"servo_step_{int(round(args.deg))}_ch{ch}.txt"
            print(f"Running servostep {args.deg:g} {ch} -> {log_path} ...")
            lines = run_single_channel(ser, args.deg, ch, log_path)
            res = analyze_capture(lines, ch)
            results.append(res)
            time.sleep(0.3)

    print("\n=== Individual Servo Step Summary ===")
    for r in results:
        if "error" in r:
            print(f"CH{r['ch']}: ERROR {r['error']} ({r.get('valid_rows', 0)}/{r.get('total_rows', 0)} valid)")
            continue
        ep = r["edge_pos"] or {}
        en = r["edge_neg"] or {}
        print(
            f"CH{r['ch']} ({r['valid_rows']}/{r['total_rows']} valid): "
            f"+cmd ss={r['pos_ss_deg']:+.2f} deg (peak {r['pos_peak_deg']:+.2f}), "
            f"-cmd ss={r['neg_ss_deg']:+.2f} deg (peak {r['neg_peak_deg']:+.2f}), "
            f"return_zero={r['end_zero_deg']:+.3f} deg"
        )
        print(
            f"   +edge: dead10={ep.get('dead_10_ms')} ms, tau={ep.get('tau_ms')} ms, "
            f"t90={ep.get('t_90_ms')} ms, slew={ep.get('peak_slew_dps', 0):.1f} deg/s"
        )
        print(
            f"   -edge: dead10={en.get('dead_10_ms')} ms, tau={en.get('tau_ms')} ms, "
            f"t90={en.get('t_90_ms')} ms, slew={en.get('peak_slew_dps', 0):.1f} deg/s"
        )


if __name__ == "__main__":
    main()
