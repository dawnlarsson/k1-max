#!/usr/bin/env python3
"""
k1max_bench_analyze.py - Signal-processing & telemetry analyzer for k1max_bench.py.

Processes ~/assistant/notes/k1max-cal/bench/bench_raw.json + 3200 Hz ADXL345 CSVs:
  - Hann-windowed FFT & constant-velocity cruise window extraction for VFA speed sweep
  - Step-response peak g, post-stop residual ringing RMS, settling time, and shaper suppression dB
  - SCV corner & 2.5mm zig-zag chatter curves
  - 5-zone spatial gantry stiffness uniformity
  - TMC2209 DRV_STATUS register health + StallGuard4 SG_RESULT rod friction uniformity
  - 4-corner strain-gauge PROBE_ACCURACY micron precision + 4-MCU 32-microstep load margins
  - Hotend dead-time L, heating tau_63, cooling rate, and optimal lookahead windows

Writes structured analysis JSON to ~/assistant/notes/k1max-cal/bench/bench_analysis.json
and human-readable engineering report to ~/assistant/notes/k1max-bench-report.md.
"""

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

G_MM_S2 = 9806.65  # Klipper ADXL345 CSV output unit is mm/s^2 (1 g = 9806.65 mm/s^2)
BENCH_DIR = Path(__file__).resolve().parent.parent / "data"
CSV_DIR = BENCH_DIR / "adxl_csv"
REPORT_PATH = Path(__file__).resolve().parent.parent / "docs" / "bench-report.md"


def load_csv(name: Optional[str]) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    if not name:
        return None
    p = CSV_DIR / name
    if not p.exists():
        return None
    rows = []
    with p.open("r", encoding="utf-8") as f:
        for line in f:
            if not line or line[0] in ("#", "t"):
                continue
            parts = line.strip().split(",")
            if len(parts) == 4:
                try:
                    rows.append((float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
                except ValueError:
                    pass
    if len(rows) < 64:
        return None
    arr = np.array(rows, dtype=np.float64)
    return arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]


def dominant_fft(sig: np.ndarray, fs: float, fmin: float = 10.0, fmax: float = 400.0) -> Tuple[float, float, List[Tuple[float, float]]]:
    """Return (dom_freq_hz, dom_amp_mg, top3_peaks) using Hann-windowed rFFT."""
    n = len(sig)
    if n < 64:
        return 0.0, 0.0, []
    s = sig - np.mean(sig)
    win = np.hanning(n)
    spec = np.abs(np.fft.rfft(s * win)) * (2.0 / np.sum(win))
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)
    mask = (freqs >= fmin) & (freqs <= fmax)
    if not np.any(mask):
        return 0.0, 0.0, []
    f_sub = freqs[mask]
    a_sub = spec[mask] / G_MM_S2 * 1000.0  # in mg
    order = np.argsort(a_sub)[::-1]
    peaks: List[Tuple[float, float]] = []
    for idx in order:
        fh = float(f_sub[idx])
        ah = float(a_sub[idx])
        if all(abs(fh - pf) > 4.0 for pf, _ in peaks):
            peaks.append((round(fh, 1), round(ah, 2)))
        if len(peaks) >= 3:
            break
    return peaks[0][0], peaks[0][1], peaks


def analyze_suite1(s1: Dict[str, Any]) -> List[Dict[str, Any]]:
    out = []
    for c in s1.get("cases", []):
        loaded = load_csv(c.get("csv"))
        rms_xy_mg = rms_tot_mg = dom_f = dom_a = 0.0
        top3: List[Tuple[float, float]] = []
        if loaded is not None:
            t, ax, ay, az = loaded
            fs = (len(t) - 1) / max(1e-6, t[-1] - t[0])
            dx, dy, dz = ax - np.mean(ax), ay - np.mean(ay), az - np.mean(az)
            rms_xy_mg = float(np.sqrt(np.mean(dx * dx + dy * dy)) / G_MM_S2 * 1000.0)
            rms_tot_mg = float(np.sqrt(np.mean(dx * dx + dy * dy + dz * dz)) / G_MM_S2 * 1000.0)
            dom_f, dom_a, top3 = dominant_fft(dx + dy, fs, fmin=15.0, fmax=600.0)
        ff = c.get("fan_feedback", {})
        out.append({
            "case": c["case"],
            "fan0_pin": c.get("fan0_pin_val"),
            "fan2_pin": c.get("fan2_pin_val"),
            "fan0_rpm": ff.get("fan0_speed"),
            "fan1_rpm": ff.get("fan1_speed"),
            "fan2_rpm": ff.get("fan2_speed"),
            "rms_xy_mg": round(rms_xy_mg, 2),
            "rms_total_mg": round(rms_tot_mg, 2),
            "dom_freq_hz": dom_f,
            "dom_amp_mg": dom_a,
            "top_peaks": top3,
        })
    return out


def analyze_suite2(s2: Dict[str, Any]) -> Dict[str, Any]:
    by_axis: Dict[str, List[Dict[str, Any]]] = {"X": [], "Y": [], "DIAG": []}
    accel = float(s2.get("sweep_accel", 5000))
    for rec in s2.get("records", []):
        loaded = load_csv(rec.get("csv"))
        if loaded is None:
            continue
        t, ax, ay, az = loaded
        fs = (len(t) - 1) / max(1e-6, t[-1] - t[0])
        dx, dy, dz = ax - np.mean(ax), ay - np.mean(ay), az - np.mean(az)
        mag_xy = np.sqrt(dx * dx + dy * dy)

        # Locate active motion envelope via 25ms smoothed XY acceleration energy
        win_n = max(8, int(0.025 * fs))
        env = np.convolve(mag_xy, np.ones(win_n) / win_n, mode="same")
        thresh = max(np.percentile(env, 20) * 2.2, 150.0)
        active_idx = np.where(env > thresh)[0]

        spd = float(rec["speed_mm_s"])
        ramp_t = spd / accel + 0.08  # trim accel/decel + shaper settling
        if len(active_idx) > 100:
            t_start = t[active_idx[0]] + ramp_t
            t_end = t[active_idx[-1]] - ramp_t
            if t_end - t_start < 0.25:
                mid = 0.5 * (t[active_idx[0]] + t[active_idx[-1]])
                t_start, t_end = mid - 0.18, mid + 0.18
        else:
            mid = 0.5 * (t[0] + t[-1])
            t_start, t_end = mid - 0.25, mid + 0.25

        cmask = (t >= t_start) & (t <= t_end)
        if np.sum(cmask) < 128:
            cmask = np.ones_like(t, dtype=bool)

        cx, cy, cz = dx[cmask], dy[cmask], dz[cmask]
        cx -= np.mean(cx)
        cy -= np.mean(cy)
        cz -= np.mean(cz)

        rms_xy_mg = float(np.sqrt(np.mean(cx * cx + cy * cy)) / G_MM_S2 * 1000.0)
        rms_tot_mg = float(np.sqrt(np.mean(cx * cx + cy * cy + cz * cz)) / G_MM_S2 * 1000.0)
        # Analyze transverse + longitudinal planar ripple spectrum
        axis = rec["axis"]
        sig_fft = cx if axis == "X" else (cy if axis == "Y" else (cx + cy) / math.sqrt(2.0))
        dom_f, dom_a, top3 = dominant_fft(sig_fft, fs, fmin=12.0, fmax=350.0)
        tooth_freq = round(spd / 2.0, 1)  # 2mm GT2 belt pitch => f_tooth = v / 2 Hz

        by_axis[axis].append({
            "speed_mm_s": int(spd),
            "gt2_tooth_hz": tooth_freq,
            "cruise_samples": int(np.sum(cmask)),
            "rms_xy_mg": round(rms_xy_mg, 2),
            "rms_total_mg": round(rms_tot_mg, 2),
            "dom_freq_hz": dom_f,
            "dom_amp_mg": dom_a,
            "top_peaks": top3,
        })

    # Compute combined multi-axis VFA score at each speed (max & RMS across X, Y, DIAG)
    speeds = sorted({r["speed_mm_s"] for r in by_axis["X"]})
    combined = []
    for s in speeds:
        vals = []
        per_ax = {}
        for ax_name in ("X", "Y", "DIAG"):
            m = next((r for r in by_axis[ax_name] if r["speed_mm_s"] == s), None)
            if m:
                vals.append(m["rms_xy_mg"])
                per_ax[ax_name] = m["rms_xy_mg"]
        if vals:
            combined.append({
                "speed_mm_s": s,
                "mean_xy_mg": round(float(np.mean(vals)), 2),
                "max_xy_mg": round(float(np.max(vals)), 2),
                "per_axis_xy_mg": per_ax,
            })

    return {"by_axis": by_axis, "combined": combined}


def analyze_suite3(s3: Dict[str, Any], baseline_mg: float) -> List[Dict[str, Any]]:
    out = []
    settle_thresh_mg = max(baseline_mg * 2.2, 18.0)
    for rec in s3.get("records", []):
        loaded = load_csv(rec.get("csv"))
        if loaded is None:
            continue
        t, ax, ay, az = loaded
        fs = (len(t) - 1) / max(1e-6, t[-1] - t[0])
        dx, dy = ax - np.mean(ax[-600:]), ay - np.mean(ay[-600:])
        axis = rec["axis"]
        proj = np.abs(dx) if axis == "X" else (np.abs(dy) if axis == "Y" else np.sqrt(dx * dx + dy * dy))
        proj_mg = proj / G_MM_S2 * 1000.0

        peak_g = float(np.max(proj_mg) / 1000.0)
        # Find deceleration peak (second major impulse) to measure post-stop ringing decay
        mid_t = t[0] + 0.45 * (t[-1] - t[0])
        # Smooth 8ms envelope
        wn = max(4, int(0.008 * fs))
        env_mg = np.convolve(proj_mg, np.ones(wn) / wn, mode="same")

        # Locate last sample where macro deceleration exceeds 250 mg (0.25 g)
        high_idx = np.where(env_mg > 250.0)[0]
        if len(high_idx) > 0:
            stop_idx = int(high_idx[-1])
            t_stop = t[stop_idx]
            post_mask_120ms = (t > t_stop + 0.005) & (t <= t_stop + 0.125)
            ring_rms_mg = float(np.sqrt(np.mean(proj_mg[post_mask_120ms] ** 2))) if np.any(post_mask_120ms) else 0.0
            # Settling time: last point after stop_idx where env_mg > settle_thresh_mg (within 250ms window)
            tail_mask = (t > t_stop) & (t <= t_stop + 0.280)
            above = np.where(tail_mask & (env_mg > settle_thresh_mg))[0]
            settle_ms = float((t[above[-1]] - t_stop) * 1000.0) if len(above) > 0 else 0.0
            dom_f, dom_a, _ = dominant_fft(
                (dx if axis == "X" else (dy if axis == "Y" else dx + dy))[post_mask_120ms],
                fs,
                fmin=20.0,
                fmax=250.0,
            )
        else:
            ring_rms_mg = 0.0
            settle_ms = 0.0
            dom_f = dom_a = 0.0

        out.append({
            "axis": axis,
            "accel_mm_s2": rec["accel_mm_s2"],
            "shaper": rec["shaper"],
            "peak_g": round(peak_g, 3),
            "post_stop_ring_rms_mg": round(ring_rms_mg, 2),
            "settle_time_ms": round(settle_ms, 1),
            "ring_freq_hz": dom_f,
            "ring_amp_mg": dom_a,
        })
    return out


def analyze_suite4(s4: Dict[str, Any]) -> List[Dict[str, Any]]:
    out = []
    for rec in s4.get("records", []):
        loaded = load_csv(rec.get("csv"))
        if loaded is None:
            continue
        t, ax, ay, az = loaded
        fs = (len(t) - 1) / max(1e-6, t[-1] - t[0])
        # Trim trailing 200ms dwell so RMS reflects active cornering/zigzagging
        active = t <= (t[-1] - 0.20)
        dx = ax[active] - np.mean(ax[active])
        dy = ay[active] - np.mean(ay[active])
        dz = az[active] - np.mean(az[active])
        xy_mg = np.sqrt(dx * dx + dy * dy) / G_MM_S2 * 1000.0
        z_mg = np.abs(dz) / G_MM_S2 * 1000.0
        dom_f, dom_a, _ = dominant_fft(dx + dy, fs, fmin=15.0, fmax=250.0)
        out.append({
            "pattern": rec["pattern"],
            "scv": rec["scv"],
            "accel": rec["accel"],
            "duration_s": round(float(t[active][-1] - t[active][0]), 3),
            "rms_xy_mg": round(float(np.sqrt(np.mean(xy_mg ** 2))), 2),
            "p95_xy_mg": round(float(np.percentile(xy_mg, 95)), 2),
            "rms_z_mg": round(float(np.sqrt(np.mean(z_mg ** 2))), 2),
            "dom_freq_hz": dom_f,
            "dom_amp_mg": dom_a,
        })
    return out


def analyze_suite5(s5: Dict[str, Any], baseline_mg: float) -> List[Dict[str, Any]]:
    fake_s3 = {
        "records": [
            {
                "axis": r["axis"],
                "accel_mm_s2": 6500,
                "shaper": r["zone"],
                "csv": r.get("csv"),
            }
            for r in s5.get("records", [])
        ]
    }
    res = analyze_suite3(fake_s3, baseline_mg)
    for item in res:
        item["zone"] = item.pop("shaper")
    return res


def analyze_suite6(s6: Dict[str, Any]) -> Dict[str, Any]:
    drv_health = {}
    for name, regs in s6.get("driver_dumps_spreadcycle", {}).items():
        drv_health[name] = {
            "GCONF": regs.get("GCONF", ""),
            "DRV_STATUS": regs.get("DRV_STATUS", ""),
            "PWM_SCALE": regs.get("PWM_SCALE", ""),
            "TSTEP": regs.get("TSTEP", ""),
        }
    sweeps_summary = {}
    for sname, pts in s6.get("stealthchop_sg_sweeps", {}).items():
        moving = [p for p in pts if p.get("v", 0) >= 20.0 and p.get("sg_x") is not None and p.get("sg_y") is not None]
        if not moving:
            moving = [p for p in pts if p.get("sg_x") is not None and p.get("sg_y") is not None]
        sgx = [p["sg_x"] for p in moving]
        sgy = [p["sg_y"] for p in moving]
        sweeps_summary[sname] = {
            "samples": len(moving),
            "sg_x_min_mean_max": [min(sgx), round(float(np.mean(sgx)), 1), max(sgx)] if sgx else [],
            "sg_x_std": round(float(np.std(sgx)), 2) if sgx else 0.0,
            "sg_y_min_mean_max": [min(sgy), round(float(np.mean(sgy)), 1), max(sgy)] if sgy else [],
            "sg_y_std": round(float(np.std(sgy)), 2) if sgy else 0.0,
            "points": moving,
        }
    return {
        "drv_health": drv_health,
        "sg_sweeps": sweeps_summary,
        "restored_gconf": s6.get("restored_gconf", {}),
    }


def analyze_suite7(s7: Dict[str, Any]) -> Dict[str, Any]:
    pm = s7.get("probe_metrics_mm", {})
    pre = s7.get("mcu_pre", {})
    post = s7.get("mcu_post", {})
    mcu_deltas = {}
    for k in ("mcu", "mcu nozzle_mcu", "mcu leveling_mcu", "mcu rpi"):
        s_pre = pre.get(k, {}).get("last_stats", {})
        s_post = post.get(k, {}).get("last_stats", {})
        if s_post:
            mcu_deltas[k] = {
                "mcu_awake_post": s_post.get("mcu_awake"),
                "mcu_task_avg_us": round(float(s_post.get("mcu_task_avg", 0)) * 1e6, 2),
                "delta_bytes_write": int(s_post.get("bytes_write", 0) - s_pre.get("bytes_write", 0)),
                "delta_retransmit_bytes": int(s_post.get("bytes_retransmit", 0) - s_pre.get("bytes_retransmit", 0)),
                "delta_invalid_bytes": int(s_post.get("bytes_invalid", 0) - s_pre.get("bytes_invalid", 0)),
                "ready_bytes": s_post.get("ready_bytes"),
                "stalled_bytes": s_post.get("stalled_bytes"),
            }
    return {
        "probe_mm": pm,
        "probe_range_um": round(pm.get("range", 0.0) * 1000.0, 1),
        "probe_stddev_um": round(pm.get("standard_deviation", 0.0) * 1000.0, 2),
        "burst_duration_s": s7.get("burst_duration_s"),
        "sysload_pre": pre.get("system_stats", {}).get("sysload"),
        "sysload_post": post.get("system_stats", {}).get("sysload"),
        "memavail_kb": post.get("system_stats", {}).get("memavail"),
        "mcu_deltas": mcu_deltas,
    }


def analyze_suite8(s8: Dict[str, Any]) -> Dict[str, Any]:
    bed = s8.get("bed_equilibrium_80c", [])
    b_temps = [x["temp"] for x in bed]
    b_pwrs = [x["power"] for x in bed]

    heat = s8.get("hotend_step_215_to_240", [])
    cool = s8.get("hotend_cool_240_to_225_fan25pct", [])

    dead_time_s = 0.0
    tau63_s = 0.0
    t90_s = 0.0
    max_slope_c_s = 0.0
    if len(heat) >= 5:
        t0_temp = heat[0]["temp"]
        dt_target = 240.0 - t0_temp
        t_63 = t0_temp + 0.632 * dt_target
        t_90 = t0_temp + 0.90 * dt_target
        for pt in heat:
            if pt["temp"] - t0_temp >= 0.35 and dead_time_s == 0.0:
                dead_time_s = pt["t"]
            if pt["temp"] >= t_63 and tau63_s == 0.0:
                tau63_s = pt["t"]
            if pt["temp"] >= t_90 and t90_s == 0.0:
                t90_s = pt["t"]
        for i in range(2, len(heat)):
            dt = heat[i]["t"] - heat[i - 2]["t"]
            if dt > 0.1:
                slope = (heat[i]["temp"] - heat[i - 2]["temp"]) / dt
                if slope > max_slope_c_s:
                    max_slope_c_s = slope

    cool_dead_s = 0.0
    cool_tau63_s = 0.0
    max_cool_c_s = 0.0
    if len(cool) >= 5:
        c0_temp = cool[0]["temp"]
        dc_target = c0_temp - 225.0
        c_63 = c0_temp - 0.632 * max(1.0, dc_target)
        for pt in cool:
            if c0_temp - pt["temp"] >= 0.35 and cool_dead_s == 0.0:
                cool_dead_s = pt["t"]
            if pt["temp"] <= c_63 and cool_tau63_s == 0.0:
                cool_tau63_s = pt["t"]
        for i in range(2, len(cool)):
            dt = cool[i]["t"] - cool[i - 2]["t"]
            if dt > 0.1:
                cslope = (cool[i - 2]["temp"] - cool[i]["temp"]) / dt
                if cslope > max_cool_c_s:
                    max_cool_c_s = cslope

    return {
        "bed_80c": {
            "temp_min_mean_max": [round(min(b_temps), 2), round(float(np.mean(b_temps)), 2), round(max(b_temps), 2)] if b_temps else [],
            "temp_pk_pk_c": round(max(b_temps) - min(b_temps), 3) if b_temps else 0.0,
            "mean_duty_pct": round(float(np.mean(b_pwrs)) * 100.0, 1) if b_pwrs else 0.0,
            "chamber_c": bed[-1].get("chamber") if bed else None,
            "mcu_temp_c": bed[-1].get("mcu_temp") if bed else None,
        },
        "hotend_heat_215_240": {
            "start_c": round(heat[0]["temp"], 2) if heat else None,
            "end_c": round(heat[-1]["temp"], 2) if heat else None,
            "dead_time_s": round(dead_time_s, 2),
            "t_to_63pct_s": round(tau63_s, 2),
            "pure_tau_heat_s": round(max(0.5, tau63_s - dead_time_s), 2),
            "t_to_90pct_s": round(t90_s, 2),
            "peak_heat_rate_c_per_s": round(max_slope_c_s, 2),
        },
        "hotend_cool_240_225_fan25": {
            "start_c": round(cool[0]["temp"], 2) if cool else None,
            "end_c": round(cool[-1]["temp"], 2) if cool else None,
            "dead_time_s": round(cool_dead_s, 2),
            "t_to_63pct_s": round(cool_tau63_s, 2),
            "peak_cool_rate_c_per_s": round(max_cool_c_s, 2),
        },
    }


def main() -> int:
    raw_path = BENCH_DIR / "bench_raw.json"
    if not raw_path.exists():
        raise SystemExit(f"Missing {raw_path} - run k1max_bench.py first.")
    raw = json.loads(raw_path.read_text(encoding="utf-8"))
    suites = raw["suites"]

    a1 = analyze_suite1(suites["suite1_fans_noise"])
    base_mg = a1[0]["rms_xy_mg"] if a1 else 10.0
    a2 = analyze_suite2(suites["suite2_vfa_sweep"])
    a3 = analyze_suite3(suites["suite3_step_response"], base_mg)
    a4 = analyze_suite4(suites["suite4_corner_zigzag"])
    a5 = analyze_suite5(suites["suite5_spatial_stiffness"], base_mg)
    a6 = analyze_suite6(suites["suite6_tmc_friction"])
    a7 = analyze_suite7(suites["suite7_probe_mcu"])
    a8 = analyze_suite8(suites["suite8_thermal"])

    analysis = {
        "timestamp": raw.get("timestamp"),
        "suite1_fans_noise": a1,
        "suite2_vfa_sweep": a2,
        "suite3_step_response": a3,
        "suite4_corner_zigzag": a4,
        "suite5_spatial_stiffness": a5,
        "suite6_tmc_friction": a6,
        "suite7_probe_mcu": a7,
        "suite8_thermal": a8,
    }
    out_path = BENCH_DIR / "bench_analysis.json"
    out_path.write_text(json.dumps(analysis, indent=2) + "\n", encoding="utf-8")
    print(f"Saved full analysis to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
