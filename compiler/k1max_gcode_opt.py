#!/usr/bin/env python3
"""
k1max_gcode_opt.py (v4) - Physics-based OrcaSlicer G-code compiler for Creality K1 Max.

Key physical & state-machine models:
  0. Byte-Exact Idempotency:
     Strips prior compiler headers/injections and restores original inline F/E/Z values before
     compiling, so running the compiler N times produces identical output to running it once.
  1. Klipper Centripetal Lookahead & Trapezoidal Time Solver (from klippy/toolhead.py):
     Tracks G90/G91, M82/M83, G92, leading-dot floats (E.63939), G2/G3 circular arcs (with 0.1mm
     chord centripetal velocity limits), and nozzle retraction mass-conservation debt. Solves
     forward/backward trapezoidal kinematics + accel_to_decel smoothing for true move duration dt
     and true reachable peak velocity v_peak.
  2. Continuous 2D CoreXY Spectral VFA Optimizer with Collinear Run Coalescing (Layer 2+, Outer wall):
     Coalesces collinear straight G1 runs (>= 4.0 mm, <= 6 deg turn) so cylinders and G2/G3 arcs
     never suffer mid-curve facet speed jumps. Evaluates exact CoreXY motor belt velocities
     v_A = v*|ux + uy| and v_B = v*|ux - uy| (36T / 72mm pulleys, 200-step & 100-pole harmonics)
     against the measured 3200 Hz ADXL345 structural modes (208.5 Hz, 246.0 Hz, 46.5 Hz) to select
     gloss-safe (+-14%) resonance-free feedrates for any wall angle 0..360 deg.
  3. FOPDT Asymmetric Thermal Feedforward + Ostwald-de Waele Shear-Thinning PA (Layer 3+):
     Backward-in-time asymmetric exponential kernel (tau_heat = 6.5s, tau_cool = 10.5s) shifted by
     measured 2.4s dead-time within a safe white-PETG melt window (240..245C), paired with pure-
     extrusion feature shear-rate Pressure Advance: PA(Q) = 0.0400 * (Q / 7.5)^(-0.12).
  4. Modal SET_VELOCITY_LIMIT Interceptor, Clamper & Deduplicator (Layer 2+):
     Intercepts and clamps all inline slicer SET_VELOCITY_LIMIT commands (preventing OrcaSlicer's
     ACCEL_TO_DECEL=ACCEL from overriding 2200 mm/s^2 short-segment support/gap-infill damping),
     strips unsupported Klipper v0.11 MINIMUM_CRUISE_RATIO parameters, and deduplicates repeats.
  5. Volume-Conserving, Island-Order-Invariant Brick Layers (opt-in --brick):
     Uniformly shifts interior Inner wall layers (3..max-2) by +0.5*lh across all islands while
     scaling transition extrusion E by 1.50x on Layer 3 and 0.50x on Layer max-1 for exact volume
     conservation.

Usage:
  /usr/bin/python3 /path/to/k1-max/compiler/k1max_gcode_opt.py [flags] <file.gcode>
  Flags: --no-vfa, --no-flow-temp, --brick, --no-brick, --no-dyn-kinematics
"""

import math
import os
import re
import sys
from typing import Dict, List, Optional, Tuple

FILAMENT_AREA = math.pi * (1.75 / 2.0) ** 2  # 2.405281875 mm^2
PULLEY_ROT_MM = 72.0                         # 36T GT2 pulley (72.0 mm/rev)
ARC_RES_MM = 0.10                            # [gcode_arcs] resolution: 0.1 mm
SQRT2_M1 = math.sqrt(2.0) - 1.0              # 0.41421356237

# Collinear straight-wall run thresholds for VFA optimization
MIN_VFA_RUN_MM = 4.0
COLLINEAR_COS_MIN = math.cos(math.radians(6.0))  # 0.99452

# FOPDT Ceramic Hotend Asymmetric Feedforward Constants (Suite 8 5 Hz step telemetry)
DEAD_TIME_S = 2.4
TAU_HEAT_S = 6.5
TAU_COOL_S = 10.5

# Safe White-PETG Temperature Window (never below 240C to prevent TiO2 cold-tearing/chipping)
TEMP_MIN_C = 240
TEMP_MAX_C = 245
FLOW_LOW_MM3S = 2.5
FLOW_HIGH_MM3S = 14.5
TEMP_HYSTERESIS_C = 1
TEMP_MIN_INTERVAL_S = 4.0

# Ostwald-de Waele Shear-Thinning Pressure Advance: PA(Q) = PA_REF * (Q / Q_REF)^(-0.12)
PA_REF = 0.0400
Q_REF_MM3S = 7.5
PA_EXPONENT = -0.12
PA_MIN = 0.0360
PA_MAX = 0.0445
PA_HYSTERESIS = 0.0015

# Suite 3 & Suite 4 Measured Kinematic Envelopes: (max_accel, max_accel_to_decel, max_scv)
FRAGILE_TYPES = {
    "Support",
    "Support interface",
    "Support transition",
    "Gap infill",
    "Internal bridge",
    "Internal Bridge",
}
PRECISION_TYPES = {
    "Outer wall",
    "Top surface",
    "Overhang wall",
}
FAST_STRUCTURAL_TYPES = {
    "Inner wall",
    "Sparse infill",
    "Internal solid infill",
    "Bridge",
    "Bottom surface",
    "Brim",
    "Skirt",
}

KIN_FRAGILE = (2200, 1100, 4.0)      # Eliminates 0.82g 25 Hz short-segment zig-zag rocking
KIN_PRECISION = (3500, 2200, 5.0)    # Inside <13 ms zero-overshoot step-response knee
KIN_FAST = (6000, 3900, 8.0)         # Measured minimum 249 Hz corner harmonic @ SCV=8
KIN_TRAVEL_MAX = (8000, 5000, 8.0)   # Below 10000 mm/s^2 34.8 ms Y-axis settling cliff
KIN_DEFAULT_END = (8000, 5000, 5.0)

G_MOVE_RE = re.compile(r"^(G[0123])\b(.*)$")
PARAM_RE = re.compile(r"\b([XYZEFIJ])(-?(?:\d+(?:\.\d*)?|\.\d+))")
F_PARAM_RE = re.compile(r"\bF(-?(?:\d+(?:\.\d*)?|\.\d+))")
Z_PARAM_RE = re.compile(r"\bZ(-?(?:\d+(?:\.\d*)?|\.\d+))")
E_PARAM_RE = re.compile(r"\bE(-?(?:\d+(?:\.\d*)?|\.\d+))")
SVL_PARAM_RE = re.compile(r"\b([A-Z_]+)=(-?(?:\d+(?:\.\d*)?|\.\d+))")

VFA_TAG_RE = re.compile(r"\s*;\s*k1max-opt-vfa orig_f=([A-Za-z0-9.+-]+)")
BRICK_TAG_RE = re.compile(r"\s*;\s*k1max-opt-brick orig_e=([0-9.+-]+)")
BRICKZ_TAG_RE = re.compile(r"\s*;\s*k1max-opt-brickz orig_z=([0-9.+-]+)")
SVL_ORIG_RE = re.compile(r";\s*k1max-opt-svl orig=([^\n\r]+)")


def parse_params(rest: str) -> Dict[str, float]:
    code = rest.split(";", 1)[0]
    out: Dict[str, float] = {}
    for k, v in PARAM_RE.findall(code):
        out[k] = float(v)
    return out


def strip_prior_opt(lines: List[str]) -> List[str]:
    """Restore a previously compiled file back to clean slicer G-code for byte-exact idempotency."""
    clean: List[str] = []
    for raw in lines:
        s = raw.strip()
        if s.startswith("; k1max-gcode-opt"):
            continue
        msvl = SVL_ORIG_RE.search(raw)
        if msvl:
            orig_svl = msvl.group(1).strip()
            if orig_svl != "NONE":
                nl = "\n" if raw.endswith("\n") else ""
                clean.append(orig_svl + nl)
            continue
        if "; k1max-opt " in raw:
            continue

        line = raw
        mv = VFA_TAG_RE.search(line)
        if mv:
            orig_f = mv.group(1)
            line = VFA_TAG_RE.sub("", line)
            nl = "\n" if line.endswith("\n") else ""
            body = line[:-1] if nl else line
            code, sep, comment = body.partition(";")
            if orig_f == "NONE":
                code = re.sub(r"\s*\bF-?(?:\d+(?:\.\d*)?|\.\d+)", "", code, count=1)
            else:
                code = F_PARAM_RE.sub(f"F{orig_f}", code, count=1)
            line = f"{code.rstrip()}{(' ;' + comment.lstrip()) if sep else ''}{nl}"

        mb = BRICK_TAG_RE.search(line)
        if mb:
            orig_e = mb.group(1)
            line = BRICK_TAG_RE.sub("", line)
            nl = "\n" if line.endswith("\n") else ""
            body = line[:-1] if nl else line
            code, sep, comment = body.partition(";")
            code = E_PARAM_RE.sub(f"E{orig_e}", code, count=1)
            line = f"{code.rstrip()}{(' ;' + comment.lstrip()) if sep else ''}{nl}"

        mbz = BRICKZ_TAG_RE.search(line)
        if mbz:
            orig_z = mbz.group(1)
            line = BRICKZ_TAG_RE.sub("", line)
            nl = "\n" if line.endswith("\n") else ""
            body = line[:-1] if nl else line
            code, sep, comment = body.partition(";")
            code = Z_PARAM_RE.sub(f"Z{orig_z}", code, count=1)
            line = f"{code.rstrip()}{(' ;' + comment.lstrip()) if sep else ''}{nl}"

        clean.append(line)
    return clean


def arc_geometry(
    cmd: str, x0: float, y0: float, x1: float, y1: float, i_off: float, j_off: float
) -> Tuple[float, float, Tuple[float, float], Tuple[float, float]]:
    """Return (arc_len_xy, radius, u_entry_xy, u_exit_xy) for G2 (CW) / G3 (CCW) arcs."""
    cx = x0 + i_off
    cy = y0 + j_off
    r0 = math.hypot(x0 - cx, y0 - cy)
    r1 = math.hypot(x1 - cx, y1 - cy)
    r = 0.5 * (r0 + r1)
    chord = math.hypot(x1 - x0, y1 - y0)
    if r < 1e-4 or r0 < 1e-5 or r1 < 1e-5:
        if chord > 1e-6:
            ux, uy = (x1 - x0) / chord, (y1 - y0) / chord
            return chord, 0.0, (ux, uy), (ux, uy)
        return 0.0, 0.0, (1.0, 0.0), (1.0, 0.0)

    rx0, ry0 = (x0 - cx) / r0, (y0 - cy) / r0
    rx1, ry1 = (x1 - cx) / r1, (y1 - cy) / r1
    if cmd == "G2":  # clockwise tangent = (+ry, -rx)
        u_in = (ry0, -rx0)
        u_out = (ry1, -rx1)
    else:            # counter-clockwise tangent = (-ry, +rx)
        u_in = (-ry0, rx0)
        u_out = (-ry1, rx1)

    if chord < 1e-5:
        return 2.0 * math.pi * r, r, u_in, u_out

    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    da = ((a0 - a1) % (2.0 * math.pi)) if cmd == "G2" else ((a1 - a0) % (2.0 * math.pi))
    if da < 1e-5:
        da = 2.0 * math.pi
    return r * da, r, u_in, u_out


def feature_kinematics(ctype: str) -> Optional[Tuple[int, int, float]]:
    if ctype in FRAGILE_TYPES:
        return KIN_FRAGILE
    if ctype in PRECISION_TYPES:
        return KIN_PRECISION
    if ctype in FAST_STRUCTURAL_TYPES:
        return KIN_FAST
    return None


def clamp_kinematics(
    cur_a: float, cur_atd: float, cur_scv: float, cap: Tuple[int, int, float]
) -> Tuple[int, int, float]:
    ca, catd, cscv = cap
    a = int(round(min(cur_a, float(ca))))
    # Enforce Klipper short-segment damping ceiling: accel_to_decel <= min(cap_atd, 0.70 * accel)
    atd = int(round(min(cur_atd, float(catd), max(500.0, 0.70 * a))))
    scv = round(min(cur_scv, float(cscv)), 1)
    return max(200, a), max(200, atd), max(1.0, scv)


def corexy_spectral_cost(v: float, ux: float, uy: float) -> float:
    """
    Continuous 2D CoreXY stepper-to-toolhead spectral resonance penalty C(v; ux, uy).
    Models 36T (72mm) pulley spatial harmonics (200-step, 100-pole, and 2mm GT2 belt tooth)
    against measured 3200 Hz ADXL345 structural modes (208.5 Hz, 246.0 Hz, and 46.5 Hz).
    """
    va = v * abs(ux + uy)
    vb = v * abs(ux - uy)
    v_sum = va + vb
    if v_sum < 1e-6:
        return 0.0

    total = 0.0
    for vm in (va, vb):
        if vm < 1.0:
            continue
        share = vm / v_sum
        f_step200 = (200.0 / PULLEY_ROT_MM) * vm  # 2.7778 Hz per mm/s belt speed
        f_pole100 = (100.0 / PULLEY_ROT_MM) * vm  # 1.3889 Hz per mm/s belt speed
        f_gt2 = 0.5 * vm                          # 0.5000 Hz per mm/s belt speed

        c = 0.0
        for fh, gain in ((f_step200, 1.0), (f_pole100, 1.08)):
            da = (fh - 208.5) / 5.8
            db = (fh - 248.5) / 8.8
            if abs(da) < 4.5:
                c += gain * 1.00 * math.exp(-0.5 * da * da)
            if abs(db) < 4.5:
                c += gain * 1.18 * math.exp(-0.5 * db * db)
            # Mid-bridge coupling between 208.5 Hz and 248.5 Hz modes (measured 391-405 mg @ 80-85 mm/s)
            dm = (fh - 228.0) / 8.5
            if abs(dm) < 4.0:
                c += gain * 0.68 * math.exp(-0.5 * dm * dm)

        for fg, gain in ((f_gt2, 0.50), (f_pole100, 0.40)):
            dg = (fg - 46.5) / 3.8
            if abs(dg) < 4.0:
                c += gain * math.exp(-0.5 * dg * dg)

        total += share * c
    return total


def optimal_vfa_speed(v0: float, ux: float, uy: float, cross_section_mm2: float) -> Optional[float]:
    """Find minimum-resonance gloss-safe (+-14%) cruise speed for a straight CoreXY outer wall."""
    if v0 < 38.0 or v0 > 210.0:
        return None
    c0 = corexy_spectral_cost(v0, ux, uy)
    if c0 < 0.28:
        return None

    lo = max(35.0, round(v0 * 0.80))
    # Never speed up cooling-limited slow perimeters (<62 mm/s) by more than +4%
    hi_mult = 1.04 if v0 < 62.0 else 1.15
    # Respect safe PETG volumetric ceiling (13.5 mm^3/s) on outer walls
    v_vol_cap = (13.5 / cross_section_mm2) if cross_section_mm2 > 0.02 else 205.0
    hi = min(205.0, max(v0, v_vol_cap), round(v0 * hi_mult))

    best_v = v0
    best_j = c0
    steps = max(1, int(round((hi - lo) * 2.0)))
    for k in range(steps + 1):
        cand = lo + (hi - lo) * (k / float(steps))
        c = corexy_spectral_cost(cand, ux, uy)
        rel_dv = (cand - v0) / v0
        j = c + 1.10 * (rel_dv * rel_dv)
        if j < best_j:
            best_j = j
            best_v = cand

    c_best = corexy_spectral_cost(best_v, ux, uy)
    if abs(best_v - v0) < 1.5 or c_best > 0.55 * c0:
        return None
    return round(best_v, 1)


def flow_to_temp(q: float) -> int:
    t = max(0.0, min(1.0, (q - FLOW_LOW_MM3S) / (FLOW_HIGH_MM3S - FLOW_LOW_MM3S)))
    return int(round(TEMP_MIN_C + t * (TEMP_MAX_C - TEMP_MIN_C)))


def flow_to_pa(q: float) -> float:
    """Ostwald-de Waele non-Newtonian shear-thinning PA scaling: PA(Q) = PA_ref * (Q/Q_ref)^(-0.12)."""
    qc = max(2.0, min(16.5, q))
    pa = PA_REF * ((qc / Q_REF_MM3S) ** PA_EXPONENT)
    return round(max(PA_MIN, min(PA_MAX, pa)), 4)


def compute_fopdt_thermal_flow(dt: List[float], dvol: List[float]) -> List[float]:
    """
    Causal First-Order Plus Dead-Time (FOPDT) asymmetric backward-exponential flow filter.
    Evaluates future flow starting at t + DEAD_TIME_S with asymmetric decay constants
    TAU_HEAT_S (6.5s) and TAU_COOL_S (10.5s). Runs in O(N) time.
    """
    n = len(dt)
    # 1. Backward asymmetric exponential moving average from end of print to start
    ema = [0.0] * n
    acc_q = 0.0
    initialized = False
    for i in range(n - 1, -1, -1):
        dti = dt[i]
        if dti > 1e-4:
            qi = dvol[i] / dti
            if not initialized and qi > 0.1:
                acc_q = qi
                initialized = True
            elif initialized:
                # In backward time, acc_q holds future demand; if future > current, nozzle must pre-heat
                tau = TAU_HEAT_S if acc_q >= qi else TAU_COOL_S
                # Gently discount brief non-extruding travel gaps (<0.5s) so travel hops don't dip temp
                eff_dt = (0.30 * dti) if dvol[i] <= 0.0 else dti
                alpha = 1.0 - math.exp(-eff_dt / tau)
                acc_q = alpha * qi + (1.0 - alpha) * acc_q
        ema[i] = acc_q

    # 2. Shift forward by transport dead-time L = DEAD_TIME_S (two-pointer O(N) scan)
    out = [0.0] * n
    j = 0
    lead_t = 0.0
    for i in range(n):
        while j < n - 1 and lead_t < DEAD_TIME_S:
            lead_t += dt[j]
            j += 1
        out[i] = ema[j]
        lead_t = max(0.0, lead_t - dt[i])
    return out


def inject_or_replace_f_tagged(raw_line: str, new_f: float) -> str:
    nl = "\n" if raw_line.endswith("\n") else ""
    body = raw_line[:-1] if nl else raw_line
    code, sep, comment = body.partition(";")
    mf = F_PARAM_RE.search(code)
    if mf:
        orig_f = mf.group(1)
        new_code = F_PARAM_RE.sub(f"F{new_f:.0f}", code, count=1).rstrip()
    else:
        orig_f = "NONE"
        new_code = f"{code.rstrip()} F{new_f:.0f}"
    existing_comment = f" ;{comment.lstrip()}" if sep else ""
    return f"{new_code}{existing_comment} ; k1max-opt-vfa orig_f={orig_f}{nl}"


def scale_e_tagged(raw_line: str, factor: float) -> str:
    nl = "\n" if raw_line.endswith("\n") else ""
    body = raw_line[:-1] if nl else raw_line
    code, sep, comment = body.partition(";")
    me = E_PARAM_RE.search(code)
    if not me:
        return raw_line
    orig_e_str = me.group(1)
    orig_e = float(orig_e_str)
    if orig_e <= 0.0:
        return raw_line
    new_e = orig_e * factor
    new_code = E_PARAM_RE.sub(f"E{new_e:.5f}", code, count=1).rstrip()
    existing_comment = f" ;{comment.lstrip()}" if sep else ""
    return f"{new_code}{existing_comment} ; k1max-opt-brick orig_e={orig_e_str}{nl}"


def solve_klipper_trapezoids(
    move_indices: List[int],
    line_dist: List[float],
    line_vmax: List[float],
    line_accel: List[float],
    line_atd: List[float],
    line_scv: List[float],
    line_uin: List[Tuple[float, float, float]],
    line_uout: List[Tuple[float, float, float]],
) -> Tuple[List[float], List[float]]:
    """
    Exact O(M) Klipper 3-pass lookahead kinematics solver (klippy/toolhead.py):
      1. Centripetal junction max_start_v2 + mid-move inscribed circle + accel_to_decel smooth_v2
      2. Backward deceleration pass
      3. Forward acceleration pass & exact accel/cruise/decel duration integration
    Returns (full_line_dt, full_line_vpeak) arrays of length N.
    """
    n_lines = len(line_dist)
    out_dt = [0.0] * n_lines
    out_vp = [0.0] * n_lines
    m = len(move_indices)
    if m == 0:
        return out_dt, out_vp

    d_arr = [line_dist[idx] for idx in move_indices]
    vmax2_arr = [line_vmax[idx] ** 2 for idx in move_indices]
    acc_arr = [max(100.0, line_accel[idx]) for idx in move_indices]
    atd_arr = [max(100.0, line_atd[idx]) for idx in move_indices]
    scv_arr = [max(0.5, line_scv[idx]) for idx in move_indices]

    max_start_v2 = [0.0] * m
    smooth_v2 = [0.0] * m

    for k in range(1, m):
        d_prev = d_arr[k - 1]
        d_cur = d_arr[k]
        if d_prev < 1e-6 or d_cur < 1e-6:
            max_start_v2[k] = 0.0
            smooth_v2[k] = 0.0
            continue

        p_u = line_uout[move_indices[k - 1]]
        c_u = line_uin[move_indices[k]]
        j_cos = -(c_u[0] * p_u[0] + c_u[1] * p_u[1] + c_u[2] * p_u[2])
        if j_cos > 0.999999:
            max_start_v2[k] = 0.0
            smooth_v2[k] = 0.0
            continue

        j_cos = max(j_cos, -0.999999)
        sin_d2 = math.sqrt(0.5 * (1.0 - j_cos))
        if sin_d2 >= 0.999999:
            v2_j = min(vmax2_arr[k - 1], vmax2_arr[k])
        else:
            r_jd = sin_d2 / (1.0 - sin_d2)
            cos_d2 = math.sqrt(max(1e-12, 0.5 * (1.0 + j_cos)))
            tan_d2 = sin_d2 / cos_d2
            jd_cur_a = (scv_arr[k] ** 2) * SQRT2_M1
            jd_prev_a = (scv_arr[k - 1] ** 2) * SQRT2_M1
            mc_cur = 0.5 * d_cur * tan_d2 * acc_arr[k]
            mc_prev = 0.5 * d_prev * tan_d2 * acc_arr[k - 1]
            v2_j = min(
                r_jd * jd_cur_a,
                r_jd * jd_prev_a,
                mc_cur,
                mc_prev,
                vmax2_arr[k],
                vmax2_arr[k - 1],
            )

        max_start_v2[k] = min(v2_j, max_start_v2[k - 1] + 2.0 * acc_arr[k - 1] * d_prev)
        smooth_v2[k] = min(max_start_v2[k], smooth_v2[k - 1] + 2.0 * atd_arr[k - 1] * d_prev)

    # Backward deceleration pass (both real accel and smoothed accel_to_decel)
    end_v2 = [0.0] * m
    smooth_end_v2 = [0.0] * m
    for k in range(m - 2, -1, -1):
        max_start_v2[k] = min(max_start_v2[k], end_v2[k + 1] + 2.0 * acc_arr[k + 1] * d_arr[k + 1])
        end_v2[k] = max_start_v2[k + 1]
        smooth_v2[k] = min(smooth_v2[k], smooth_end_v2[k + 1] + 2.0 * atd_arr[k + 1] * d_arr[k + 1])
        smooth_end_v2[k] = smooth_v2[k + 1]

    # Forward pass & exact trapezoid time calculation
    cur_sv2 = 0.0
    cur_sm_sv2 = 0.0
    for k in range(m):
        idx = move_indices[k]
        d = d_arr[k]
        a = acc_arr[k]
        atd = atd_arr[k]
        ev2 = min(end_v2[k], cur_sv2 + 2.0 * a * d)
        sm_ev2 = min(smooth_end_v2[k], cur_sm_sv2 + 2.0 * atd * d)

        # Klipper caps cruise_v2 by smoothed accel_to_decel peak: 0.5*(sm_sv2 + sm_ev2) + atd*d
        peak_real_v2 = 0.5 * (cur_sv2 + ev2) + a * d
        peak_smooth_v2 = 0.5 * (cur_sm_sv2 + sm_ev2) + atd * d
        cv2 = min(vmax2_arr[k], peak_real_v2, max(cur_sv2, ev2, peak_smooth_v2))

        sv = math.sqrt(max(0.0, cur_sv2))
        cv = math.sqrt(max(1e-6, cv2))
        ev = math.sqrt(max(0.0, ev2))

        inv_2a = 0.5 / a
        da = max(0.0, (cv2 - cur_sv2) * inv_2a)
        dd = max(0.0, (cv2 - ev2) * inv_2a)
        dc = max(0.0, d - da - dd)

        ta = da / max(1e-3, 0.5 * (sv + cv))
        tc = dc / cv
        td = dd / max(1e-3, 0.5 * (cv + ev))

        out_dt[idx] = ta + tc + td
        out_vp[idx] = cv
        cur_sv2 = ev2
        cur_sm_sv2 = sm_ev2

    return out_dt, out_vp


def optimize_gcode(
    raw_lines: List[str],
    enable_vfa: bool = True,
    enable_flow_temp: bool = True,
    enable_brick: bool = False,
    enable_dyn_kin: bool = True,
) -> Tuple[List[str], Dict[str, int]]:
    # Pass 0: Guarantee byte-exact idempotency
    lines = strip_prior_opt(raw_lines)
    n = len(lines)

    # --- Pre-scan: full 3D + Extruder + Modal Kinematics state machine ---
    x = y = z = 0.0
    f_mm_min = 3600.0
    rel_xyz = False
    rel_e = False
    e_abs = 0.0
    retract_debt = 0.0

    modal_a = 6000.0
    modal_atd = 4000.0
    modal_scv = 5.0

    layer = 0
    max_layer = 0
    cur_type = ""
    in_end = False

    line_layer = [0] * n
    line_type = [""] * n
    line_cmd = [""] * n
    line_is_move = [False] * n
    line_is_extrude = [False] * n
    line_has_explicit_f = [False] * n
    line_modal_f = [3600.0] * n
    line_req_speed = [0.0] * n
    line_dist_xy = [0.0] * n
    line_dist_3d = [0.0] * n
    line_dvol = [0.0] * n
    line_vmax = [0.0] * n
    line_accel = [6000.0] * n
    line_atd = [4000.0] * n
    line_scv = [5.0] * n
    line_uin: List[Tuple[float, float, float]] = [(1.0, 0.0, 0.0)] * n
    line_uout: List[Tuple[float, float, float]] = [(1.0, 0.0, 0.0)] * n
    kinematic_move_indices: List[int] = []
    layer_z_map: Dict[int, float] = {}

    for i, raw in enumerate(lines):
        s = raw.strip()
        if s.startswith(";LAYER_CHANGE"):
            layer += 1
            if layer > max_layer:
                max_layer = layer
        elif s.startswith(";TYPE:"):
            cur_type = s[6:].strip()
        elif s.startswith("G90"):
            rel_xyz = False
        elif s.startswith("G91"):
            rel_xyz = True
        elif s.startswith("M83"):
            rel_e = True
        elif s.startswith("M82"):
            rel_e = False
        elif s.startswith("G92"):
            p = parse_params(s[3:])
            if "X" in p:
                x = p["X"]
            if "Y" in p:
                y = p["Y"]
            if "Z" in p:
                z = p["Z"]
            if "E" in p:
                e_abs = p["E"]
        elif s.startswith("SET_VELOCITY_LIMIT"):
            code = s.split(";", 1)[0]
            for k, v in SVL_PARAM_RE.findall(code):
                fv = float(v)
                if k == "ACCEL":
                    modal_a = fv
                elif k == "ACCEL_TO_DECEL":
                    modal_atd = fv
                elif k == "SQUARE_CORNER_VELOCITY":
                    modal_scv = fv
        elif s.startswith("END_PRINT") or s.startswith("; EXECUTABLE_BLOCK_END"):
            in_end = True

        line_layer[i] = layer
        line_type[i] = cur_type

        if in_end:
            line_modal_f[i] = f_mm_min
            continue

        m = G_MOVE_RE.match(s)
        if not m:
            line_modal_f[i] = f_mm_min
            continue

        cmd = m.group(1)
        p = parse_params(m.group(2))
        line_cmd[i] = cmd
        line_is_move[i] = True

        if "F" in p and p["F"] > 0.0:
            f_mm_min = p["F"]
            line_has_explicit_f[i] = True
        line_modal_f[i] = f_mm_min

        if rel_xyz:
            nx = x + p.get("X", 0.0)
            ny = y + p.get("Y", 0.0)
            nz = z + p.get("Z", 0.0)
        else:
            nx = p.get("X", x)
            ny = p.get("Y", y)
            nz = p.get("Z", z)

        de = 0.0
        if "E" in p:
            if rel_e:
                de = p["E"]
            else:
                de = p["E"] - e_abs
                e_abs = p["E"]

        # Mass-conserving nozzle retraction debt tracking
        net_de = 0.0
        if de < 0.0:
            retract_debt = min(15.0, retract_debt + (-de))
        elif de > 0.0:
            repaid = min(de, retract_debt)
            retract_debt -= repaid
            net_de = de - repaid

        dx = nx - x
        dy = ny - y
        dz = nz - z

        arc_r = 0.0
        if cmd in ("G2", "G3") and ("I" in p or "J" in p):
            dist_xy, arc_r, u_in2, u_out2 = arc_geometry(cmd, x, y, nx, ny, p.get("I", 0.0), p.get("J", 0.0))
            dist_3d = math.hypot(dist_xy, dz)
            if dist_3d > 1e-6:
                scale_xy = dist_xy / dist_3d
                uz = dz / dist_3d
                u_in = (u_in2[0] * scale_xy, u_in2[1] * scale_xy, uz)
                u_out = (u_out2[0] * scale_xy, u_out2[1] * scale_xy, uz)
            else:
                u_in = u_out = (1.0, 0.0, 0.0)
        else:
            dist_xy = math.hypot(dx, dy)
            dist_3d = math.hypot(dist_xy, dz)
            if dist_3d > 1e-6:
                u_in = u_out = (dx / dist_3d, dy / dist_3d, dz / dist_3d)
            else:
                u_in = u_out = (1.0, 0.0, 0.0)

        req_spd = f_mm_min / 60.0
        is_ext = (de > 0.0) and (dist_xy > 1e-4)

        # Effective kinematic limits (accounting for Pass 4 clamping on Layer 2+)
        eff_a, eff_atd, eff_scv = modal_a, modal_atd, modal_scv
        if enable_dyn_kin and layer >= 2:
            cap = (feature_kinematics(cur_type) or KIN_FAST) if is_ext else KIN_TRAVEL_MAX
            eff_a, eff_atd, eff_scv = clamp_kinematics(modal_a, modal_atd, modal_scv, cap)

        # Apply Klipper gcode_arcs 0.1mm chord centripetal cap on G2/G3 arcs
        vmax_move = req_spd
        if arc_r > 0.05:
            v_cent = math.sqrt(eff_a * arc_r)
            s_chord = min(0.999, ARC_RES_MM / (2.0 * arc_r))
            r_jd_arc = s_chord / (1.0 - s_chord)
            # Wait: small s_chord means straighter chords -> R_jd = cos/sin! Let's use exact sin(pi/2 - alpha/2):
            # Between adjacent chords of angle d_alpha = ARC_RES_MM / R, junction_cos_theta = -cos(d_alpha)!
            d_alpha = min(math.pi * 0.95, ARC_RES_MM / arc_r)
            sin_half = math.cos(0.5 * d_alpha)  # sqrt(0.5*(1 + cos(d_alpha)))
            v_jd_arc = eff_scv * math.sqrt(SQRT2_M1 * sin_half / max(1e-6, 1.0 - sin_half))
            vmax_move = min(vmax_move, v_cent, v_jd_arc)

        line_req_speed[i] = req_spd
        line_dist_xy[i] = dist_xy
        line_dist_3d[i] = dist_3d
        line_accel[i] = float(eff_a)
        line_atd[i] = float(eff_atd)
        line_scv[i] = float(eff_scv)
        line_vmax[i] = max(0.5, vmax_move)
        line_uin[i] = u_in
        line_uout[i] = u_out

        if dist_3d > 1e-5:
            kinematic_move_indices.append(i)

        if is_ext:
            line_is_extrude[i] = True
            line_dvol[i] = net_de * FILAMENT_AREA
            if layer > 0 and layer not in layer_z_map and nz > 0.0:
                layer_z_map[layer] = nz

        x, y, z = nx, ny, nz

    # Solve exact Klipper trapezoidal move times and reachable peak speeds
    line_dt, line_vpeak = solve_klipper_trapezoids(
        kinematic_move_indices,
        line_dist_3d,
        line_vmax,
        line_accel,
        line_atd,
        line_scv,
        line_uin,
        line_uout,
    )
    # Include pure E-only retract/deretract dwell times
    for i in range(n):
        if line_is_move[i] and line_dist_3d[i] <= 1e-5:
            p = parse_params(lines[i].strip()[2:])
            if "E" in p and line_req_speed[i] > 1e-3:
                line_dt[i] = abs(p["E"]) / line_req_speed[i]

    # --- Precompute Collinear Straight Outer-Wall VFA Targets ---
    vfa_target_speed: List[Optional[float]] = [None] * n
    if enable_vfa:
        i = 0
        while i < n:
            if (
                line_layer[i] >= 2
                and line_type[i] == "Outer wall"
                and line_is_extrude[i]
                and line_cmd[i] == "G1"
                and line_dist_xy[i] > 1e-4
            ):
                u0 = line_uin[i]
                spd0 = line_req_speed[i]
                run_indices = [i]
                run_len = line_dist_xy[i]
                run_dvol = line_dvol[i]
                j = i + 1
                while j < n:
                    s_j = lines[j].strip()
                    if s_j.startswith((";", "M106", "M104", "M73")):
                        if s_j.startswith((";LAYER_CHANGE", ";TYPE:")):
                            break
                        j += 1
                        continue
                    if (
                        line_is_extrude[j]
                        and line_cmd[j] == "G1"
                        and line_type[j] == "Outer wall"
                        and abs(line_req_speed[j] - spd0) < 1.0
                        and (line_uin[j][0] * u0[0] + line_uin[j][1] * u0[1]) >= COLLINEAR_COS_MIN
                    ):
                        run_indices.append(j)
                        run_len += line_dist_xy[j]
                        run_dvol += line_dvol[j]
                        j += 1
                    else:
                        break

                max_vp_in_run = max(line_vpeak[idx] for idx in run_indices)
                if run_len >= MIN_VFA_RUN_MM and max_vp_in_run >= 0.86 * spd0:
                    xsec = run_dvol / run_len if run_len > 1e-3 else 0.088
                    ux_xy = u0[0] / max(1e-6, math.hypot(u0[0], u0[1]))
                    uy_xy = u0[1] / max(1e-6, math.hypot(u0[0], u0[1]))
                    new_v = optimal_vfa_speed(spd0, ux_xy, uy_xy, xsec)
                    if new_v is not None:
                        for idx in run_indices:
                            vfa_target_speed[idx] = new_v
                i = j
            else:
                i += 1

    # --- Precompute FOPDT Thermal Feedforward + Pure-Extrusion Block Shear-Rate PA ---
    if enable_flow_temp:
        thermal_q = compute_fopdt_thermal_flow(line_dt, line_dvol)
    else:
        thermal_q = [0.0] * n

    # Pure-extrusion volumetric flow Q_block per contiguous `;TYPE:` extruding block (excludes travel dt!)
    block_pa_q = [0.0] * n
    if enable_flow_temp:
        i = 0
        while i < n:
            if line_layer[i] >= 3 and line_type[i]:
                t_cur = line_type[i]
                l_cur = line_layer[i]
                j = i
                sum_v = 0.0
                sum_ext_t = 0.0
                while j < n and line_type[j] == t_cur and line_layer[j] == l_cur:
                    if line_is_extrude[j] and line_dvol[j] > 0.0 and line_dt[j] > 1e-5:
                        sum_v += line_dvol[j]
                        sum_ext_t += line_dt[j]
                    j += 1
                bq = (sum_v / sum_ext_t) if sum_ext_t > 0.04 else 0.0
                for k in range(i, j):
                    block_pa_q[k] = bq
                i = j
            else:
                i += 1

    # Lookahead helper: for each line i, is the next move extruding or travel?
    next_move_is_ext = [False] * n
    next_move_type = [""] * n
    cur_nm_ext = False
    cur_nm_type = ""
    for i in range(n - 1, -1, -1):
        if line_is_move[i] and (line_dist_3d[i] > 1e-5 or line_is_extrude[i]):
            cur_nm_ext = line_is_extrude[i]
            cur_nm_type = line_type[i]
        next_move_is_ext[i] = cur_nm_ext
        next_move_type[i] = cur_nm_type

    # --- Rewrite Pass ---
    out: List[str] = []
    stats = {
        "vfa_notched": 0,
        "temp_updates": 0,
        "pa_updates": 0,
        "brick_shifts": 0,
        "kin_updates": 0,
    }

    last_temp: Optional[int] = None
    last_temp_t = -999.0
    elapsed_t = 0.0
    last_pa: Optional[float] = None
    emitted_kin: Optional[Tuple[int, int, float]] = None
    slicer_modal_a = 6000.0
    slicer_modal_atd = 4000.0
    slicer_modal_scv = 5.0

    prev_type = ""
    prev_layer = 0
    in_end = False
    rel_e = False

    brick_active = False
    brick_restore_z: Optional[float] = None
    brick_first_layer = 3
    brick_last_shifted_layer = 2
    if enable_brick and max_layer >= 5 and (2 in layer_z_map):
        for cand_l in range(3, max_layer - 1):
            if (
                cand_l in layer_z_map
                and (cand_l + 1) in layer_z_map
                and 0.08 <= (layer_z_map[cand_l] - layer_z_map[cand_l - 1]) <= 0.26
            ):
                brick_last_shifted_layer = cand_l
            else:
                break
    brick_cap_layer = brick_last_shifted_layer + 1
    brick_eligible = enable_brick and (brick_last_shifted_layer >= brick_first_layer)

    vfa_f_overridden = False
    active_vfa_f: Optional[float] = None

    for i, raw in enumerate(lines):
        s = raw.strip()
        if s.startswith("M83"):
            rel_e = True
        elif s.startswith("M82"):
            rel_e = False
        elif s.startswith("END_PRINT") or s.startswith("; EXECUTABLE_BLOCK_END"):
            if brick_active and brick_restore_z is not None:
                out.append(f"G0 Z{brick_restore_z:.3f} ; k1max-opt brick restore\n")
                brick_active = False
                brick_restore_z = None
            if enable_dyn_kin and emitted_kin is not None and not in_end:
                a, atd, scv = KIN_DEFAULT_END
                out.append(
                    f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                    f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt kin restore\n"
                )
                emitted_kin = None
            in_end = True

        lyr = line_layer[i]
        ctype = line_type[i]

        if lyr != prev_layer:
            if brick_active and brick_restore_z is not None:
                out.append(f"G0 Z{brick_restore_z:.3f} ; k1max-opt brick restore\n")
                brick_active = False
                brick_restore_z = None
            prev_layer = lyr

        # Intercept & clamp inline slicer SET_VELOCITY_LIMIT commands (Layer 2+)
        if not in_end and s.startswith("SET_VELOCITY_LIMIT"):
            code = s.split(";", 1)[0]
            for k, v in SVL_PARAM_RE.findall(code):
                fv = float(v)
                if k == "ACCEL":
                    slicer_modal_a = fv
                elif k == "ACCEL_TO_DECEL":
                    slicer_modal_atd = fv
                elif k == "SQUARE_CORNER_VELOCITY":
                    slicer_modal_scv = fv

            if enable_dyn_kin and lyr >= 2:
                cap = (
                    (feature_kinematics(next_move_type[i]) or KIN_FAST)
                    if next_move_is_ext[i]
                    else KIN_TRAVEL_MAX
                )
                clamped = clamp_kinematics(slicer_modal_a, slicer_modal_atd, slicer_modal_scv, cap)
                orig_clean = s.rstrip()
                if clamped != emitted_kin:
                    a, atd, scv = clamped
                    out.append(
                        f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                        f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt-svl orig={orig_clean}\n"
                    )
                    emitted_kin = clamped
                    stats["kin_updates"] += 1
                else:
                    # Preserve original line inertly in comment for byte-exact idempotent round-trip
                    out.append(f"; k1max-opt-svl orig={orig_clean}\n")
                continue

        # Handle `;TYPE:` transitions
        if not in_end and ctype != prev_type:
            if brick_active and ctype != "Inner wall":
                if brick_restore_z is not None:
                    out.append(f"G0 Z{brick_restore_z:.3f} ; k1max-opt brick restore\n")
                brick_active = False
                brick_restore_z = None

            # Emit per-feature SET_VELOCITY_LIMIT if slicer didn't already set it
            if enable_dyn_kin and lyr >= 2:
                cap = feature_kinematics(ctype)
                if cap is not None:
                    clamped = clamp_kinematics(slicer_modal_a, slicer_modal_atd, slicer_modal_scv, cap)
                    if clamped != emitted_kin:
                        a, atd, scv = clamped
                        out.append(
                            f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                            f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt {ctype}\n"
                        )
                        emitted_kin = clamped
                        stats["kin_updates"] += 1

            # Volume-conserving, island-order-invariant Brick shift on ALL Inner wall blocks (Layers 3..max-2)
            if (
                brick_eligible
                and rel_e
                and ctype == "Inner wall"
                and brick_first_layer <= lyr <= brick_last_shifted_layer
            ):
                lh = layer_z_map[lyr] - layer_z_map[lyr - 1]
                shift_z = layer_z_map[lyr] + 0.5 * lh
                brick_restore_z = layer_z_map[lyr]
                out.append(f"G0 Z{shift_z:.3f} ; k1max-opt brick +{0.5*lh:.2f}mm\n")
                brick_active = True
                stats["brick_shifts"] += 1

            # Ostwald-de Waele shear-thinning Pressure Advance on type transitions (Layer 3+)
            q_pa = block_pa_q[i]
            if enable_flow_temp and lyr >= 3 and q_pa > 0.5:
                target_pa = flow_to_pa(q_pa)
                if last_pa is None or abs(target_pa - last_pa) >= PA_HYSTERESIS:
                    out.append(
                        f"SET_PRESSURE_ADVANCE ADVANCE={target_pa:.4f} "
                        f"; k1max-opt Qblk={q_pa:.1f}\n"
                    )
                    last_pa = target_pa
                    stats["pa_updates"] += 1

            prev_type = ctype

        # Enforce per-move kinematic envelope even when transitioning from travel back to extrusion mid-type
        if (
            enable_dyn_kin
            and not in_end
            and lyr >= 2
            and line_is_extrude[i]
        ):
            cap = feature_kinematics(ctype)
            if cap is not None:
                clamped = clamp_kinematics(slicer_modal_a, slicer_modal_atd, slicer_modal_scv, cap)
                if clamped != emitted_kin:
                    a, atd, scv = clamped
                    out.append(
                        f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                        f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt {ctype}\n"
                    )
                    emitted_kin = clamped
                    stats["kin_updates"] += 1

        # FOPDT Asymmetric Thermal Feedforward M104 (Layer 3+, safe 240..245C window)
        if (
            enable_flow_temp
            and not in_end
            and lyr >= 3
            and line_is_extrude[i]
            and thermal_q[i] > 0.5
            and (elapsed_t - last_temp_t) >= TEMP_MIN_INTERVAL_S
        ):
            target_t = flow_to_temp(thermal_q[i])
            if last_temp is None or abs(target_t - last_temp) >= TEMP_HYSTERESIS_C:
                out.append(f"M104 S{target_t} ; k1max-opt Q={thermal_q[i]:.1f}mm3/s\n")
                last_temp = target_t
                last_temp_t = elapsed_t
                stats["temp_updates"] += 1

        # Continuous CoreXY VFA feedrate rewrite (coalesced across collinear runs)
        modified = raw
        if line_is_move[i] and line_has_explicit_f[i]:
            vfa_f_overridden = False
            active_vfa_f = None

        tgt_v = vfa_target_speed[i]
        if tgt_v is not None and not in_end:
            new_f = round(tgt_v * 60.0)
            if line_has_explicit_f[i] or active_vfa_f != new_f:
                modified = inject_or_replace_f_tagged(modified, new_f)
                vfa_f_overridden = True
                active_vfa_f = new_f
            stats["vfa_notched"] += 1
        elif vfa_f_overridden and line_is_move[i]:
            if not line_has_explicit_f[i]:
                modified = inject_or_replace_f_tagged(modified, line_modal_f[i])
            vfa_f_overridden = False
            active_vfa_f = None

        # Brick-layer transition E-volume conservation (1.50x on entry Layer 3, 0.50x on cap Layer max-1)
        if (
            brick_eligible
            and rel_e
            and not in_end
            and ctype == "Inner wall"
            and line_is_extrude[i]
        ):
            if lyr == brick_first_layer:
                modified = scale_e_tagged(modified, 1.50)
            elif lyr == brick_cap_layer:
                modified = scale_e_tagged(modified, 0.50)

        # Keep Z-hops inside brick-shifted inner wall consistent
        if brick_active and brick_restore_z is not None and line_is_move[i]:
            code_part = modified.split(";", 1)[0]
            p = parse_params(code_part[2:])
            if "Z" in p and abs(p["Z"] - brick_restore_z) < 0.005:
                lh = layer_z_map[lyr] - layer_z_map[lyr - 1]
                shift_z = brick_restore_z + 0.5 * lh
                nl = "\n" if modified.endswith("\n") else ""
                body = modified[:-1] if nl else modified
                c_part, sep, com_part = body.partition(";")
                mz = Z_PARAM_RE.search(c_part)
                orig_z_str = mz.group(1) if mz else f"{brick_restore_z:.3f}"
                c_part = Z_PARAM_RE.sub(f"Z{shift_z:.3f}", c_part, count=1).rstrip()
                existing_com = f" ;{com_part.lstrip()}" if sep else ""
                modified = f"{c_part}{existing_com} ; k1max-opt-brickz orig_z={orig_z_str}{nl}"

        out.append(modified)
        elapsed_t += line_dt[i]

    header = (
        f"; k1max-gcode-opt v4: vfa_notched={stats['vfa_notched']} "
        f"temp_updates={stats['temp_updates']} "
        f"pa_updates={stats['pa_updates']} "
        f"brick_shifts={stats['brick_shifts']} "
        f"kin_updates={stats['kin_updates']} "
        f"est_time_s={elapsed_t:.1f}\n"
    )
    return [header] + out, stats


def main(argv: List[str]) -> int:
    enable_vfa = "--no-vfa" not in argv
    enable_flow_temp = "--no-flow-temp" not in argv
    enable_brick = "--brick" in argv and "--no-brick" not in argv
    enable_dyn_kin = "--no-dyn-kinematics" not in argv
    files = [a for a in argv[1:] if not a.startswith("--")]
    if not files:
        sys.stderr.write(
            "Usage: k1max_gcode_opt.py [--no-vfa] [--no-flow-temp] [--brick] [--no-dyn-kinematics] <file.gcode>\n"
        )
        return 1

    path = files[-1]
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        lines = f.readlines()

    new_lines, _ = optimize_gcode(
        lines,
        enable_vfa=enable_vfa,
        enable_flow_temp=enable_flow_temp,
        enable_brick=enable_brick,
        enable_dyn_kin=enable_dyn_kin,
    )

    tmp = path + ".k1opt.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.writelines(new_lines)
    os.replace(tmp, path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
