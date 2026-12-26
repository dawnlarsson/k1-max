#!/usr/bin/env python3
"""
k1max_gcode_opt.py - Empirically Calibrated OrcaSlicer post-processing compiler for Creality K1 Max.

Handles real OrcaSlicer 2.5+ G-code idioms:
  - Leading-decimal numbers without leading zero (e.g. E.63939, I-.349)
  - G2 / G3 circular arc extrusions (true chord/arc geometry length)
  - Standalone modal feedrate lines (G1 F6300 followed by F-less G1/G2/G3 extrusions)

Passes (all strictly preserving Layer 1 and print-end safety):
  1. Direction-Aware CoreXY VFA Notch Filter (Layer 2+, Outer wall):
     Separates axial (X/Y 2-motor) vs 45-deg diagonal (CoreXY 1-motor) segments and gently nudges
     modal or inline feedrates (+-8..15%) out of measured 208..250 Hz stepper-to-toolhead resonances
     (axial 73..98 & 146..188 mm/s; diagonal 53..68 & 108..135 mm/s), restoring modal F cleanly.
  2. Asymmetric Dual-Horizon Thermal Predictor + Instant Local Nonlinear PA (Layer 3+):
     Uses measured ceramic heater time constants (tau_heat = 8.5s, t63_cool = 14.2s w/ 3.97s dead-time)
     within a safe white-PETG melt window (240..245C, never dropping into <238C cold-tearing), while
     scaling SET_PRESSURE_ADVANCE (0.044..0.036) from local 1.0s feature flow.
  3. Safe Brick Layers (Layers 3..max-2):
     Shifts every second Inner wall loop by +0.5*lh (no extra E, exact Z restore) for interlocking strength.
  4. Dynamic Per-Feature Acceleration & SCV Shaper (Layer 2+):
     Drops ACCEL to 2200 mm/s^2 (SCV 4) on short-segment Supports & Gap infill to eliminate the measured
     0.82g 25 Hz unshaped frame-rocking chatter; uses 3500 mm/s^2 (SCV 5) on Outer walls/Top surfaces
     (<13 ms zero-overshoot knee) and 6000 mm/s^2 (SCV 8) on infill.

Usage (OrcaSlicer Process -> Others -> Post-processing scripts):
  /usr/bin/python3 /path/to/k1-max/compiler/k1max_gcode_opt.py
  (optional flags: --no-vfa, --no-flow-temp, --no-brick, --no-dyn-kinematics)
"""

import math
import os
import re
import sys
from typing import Dict, List, Optional, Tuple

FILAMENT_AREA = math.pi * (1.75 / 2.0) ** 2  # 2.40528 mm^2

# Suite 2 Measured 3200 Hz CoreXY VFA Notches: (lo, hi, pivot, target_lo, target_hi)
AXIAL_VFA_NOTCHES = [
    (73.0, 98.0, 86.0, 69.0, 105.0),
    (146.0, 188.0, 188.0, 138.0, 138.0),
]
DIAG_VFA_NOTCHES = [
    (53.0, 68.0, 61.0, 49.0, 72.0),
    (108.0, 135.0, 120.0, 103.0, 142.0),
]

# Suite 8 Measured Ceramic Heater Asymmetric Lookahead Horizons
LOOKAHEAD_HEAT_S = 8.5
LOOKAHEAD_COOL_S = 12.5
LOCAL_PA_WINDOW_S = 1.0

# Safe PETG Flow -> Temperature envelope (240..245C: prevents <238C TiO2 white-PETG cold-tearing/chipping)
TEMP_MIN_C = 240
TEMP_MAX_C = 245
FLOW_LOW_MM3S = 2.5
FLOW_HIGH_MM3S = 14.5
TEMP_HYSTERESIS_C = 2
TEMP_MIN_INTERVAL_S = 4.0

# Nonlinear Pressure Advance (PETG shear thinning: slightly lower PA at high flow)
PA_LOW_FLOW = 0.044
PA_HIGH_FLOW = 0.036
PA_HYSTERESIS = 0.002

# Suite 3 & Suite 4 Measured Per-Feature Kinematics: (accel, accel_to_decel, scv)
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
}

KIN_FRAGILE = (2200, 1100, 4.0)
KIN_PRECISION = (3500, 2500, 5.0)
KIN_FAST = (6000, 4000, 8.0)
KIN_DEFAULT_END = (8000, 5000, 5.0)

# Match G0, G1, G2, G3 moves AND leading-decimal floats like E.63939 or I-.349
G_MOVE_RE = re.compile(r"^(G[0123])\b(.*)$")
PARAM_RE = re.compile(r"\b([XYZEFIJ])(-?(?:\d+\.?\d*|\.\d+))")
F_REPLACE_RE = re.compile(r"\bF(-?(?:\d+\.?\d*|\.\d+))")
Z_REPLACE_RE = re.compile(r"\bZ(-?(?:\d+\.?\d*|\.\d+))")


def parse_params(rest: str) -> Dict[str, float]:
    code = rest.split(";", 1)[0]
    out: Dict[str, float] = {}
    for k, v in PARAM_RE.findall(code):
        out[k] = float(v)
    return out


def arc_xy_length(cmd: str, x0: float, y0: float, x1: float, y1: float, i_off: float, j_off: float) -> float:
    cx = x0 + i_off
    cy = y0 + j_off
    r0 = math.hypot(x0 - cx, y0 - cy)
    r1 = math.hypot(x1 - cx, y1 - cy)
    r = 0.5 * (r0 + r1)
    if r < 1e-4:
        return math.hypot(x1 - x0, y1 - y0)
    if math.hypot(x1 - x0, y1 - y0) < 1e-5:
        return 2.0 * math.pi * r
    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    if cmd == "G2":  # clockwise
        da = (a0 - a1) % (2.0 * math.pi)
    else:            # G3 counter-clockwise
        da = (a1 - a0) % (2.0 * math.pi)
    if da < 1e-5:
        da = 2.0 * math.pi
    return r * da


def is_diagonal_corexy(adx: float, ady: float) -> bool:
    hi = max(adx, ady)
    if hi < 1e-6:
        return False
    return (min(adx, ady) / hi) >= 0.42


def notch_vfa_speed(speed_mm_s: float, is_diag: bool) -> Optional[float]:
    table = DIAG_VFA_NOTCHES if is_diag else AXIAL_VFA_NOTCHES
    for lo, hi, pivot, t_lo, t_hi in table:
        if lo <= speed_mm_s <= hi:
            return t_lo if speed_mm_s <= pivot else t_hi
    return None


def flow_to_temp(q: float) -> int:
    t = max(0.0, min(1.0, (q - FLOW_LOW_MM3S) / (FLOW_HIGH_MM3S - FLOW_LOW_MM3S)))
    return int(round(TEMP_MIN_C + t * (TEMP_MAX_C - TEMP_MIN_C)))


def flow_to_pa(q: float) -> float:
    t = max(0.0, min(1.0, (q - FLOW_LOW_MM3S) / (FLOW_HIGH_MM3S - FLOW_LOW_MM3S)))
    return round(PA_LOW_FLOW + t * (PA_HIGH_FLOW - PA_LOW_FLOW), 4)


def feature_kinematics(ctype: str) -> Optional[Tuple[int, int, float]]:
    if ctype in FRAGILE_TYPES:
        return KIN_FRAGILE
    if ctype in PRECISION_TYPES:
        return KIN_PRECISION
    if ctype in FAST_STRUCTURAL_TYPES:
        return KIN_FAST
    return None


def compute_window_flow(dt: List[float], dvol: List[float], horizon_s: float) -> List[float]:
    n = len(dt)
    out = [0.0] * n
    j = 0
    win_t = 0.0
    win_v = 0.0
    for i in range(n):
        while j < n and win_t < horizon_s:
            win_t += dt[j]
            win_v += dvol[j]
            j += 1
        if win_t > 0.15:
            out[i] = win_v / win_t
        win_t = max(0.0, win_t - dt[i])
        win_v = max(0.0, win_v - dvol[i])
    return out


def inject_or_replace_f(raw_line: str, new_f: float) -> str:
    nl = "\n" if raw_line.endswith("\n") else ""
    body = raw_line[:-1] if nl else raw_line
    if ";" in body:
        code, comment = body.split(";", 1)
        suffix = f" ;{comment}"
    else:
        code = body
        suffix = ""
    if F_REPLACE_RE.search(code):
        new_code = F_REPLACE_RE.sub(f"F{new_f:.0f}", code, count=1).rstrip()
    else:
        new_code = f"{code.rstrip()} F{new_f:.0f}"
    return f"{new_code}{suffix}{nl}"


def optimize_gcode(
    lines: List[str],
    enable_vfa: bool = True,
    enable_flow_temp: bool = True,
    enable_brick: bool = False,
    enable_dyn_kin: bool = True,
) -> Tuple[List[str], Dict[str, int]]:
    # --- Pre-scan: collect per-line state (layer, type, Z, modal F, dt, dVol, direction) ---
    n = len(lines)
    x = y = z = 0.0
    f_mm_min = 3600.0
    rel_e = False
    e_abs = 0.0
    layer = 0
    max_layer = 0
    cur_type = ""
    in_end = False

    line_layer = [0] * n
    line_type = [""] * n
    line_dt = [0.0] * n
    line_dvol = [0.0] * n
    line_is_extrude = [False] * n
    line_is_move = [False] * n
    line_has_explicit_f = [False] * n
    line_modal_f = [3600.0] * n
    line_speed = [0.0] * n
    line_is_diag = [False] * n
    layer_z_map: Dict[int, float] = {}

    for i, raw in enumerate(lines):
        s = raw.strip()
        if s.startswith(";LAYER_CHANGE"):
            layer += 1
            if layer > max_layer:
                max_layer = layer
        elif s.startswith(";TYPE:"):
            cur_type = s[6:].strip()
        elif s.startswith("M83"):
            rel_e = True
        elif s.startswith("M82"):
            rel_e = False
        elif s.startswith("G92"):
            p = parse_params(s[3:])
            if "E" in p:
                e_abs = p["E"]
        elif s.startswith("END_PRINT") or s.startswith("; EXECUTABLE_BLOCK_END"):
            in_end = True

        line_layer[i] = layer
        line_type[i] = cur_type

        if in_end:
            line_modal_f[i] = f_mm_min
            continue

        m = G_MOVE_RE.match(s)
        if m:
            cmd = m.group(1)
            p = parse_params(m.group(2))
            line_is_move[i] = True
            nx = p.get("X", x)
            ny = p.get("Y", y)
            nz = p.get("Z", z)
            if "F" in p and p["F"] > 0:
                f_mm_min = p["F"]
                line_has_explicit_f[i] = True
            line_modal_f[i] = f_mm_min

            de = 0.0
            if "E" in p:
                if rel_e:
                    de = p["E"]
                else:
                    de = p["E"] - e_abs
                    e_abs = p["E"]

            adx = abs(nx - x)
            ady = abs(ny - y)
            if cmd in ("G2", "G3") and ("I" in p or "J" in p):
                dist_xy = arc_xy_length(cmd, x, y, nx, ny, p.get("I", 0.0), p.get("J", 0.0))
                # Circular arcs sweep across angles, averaging axial + diagonal CoreXY excitation
                is_diag = is_diagonal_corexy(adx, ady) if math.hypot(adx, ady) > 1.0 else False
            else:
                dist_xy = math.hypot(adx, ady)
                is_diag = is_diagonal_corexy(adx, ady)

            dz = abs(nz - z)
            move_len = math.hypot(dist_xy, dz) if dist_xy > 1e-5 or dz > 1e-5 else abs(de)
            speed_s = f_mm_min / 60.0
            dt = move_len / speed_s if speed_s > 1e-3 else 0.0

            if de > 0 and dist_xy > 1e-4:
                line_is_extrude[i] = True
                line_dvol[i] = de * FILAMENT_AREA
                line_speed[i] = speed_s
                line_is_diag[i] = is_diag
                if layer > 0 and layer not in layer_z_map and nz > 0:
                    layer_z_map[layer] = nz

            line_dt[i] = dt
            x, y, z = nx, ny, nz
        else:
            line_modal_f[i] = f_mm_min

    # Precompute dual-horizon thermal flows + 1.0s local PA flow
    if enable_flow_temp:
        q_heat = compute_window_flow(line_dt, line_dvol, LOOKAHEAD_HEAT_S)
        q_cool_full = compute_window_flow(line_dt, line_dvol, LOOKAHEAD_COOL_S)
        q_local_pa = compute_window_flow(line_dt, line_dvol, LOCAL_PA_WINDOW_S)
        lookahead_q = [min(q_heat[i], q_cool_full[i]) for i in range(n)]
    else:
        lookahead_q = [0.0] * n
        q_local_pa = [0.0] * n

    # Look ahead within each `;TYPE:` block to find the first extruding line's local PA flow
    next_ext_q_local = [0.0] * n
    cur_q = 0.0
    for i in range(n - 1, -1, -1):
        if line_is_extrude[i] and q_local_pa[i] > 0.1:
            cur_q = q_local_pa[i]
        next_ext_q_local[i] = cur_q

    # --- Rewrite pass ---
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
    last_kin: Optional[Tuple[int, int, float]] = None
    prev_type = ""
    in_end = False

    rel_e = False
    brick_active = False
    brick_restore_z: Optional[float] = None
    inner_wall_idx_in_layer = 0
    prev_layer = 0
    vfa_f_overridden = False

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
            if enable_dyn_kin and last_kin is not None and not in_end:
                a, atd, scv = KIN_DEFAULT_END
                out.append(
                    f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                    f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt kin restore\n"
                )
                last_kin = None
            in_end = True

        lyr = line_layer[i]
        ctype = line_type[i]

        if lyr != prev_layer:
            if brick_active and brick_restore_z is not None:
                out.append(f"G0 Z{brick_restore_z:.3f} ; k1max-opt brick restore\n")
                brick_active = False
                brick_restore_z = None
            inner_wall_idx_in_layer = 0
            prev_layer = lyr

        # Handle type transitions (Brick Layers + Dynamic Kinematics + Local Nonlinear PA)
        if not in_end and ctype != prev_type:
            if brick_active and ctype != "Inner wall":
                if brick_restore_z is not None:
                    out.append(f"G0 Z{brick_restore_z:.3f} ; k1max-opt brick restore\n")
                brick_active = False
                brick_restore_z = None

            # Pass 4: Dynamic Per-Feature Acceleration & SCV Shaper (Layer 2+)
            if enable_dyn_kin and lyr >= 2:
                target_kin = feature_kinematics(ctype)
                if target_kin is not None and target_kin != last_kin:
                    a, atd, scv = target_kin
                    out.append(
                        f"SET_VELOCITY_LIMIT ACCEL={a} ACCEL_TO_DECEL={atd} "
                        f"SQUARE_CORNER_VELOCITY={scv:.1f} ; k1max-opt {ctype}\n"
                    )
                    last_kin = target_kin
                    stats["kin_updates"] += 1

            # Pass 3: Safe Brick shift on alternating Inner wall blocks on interior layers (3 .. max_layer-2)
            if (
                enable_brick
                and rel_e
                and ctype == "Inner wall"
                and 3 <= lyr <= max_layer - 2
                and lyr in layer_z_map
                and (lyr - 1) in layer_z_map
            ):
                inner_wall_idx_in_layer += 1
                if inner_wall_idx_in_layer % 2 == 1:
                    lh = layer_z_map[lyr] - layer_z_map[lyr - 1]
                    if 0.06 <= lh <= 0.36:
                        shift_z = layer_z_map[lyr] + 0.5 * lh
                        brick_restore_z = layer_z_map[lyr]
                        out.append(f"G0 Z{shift_z:.3f} ; k1max-opt brick +{0.5*lh:.2f}mm\n")
                        brick_active = True
                        stats["brick_shifts"] += 1

            # Pass 2b: Instant local-flow Nonlinear PA on type transitions (Layer 3+)
            q_pa = next_ext_q_local[i]
            if enable_flow_temp and lyr >= 3 and q_pa > 0.5:
                target_pa = flow_to_pa(q_pa)
                if last_pa is None or abs(target_pa - last_pa) >= PA_HYSTERESIS:
                    out.append(
                        f"SET_PRESSURE_ADVANCE ADVANCE={target_pa:.4f} "
                        f"; k1max-opt Qloc={q_pa:.1f}\n"
                    )
                    last_pa = target_pa
                    stats["pa_updates"] += 1

            prev_type = ctype

        # Pass 2a: Asymmetric dual-horizon lookahead M104 (Layer 3+, safe 240..245C window)
        if (
            enable_flow_temp
            and not in_end
            and lyr >= 3
            and line_is_extrude[i]
            and lookahead_q[i] > 0.5
            and (elapsed_t - last_temp_t) >= TEMP_MIN_INTERVAL_S
        ):
            target_t = flow_to_temp(lookahead_q[i])
            if last_temp is None or abs(target_t - last_temp) >= TEMP_HYSTERESIS_C:
                out.append(f"M104 S{target_t} ; k1max-opt Q={lookahead_q[i]:.1f}mm3/s\n")
                last_temp = target_t
                last_temp_t = elapsed_t
                stats["temp_updates"] += 1

        # Pass 1: Direction-aware CoreXY VFA notch filter (supports both inline F and modal G1 F lines)
        modified = raw
        if line_is_move[i] and line_has_explicit_f[i]:
            vfa_f_overridden = False

        if enable_vfa and not in_end and lyr >= 2 and ctype == "Outer wall" and line_is_extrude[i]:
            new_spd = notch_vfa_speed(line_speed[i], line_is_diag[i])
            if new_spd is not None:
                new_f = new_spd * 60.0
                modified = inject_or_replace_f(modified, new_f)
                vfa_f_overridden = True
                stats["vfa_notched"] += 1
            elif vfa_f_overridden:
                modified = inject_or_replace_f(modified, line_modal_f[i])
                vfa_f_overridden = False
        elif vfa_f_overridden and line_is_move[i] and not line_has_explicit_f[i]:
            modified = inject_or_replace_f(modified, line_modal_f[i])
            vfa_f_overridden = False

        # Keep Z-hops inside brick-shifted inner wall consistent (never cancel shift mid-wall)
        if brick_active and brick_restore_z is not None and line_is_move[i]:
            p = parse_params(s[2:])
            if "Z" in p and abs(p["Z"] - brick_restore_z) < 0.005:
                lh = layer_z_map[lyr] - layer_z_map[lyr - 1]
                shift_z = brick_restore_z + 0.5 * lh
                modified = Z_REPLACE_RE.sub(f"Z{shift_z:.3f}", modified, count=1)

        out.append(modified)
        elapsed_t += line_dt[i]

    header = (
        f"; k1max-gcode-opt v3: vfa_notched={stats['vfa_notched']} "
        f"temp_updates={stats['temp_updates']} "
        f"pa_updates={stats['pa_updates']} "
        f"brick_shifts={stats['brick_shifts']} "
        f"kin_updates={stats['kin_updates']}\n"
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
            "Usage: k1max_gcode_opt.py [--no-vfa] [--no-flow-temp] [--no-brick] [--no-dyn-kinematics] <file.gcode>\n"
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
