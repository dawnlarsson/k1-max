#!/usr/bin/env python3
"""Comprehensive QA & mathematical invariant test suite for k1max-gcode-opt.py v4."""

import importlib.util
import math
import os
import re

spec = importlib.util.spec_from_file_location(
    "k1max_gcode_opt",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "k1max_gcode_opt.py"),
)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def total_extruded_e(lines):
    total = 0.0
    for raw in lines:
        s = raw.strip()
        if s.startswith(("G0", "G1", "G2", "G3")):
            p = mod.parse_params(s[2:])
            if "E" in p:
                total += p["E"]
    return total


# --- 1. Continuous 2D CoreXY Spectral VFA Math Checks ---
# Axial X (0 deg) at 75 mm/s (208.3 Hz) & 90 mm/s (250.0 Hz) MUST be notched with >45% spectral cost drop
for v_bad in (75.0, 88.0, 90.0, 165.0, 180.0):
    v_opt = mod.optimal_vfa_speed(v_bad, 1.0, 0.0, 0.088)
    assert v_opt is not None, f"Axial {v_bad} mm/s was not notched!"
    assert mod.corexy_spectral_cost(v_opt, 1.0, 0.0) <= 0.55 * mod.corexy_spectral_cost(v_bad, 1.0, 0.0)

# Axial X at 50 mm/s & 105 mm/s quiet valleys MUST stay untouched
assert mod.optimal_vfa_speed(50.0, 1.0, 0.0, 0.088) is None, "50 mm/s axial quiet valley wrongly shifted!"
assert mod.optimal_vfa_speed(105.0, 1.0, 0.0, 0.088) is None, "105 mm/s axial quiet valley wrongly shifted!"

# 45-deg single-motor CoreXY: 75 mm/s is in a quiet valley (untouched), while 60 & 115 mm/s MUST be notched
u45 = math.sqrt(0.5)
assert mod.optimal_vfa_speed(75.0, u45, u45, 0.088) is None, "75 mm/s 45-deg quiet valley wrongly shifted!"
for v_diag_bad in (58.0, 62.0, 112.0, 125.0):
    v_opt = mod.optimal_vfa_speed(v_diag_bad, u45, u45, 0.088)
    assert v_opt is not None, f"45-deg {v_diag_bad} mm/s was not notched!"

# Intermediate 30-deg hexagon wall at 115 mm/s (|ux+uy| = 1.366 -> f1 = 218.2 Hz) MUST also be caught!
v_hex = mod.optimal_vfa_speed(115.0, math.cos(math.radians(30)), math.sin(math.radians(30)), 0.088)
assert v_hex is not None, "30-deg intermediate CoreXY resonance missed!"

# --- 2. Ostwald-de Waele Shear-Thinning PA Monotonicity ---
pa_low = mod.flow_to_pa(2.5)
pa_mid = mod.flow_to_pa(7.5)
pa_hi = mod.flow_to_pa(14.0)
assert mod.PA_MAX >= pa_low > pa_mid > pa_hi >= mod.PA_MIN, (pa_low, pa_mid, pa_hi)
assert abs(pa_mid - 0.0400) < 1e-4

# --- 3. Full G-Code State Machine, curved cylinder immunity, SVL clamping, Brick Volume Conservation & Idempotency ---
sample = [
    "G90\n",
    "M83\n",
    "START_PRINT EXTRUDER_TEMP=245 BED_TEMP=85\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z.24 F18000\n",
    "SET_VELOCITY_LIMIT ACCEL=500 ACCEL_TO_DECEL=500 MINIMUM_CRUISE_RATIO=0 SQUARE_CORNER_VELOCITY=4\n",
    ";TYPE:Outer wall\n",
    "G1 F5400\n",
    "G1 X160 Y100 E2.6 ; 90mm/s on layer 1 MUST NOT be touched\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z.44 F18000\n",
    "SET_VELOCITY_LIMIT ACCEL=6500 ACCEL_TO_DECEL=6500 MINIMUM_CRUISE_RATIO=0 SQUARE_CORNER_VELOCITY=9\n",
    ";TYPE:Outer wall\n",
    "G1 F4500\n",
    "G1 X150 Y100 E1.85 ; 50mm long 75mm/s axial X -> notch!\n",
    "G1 X185 Y135 E1.82 ; 49.5mm long 75mm/s 45-deg quiet valley -> restore F4500!\n",
    # 24-facet curved cylinder of 0.8mm chords at 85mm/s -> MUST NOT notch mid-curve (<4mm collinear runs)!
]
for k in range(24):
    ang = (2.0 * math.pi * k) / 24.0
    cx = 150.0 + 3.0 * math.cos(ang)
    cy = 150.0 + 3.0 * math.sin(ang)
    sample.append(f"G1 X{cx:.3f} Y{cy:.3f} E.031 F5100 ; cylinder facet {k}\n")

sample += [
    # Inline OrcaSlicer travel + Gap infill SET_VELOCITY_LIMIT clobber test
    "SET_VELOCITY_LIMIT ACCEL=10000 ACCEL_TO_DECEL=10000 MINIMUM_CRUISE_RATIO=0 SQUARE_CORNER_VELOCITY=12\n",
    "G1 X200 Y200 F30000\n",
    "SET_VELOCITY_LIMIT ACCEL=6500 ACCEL_TO_DECEL=6500 MINIMUM_CRUISE_RATIO=0 SQUARE_CORNER_VELOCITY=10\n",
    ";TYPE:Gap infill\n",
    "G1 F5400\n",
    "G1 X202.5 Y200 E.09\n",
    "G1 X202.5 Y202.5 E.09\n",
    # Retract + travel + deretract mass-conservation test (must contribute 0 net flow)
    "G1 E-.8 F2400\n",
    "G91\n",
    "G1 Z.2 F1200\n",
    "G90\n",
    "G1 X100 Y100 Z.64 F18000\n",
    "G1 E.8 F2400\n",
]

# Add Layers 3, 4, 5, 6 with TWO islands per layer (swapping island order on Layer 4!) to test Brick volume & island safety
for lyr_idx, z_val in [(3, 0.64), (4, 0.84), (5, 1.04), (6, 1.24)]:
    sample.append(";LAYER_CHANGE\n")
    sample.append(f"G1 X100 Y100 Z{z_val + 0.20:.2f} F18000\n")
    sample.append(f"G1 Z{z_val:.2f}\n")
    islands = [((100, 100), (140, 100)), ((180, 180), (220, 180))]
    if lyr_idx == 4:
        islands.reverse()
    for (x0, y0), (x1, y1) in islands:
        sample.append(f"G1 X{x0} Y{y0} F18000\n")
        sample.append(";TYPE:Inner wall\n")
        sample.append("G1 F8400\n")
        sample.append(f"G1 X{x1} Y{y1} E1.45000\n")
        if lyr_idx == 3:
            # Mid-brick Z-hop return test
            sample.append(f"G1 Z{z_val + 0.15:.3f} F18000\n")
            sample.append(f"G1 Z{z_val:.3f} F18000\n")
        sample.append(";TYPE:Outer wall\n")
        sample.append("G1 F3000\n")
        sample.append(f"G1 X{x0} Y{y0} E1.38000\n")
    sample.append(";TYPE:Sparse infill\n")
    sample.append("G1 F9000\n")
    sample.append("G1 X140 Y140 E2.80000\n")
    sample.append("G1 X100 Y140 E2.80000\n")

sample.append("END_PRINT\n")

# Default compile (brick OFF)
out1, stats1 = mod.optimize_gcode(sample)
joined1 = "".join(out1)

# Byte-exact idempotency check (default)
out1_idem, stats1_idem = mod.optimize_gcode(out1)
assert out1_idem == out1, "Default compilation is NOT byte-exact idempotent!"
assert stats1_idem == stats1

# Layer 1 untouched check
assert "SET_VELOCITY_LIMIT ACCEL=500 ACCEL_TO_DECEL=500 MINIMUM_CRUISE_RATIO=0 SQUARE_CORNER_VELOCITY=4" in joined1
assert "G1 X160 Y100 E2.6 ; 90mm/s on layer 1 MUST NOT be touched\n" in joined1

# Curved cylinder facets untouched by VFA check
for k in range(24):
    assert f"E.031 F5100 ; cylinder facet {k}\n" in joined1, f"Cylinder facet {k} was notched!"

# Gap infill inline SET_VELOCITY_LIMIT clamped to 2200 / 1100 / 4.0 and MINIMUM_CRUISE_RATIO stripped
assert "SET_VELOCITY_LIMIT ACCEL=2200 ACCEL_TO_DECEL=1100 SQUARE_CORNER_VELOCITY=4.0" in joined1
assert "SET_VELOCITY_LIMIT ACCEL=8000 ACCEL_TO_DECEL=5000 SQUARE_CORNER_VELOCITY=8.0" in joined1

# Safe temperature window check (strictly 240..245C)
m104_temps = [int(m.group(1)) for m in re.finditer(r"M104 S(\d+) ; k1max-opt", joined1)]
assert len(m104_temps) >= 1
assert all(240 <= t <= 245 for t in m104_temps), f"Unsafe temp in {m104_temps}"

# Brick-enabled compile: verify exact total E volume conservation + byte-exact idempotency!
out_b1, stats_b1 = mod.optimize_gcode(sample, enable_brick=True)
out_b2, stats_b2 = mod.optimize_gcode(out_b1, enable_brick=True)
assert out_b2 == out_b1, "Brick compilation is NOT byte-exact idempotent!"
assert stats_b1["brick_shifts"] == 4  # 2 islands x 2 shifted interior layers (Layers 3 and 4; Layer 5 is 0.5x cap; Layer 6 is top)

e_orig = total_extruded_e(sample)
e_default = total_extruded_e(out1)
e_brick = total_extruded_e(out_b1)
assert abs(e_default - e_orig) < 1e-6, f"Default changed E volume: {e_default} vs {e_orig}"
assert abs(e_brick - e_orig) < 1e-4, f"Brick violated volume conservation: {e_brick} vs {e_orig}"

# Verify cross-mode idempotency (brick ON -> default OFF strips brick cleanly back to out1!)
out_back_to_std, _ = mod.optimize_gcode(out_b1, enable_brick=False)
assert out_back_to_std == out1, "Switching --brick back to default did not recover byte-identical output!"

print("ALL K1MAX-GCODE-OPT V4 QA & INVARIANT TESTS PASSED:", {
    "default_stats": stats1,
    "brick_stats": stats_b1,
    "e_volume_orig_vs_brick": (round(e_orig, 5), round(e_brick, 5)),
})
