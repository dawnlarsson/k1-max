#!/usr/bin/env python3
"""Unit tests for k1max-gcode-opt.py v2 (empirically calibrated CoreXY compiler)."""
import importlib.util
import os

spec = importlib.util.spec_from_file_location(
    "k1max_gcode_opt",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "k1max_gcode_opt.py"),
)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

sample = [
    "M83\n",
    "START_PRINT EXTRUDER_TEMP=245 BED_TEMP=85\n",
    ";LAYER_CHANGE\n",
    "G0 X100 Y100 Z0.24 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 X150 Y100 E2.5 F5400 ; 90mm/s on layer 1 MUST NOT be touched\n",
    ";LAYER_CHANGE\n",
    "G0 X100 Y100 Z0.44 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 X150 Y100 E2.2 F4500 ; 75mm/s axial X on layer 2 -> notch down to 69mm/s (F4140)\n",
    "G1 X200 Y100 E2.2 F5400 ; 90mm/s axial X on layer 2 -> notch up to 105mm/s (F6300)\n",
    "G1 X235 Y135 E2.2 F3900 ; 65mm/s 45-deg diag on layer 2 -> notch up to 72mm/s (F4320)\n",
    "G1 X270 Y170 E2.2 F4500 ; 75mm/s 45-deg diag quiet valley -> MUST stay F4500!\n",
    ";TYPE:Support\n",
    "G1 X272.5 Y170 E0.1 F2700\n",
    "G1 X272.5 Y172.5 E0.1 F2700\n",
    ";LAYER_CHANGE\n",
    "G0 X100 Y100 Z0.64 F18000\n",
    ";TYPE:Inner wall\n",
    "G1 X150 Y100 E2.2 F6300 ; 105mm/s inner wall -> brick shift +0.10mm to Z0.740\n",
    ";TYPE:Outer wall\n",
    "G1 X150 Y150 E2.2 F3000 ; 50mm/s axial quiet valley -> untouched, Z restored to 0.640\n",
    ";TYPE:Sparse infill\n",
    "G1 X100 Y150 E4.5 F12000\n",
    "G1 X100 Y100 E4.5 F12000\n",
    ";LAYER_CHANGE\n",
    "G0 X100 Y100 Z0.84 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 X150 Y100 E2.2 F3000\n",
    ";LAYER_CHANGE\n",
    "G0 X100 Y100 Z1.04 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 X150 Y100 E2.2 F3000\n",
    "END_PRINT\n",
]

out, stats = mod.optimize_gcode(sample)
joined = "".join(out)

assert stats["vfa_notched"] == 3, f"Expected 3 direction-aware VFA notches, got {stats}"
assert stats["brick_shifts"] == 1, f"Expected 1 brick shift, got {stats}"
assert stats["temp_updates"] >= 1, f"Expected >=1 dynamic M104, got {stats}"
assert stats["pa_updates"] >= 1, f"Expected >=1 dynamic PA, got {stats}"
assert stats["kin_updates"] >= 3, f"Expected >=3 dynamic SET_VELOCITY_LIMIT updates, got {stats}"

# Layer 1 90mm/s move must stay F5400
assert "F5400 ; 90mm/s on layer 1" in joined, "Layer 1 was modified!"
# Layer 2 axial vs diagonal VFA routing
assert "F4140 ; 75mm/s axial X" in joined, "75mm/s axial notch failed"
assert "F6300 ; 90mm/s axial X" in joined, "90mm/s axial notch failed"
assert "F4320 ; 65mm/s 45-deg diag" in joined, "65mm/s diagonal notch failed"
assert "F4500 ; 75mm/s 45-deg diag quiet valley" in joined, "75mm/s diagonal quiet valley was wrongly modified!"
# Dynamic per-feature kinematics
assert "SET_VELOCITY_LIMIT ACCEL=2200 ACCEL_TO_DECEL=1100 SQUARE_CORNER_VELOCITY=4.0 ; k1max-opt Support" in joined
assert "SET_VELOCITY_LIMIT ACCEL=3500 ACCEL_TO_DECEL=2500 SQUARE_CORNER_VELOCITY=5.0 ; k1max-opt Outer wall" in joined
assert "SET_VELOCITY_LIMIT ACCEL=6000 ACCEL_TO_DECEL=4000 SQUARE_CORNER_VELOCITY=8.0 ; k1max-opt Inner wall" in joined
assert "SET_VELOCITY_LIMIT ACCEL=8000 ACCEL_TO_DECEL=5000 SQUARE_CORNER_VELOCITY=5.0 ; k1max-opt kin restore" in joined
# Brick shift + restore must bracket Inner wall on Layer 3
assert "G0 Z0.740 ; k1max-opt brick +0.10mm" in joined, "Brick shift missing"
assert "G0 Z0.640 ; k1max-opt brick restore" in joined, "Brick restore missing"

print("ALL K1MAX-GCODE-OPT V2 TESTS PASSED:", stats)
