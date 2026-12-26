#!/usr/bin/env python3
"""Unit tests for k1max-gcode-opt.py v3 (leading-dot E.xxx, G2/G3 arcs, standalone modal G1 F)."""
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
    "G1 X100 Y100 Z.24 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 F5400\n",
    "G1 X150 Y100 E.85 ; 90mm/s on layer 1 MUST NOT be touched\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z.44 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 F4500\n",
    "G1 X150 Y100 E.82 ; 75mm/s modal F axial X on layer 2 -> inject F4140\n",
    "G1 X185 Y135 E.82 ; 75mm/s 45-deg diag quiet valley -> MUST restore modal F4500!\n",
    "G1 X235 Y135 E.82 F5400 ; 90mm/s inline F axial X -> F6300\n",
    "G3 X255 Y155 I0 J20 E.65 F3900 ; 65mm/s G3 arc (chord 45-deg) -> F4320\n",
    ";TYPE:Support\n",
    "G1 F2700\n",
    "G1 X257.5 Y155 E.08\n",
    "G1 X257.5 Y157.5 E.08\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z1.04 F18000 ; Z-hop travel\n",
    "G1 Z.64\n",
    ";TYPE:Inner wall\n",
    "G1 F6300\n",
    "G1 X150 Y100 E.85 ; 105mm/s inner wall -> brick shift +0.10mm to Z0.740\n",
    ";TYPE:Outer wall\n",
    "G1 F3000\n",
    "G1 X150 Y150 E.85 ; 50mm/s axial quiet valley -> untouched, Z restored to 0.640\n",
    ";TYPE:Sparse infill\n",
    "G1 F12000\n",
    "G1 X100 Y150 E3.5\n",
    "G1 X100 Y100 E3.5\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z.84 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 F3000\n",
    "G1 X150 Y100 E.85\n",
    ";LAYER_CHANGE\n",
    "G1 X100 Y100 Z1.04 F18000\n",
    ";TYPE:Outer wall\n",
    "G1 F3000\n",
    "G1 X150 Y100 E.85\n",
    "END_PRINT\n",
]

out, stats = mod.optimize_gcode(sample, enable_brick=True)
_, stats_default = mod.optimize_gcode(sample)
assert stats_default["brick_shifts"] == 0, "Brick shift must default to off for multi-island safety"
joined = "".join(out)

assert stats["vfa_notched"] == 3, f"Expected 3 VFA notches, got {stats}"
assert stats["brick_shifts"] == 1, f"Expected 1 brick shift, got {stats}"
assert stats["temp_updates"] >= 1, f"Expected >=1 dynamic M104, got {stats}"
assert stats["pa_updates"] >= 1, f"Expected >=1 dynamic PA, got {stats}"
assert stats["kin_updates"] >= 3, f"Expected >=3 dynamic SET_VELOCITY_LIMIT updates, got {stats}"

assert "E.85 ; 90mm/s on layer 1" in joined and "E.85 F" not in joined.splitlines()[7], "Layer 1 modified!"
assert "G1 X150 Y100 E.82 F4140 ; 75mm/s modal F axial X" in joined, f"Modal VFA inject failed:\n{joined}"
assert "G1 X185 Y135 E.82 F4500 ; 75mm/s 45-deg diag quiet valley" in joined, f"Modal F restore failed:\n{joined}"
assert "G1 X235 Y135 E.82 F6300 ; 90mm/s inline F axial X" in joined
assert "G3 X255 Y155 I0 J20 E.65 F4320" in joined
assert "M104 S234" not in joined, "Temperature dropped below safe 240C floor!"
assert "G0 Z0.740 ; k1max-opt brick +0.10mm" in joined
assert "G0 Z0.640 ; k1max-opt brick restore" in joined

print("ALL K1MAX-GCODE-OPT V3 TESTS PASSED:", stats)
