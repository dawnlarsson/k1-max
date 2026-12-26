#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-MITNC-1.0
"""Self-contained unit tests for k1max_cv_check.py (720p chamber defect guard)."""

import importlib.util
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("k1max_cv_check", str(HERE / "k1max_cv_check.py"))
cv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cv)

# Construct a realistic dark K1 Max chamber baseline (720x1280x3) including copper top belts
# above y=160 and threaded Z leadscrews at x=50 and x=945 so ROI & baseline masking are tested.
rng = np.random.default_rng(7)
base = rng.normal(loc=31.0, scale=2.2, size=(720, 1280, 3)).clip(0, 255).astype(np.float32)
base[20:140, :] = np.array([150.0, 95.0, 52.0], dtype=np.float32)  # Top copper GT2 belts (outside ROI)
for y in range(250, 580, 6):
    base[y : y + 2, 938:958] = np.array([175.0, 175.0, 175.0], dtype=np.float32)  # Rear-right Z screw

# 1. Empty chamber vs itself -> zero defects (both with and without baseline)
r_empty = cv.analyze_frame(base.copy(), base, prev_plate_px=0, z_pos=0.2)
assert r_empty["ok"] and not r_empty["DefectSuspect"], f"Empty bed false positive: {r_empty}"
r_no_base = cv.analyze_frame(base.copy(), None, prev_plate_px=0, z_pos=1.0)
assert r_no_base["ok"], f"No-baseline empty chamber false positive: {r_no_base}"

# 2. Clean white PETG box with horizontal layer lines -> zero defects
clean_print = base.copy()
clean_print[480:610, 520:740] = np.array([215.0, 218.0, 214.0], dtype=np.float32)
for y in range(480, 610, 4):
    clean_print[y, 520:740] = np.array([175.0, 178.0, 174.0], dtype=np.float32)
r_clean = cv.analyze_frame(clean_print, base, prev_plate_px=20000, z_pos=12.0)
assert r_clean["ok"], f"Clean white PETG triggered false positive: {r_clean}"
assert r_clean["metrics"]["plate_px"] > 20000

# 3. Scorched golden-brown PETG booger on model wall -> flagged
booger_frame = clean_print.copy()
booger_frame[520:534, 600:614] = np.array([185.0, 122.0, 58.0], dtype=np.float32)
r_booger = cv.analyze_frame(booger_frame, base, prev_plate_px=r_clean["metrics"]["plate_px"], z_pos=12.0)
assert r_booger["DefectSuspect"] and any("scorched_blob" in s for s in r_booger["reasons"]), r_booger

# 4. Spaghetti tangle (multi-angle 2px filament strands) -> flagged
spag_frame = clean_print.copy()
for _ in range(95):
    x0 = int(rng.integers(460, 760))
    y0 = int(rng.integers(340, 510))
    ang = float(rng.uniform(0, math.pi))
    for step in range(-35, 35):
        px = int(round(x0 + step * math.cos(ang)))
        py = int(round(y0 + step * math.sin(ang)))
        if 300 <= py < 690 and 150 <= px < 900:
            spag_frame[py : py + 2, px : px + 2] = np.array([220.0, 220.0, 218.0], dtype=np.float32)
r_spag = cv.analyze_frame(spag_frame, base, prev_plate_px=r_clean["metrics"]["plate_px"], z_pos=18.0)
assert r_spag["DefectSuspect"] and any("spaghetti_chaos" in s for s in r_spag["reasons"]), r_spag

# 5. Sudden build-plate detachment -> flagged
r_det = cv.analyze_frame(base.copy(), base, prev_plate_px=r_clean["metrics"]["plate_px"], z_pos=4.0)
assert r_det["DefectSuspect"] and any("bed_detachment" in s for s in r_det["reasons"]), r_det

print("ALL CV DEFECT GUARD TESTS PASSED")
