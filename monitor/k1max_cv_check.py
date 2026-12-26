#!/usr/bin/env python3
"""
k1max_cv_check.py - Fast local computer-vision print defect analyzer for K1 Max (720p MJPEG snapshots).

Zero cloud, zero external dependencies beyond NumPy + Pillow (<35 ms per frame).
Compares current snapshot against the print's baseline frame to mask static chamber hardware
(Z leadscrews, rear fan grille, build-plate scuffs) and evaluates 3 physical defect signatures:
  1. Scorched "toasty booger" detector (golden-brown oxidized PETG crust on white/neutral prints)
  2. Spaghetti / thin-strand chaos detector (high-pass filament ridge density + orientation disorder)
  3. Build-plate detachment detector (established print footprint suddenly vanishing from bed zone)

CLI usage:
  /usr/bin/python3 k1max_cv_check.py --current <snap.jpg> [--baseline <base.jpg>] [--prev-plate-px <int>]
Outputs a single JSON line to stdout.
"""

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np
from PIL import Image

# Print-volume ROI on 1280x720 K1 Max camera (excludes top copper GT2 belts y<290, left leadscrew x<130, and rear-right Z leadscrew x>920)
ROI_Y0, ROI_Y1 = 290, 705
ROI_X0, ROI_X1 = 130, 920

# Lower build-plate footprint sub-ROI (within ROI coordinates: y 430..700 => 140..415)
PLATE_SUB_Y0 = 140


def box_blur_7(arr: np.ndarray) -> np.ndarray:
    """Fast separable 7x7 box blur in pure NumPy."""
    pad_y = np.pad(arr, ((3, 3), (0, 0)), mode="edge")
    cs_y = np.cumsum(np.pad(pad_y, ((1, 0), (0, 0)), mode="constant"), axis=0)
    blur_y = (cs_y[7:, :] - cs_y[:-7, :]) / 7.0

    pad_x = np.pad(blur_y, ((0, 0), (3, 3)), mode="edge")
    cs_x = np.cumsum(np.pad(pad_x, ((0, 0), (1, 0)), mode="constant"), axis=1)
    return (cs_x[:, 7:] - cs_x[:, :-7]) / 7.0


def load_rgb(path: Path) -> np.ndarray:
    with Image.open(path) as im:
        im_rgb = im.convert("RGB")
        if im_rgb.size != (1280, 720):
            im_rgb = im_rgb.resize((1280, 720), Image.Resampling.BILINEAR)
        return np.asarray(im_rgb, dtype=np.float32)


def analyze_frame(
    cur_rgb: np.ndarray,
    base_rgb: Optional[np.ndarray] = None,
    prev_plate_px: int = 0,
    z_pos: float = 0.0,
) -> Dict[str, Any]:
    roi = cur_rgb[ROI_Y0:ROI_Y1, ROI_X0:ROI_X1]
    r, g, b = roi[:, :, 0], roi[:, :, 1], roi[:, :, 2]
    gray = 0.299 * r + 0.587 * g + 0.114 * b

    if base_rgb is not None:
        broi = base_rgb[ROI_Y0:ROI_Y1, ROI_X0:ROI_X1]
        bgray = 0.299 * broi[:, :, 0] + 0.587 * broi[:, :, 1] + 0.114 * broi[:, :, 2]
        fg_mask = np.abs(gray - bgray) > 22.0
        # Also require warm shift relative to baseline for booger detection
        base_warm_diff = (r - b) - (broi[:, :, 0] - broi[:, :, 2])
    else:
        fg_mask = gray > 110.0
        base_warm_diff = r - b

    fg_px = int(np.sum(fg_mask))

    # 1. Scorched golden-brown / amber PETG "booger" signature
    # Oxidized white PETG turns amber/caramel: R > G > B with strong R-B chroma
    amber_mask = (
        fg_mask
        & (r > 95.0)
        & (g > 52.0)
        & (r > g + 10.0)
        & (g >= b + 8.0)
        & ((r - b) > 38.0)
        & (base_warm_diff > 28.0)
    )
    # Suppress isolated single-pixel sensor noise using 7x7 local density >= 0.25 (~12 neighbors)
    amber_density = box_blur_7(amber_mask.astype(np.float32))
    clustered_booger_px = int(np.sum(amber_mask & (amber_density >= 0.24)))

    # 2. Spaghetti / thin-strand chaos detector
    # Thin extruded strands stand out strongly above a 7x7 local box blur (high-pass ridge)
    smooth = box_blur_7(gray)
    ridge_mask = fg_mask & ((gray - smooth) > 20.0) & (gray > 68.0)
    ridge_px = int(np.sum(ridge_mask))

    # Compute gradient orientation disorder across 32x32 tiles containing ridges
    gx = np.zeros_like(gray)
    gy = np.zeros_like(gray)
    gx[:, 1:-1] = 0.5 * (gray[:, 2:] - gray[:, :-2])
    gy[1:-1, :] = 0.5 * (gray[2:, :] - gray[:-2, :])
    gmag = np.hypot(gx, gy)
    # Double-angle structure coherence: coherent parallel layer lines have |mean(exp(i*2*theta))| ~ 1;
    # tangled spaghetti strands in a tile have low coherence (< 0.48) and high ridge density.
    chaotic_tiles = 0
    th, tw = 32, 32
    h, w = gray.shape
    for ty in range(0, h - th + 1, th):
        for tx in range(0, w - tw + 1, tw):
            rm = ridge_mask[ty : ty + th, tx : tx + tw]
            r_cnt = int(np.sum(rm))
            if r_cnt < 26:
                continue
            gm = gmag[ty : ty + th, tx : tx + tw][rm]
            valid = gm > 12.0
            if int(np.sum(valid)) < 20:
                continue
            tx_g = gx[ty : ty + th, tx : tx + tw][rm][valid]
            ty_g = gy[ty : ty + th, tx : tx + tw][rm][valid]
            m2 = tx_g * tx_g + ty_g * ty_g + 1e-6
            # cos(2*theta) = (gx^2 - gy^2)/(gx^2+gy^2), sin(2*theta) = 2*gx*gy/(gx^2+gy^2)
            c2 = float(np.mean((tx_g * tx_g - ty_g * ty_g) / m2))
            s2 = float(np.mean((2.0 * tx_g * ty_g) / m2))
            coherence = float(np.hypot(c2, s2))
            # Thin-strand ratio in tile: ridges vs total bright foreground in tile
            fg_tile = max(1, int(np.sum(fg_mask[ty : ty + th, tx : tx + tw])))
            ridge_ratio = r_cnt / float(fg_tile)
            if coherence < 0.46 and ridge_ratio > 0.28:
                chaotic_tiles += 1

    # 3. Build-plate print footprint (for sudden peel/detachment detection)
    plate_fg = fg_mask[PLATE_SUB_Y0:, 60:-60] & (gray[PLATE_SUB_Y0:, 60:-60] > 78.0)
    plate_px = int(np.sum(plate_fg))

    detachment_suspect = False
    if z_pos >= 0.6 and prev_plate_px >= 2200 and plate_px < int(prev_plate_px * 0.40):
        detachment_suspect = True

    booger_suspect = clustered_booger_px >= 55
    spaghetti_suspect = chaotic_tiles >= 12 and ridge_px >= 900

    reasons = []
    if spaghetti_suspect:
        reasons.append(f"spaghetti_chaos(tiles={chaotic_tiles},ridges={ridge_px})")
    if booger_suspect:
        reasons.append(f"scorched_blob(px={clustered_booger_px})")
    if detachment_suspect:
        reasons.append(f"bed_detachment(plate_px={plate_px}<40%_of_{prev_plate_px})")

    return {
        "ok": len(reasons) == 0,
        "DefectSuspect": len(reasons) > 0,
        "reasons": reasons,
        "metrics": {
            "fg_px": fg_px,
            "plate_px": plate_px,
            "clustered_booger_px": clustered_booger_px,
            "ridge_px": ridge_px,
            "chaotic_tiles": chaotic_tiles,
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--current", required=True, type=Path)
    ap.add_argument("--baseline", default=None, type=Path)
    ap.add_argument("--prev-plate-px", default=0, type=int)
    ap.add_argument("--z-pos", default=0.0, type=float)
    args = ap.parse_args()

    if not args.current.exists():
        print(json.dumps({"ok": True, "DefectSuspect": False, "reasons": [], "error": "missing_current"}))
        return 0

    cur = load_rgb(args.current)
    base = load_rgb(args.baseline) if (args.baseline and args.baseline.exists()) else None
    res = analyze_frame(cur, base, prev_plate_px=args.prev_plate_px, z_pos=args.z_pos)
    print(json.dumps(res))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
