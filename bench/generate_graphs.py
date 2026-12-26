#!/usr/bin/env python3
"""
generate_graphs.py - Renders the 6 empirical K1 Max telemetry SVG charts in assets/ from data/.
Pure Python stdlib (zero third-party plotting libraries required).
"""

import csv
import json
import math
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data"
ASSETS = ROOT / "assets"

BG = "#0d1117"
PANEL = "#161b22"
GRID = "#262c36"
AXIS = "#8b949e"
TEXT = "#e6edf3"
MUTED = "#9ca3af"
CYAN = "#38bdf8"
AMBER = "#f59e0b"
RED = "#f87171"
GREEN = "#34d399"
PURPLE = "#c084fc"


def esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace('"', "&quot;")


def svg_header(w: int, h: int, title: str) -> List[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" '
        f'font-family="ui-monospace, SFMono-Regular, Menlo, Consolas, monospace">',
        f"  <title>{esc(title)}</title>",
        f'  <rect width="{w}" height="{h}" rx="10" fill="{BG}"/>',
    ]


def polyline(pts: List[Tuple[float, float]], color: str, width: float = 2.2, dash: str = "") -> str:
    d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    return f'  <polyline fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round"{da} points="{d}"/>'


def gen_vfa_sweep(analysis: dict) -> None:
    w, h = 920, 470
    lx, rx, ty, by = 78, 885, 76, 405
    pw, ph = rx - lx, by - ty
    vmin, vmax = 20.0, 180.0
    ymin, ymax = 0.0, 820.0

    def sx(v: float) -> float:
        return lx + (v - vmin) / (vmax - vmin) * pw

    def sy(mg: float) -> float:
        return by - (mg - ymin) / (ymax - ymin) * ph

    out = svg_header(w, h, "Creality K1 Max 3200 Hz Constant-Velocity VFA Vibration Spectrum (36T Pulleys)")
    out.append(f'  <text x="{lx}" y="31" fill="{TEXT}" font-size="14.5" font-weight="700">Constant-Velocity VFA Spectrum: 20 to 180 mm/s (3200 Hz ADXL345, Cruise Isolated)</text>')
    out.append(f'  <text x="{lx}" y="50" fill="{MUTED}" font-size="11">36T pulleys (72 mm/rev) + 1.8 deg steppers excite unshaped 208-250 Hz toolhead resonance at 75-95 and 150-180 mm/s</text>')
    out.append(f'  <rect x="{lx}" y="{ty}" width="{pw}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')

    # Shaded resonance zones & quiet valleys
    # Quiet valley 1: 45..52
    out.append(f'  <rect x="{sx(45):.1f}" y="{ty}" width="{sx(53)-sx(45):.1f}" height="{ph}" fill="{GREEN}" fill-opacity="0.09"/>')
    # Axial resonance 1: 73..98
    out.append(f'  <rect x="{sx(73):.1f}" y="{ty}" width="{sx(98)-sx(73):.1f}" height="{ph}" fill="{RED}" fill-opacity="0.10"/>')
    # High-speed pocket: 103..108
    out.append(f'  <rect x="{sx(102):.1f}" y="{ty}" width="{sx(109)-sx(102):.1f}" height="{ph}" fill="{GREEN}" fill-opacity="0.09"/>')
    # 1st harmonic cliff: 146..180
    out.append(f'  <rect x="{sx(146):.1f}" y="{ty}" width="{sx(180)-sx(146):.1f}" height="{ph}" fill="{RED}" fill-opacity="0.10"/>')

    for yv in range(0, 801, 100):
        yy = sy(yv)
        out.append(f'  <line x1="{lx}" y1="{yy:.1f}" x2="{rx}" y2="{yy:.1f}" stroke="{GRID}" stroke-width="1"/>')
        out.append(f'  <text x="{lx - 10}" y="{yy + 4:.1f}" fill="{AXIS}" font-size="11" text-anchor="end">{yv}</text>')

    for xv in range(20, 181, 10):
        xx = sx(xv)
        out.append(f'  <line x1="{xx:.1f}" y1="{ty}" x2="{xx:.1f}" y2="{by}" stroke="{GRID}" stroke-width="1"/>')
        out.append(f'  <text x="{xx:.1f}" y="{by + 18}" fill="{AXIS}" font-size="11" text-anchor="middle">{xv}</text>')

    out.append(f'  <text x="{(lx+rx)/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="12" text-anchor="middle">Print / Travel Cruise Speed (mm/s)</text>')
    out.append(f'  <text x="20" y="{(ty+by)/2:.1f}" fill="{TEXT}" font-size="12" text-anchor="middle" transform="rotate(-90 20 {(ty+by)/2:.1f})">Planar XY Vibration RMS (mg)</text>')

    by_axis = analysis["suite2_vfa_sweep"]["by_axis"]
    for ax_name, col in [("X", CYAN), ("Y", AMBER), ("DIAG", PURPLE)]:
        pts = [(sx(r["speed_mm_s"]), sy(r["rms_xy_mg"])) for r in by_axis[ax_name]]
        out.append(polyline(pts, col, 2.5))
        for px, py in pts:
            out.append(f'  <circle cx="{px:.1f}" cy="{py:.1f}" r="3.2" fill="{col}"/>')

    # Callouts
    out.append(f'  <text x="{sx(49.5):.1f}" y="{sy(108) - 24:.1f}" fill="{GREEN}" font-size="11" text-anchor="middle" font-weight="700">50 mm/s</text>')
    out.append(f'  <text x="{sx(49.5):.1f}" y="{sy(108) - 11:.1f}" fill="{GREEN}" font-size="10" text-anchor="middle">108 mg valley</text>')
    out.append(f'  <text x="{sx(85.5):.1f}" y="{ty + 18}" fill="{RED}" font-size="11" text-anchor="middle" font-weight="700">75-95 mm/s</text>')
    out.append(f'  <text x="{sx(85.5):.1f}" y="{ty + 32}" fill="{RED}" font-size="10" text-anchor="middle">463-528 mg (208-250 Hz)</text>')
    out.append(f'  <text x="{sx(105.5):.1f}" y="{ty + 52}" fill="{GREEN}" font-size="11" text-anchor="middle" font-weight="700">105 mm/s</text>')
    out.append(f'  <text x="{sx(105.5):.1f}" y="{ty + 66}" fill="{GREEN}" font-size="10" text-anchor="middle">Fast wall</text>')
    out.append(f'  <text x="{sx(130):.1f}" y="{sy(450.5) - 10:.1f}" fill="{PURPLE}" font-size="10" text-anchor="middle">130: 451 mg (45 deg)</text>')
    out.append(f'  <text x="{sx(163):.1f}" y="{ty + 18}" fill="{RED}" font-size="11" text-anchor="middle" font-weight="700">150-180 mm/s</text>')
    out.append(f'  <text x="{sx(163):.1f}" y="{ty + 32}" fill="{RED}" font-size="10" text-anchor="middle">535-768 mg 1st harm.</text>')

    # Legend
    lx0 = lx + 14
    ly0 = ty + 18
    out.append(f'  <rect x="{lx0 - 6}" y="{ly0 - 12}" width="218" height="62" rx="5" fill="{BG}" fill-opacity="0.86" stroke="{GRID}"/>')
    for idx, (label, col) in enumerate([("X axis (A+B motors)", CYAN), ("Y axis (A-B motors)", AMBER), ("45 deg (1 CoreXY motor)", PURPLE)]):
        yy = ly0 + idx * 18
        out.append(f'  <line x1="{lx0}" y1="{yy - 3}" x2="{lx0 + 18}" y2="{yy - 3}" stroke="{col}" stroke-width="2.6"/>')
        out.append(f'  <text x="{lx0 + 25}" y="{yy + 1}" fill="{TEXT}" font-size="11">{esc(label)}</text>')

    out.append("</svg>\n")
    (ASSETS / "vfa-speed-sweep.svg").write_text("\n".join(out), encoding="utf-8")


def gen_shaper_and_belts() -> None:
    def read_psd(p: Path):
        freqs, raw_xyz, shaped = [], [], []
        with p.open("r", encoding="utf-8") as f:
            rdr = csv.DictReader(f)
            cols = rdr.fieldnames or []
            sh_col = next((c for c in cols if c.startswith("ei(") and "hump" not in c), cols[-1])
            if "y" in p.name:
                sh_col = next((c for c in cols if c.startswith("mzv(")), sh_col)
            for row in rdr:
                fq = float(row["freq"])
                if 5.0 <= fq <= 130.0:
                    freqs.append(fq)
                    psd_v = float(row["psd_xyz"])
                    freqs_last = psd_v
                    raw_xyz.append(psd_v)
                    shaped.append(psd_v * float(row[sh_col]))
        return freqs, raw_xyz, shaped

    fx, rx_raw, rx_sh = read_psd(DATA / "shaper_psd_x.csv")
    fy, ry_raw, ry_sh = read_psd(DATA / "shaper_psd_y.csv")
    belts = json.loads((DATA / "belts_psd.json").read_text())

    w, h = 920, 420
    out = svg_header(w, h, "Input Shaper X/Y PSD and CoreXY Belt A/B Tension Symmetry")
    out.append(f'  <text x="58" y="30" fill="{TEXT}" font-size="15" font-weight="700">ADXL345 Resonance Spectra: Input Shaper PSD &amp; CoreXY Belt Tension Symmetry</text>')
    out.append(f'  <text x="58" y="49" fill="{MUTED}" font-size="11">Left: X (ei @ 47.0 Hz) &amp; Y (mzv @ 47.4 Hz) raw vs shaped PSD | Right: Belt A (1,-1) vs Belt B (1,1) = 0.0 Hz delta</text>')

    # Left panel: X & Y PSD
    p1x, p1w, py0, ph = 58, 390, 74, 290
    out.append(f'  <rect x="{p1x}" y="{py0}" width="{p1w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    pmax1 = max(max(rx_raw), max(ry_raw)) * 1.08

    def s1x(f: float) -> float:
        return p1x + (f - 5.0) / 125.0 * p1w

    def s1y(v: float) -> float:
        return py0 + ph - (v / pmax1) * ph

    for fq in (20, 40, 47, 60, 80, 100, 120):
        xx = s1x(fq)
        col = GREEN if fq == 47 else GRID
        out.append(f'  <line x1="{xx:.1f}" y1="{py0}" x2="{xx:.1f}" y2="{py0+ph}" stroke="{col}" stroke-width="1" stroke-dasharray="{"3,3" if fq==47 else ""}"/>')
        if fq != 47:
            out.append(f'  <text x="{xx:.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{fq}</text>')

    out.append(polyline([(s1x(f), s1y(v)) for f, v in zip(fx, rx_raw)], CYAN, 2.0))
    out.append(polyline([(s1x(f), s1y(v)) for f, v in zip(fy, ry_raw)], AMBER, 2.0))
    out.append(polyline([(s1x(f), s1y(v)) for f, v in zip(fy, ry_sh)], GREEN, 1.8, "4,3"))
    out.append(f'  <text x="{s1x(47)+6:.1f}" y="{py0+18}" fill="{GREEN}" font-size="10" font-weight="700">47.0 / 47.4 Hz</text>')
    out.append(f'  <text x="{p1x + p1w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">X &amp; Y Axis Frequency (Hz)</text>')
    out.append(f'  <text x="{p1x + 10}" y="{py0 + 18}" fill="{CYAN}" font-size="11">X raw PSD</text>')
    out.append(f'  <text x="{p1x + 10}" y="{py0 + 34}" fill="{AMBER}" font-size="11">Y raw PSD</text>')
    out.append(f'  <text x="{p1x + 10}" y="{py0 + 50}" fill="{GREEN}" font-size="11">Y shaped (mzv 1.2%)</text>')

    # Right panel: Belt A vs Belt B
    p2x, p2w = 492, 395
    out.append(f'  <rect x="{p2x}" y="{py0}" width="{p2w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    bf = belts["freq_hz"]
    ba = belts["belt_a_psd"]
    bb = belts["belt_b_psd"]
    pmax2 = max(max(ba), max(bb)) * 1.08

    def s2x(f: float) -> float:
        return p2x + (f - 5.0) / 125.0 * p2w

    def s2y(v: float) -> float:
        return py0 + ph - (v / pmax2) * ph

    for fq in (20, 40, 60, 80, 100, 120):
        xx = s2x(fq)
        out.append(f'  <line x1="{xx:.1f}" y1="{py0}" x2="{xx:.1f}" y2="{py0+ph}" stroke="{GRID}" stroke-width="1"/>')
        out.append(f'  <text x="{xx:.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{fq}</text>')

    out.append(polyline([(s2x(f), s2y(v)) for f, v in zip(bf, ba)], CYAN, 2.2))
    out.append(polyline([(s2x(f), s2y(v)) for f, v in zip(bf, bb)], PURPLE, 2.0, "5,3"))
    out.append(f'  <text x="{p2x + 12}" y="{py0 + 18}" fill="{CYAN}" font-size="11">Belt A (axis 1,-1)</text>')
    out.append(f'  <text x="{p2x + 12}" y="{py0 + 34}" fill="{PURPLE}" font-size="11">Belt B (axis 1,1)</text>')
    out.append(f'  <text x="{p2x + 12}" y="{py0 + 52}" fill="{GREEN}" font-size="11" font-weight="700">Peak delta: 0.0 Hz (46 / 54 Hz)</text>')
    out.append(f'  <text x="{p2x + p2w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">CoreXY Individual Belt Frequency (Hz)</text>')

    out.append("</svg>\n")
    (ASSETS / "input-shaper-belts-psd.svg").write_text("\n".join(out), encoding="utf-8")


def gen_step_and_zigzag(analysis: dict) -> None:
    s3 = analysis["suite3_step_response"]
    s4 = analysis["suite4_corner_zigzag"]
    w, h = 920, 430
    out = svg_header(w, h, "Start/Stop Settling Time and Short-Segment 25 Hz Support Chatter")
    out.append(f'  <text x="64" y="30" fill="{TEXT}" font-size="15" font-weight="700">Start/Stop Settling Time vs Acceleration &amp; 2.5 mm Support Zig-Zag Chatter</text>')
    out.append(f'  <text x="64" y="49" fill="{MUTED}" font-size="11">Left: Post-stop settling time (ms) w/ Shaper ON vs OFF | Right: 2.5 mm zig-zag excites 0.82 g @ 24.9 Hz across all SCV</text>')

    # Left panel: Settling time vs accel
    p1x, p1w, py0, ph = 64, 390, 74, 295
    out.append(f'  <rect x="{p1x}" y="{py0}" width="{p1w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    ymax1 = 125.0

    def s1x(a: float) -> float:
        return p1x + 25 + (a - 2500.0) / 7500.0 * (p1w - 50)

    def s1y(ms: float) -> float:
        return py0 + ph - min(ms, ymax1) / ymax1 * ph

    for ms_v in (0, 20, 40, 60, 80, 100, 120):
        yy = s1y(ms_v)
        out.append(f'  <line x1="{p1x}" y1="{yy:.1f}" x2="{p1x+p1w}" y2="{yy:.1f}" stroke="{GRID}"/>')
        out.append(f'  <text x="{p1x - 8}" y="{yy + 4:.1f}" fill="{AXIS}" font-size="10" text-anchor="end">{ms_v}</text>')

    for acc in (2500, 4500, 6500, 8500, 10000):
        xx = s1x(acc)
        out.append(f'  <text x="{xx:.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{acc//1000 if acc%1000==0 else acc/1000:.1f}k</text>')

    for ax_name, col in [("X", CYAN), ("Y", AMBER), ("DIAG", PURPLE)]:
        rows = [r for r in s3 if r["axis"] == ax_name and r["shaper"] == "ON"]
        pts = [(s1x(r["accel_mm_s2"]), s1y(r["settle_time_ms"])) for r in rows]
        out.append(polyline(pts, col, 2.4))
        for px, py in pts:
            out.append(f'  <circle cx="{px:.1f}" cy="{py:.1f}" r="3.4" fill="{col}"/>')

    # Unshaped 6500 markers
    x_off = next(r for r in s3 if r["axis"] == "X" and r["shaper"] == "OFF")
    y_off = next(r for r in s3 if r["axis"] == "Y" and r["shaper"] == "OFF")
    out.append(f'  <circle cx="{s1x(6500):.1f}" cy="{s1y(x_off["settle_time_ms"]):.1f}" r="5" fill="none" stroke="{CYAN}" stroke-width="2"/>')
    out.append(f'  <text x="{s1x(6500)+8:.1f}" y="{s1y(x_off["settle_time_ms"])+4:.1f}" fill="{CYAN}" font-size="10">X shaper OFF: 47.8 ms</text>')
    out.append(f'  <circle cx="{s1x(6500):.1f}" cy="{s1y(y_off["settle_time_ms"]):.1f}" r="5" fill="none" stroke="{AMBER}" stroke-width="2"/>')
    out.append(f'  <text x="{s1x(6500)-8:.1f}" y="{s1y(y_off["settle_time_ms"])+4:.1f}" fill="{AMBER}" font-size="10" text-anchor="end">Y shaper OFF: 114.5 ms</text>')
    out.append(f'  <text x="{p1x + p1w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">Acceleration (mm/s^2) - Shaper ON (solid) vs OFF (ring)</text>')
    out.append(f'  <text x="18" y="{py0 + ph/2:.1f}" fill="{TEXT}" font-size="11" text-anchor="middle" transform="rotate(-90 18 {py0 + ph/2:.1f})">Settling Time (ms)</text>')

    # Right panel: SCV square vs 2.5mm zigzag
    p2x, p2w = 505, 380
    out.append(f'  <rect x="{p2x}" y="{py0}" width="{p2w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    ymax2 = 900.0

    def s2x(scv: float) -> float:
        return p2x + 28 + (scv - 3.0) / 9.0 * (p2w - 56)

    def s2y(mg: float) -> float:
        return py0 + ph - mg / ymax2 * ph

    for mg_v in (0, 200, 400, 600, 800):
        yy = s2y(mg_v)
        out.append(f'  <line x1="{p2x}" y1="{yy:.1f}" x2="{p2x+p2w}" y2="{yy:.1f}" stroke="{GRID}"/>')
        out.append(f'  <text x="{p2x - 8}" y="{yy + 4:.1f}" fill="{AXIS}" font-size="10" text-anchor="end">{mg_v}</text>')

    for scv in (3, 5, 7, 9, 12):
        out.append(f'  <text x="{s2x(scv):.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{scv}</text>')

    sq = [r for r in s4 if r["pattern"] == "square_40mm"]
    zz = [r for r in s4 if r["pattern"] == "zigzag_2p5mm"]
    out.append(polyline([(s2x(r["scv"]), s2y(r["rms_xy_mg"])) for r in sq], GREEN, 2.4))
    out.append(polyline([(s2x(r["scv"]), s2y(r["rms_xy_mg"])) for r in zz], AMBER, 2.4))
    out.append(polyline([(s2x(r["scv"]), s2y(r["p95_xy_mg"])) for r in zz], RED, 2.4, "5,3"))

    out.append(f'  <text x="{p2x + 14}" y="{s2y(816) - 8:.1f}" fill="{RED}" font-size="10" font-weight="700">2.5mm zig-zag p95: 816 mg @ 24.9 Hz (unshaped!)</text>')
    out.append(f'  <text x="{p2x + 14}" y="{s2y(455) - 8:.1f}" fill="{AMBER}" font-size="10">2.5mm zig-zag RMS: 448-461 mg</text>')
    out.append(f'  <text x="{p2x + 14}" y="{s2y(325) + 16:.1f}" fill="{GREEN}" font-size="10">40mm square RMS: 324-327 mg (min 249Hz @ SCV 8-9)</text>')
    out.append(f'  <text x="{p2x + p2w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">Square Corner Velocity SCV (mm/s)</text>')

    out.append("</svg>\n")
    (ASSETS / "step-response-and-zigzag.svg").write_text("\n".join(out), encoding="utf-8")


def gen_fan_resonance(analysis: dict) -> None:
    s1 = analysis["suite1_fans_noise"]
    fan0_pts = [
        (0, 0.0, s1[0]["rms_xy_mg"]),
        (15, s1[1]["fan0_pin"] * 100, s1[1]["rms_xy_mg"]),
        (25, s1[2]["fan0_pin"] * 100, s1[2]["rms_xy_mg"]),
        (50, s1[3]["fan0_pin"] * 100, s1[3]["rms_xy_mg"]),
        (75, s1[4]["fan0_pin"] * 100, s1[4]["rms_xy_mg"]),
        (100, s1[5]["fan0_pin"] * 100, s1[5]["rms_xy_mg"]),
    ]
    w, h = 860, 400
    lx, rx, ty, by = 74, 800, 74, 340
    pw, ph = rx - lx, by - ty
    out = svg_header(w, h, "Part Cooling Blower fan0 Non-Linear PWM and 135 Hz Shroud Resonance")
    out.append(f'  <text x="{lx}" y="30" fill="{TEXT}" font-size="15" font-weight="700">Toolhead Blower (fan0) PWM Floor &amp; 135.1 Hz Shroud Resonance</text>')
    out.append(f'  <text x="{lx}" y="49" fill="{MUTED}" font-size="11">50% slicer fan (S128 -> 55.1% actual PWM) hits a 230.4 mg @ 135.1 Hz resonance; 15-42% stays quiet</text>')
    out.append(f'  <rect x="{lx}" y="{ty}" width="{pw}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')

    def sx(pct: float) -> float:
        return lx + pct / 100.0 * pw

    def sy_mg(mg: float) -> float:
        return by - mg / 650.0 * ph

    def sy_pwm(p: float) -> float:
        return by - p / 100.0 * ph

    for mg_v in (0, 100, 200, 300, 400, 500, 600):
        yy = sy_mg(mg_v)
        out.append(f'  <line x1="{lx}" y1="{yy:.1f}" x2="{rx}" y2="{yy:.1f}" stroke="{GRID}"/>')
        out.append(f'  <text x="{lx - 8}" y="{yy + 4:.1f}" fill="{AXIS}" font-size="10" text-anchor="end">{mg_v}</text>')

    for pct in (0, 15, 25, 42, 50, 75, 100):
        xx = sx(pct)
        col = GREEN if pct == 42 else (RED if pct == 50 else GRID)
        out.append(f'  <line x1="{xx:.1f}" y1="{ty}" x2="{xx:.1f}" y2="{by}" stroke="{col}" stroke-dasharray="{"4,3" if pct in (42,50) else ""}"/>')
        out.append(f'  <text x="{xx:.1f}" y="{by + 17}" fill="{col if pct in (42,50) else AXIS}" font-size="10" text-anchor="middle">{pct}%</text>')

    out.append(polyline([(sx(p), sy_pwm(duty)) for p, duty, _ in fan0_pts], CYAN, 2.0, "5,3"))
    out.append(polyline([(sx(p), sy_mg(mg)) for p, _, mg in fan0_pts], AMBER, 2.8))
    for p, _, mg in fan0_pts:
        col = RED if p in (50, 100) else AMBER
        out.append(f'  <circle cx="{sx(p):.1f}" cy="{sy_mg(mg):.1f}" r="4.2" fill="{col}"/>')

    out.append(f'  <text x="{sx(50) + 10:.1f}" y="{sy_mg(230.4) - 8:.1f}" fill="{RED}" font-size="11" font-weight="700">50%: 230.4 mg (135.1 Hz peak!)</text>')
    out.append(f'  <text x="{sx(42) - 8:.1f}" y="{ty + 22}" fill="{GREEN}" font-size="11" text-anchor="end" font-weight="700">42% new overhang cap</text>')
    out.append(f'  <text x="{sx(75):.1f}" y="{sy_mg(161.8) + 18:.1f}" fill="{AMBER}" font-size="10" text-anchor="middle">75%: drops to 161.8 mg</text>')
    out.append(f'  <text x="{sx(15)+6:.1f}" y="{sy_pwm(23.2)-8:.1f}" fill="{CYAN}" font-size="10">Actual PWM duty (fan0_min=25)</text>')
    out.append(f'  <text x="{(lx+rx)/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="12" text-anchor="middle">Slicer Fan Command M106 P0 (% of 255)</text>')
    out.append(f'  <text x="20" y="{(ty+by)/2:.1f}" fill="{TEXT}" font-size="12" text-anchor="middle" transform="rotate(-90 20 {(ty+by)/2:.1f})">Toolhead XY Vibration RMS (mg)</text>')

    out.append("</svg>\n")
    (ASSETS / "fan-resonance-curve.svg").write_text("\n".join(out), encoding="utf-8")


def gen_thermal_step() -> None:
    th = json.loads((DATA / "thermal_step_5hz.json").read_text())
    heat = th["hotend_step_215_to_240"]
    cool = th["hotend_cool_240_to_225_fan25pct"]

    w, h = 920, 410
    out = svg_header(w, h, "K1 Max Ceramic Hotend 5 Hz Step Response (Heating vs Cooling Lag)")
    out.append(f'  <text x="64" y="30" fill="{TEXT}" font-size="15" font-weight="700">Ceramic Hotend Asymmetric Step Response (5 Hz Live Extruder Telemetry)</text>')
    out.append(f'  <text x="64" y="49" fill="{MUTED}" font-size="11">Cooling dead-time (3.97 s) &amp; t63 (14.21 s) lag heating (1.89 s, 10.43 s) -> 8.5 s heat / 12.5 s cool lookahead</text>')

    # Left panel: Heating 215 -> 240
    p1x, p1w, py0, ph = 64, 385, 74, 280
    out.append(f'  <rect x="{p1x}" y="{py0}" width="{p1w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    tmax1 = max(pt["t"] for pt in heat)

    def s1x(t: float) -> float:
        return p1x + t / tmax1 * p1w

    def s1y(c: float) -> float:
        return py0 + ph - (c - 214.0) / 32.0 * ph

    for cv in (215, 220, 225, 230, 235, 240, 245):
        yy = s1y(cv)
        out.append(f'  <line x1="{p1x}" y1="{yy:.1f}" x2="{p1x+p1w}" y2="{yy:.1f}" stroke="{GRID}"/>')
        out.append(f'  <text x="{p1x - 8}" y="{yy + 4:.1f}" fill="{AXIS}" font-size="10" text-anchor="end">{cv}C</text>')

    for tv in range(0, int(tmax1) + 1, 5):
        xx = s1x(tv)
        out.append(f'  <line x1="{xx:.1f}" y1="{py0}" x2="{xx:.1f}" y2="{py0+ph}" stroke="{GRID}"/>')
        out.append(f'  <text x="{xx:.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{tv}s</text>')

    out.append(polyline([(s1x(p["t"]), s1y(p["temp"])) for p in heat], AMBER, 2.6))
    out.append(f'  <line x1="{s1x(1.89):.1f}" y1="{py0}" x2="{s1x(1.89):.1f}" y2="{py0+ph}" stroke="{RED}" stroke-dasharray="4,3"/>')
    out.append(f'  <line x1="{s1x(10.43):.1f}" y1="{py0}" x2="{s1x(10.43):.1f}" y2="{py0+ph}" stroke="{GREEN}" stroke-dasharray="4,3"/>')
    out.append(f'  <text x="{s1x(1.89)+5:.1f}" y="{py0+20}" fill="{RED}" font-size="10">L=1.89s</text>')
    out.append(f'  <text x="{s1x(10.43)+5:.1f}" y="{py0+ph-18}" fill="{GREEN}" font-size="10" font-weight="700">t63=10.43s (tau=8.54s, +3.65 C/s)</text>')
    out.append(f'  <text x="{p1x + p1w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">Heating Step: M104 S240 at t=0s</text>')

    # Right panel: Cooling 242.5 -> 225 @ 25% fan0
    p2x, p2w = 505, 385
    out.append(f'  <rect x="{p2x}" y="{py0}" width="{p2w}" height="{ph}" fill="{PANEL}" stroke="{GRID}"/>')
    tmax2 = max(pt["t"] for pt in cool)

    def s2x(t: float) -> float:
        return p2x + t / tmax2 * p2w

    for cv in (215, 220, 225, 230, 235, 240, 245):
        yy = s1y(cv)
        out.append(f'  <line x1="{p2x}" y1="{yy:.1f}" x2="{p2x+p2w}" y2="{yy:.1f}" stroke="{GRID}"/>')

    for tv in range(0, int(tmax2) + 1, 5):
        xx = s2x(tv)
        out.append(f'  <line x1="{xx:.1f}" y1="{py0}" x2="{xx:.1f}" y2="{py0+ph}" stroke="{GRID}"/>')
        out.append(f'  <text x="{xx:.1f}" y="{py0+ph+17}" fill="{AXIS}" font-size="10" text-anchor="middle">{tv}s</text>')

    out.append(polyline([(s2x(p["t"]), s1y(p["temp"])) for p in cool], CYAN, 2.6))
    out.append(f'  <line x1="{s2x(3.97):.1f}" y1="{py0}" x2="{s2x(3.97):.1f}" y2="{py0+ph}" stroke="{RED}" stroke-dasharray="4,3"/>')
    out.append(f'  <line x1="{s2x(14.21):.1f}" y1="{py0}" x2="{s2x(14.21):.1f}" y2="{py0+ph}" stroke="{GREEN}" stroke-dasharray="4,3"/>')
    out.append(f'  <text x="{s2x(3.97)+5:.1f}" y="{py0+20}" fill="{RED}" font-size="10">L=3.97s dead-time</text>')
    out.append(f'  <text x="{s2x(14.21)-6:.1f}" y="{py0+ph-18}" fill="{GREEN}" font-size="10" text-anchor="end" font-weight="700">t63=14.21s (-2.02 C/s @ 25% fan0)</text>')
    out.append(f'  <text x="{p2x + p2w/2:.1f}" y="{h - 14}" fill="{TEXT}" font-size="11" text-anchor="middle">Cooling Step: M104 S225 at t=0s (25% part fan)</text>')

    out.append("</svg>\n")
    (ASSETS / "hotend-thermal-step.svg").write_text("\n".join(out), encoding="utf-8")


def gen_bed_mesh() -> None:
    bm = json.loads((DATA / "bed_mesh_80c.json").read_text())
    rel = bm["mean_centered_z_mm"]
    gx = bm["grid_x_mm"]
    gy = bm["grid_y_mm"]

    w, h = 760, 460
    out = svg_header(w, h, "Hot 80C 300x300mm 6x6 Strain-Gauge Bed Mesh")
    out.append(f'  <text x="54" y="30" fill="{TEXT}" font-size="15" font-weight="700">Hot 80 C Bed Mesh (6x6 Load-Cell Probe, Mean-Centered mm)</text>')
    out.append(f'  <text x="54" y="49" fill="{MUTED}" font-size="10.5">Rigid plane tilt: 0.023 mm across 300 mm (flat) | Bowl warp: 0.521 mm | Probe sigma: 23.0 um</text>')

    x0, y0, cell = 90, 74, 54

    def z_color(dz: float) -> str:
        # Map -0.25 .. +0.35 mm -> cool blue (#1d4ed8) -> dark green (#065f46) -> warm amber/red (#b45309)
        t = max(-1.0, min(1.0, dz / 0.32))
        if t < 0:
            a = -t
            r = int(22 * (1 - a) + 29 * a)
            g = int(85 * (1 - a) + 78 * a)
            b = int(70 * (1 - a) + 216 * a)
        else:
            a = t
            r = int(22 * (1 - a) + 194 * a)
            g = int(85 * (1 - a) + 65 * a)
            b = int(70 * (1 - a) + 12 * a)
        return f"#{r:02x}{g:02x}{b:02x}"

    # Display row 5 (Y=295 rear) at top down to row 0 (Y=5 front) at bottom
    for r_idx in range(6):
        mesh_row = 5 - r_idx
        yy = y0 + r_idx * cell
        out.append(f'  <text x="{x0 - 10}" y="{yy + cell/2 + 4:.1f}" fill="{AXIS}" font-size="11" text-anchor="end">Y={gy[mesh_row]}</text>')
        for c_idx in range(6):
            xx = x0 + c_idx * cell
            dz = rel[mesh_row][c_idx]
            out.append(f'  <rect x="{xx}" y="{yy}" width="{cell-2}" height="{cell-2}" rx="4" fill="{z_color(dz)}" stroke="{GRID}"/>')
            out.append(f'  <text x="{xx + (cell-2)/2:.1f}" y="{yy + (cell-2)/2 + 4:.1f}" fill="{TEXT}" font-size="11" text-anchor="middle" font-weight="600">{dz:+.2f}</text>')

    for c_idx in range(6):
        xx = x0 + c_idx * cell + (cell - 2) / 2
        out.append(f'  <text x="{xx:.1f}" y="{y0 + 6*cell + 18}" fill="{AXIS}" font-size="11" text-anchor="middle">X={gx[c_idx]}</text>')

    # Side stats box
    bx = x0 + 6 * cell + 34
    out.append(f'  <rect x="{bx}" y="{y0}" width="275" height="230" rx="6" fill="{PANEL}" stroke="{GRID}"/>')
    stats_lines = [
        ("Bed Temperature:", "80.0 C (+/-0.10 C @ 7% PWM)"),
        ("Total Z Range:", f"{bm['total_range_mm']:.3f} mm (was 0.774 cold)"),
        ("Rigid Plane Tilt:", "0.023 mm (no Z skip needed)"),
        ("Thermal Bowl:", "Low center (-0.23), high edges"),
        ("10-Tap Repeat.:", "sigma = 23.0 um (range 77.2 um)"),
        ("Compensation:", "KAMP Adaptive + Bicubic (3,3 pps)"),
        ("PETG Plate Prep:", "Bare soap-washed PEI (+0.03 Z)"),
    ]
    for idx, (k, v) in enumerate(stats_lines):
        yy = y0 + 26 + idx * 30
        out.append(f'  <text x="{bx + 14}" y="{yy}" fill="{CYAN}" font-size="11" font-weight="700">{esc(k)}</text>')
        out.append(f'  <text x="{bx + 14}" y="{yy + 14}" fill="{TEXT}" font-size="10.5">{esc(v)}</text>')

    out.append("</svg>\n")
    (ASSETS / "bed-mesh-80c-heatmap.svg").write_text("\n".join(out), encoding="utf-8")


def main() -> int:
    ASSETS.mkdir(parents=True, exist_ok=True)
    analysis = json.loads((DATA / "bench_analysis.json").read_text())
    gen_vfa_sweep(analysis)
    gen_shaper_and_belts()
    gen_step_and_zigzag(analysis)
    gen_fan_resonance(analysis)
    gen_thermal_step()
    gen_bed_mesh()
    for p in sorted(ASSETS.glob("*.svg")):
        print(f"Generated {p.name} ({p.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
