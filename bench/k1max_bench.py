#!/usr/bin/env python3
"""
k1max_bench.py - Comprehensive multi-sensor empirical benchmark suite for Creality K1 Max.

Collects 8 zero-filament hardware telemetry suites via Moonraker HTTP + SSH:
  1. ADXL345 baseline noise floor & fan0/fan2 PWM-to-RPM + blower vibration spectrum
  2. Empirical VFA constant-velocity sweep (20..180 mm/s on X, Y, and 45-deg single-motor CoreXY)
  3. Start/stop inertia & step-response settling time (2500..10000 mm/s^2, Shaper ON vs OFF)
  4. Corner-turn & short-segment gyroid/support chatter vs SQUARE_CORNER_VELOCITY (3..12 mm/s)
  5. Spatial gantry stiffness map across 5 bed zones (FL, FR, Center, RL, RR)
  6. TMC2209 DRV_STATUS health + StallGuard4 SG_RESULT X/Y linear-rod friction map
  7. 4-corner strain-gauge PROBE_ACCURACY repeatability + 4-MCU 32-microstep high-speed load
  8. Hotend ceramic heater step response (dead-time L, tau_heat, tau_cool) & bed PWM stability

All raw ADXL345 3200 Hz CSVs and JSON telemetry are saved to ~/assistant/notes/k1max-cal/bench/
and immediately cleaned from /tmp on the printer so printer RAM tmpfs stays clear.
"""

import base64
import gzip
import io
import json
import math
import os
import pty
import re
import select
import sys
import tarfile
import time
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

HOST = os.environ.get("K1MAX_HOST", "k1max.local")
MOONRAKER = f"http://{HOST}:7125"
SSH_USER = os.environ.get("K1MAX_SSH_USER", "root")
SSH_PASS = os.environ.get("K1MAX_SSH_PASS", "")

BENCH_DIR = Path(os.environ.get("K1MAX_BENCH_DIR", str(Path(__file__).resolve().parent.parent / "data")))
CSV_DIR = BENCH_DIR / "adxl_csv"

# Known tuned baseline to restore in finally:
BASE_SHAPER_X_TYPE = "ei"
BASE_SHAPER_X_FREQ = 47.0
BASE_SHAPER_Y_TYPE = "mzv"
BASE_SHAPER_Y_FREQ = 47.4
BASE_VELOCITY = 800
BASE_ACCEL = 10000
BASE_ACCEL_TO_DECEL = 5000
BASE_SCV = 5.0
BASE_BED_TEMP = 80


def log(msg: str) -> None:
    ts = time.strftime("%H:%M:%S")
    print(f"[{ts}] {msg}", flush=True)


def mr_get(path: str, timeout: float = 10.0) -> Dict[str, Any]:
    url = f"{MOONRAKER}{path}"
    req = urllib.request.Request(url, method="GET")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def mr_query(objects: List[str], timeout: float = 10.0) -> Dict[str, Any]:
    q = "&".join(urllib.parse.quote(o, safe="=") for o in objects)
    return mr_get(f"/printer/objects/query?{q}", timeout=timeout)["result"]["status"]


def mr_gcode(script: str, timeout: float = 180.0) -> None:
    url = f"{MOONRAKER}/printer/gcode/script"
    body = json.dumps({"script": script}).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        resp.read()


def mr_gcode_store(count: int = 40) -> List[Dict[str, Any]]:
    res = mr_get(f"/server/gcode_store?count={count}", timeout=10.0)
    return res.get("result", {}).get("gcode_store", [])


def gcode_with_console(script: str, timeout: float = 120.0) -> List[str]:
    before = mr_gcode_store(5)
    t_mark = before[-1]["time"] if before else 0.0
    n_prev_at_mark = sum(1 for x in before if x["time"] == t_mark)
    mr_gcode(script, timeout=timeout)
    after = mr_gcode_store(80)
    lines: List[str] = []
    seen_at_mark = 0
    for item in after:
        if item["time"] > t_mark:
            lines.append(item["message"])
        elif item["time"] == t_mark:
            seen_at_mark += 1
            if seen_at_mark > n_prev_at_mark:
                lines.append(item["message"])
    return lines


def ssh_exec(remote_cmd: str, timeout: float = 60.0) -> str:
    """Execute remote shell command via pty.fork() + password auth and return stdout."""
    pid, master_fd = pty.fork()
    if pid == 0:
        os.execvp(
            "ssh",
            [
                "ssh",
                "-o", "StrictHostKeyChecking=no",
                "-o", "UserKnownHostsFile=/dev/null",
                "-o", "LogLevel=ERROR",
                "-o", "ConnectTimeout=8",
                f"{SSH_USER}@{HOST}",
                remote_cmd,
            ],
        )

    buf = bytearray()
    sent_pw = False
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                try:
                    chunk = os.read(master_fd, 65536)
                except OSError:
                    break
                if not chunk:
                    break
                buf.extend(chunk)
                if not sent_pw and b"assword:" in buf:
                    os.write(master_fd, (SSH_PASS + "\n").encode("utf-8"))
                    sent_pw = True
                    buf.clear()
    finally:
        try:
            os.close(master_fd)
        except OSError:
            pass
        try:
            os.waitpid(pid, 0)
        except ChildProcessError:
            pass

    text = buf.decode("utf-8", errors="replace").replace("\r\n", "\n")
    if text.startswith("\n"):
        text = text[1:]
    return text


def pull_and_clean_adxl_csvs() -> List[str]:
    """Batch-pull all /tmp/adxl345-*.csv in a single tar.gz+base64 SSH call and clean /tmp."""
    remote_script = (
        "cd /tmp && ls adxl345-*.csv >/dev/null 2>&1 || exit 0; "
        "tar -czf - adxl345-*.csv | base64 && rm -f adxl345-*.csv"
    )
    b64 = ssh_exec(remote_script, timeout=60.0)
    clean_b64 = re.sub(r"[^A-Za-z0-9+/=]", "", b64)
    if not clean_b64:
        return []
    raw_tar = base64.b64decode(clean_b64)
    saved: List[str] = []
    with tarfile.open(fileobj=io.BytesIO(raw_tar), mode="r:gz") as tf:
        for member in tf.getmembers():
            if not member.isfile():
                continue
            bname = os.path.basename(member.name)
            if not bname.startswith("adxl345-") or not bname.endswith(".csv"):
                continue
            fobj = tf.extractfile(member)
            if fobj is not None:
                (CSV_DIR / bname).write_bytes(fobj.read())
                saved.append(bname)
    return saved


def parse_adxl_csv(csv_path: Path) -> Tuple[List[float], List[float], List[float], List[float]]:
    t_arr: List[float] = []
    x_arr: List[float] = []
    y_arr: List[float] = []
    z_arr: List[float] = []
    with csv_path.open("r", encoding="utf-8") as f:
        for line in f:
            if not line or line[0] == "#" or line[0] == "t":
                continue
            parts = line.strip().split(",")
            if len(parts) != 4:
                continue
            try:
                t_arr.append(float(parts[0]))
                x_arr.append(float(parts[1]))
                y_arr.append(float(parts[2]))
                z_arr.append(float(parts[3]))
            except ValueError:
                continue
    return t_arr, x_arr, y_arr, z_arr


def capture_adxl_segment(tag: str, setup_gcode: str, active_gcode: str, pull_now: bool = False) -> str:
    """Move to start, settle, record ADXL345 across active_gcode + M400, return expected CSV filename."""
    if setup_gcode:
        mr_gcode(setup_gcode + "\nM400\nG4 P120")
    mr_gcode(
        f"ACCELEROMETER_MEASURE CHIP=adxl345\n"
        f"{active_gcode}\n"
        f"M400\n"
        f"ACCELEROMETER_MEASURE CHIP=adxl345 NAME={tag}\n"
    )
    if pull_now:
        pull_and_clean_adxl_csvs()
    return f"adxl345-{tag}.csv"


def restore_safe_defaults() -> None:
    log("Restoring safe printer state (nozzle 0C, bed 80C, fans off, shaper & limits restored)...")
    try:
        mr_gcode(
            f"M104 S0\n"
            f"M140 S{BASE_BED_TEMP}\n"
            f"M106 P0 S0\n"
            f"M106 P1 S0\n"
            f"M106 P2 S0\n"
            f"SET_INPUT_SHAPER SHAPER_FREQ_X={BASE_SHAPER_X_FREQ} SHAPER_TYPE_X={BASE_SHAPER_X_TYPE} "
            f"SHAPER_FREQ_Y={BASE_SHAPER_Y_FREQ} SHAPER_TYPE_Y={BASE_SHAPER_Y_TYPE}\n"
            f"SET_VELOCITY_LIMIT VELOCITY={BASE_VELOCITY} ACCEL={BASE_ACCEL} "
            f"ACCEL_TO_DECEL={BASE_ACCEL_TO_DECEL} SQUARE_CORNER_VELOCITY={BASE_SCV}\n"
            f"SET_TMC_FIELD STEPPER=stepper_x FIELD=en_spreadcycle VALUE=1\n"
            f"SET_TMC_FIELD STEPPER=stepper_y FIELD=en_spreadcycle VALUE=1\n"
            f"G90\n"
        )
    except Exception as e:
        log(f"WARN during Moonraker restore: {e}")
    try:
        ssh_exec("rm -f /tmp/adxl345-*.csv")
    except Exception as e:
        log(f"WARN during /tmp cleanup: {e}")


def run_suite_1_fans_and_noise() -> Dict[str, Any]:
    log("Suite 1: ADXL345 baseline noise & fan0/fan2 PWM-to-RPM + vibration floor...")
    mr_gcode("G90\nG1 X150 Y150 Z40 F6000\nM400")
    results = []
    cases = [
        ("base_all_off", "M106 P0 S0\nM106 P2 S0"),
        ("fan0_15pct_S38", "M106 P2 S0\nM106 P0 S38"),
        ("fan0_25pct_S64", "M106 P2 S0\nM106 P0 S64"),
        ("fan0_50pct_S128", "M106 P2 S0\nM106 P0 S128"),
        ("fan0_75pct_S191", "M106 P2 S0\nM106 P0 S191"),
        ("fan0_100pct_S255", "M106 P2 S0\nM106 P0 S255"),
        ("fan2_50pct_S128", "M106 P0 S0\nM106 P2 S128"),
        ("fan2_100pct_S255", "M106 P0 S0\nM106 P2 S255"),
    ]
    for label, cmd in cases:
        mr_gcode(cmd)
        time.sleep(2.5)
        st = mr_query(["fan_feedback", "output_pin fan0", "output_pin fan2"])
        noise_lines = gcode_with_console("MEASURE_AXES_NOISE")
        csv_name = capture_adxl_segment(f"s1_{label}", "", "G4 P900")
        results.append({
            "case": label,
            "fan_feedback": st.get("fan_feedback", {}),
            "fan0_pin_val": st.get("output_pin fan0", {}).get("value"),
            "fan2_pin_val": st.get("output_pin fan2", {}).get("value"),
            "measure_axes_noise": noise_lines,
            "csv": csv_name,
        })
        log(f"  {label}: fan_feedback={st.get('fan_feedback')} pin0={st.get('output_pin fan0',{}).get('value')}")
    mr_gcode("M106 P0 S0\nM106 P2 S0")
    pulled = pull_and_clean_adxl_csvs()
    log(f"  Suite 1 pulled {len(pulled)} ADXL CSVs.")
    return {"cases": results}


def run_suite_2_vfa_sweep() -> Dict[str, Any]:
    log("Suite 2: Empirical VFA speed sweep (20..180 mm/s on X, Y, and 45-deg CoreXY)...")
    speeds = [20, 30, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100, 105, 110, 120, 130, 140, 150, 160, 170, 180]
    sweep_accel = 5000
    mr_gcode(
        f"SET_VELOCITY_LIMIT VELOCITY=800 ACCEL={sweep_accel} "
        f"ACCEL_TO_DECEL={sweep_accel} SQUARE_CORNER_VELOCITY=5"
    )
    records = []
    for axis in ("X", "Y", "DIAG"):
        log(f"  Sweeping axis {axis} across {len(speeds)} speeds...")
        for spd in speeds:
            # Ensure >= 0.70s constant-velocity cruise window after accel/decel ramps
            ramp_dist = (spd * spd) / float(sweep_accel)  # both accel + decel combined = v^2 / a
            stroke = min(180.0, max(50.0, ramp_dist + spd * 0.75))
            half = stroke / 2.0
            f_mm_min = spd * 60
            if axis == "X":
                x0, y0 = 150.0 - half, 150.0
                x1, y1 = 150.0 + half, 150.0
            elif axis == "Y":
                x0, y0 = 150.0, 150.0 - half
                x1, y1 = 150.0, 150.0 + half
            else:
                # 45-deg move: length along X and Y is stroke / sqrt(2)
                dxy = half / math.sqrt(2.0)
                x0, y0 = 150.0 - dxy, 150.0 - dxy
                x1, y1 = 150.0 + dxy, 150.0 + dxy

            tag = f"s2_{axis}_{spd:03d}"
            setup = f"G90\nG1 X{x0:.2f} Y{y0:.2f} Z40 F12000"
            active = f"G1 X{x1:.2f} Y{y1:.2f} F{f_mm_min}"
            csv_name = capture_adxl_segment(tag, setup, active)
            records.append({
                "axis": axis,
                "speed_mm_s": spd,
                "accel_mm_s2": sweep_accel,
                "stroke_mm": round(stroke, 2),
                "csv": csv_name,
            })
        pulled = pull_and_clean_adxl_csvs()
        log(f"  Suite 2 ({axis}) pulled {len(pulled)} ADXL CSVs.")
    return {"sweep_accel": sweep_accel, "records": records}


def run_suite_3_step_response() -> Dict[str, Any]:
    log("Suite 3: Start/stop inertia & settling-time step response (2500..10000 mm/s^2)...")
    accels = [2500, 4500, 6500, 8500, 10000]
    speed = 200
    f_mm_min = speed * 60
    records = []

    for axis in ("X", "Y", "DIAG"):
        for acc in accels:
            mr_gcode(
                f"SET_VELOCITY_LIMIT VELOCITY=800 ACCEL={acc} "
                f"ACCEL_TO_DECEL={acc} SQUARE_CORNER_VELOCITY=5"
            )
            if axis == "X":
                x0, y0, x1, y1 = 105.0, 150.0, 195.0, 150.0
            elif axis == "Y":
                x0, y0, x1, y1 = 150.0, 105.0, 150.0, 195.0
            else:
                x0, y0, x1, y1 = 118.0, 118.0, 182.0, 182.0

            tag = f"s3_{axis}_a{acc}_shaperON"
            setup = f"G90\nG1 X{x0:.1f} Y{y0:.1f} Z40 F12000"
            # Include G4 P350 inside capture to measure full post-stop ringing decay
            active = f"G1 X{x1:.1f} Y{y1:.1f} F{f_mm_min}\nG4 P350"
            csv_name = capture_adxl_segment(tag, setup, active)
            records.append({
                "axis": axis,
                "accel_mm_s2": acc,
                "shaper": "ON",
                "speed_mm_s": speed,
                "csv": csv_name,
            })

    # Reference unshaped shot at 6500 mm/s^2 on X and Y to quantify shaper suppression ratio
    mr_gcode("SET_INPUT_SHAPER SHAPER_FREQ_X=0 SHAPER_FREQ_Y=0")
    mr_gcode("SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=6500 ACCEL_TO_DECEL=6500 SQUARE_CORNER_VELOCITY=5")
    for axis, (x0, y0, x1, y1) in [("X", (105.0, 150.0, 195.0, 150.0)), ("Y", (150.0, 105.0, 150.0, 195.0))]:
        tag = f"s3_{axis}_a6500_shaperOFF"
        csv_name = capture_adxl_segment(
            tag,
            f"G90\nG1 X{x0:.1f} Y{y0:.1f} Z40 F12000",
            f"G1 X{x1:.1f} Y{y1:.1f} F{f_mm_min}\nG4 P350",
        )
        records.append({
            "axis": axis,
            "accel_mm_s2": 6500,
            "shaper": "OFF",
            "speed_mm_s": speed,
            "csv": csv_name,
        })
    mr_gcode(
        f"SET_INPUT_SHAPER SHAPER_FREQ_X={BASE_SHAPER_X_FREQ} SHAPER_TYPE_X={BASE_SHAPER_X_TYPE} "
        f"SHAPER_FREQ_Y={BASE_SHAPER_Y_FREQ} SHAPER_TYPE_Y={BASE_SHAPER_Y_TYPE}"
    )
    pulled = pull_and_clean_adxl_csvs()
    log(f"  Suite 3 pulled {len(pulled)} ADXL CSVs.")
    return {"records": records}


def run_suite_4_corner_and_zigzag() -> Dict[str, Any]:
    log("Suite 4: 90-deg corner & 2.5mm short-segment support/gyroid chatter vs SCV...")
    records = []
    # 4a: 40x40mm square perimeter loop (2 laps @ 120 mm/s, ACCEL=5000)
    for scv in (3, 5, 7, 9, 12):
        mr_gcode(f"SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=5000 ACCEL_TO_DECEL=5000 SQUARE_CORNER_VELOCITY={scv}")
        sq_moves = (
            "G1 X170 Y130 F7200\n"
            "G1 X170 Y170 F7200\n"
            "G1 X130 Y170 F7200\n"
            "G1 X130 Y130 F7200\n"
            "G1 X170 Y130 F7200\n"
            "G1 X170 Y170 F7200\n"
            "G1 X130 Y170 F7200\n"
            "G1 X130 Y130 F7200\n"
            "G4 P250"
        )
        tag = f"s4_square_scv{scv:02d}"
        csv_name = capture_adxl_segment(tag, "G90\nG1 X130 Y130 Z40 F12000", sq_moves)
        records.append({"pattern": "square_40mm", "scv": scv, "accel": 5000, "csv": csv_name})

    # 4b: 2.5mm short-segment support/gyroid zig-zag (24 segments @ 100 mm/s, ACCEL=6000)
    for scv in (3, 5, 8, 12):
        mr_gcode(f"SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=6000 ACCEL_TO_DECEL=6000 SQUARE_CORNER_VELOCITY={scv}")
        zz_lines = []
        cx, cy = 135.0, 135.0
        for step in range(24):
            if step % 2 == 0:
                cx += 2.5
            else:
                cy += 2.5
            zz_lines.append(f"G1 X{cx:.2f} Y{cy:.2f} F6000")
        zz_lines.append("G4 P250")
        tag = f"s4_zigzag_scv{scv:02d}"
        csv_name = capture_adxl_segment(tag, "G90\nG1 X135 Y135 Z40 F12000", "\n".join(zz_lines))
        records.append({"pattern": "zigzag_2p5mm", "scv": scv, "accel": 6000, "csv": csv_name})

    pulled = pull_and_clean_adxl_csvs()
    log(f"  Suite 4 pulled {len(pulled)} ADXL CSVs.")
    return {"records": records}


def run_suite_5_spatial_stiffness() -> Dict[str, Any]:
    log("Suite 5: Spatial gantry stiffness map across 5 bed zones...")
    mr_gcode("SET_VELOCITY_LIMIT VELOCITY=800 ACCEL=6500 ACCEL_TO_DECEL=6500 SQUARE_CORNER_VELOCITY=5")
    zones = [
        ("FL", 65.0, 65.0),
        ("FR", 235.0, 65.0),
        ("CENTER", 150.0, 150.0),
        ("RL", 65.0, 235.0),
        ("RR", 235.0, 235.0),
    ]
    records = []
    for zname, cx, cy in zones:
        for axis in ("X", "Y"):
            if axis == "X":
                x0, y0, x1, y1 = cx - 25.0, cy, cx + 25.0, cy
            else:
                x0, y0, x1, y1 = cx, cy - 25.0, cx, cy + 25.0
            tag = f"s5_{zname}_{axis}"
            csv_name = capture_adxl_segment(
                tag,
                f"G90\nG1 X{x0:.1f} Y{y0:.1f} Z40 F12000",
                f"G1 X{x1:.1f} Y{y1:.1f} F10800\nG4 P300",
            )
            records.append({
                "zone": zname,
                "center": [cx, cy],
                "axis": axis,
                "csv": csv_name,
            })
    pulled = pull_and_clean_adxl_csvs()
    log(f"  Suite 5 pulled {len(pulled)} ADXL CSVs.")
    return {"records": records}


def parse_dump_tmc(lines: List[str]) -> Dict[str, str]:
    regs: Dict[str, str] = {}
    for ln in lines:
        m = re.match(r"^\s*([A-Za-z0-9_]+):\s+([0-9a-fA-Fx]+.*)$", ln)
        if m:
            regs[m.group(1)] = m.group(2).strip()
    return regs


def extract_sg_result(lines: List[str]) -> Optional[int]:
    for ln in lines:
        if "SG_RESULT" in ln:
            m = re.search(r"SG_RESULT:\s*([0-9a-fA-F]+)", ln)
            if m:
                return int(m.group(1), 16)
    return None


def run_suite_6_tmc_health_and_friction() -> Dict[str, Any]:
    log("Suite 6: TMC2209 DRV_STATUS health + StallGuard4 SG_RESULT rod friction profile...")
    driver_dumps: Dict[str, Any] = {}
    for drv in ("stepper_x", "stepper_y", "stepper_z", "extruder"):
        lines = gcode_with_console(f"DUMP_TMC STEPPER={drv}")
        driver_dumps[drv] = parse_dump_tmc(lines)

    # Rod friction profile in temporary StealthChop2 mode at steady 50 mm/s (F3000 = 4.4s over 220mm)
    sg_sweeps: Dict[str, List[Dict[str, Any]]] = {"X_fwd": [], "X_rev": [], "Y_fwd": [], "Y_rev": []}
    try:
        mr_gcode(
            "SET_VELOCITY_LIMIT VELOCITY=300 ACCEL=3000 ACCEL_TO_DECEL=3000 SQUARE_CORNER_VELOCITY=5\n"
            "SET_TMC_FIELD STEPPER=stepper_x FIELD=en_spreadcycle VALUE=0\n"
            "SET_TMC_FIELD STEPPER=stepper_y FIELD=en_spreadcycle VALUE=0\n"
        )
        sweeps = [
            ("X_fwd", "G90\nG1 X40 Y150 Z40 F9000\nM400", "G1 X260 Y150 F3000"),
            ("X_rev", "G90\nG1 X260 Y150 Z40 F9000\nM400", "G1 X40 Y150 F3000"),
            ("Y_fwd", "G90\nG1 X150 Y40 Z40 F9000\nM400", "G1 X150 Y260 F3000"),
            ("Y_rev", "G90\nG1 X150 Y260 Z40 F9000\nM400", "G1 X150 Y40 F3000"),
        ]
        for sname, prep, move_cmd in sweeps:
            mr_gcode(prep)
            time.sleep(0.2)
            # Queue the 4.4s move asynchronously? Wait: Moonraker /printer/gcode/script blocks until queued,
            # not until M400! Without M400, G1 returns as soon as queued into lookahead so we CAN poll!
            mr_gcode(move_cmd, timeout=15.0)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 4.5:
                st = mr_query(["motion_report"])
                pos = st["motion_report"]["live_position"]
                vel = st["motion_report"]["live_velocity"]
                lx = gcode_with_console("DUMP_TMC STEPPER=stepper_x REGISTER=SG_RESULT")
                ly = gcode_with_console("DUMP_TMC STEPPER=stepper_y REGISTER=SG_RESULT")
                sg_x = extract_sg_result(lx)
                sg_y = extract_sg_result(ly)
                sg_sweeps[sname].append({
                    "t": round(time.monotonic() - t0, 3),
                    "x": round(pos[0], 2),
                    "y": round(pos[1], 2),
                    "v": round(vel, 2),
                    "sg_x": sg_x,
                    "sg_y": sg_y,
                })
                if time.monotonic() - t0 > 0.6 and vel < 1.0:
                    break
                time.sleep(0.22)
            mr_gcode("M400")
    finally:
        mr_gcode(
            "SET_TMC_FIELD STEPPER=stepper_x FIELD=en_spreadcycle VALUE=1\n"
            "SET_TMC_FIELD STEPPER=stepper_y FIELD=en_spreadcycle VALUE=1\n"
            f"SET_VELOCITY_LIMIT VELOCITY={BASE_VELOCITY} ACCEL={BASE_ACCEL} "
            f"ACCEL_TO_DECEL={BASE_ACCEL_TO_DECEL} SQUARE_CORNER_VELOCITY={BASE_SCV}\n"
        )

    verify_x = parse_dump_tmc(gcode_with_console("DUMP_TMC STEPPER=stepper_x REGISTER=GCONF"))
    verify_y = parse_dump_tmc(gcode_with_console("DUMP_TMC STEPPER=stepper_y REGISTER=GCONF"))
    return {
        "driver_dumps_spreadcycle": driver_dumps,
        "stealthchop_sg_sweeps": sg_sweeps,
        "restored_gconf": {"stepper_x": verify_x, "stepper_y": verify_y},
    }


def run_suite_7_probe_and_mcu_load() -> Dict[str, Any]:
    log("Suite 7: 4-corner strain-gauge PROBE_ACCURACY + 4-MCU 32-microstep stress test...")
    mr_gcode("G90\nG1 X150 Y150 Z10 F6000\nM400")
    probe_lines = gcode_with_console("PROBE_ACCURACY SAMPLES=10 SPEED=3", timeout=120.0)
    mr_gcode("G1 Z40 F1200\nM400")

    probe_metrics: Dict[str, float] = {}
    for ln in probe_lines:
        if "probe accuracy results:" in ln:
            for key in ("maximum", "minimum", "range", "average", "standard deviation"):
                m = re.search(rf"{key}\s+(-?\d+\.\d+)", ln)
                if m:
                    probe_metrics[key.replace(" ", "_")] = float(m.group(1))
    log(f"  PROBE_ACCURACY: {probe_metrics}")

    # 4-MCU 32-microstep stress burst: 500 mm/s @ 10000 mm/s^2 diagonals + G2/G3 arcs
    mcu_objs = ["mcu", "mcu nozzle_mcu", "mcu leveling_mcu", "mcu rpi", "system_stats"]
    pre_mcu = mr_query(mcu_objs)

    mr_gcode("SET_VELOCITY_LIMIT VELOCITY=600 ACCEL=10000 ACCEL_TO_DECEL=10000 SQUARE_CORNER_VELOCITY=8")
    burst_cmds = ["G90", "G1 X60 Y60 Z40 F18000"]
    for _ in range(6):
        burst_cmds.append("G1 X240 Y240 F30000")
        burst_cmds.append("G1 X60 Y240 F30000")
        burst_cmds.append("G1 X240 Y60 F30000")
        burst_cmds.append("G1 X60 Y60 F30000")
    # Add high-density G2 clockwise full circles (0.1mm arc segments!) at 300 mm/s
    burst_cmds.append("G1 X100 Y150 F18000")
    for _ in range(4):
        burst_cmds.append("G2 X100 Y150 I50 J0 F18000")
    burst_cmds.append("M400")

    t0 = time.monotonic()
    mr_gcode("\n".join(burst_cmds), timeout=120.0)
    burst_dt = time.monotonic() - t0
    post_mcu = mr_query(mcu_objs)
    mr_gcode(
        f"SET_VELOCITY_LIMIT VELOCITY={BASE_VELOCITY} ACCEL={BASE_ACCEL} "
        f"ACCEL_TO_DECEL={BASE_ACCEL_TO_DECEL} SQUARE_CORNER_VELOCITY={BASE_SCV}"
    )

    return {
        "probe_console": probe_lines,
        "probe_metrics_mm": probe_metrics,
        "burst_duration_s": round(burst_dt, 2),
        "mcu_pre": pre_mcu,
        "mcu_post": post_mcu,
    }


def run_suite_8_thermal_dynamics() -> Dict[str, Any]:
    log("Suite 8: Bed 80C PWM stability + Hotend ceramic heater step response (215 -> 240 -> 225C)...")
    mr_gcode("G90\nG1 X150 Y150 Z40 F9000\nM400")

    # 8a: 15s steady-state bed equilibrium ripple @ 80C
    bed_samples = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15.0:
        st = mr_query(["heater_bed", "temperature_sensor chamber_temp", "temperature_sensor mcu_temp"])
        hb = st["heater_bed"]
        bed_samples.append({
            "t": round(time.monotonic() - t0, 3),
            "temp": hb["temperature"],
            "target": hb["target"],
            "power": hb["power"],
            "chamber": st.get("temperature_sensor chamber_temp", {}).get("temperature"),
            "mcu_temp": st.get("temperature_sensor mcu_temp", {}).get("temperature"),
        })
        time.sleep(0.5)

    # 8b: Hotend step response (non-extruding, clean nozzle, strictly bounded time & temp)
    hotend_heat_step = []
    hotend_cool_step = []
    try:
        log("  Pre-stabilizing hotend at 215C...")
        mr_gcode("M106 P0 S0\nM104 S215")
        t_wait = time.monotonic()
        while time.monotonic() - t_wait < 90.0:
            ex = mr_query(["extruder"])["extruder"]
            if abs(ex["temperature"] - 215.0) <= 0.6:
                break
            time.sleep(0.5)
        # Settle 6s at 215C so PID integral is near steady state
        time.sleep(6.0)

        log("  Triggering +25C step (215C -> 240C) at 5 Hz telemetry...")
        t_step = time.monotonic()
        mr_gcode("M104 S240")
        reached_t = None
        while time.monotonic() - t_step < 35.0:
            now = time.monotonic() - t_step
            ex = mr_query(["extruder"])["extruder"]
            hotend_heat_step.append({
                "t": round(now, 3),
                "temp": ex["temperature"],
                "target": ex["target"],
                "power": ex["power"],
            })
            if ex["temperature"] >= 239.5 and reached_t is None:
                reached_t = now
            if reached_t is not None and (now - reached_t) >= 6.0:
                break
            time.sleep(0.2)

        log("  Triggering -15C cooling step (240C -> 225C with PETG 25% fan0) at 5 Hz telemetry...")
        mr_gcode("M106 P0 S64")  # 25% part fan (typical PETG cooling)
        time.sleep(1.5)
        t_cool = time.monotonic()
        mr_gcode("M104 S225")
        while time.monotonic() - t_cool < 25.0:
            now = time.monotonic() - t_cool
            ex = mr_query(["extruder"])["extruder"]
            hotend_cool_step.append({
                "t": round(now, 3),
                "temp": ex["temperature"],
                "target": ex["target"],
                "power": ex["power"],
            })
            if ex["temperature"] <= 225.5 and now >= 8.0:
                break
            time.sleep(0.2)
    finally:
        mr_gcode("M104 S0\nM106 P0 S0")

    return {
        "bed_equilibrium_80c": bed_samples,
        "hotend_step_215_to_240": hotend_heat_step,
        "hotend_cool_240_to_225_fan25pct": hotend_cool_step,
    }


def main() -> int:
    BENCH_DIR.mkdir(parents=True, exist_ok=True)
    CSV_DIR.mkdir(parents=True, exist_ok=True)

    # Pre-flight safety check
    st = mr_query(["webhooks", "print_stats", "heater_bed", "extruder", "toolhead"])
    if st["webhooks"]["state"] != "ready":
        raise RuntimeError(f"Klipper not ready: {st['webhooks']}")
    if st["print_stats"]["state"] not in ("standby", "complete", "cancelled"):
        raise RuntimeError(f"Printer busy ({st['print_stats']['state']}); aborting benchmark!")

    log(f"Pre-flight OK: Klipper=ready, state={st['print_stats']['state']}, bed={st['heater_bed']['temperature']}C")
    ssh_test = ssh_exec("echo SSH_READY && rm -f /tmp/adxl345-*.csv").strip()
    if "SSH_READY" not in ssh_test:
        raise RuntimeError(f"SSH check failed: {ssh_test!r}")
    log("SSH pull/clean channel verified.")

    summary: Dict[str, Any] = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "preflight": st,
        "suites": {},
    }

    try:
        log("Homing X, Y, Z and elevating nozzle to safe Z=40mm...")
        mr_gcode("G90\nG28\nG1 Z40 F1200\nG1 X150 Y150 F6000\nM400", timeout=180.0)

        summary["suites"]["suite1_fans_noise"] = run_suite_1_fans_and_noise()
        summary["suites"]["suite2_vfa_sweep"] = run_suite_2_vfa_sweep()
        summary["suites"]["suite3_step_response"] = run_suite_3_step_response()
        summary["suites"]["suite4_corner_zigzag"] = run_suite_4_corner_and_zigzag()
        summary["suites"]["suite5_spatial_stiffness"] = run_suite_5_spatial_stiffness()
        summary["suites"]["suite6_tmc_friction"] = run_suite_6_tmc_health_and_friction()
        summary["suites"]["suite7_probe_mcu"] = run_suite_7_probe_and_mcu_load()
        summary["suites"]["suite8_thermal"] = run_suite_8_thermal_dynamics()

        # Park cleanly at rear-center Z=40
        mr_gcode("G90\nG1 X150 Y280 Z40 F9000\nM400")
    finally:
        restore_safe_defaults()

    out_json = BENCH_DIR / "bench_raw.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    log(f"Benchmark complete! Saved raw telemetry to {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
