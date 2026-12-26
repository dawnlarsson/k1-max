# Creality K1 Max: Outbound Telemetry Audit, Kernel LAN Lock, and 3200 Hz Sensor Tuning

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

Measurements, firmware hardening scripts, Klipper configurations, and a G-code post-processing compiler for a rooted Creality K1 Max running firmware `1.3.5.22` (mainboard `CR4CU220812S12`, early 36-tooth XY pulleys with `rotation_distance: 72`, glass lid installed, front door removed).

## What is in this repository

Stock K1 Max firmware phones home to Alibaba Cloud over unencrypted MQTT every 3 to 6 seconds even when cloud data collection is turned off in settings and no Creality Cloud account is linked. Disabling the cloud daemons also breaks the stock WebRTC camera feed unless local MJPEG streaming is wired straight to loopback.

On the mechanical side, generic CoreXY tuning guides calculate vertical fine artifact (VFA) speeds from 2 mm GT2 belt teeth passing over 36-tooth pulleys against the 47 Hz gantry resonance, putting resonant peaks at `47.2` and `94.4 mm/s` and recommending `75` or `130 mm/s` for outer walls. Sweeping 24 constant cruise speeds across X, Y, and 45-degree single-motor paths with the toolhead ADXL345 at 3200 Hz showed the opposite: `75 mm/s` (`463.3 mg`) and `130 mm/s` (`450.5 mg` on 45-degree walls) sit directly on 1.8-degree stepper spatial harmonics exciting an unshaped `208 to 250 Hz` toolhead carriage mode.

* [`docs/telemetry-audit.md`](docs/telemetry-audit.md): process, socket, log, and audio hardware inspection of firmware `1.3.5.22`, plus the early-boot kernel routing blackhole.
* [`docs/kinematics-and-petg.md`](docs/kinematics-and-petg.md): 8-suite multi-sensor benchmark analysis (`adxl345`, `tmc2209`, 4-corner load-cell `prtouch_v2`, 4-MCU step load, and 5 Hz hotend step responses) and bare-PEI PETG calibration.
* [`printer/lan-only/`](printer/lan-only/): `/etc/init.d/S39lan_only` kernel blackhole installer, `udhcpc` lease-renewal guard, loopback `mjpg_streamer` bridge (`S98local_mjpg`), and verification script.
* [`printer/klipper/`](printer/klipper/): 32-microstep non-interpolated SpreadCycle overrides, `0.48 A` extruder heat-creep fix, `80 C` auto-preheat lifecycle with 10-minute cold-bed soak, and brim-safe KAMP offsets.
* [`compiler/k1max_gcode_opt.py`](compiler/k1max_gcode_opt.py): zero-dependency, byte-exact idempotent Python post-processor for OrcaSlicer implementing Klipper's 3-pass centripetal trapezoidal kinematics solver (`toolhead.py`), continuous 2D CoreXY spectral VFA optimization across collinear runs (`>= 4 mm`), FOPDT asymmetric thermal feedforward (`240-245 C`), Ostwald-de Waele shear-thinning Pressure Advance, inline `SET_VELOCITY_LIMIT` clamping/deduplication, and opt-in volume-conserving brick layers.
* [`monitor/`](monitor/): local Bun + NumPy/Pillow 720p camera watcher (`<35 ms` per frame) that flags spaghetti strand chaos, oxidized amber PETG blobs, and bed detachment over LAN.
* [`orca-profiles/`](orca-profiles/): calibrated OrcaSlicer machine, filament, and process JSON presets.
* [`bench/`](bench/) and [`data/`](data/): reproducible Moonraker/SSH 8-suite benchmark harness, FFT analyzer, measured datasets, and the pure-Python SVG chart generator.

---

## Outbound telemetry summary (`1.3.5.22`)

Inspecting `/proc/net/tcp`, `/etc/init.d/`, and `/usr/data/creality/userdata/log/` on a rooted K1 Max with `"data_collect": 0` in `system_config.json` and no user account bound (`no userinfo info in file`) exposed three active background services:

| Binary | Init Script | Destination | Observed Payload / Behavior |
|---|---|---|---|
| `/usr/bin/app-server` | `S99start_app` | `47.253.214.226:1883` (Alibaba Cloud US-West MQTT) | Streams JSON every 3-6 s (`cloudMqttServer.cpp:455`): live `curPosition` (`X`, `Y`, `Z`), `nozzleTemp`, `bedTemp`, `boxTemp`, `curHome`, `tfCard`, `err`, and job state. |
| `/usr/bin/webrtc` | `S97webrtc` | Creality Cloud signaling MQTT | Sends `device_sn` (14-digit serial), `device_mac`, and `model: CR-K1 Max` (`signaling_mqtt.c`); holds an open session for remote camera relay. |
| `/usr/bin/upgrade-server` | `S99start_app` | Creality OTA endpoints | Reports `sys = 1.3.5.22`, `hw = CR4CU220812S11`, `model = 1004` (`ServerMessage.c:749`) and processes remote firmware packages. |

No microphone exists on the printer. The chamber camera exposes USB video only, `/proc/asound/cards` registers only the SoC output codec (`0 [icodecsoundcard]`), and `/usr/bin/audio-server` only receives local 16-byte IPC command `802` packets to trigger UI beeps.

Editing `/etc/hosts` does not stop `app-server` when an IP literal is used, and BusyBox `udhcpc` overwrites `/etc/resolv.conf` and reinstalls `default gw` on every DHCP renewal. [`printer/lan-only/install-lan-only.sh`](printer/lan-only/install-lan-only.sh) disables all three binaries, installs `/etc/init.d/S39lan_only` ahead of `S40network` to insert `ip route replace blackhole default` and `disable_ipv6=1` in the Linux kernel before networking comes up, hooks `udhcpc` renewals, and binds `mjpg_streamer` (`input_memfd.so`) strictly to `127.0.0.1:8080` so nginx continues serving local 720p video on `:4408` and `:4409`. Full log excerpts are in [`docs/telemetry-audit.md`](docs/telemetry-audit.md).

---

## Measured hardware telemetry

All six plots below are generated directly from [`data/`](data/) by [`bench/generate_graphs.py`](bench/generate_graphs.py).

### 1. Constant-velocity VFA speed sweep (20 to 180 mm/s)

![Constant-Velocity VFA Spectrum](assets/vfa-speed-sweep.svg)

With acceleration ramps trimmed out of each 3200 Hz capture, planar XY vibration stays at `99 to 134 mg` between `30` and `50 mm/s`, then spikes to `463.3 mg` on X at `75 mm/s` (`208.1 Hz`) and `528.0 mg` at `90 mm/s` (`249.6 Hz`). Those frequencies match 200 full steps per `72.0 mm` pulley revolution (`2.778 Hz` per `mm/s`) ringing the toolhead assembly. On 45-degree moves (where only one CoreXY motor turns, shifting the spatial harmonic by `sqrt(2)`), peaks shift to `65 mm/s` (`382.0 mg`) and `130 mm/s` (`450.5 mg`), while `75 mm/s` drops into a `163.7 mg` valley.

Moving quality outer walls from `75` to `50 mm/s` cuts X cruise vibration by a factor of 4.3 (`463.3 -> 107.7 mg`). Moving fast outer walls from `130` to `105 mm/s` and fast inner walls from `185` (`768.5 mg` at `180 mm/s`) to `142 mm/s` avoids both the diagonal peak and the first-harmonic cliff.

### 2. Input Shaper PSD and CoreXY belt symmetry

![Input Shaper and Belt PSD](assets/input-shaper-belts-psd.svg)

Half-axis belt sweeps (`AXIS=1,-1` vs `AXIS=1,1`) measured identical `46.0 Hz` primary and `54.0 Hz` secondary peaks (`0.0 Hz` delta between Belt A and Belt B). Pairing `ei @ 47.0 Hz` on X with `mzv @ 47.4 Hz` on Y reduced `6500 mm/s^2` post-stop settling time from `47.8 ms` to `9.9 ms` on X (`-9.7 dB`) and from `114.5 ms` to `15.9 ms` on Y (`-14.1 dB`).

### 3. Step-response settling knee and 25 Hz short-segment support chatter

![Step Response and Support Zig-Zag Chatter](assets/step-response-and-zigzag.svg)

Y-axis settling stays flat at `12.8 to 16.3 ms` from `4500` through `8500 mm/s^2`, then doubles to `34.8 ms` at `10000 mm/s^2`. On 2.5 mm 90-degree zig-zag segments (typical of internal tree-support infill and gap fill), `6000 mm/s^2` reversals pump `816 mg` (`0.82 g` p95) into an unshaped `24.9 Hz` rigid-body cabinet rocking mode across every `SQUARE_CORNER_VELOCITY` setting from `3` to `12 mm/s`. That low-frequency oscillation tears fresh single-wall PETG support lines apart unless acceleration is dropped dynamically for support features.

### 4. Part-cooling blower (`fan0`) shroud resonance

![Part Cooling Blower Resonance](assets/fan-resonance-curve.svg)

Creality's `M106` macro applies a hard PWM floor (`fan0_min: 25/255`, `fan2_min: 180/255`). Stationary ADXL345 captures show `32.7 mg` baseline noise with fans off and `39.3 to 53.4 mg` at `15% to 25%` part cooling, followed by a `230.4 mg` impeller-to-shroud resonance at `50%` (`135.1 Hz`) that drops back to `161.8 mg` at `75%` before climbing to `608.0 mg` (`208.4 Hz`) at `100%`. Capping PETG overhang fan speed at `40% to 42%` keeps overhangs below the `135 Hz` spike.

### 5. Ceramic hotend heating vs. cooling lag (5 Hz step telemetry)

![Ceramic Hotend Step Response](assets/hotend-thermal-step.svg)

Stepping the ceramic ring heater from `216.8 C` to `240 C` exhibits a `1.89 s` dead-time and `10.43 s` 63.2% response (`tau = 8.54 s`, peak slew `+3.65 C/s`). Cooling from `242.6 C` to `225 C` under `25%` part fan has more than double the dead-time (`3.97 s`) and takes `14.21 s` to reach 63.2% (`-2.02 C/s`). A short 5-second lookahead barely clears the cooling dead-time, leaving the melt zone hot for ~9 seconds after entering slow overhangs and scorching white PETG into brown nozzle crusts.

### 6. Hot 80 C load-cell bed mesh

![Hot 80 C Bed Mesh](assets/bed-mesh-80c-heatmap.svg)

Heating the 300x300 mm bed to `80.0 C` reduces total Z range from `0.774 mm` (cold) to `0.544-0.623 mm`. Fitting a best-fit plane shows only `0.023 mm` of rigid tilt across 300 mm (leadscrews are already trammed flat; tooth-skipping would make it worse), leaving a symmetric thermal bowl (`-0.23 mm` center, `+0.29 to +0.39 mm` corners) handled by KAMP adaptive `bicubic` meshing (`mesh_pps: 3,3`). At `80 C` steady state, the bed holds within `0.20 C` peak-to-peak at `7.0%` PWM (~70 W), and 10-tap `PROBE_ACCURACY` measures `23.0 um` standard deviation.

---

## Quick start

### 1. Apply the kernel LAN-only lock and local camera bridge

Copy `printer/lan-only/` to the rooted printer over SCP and run the installer as `root`:

```sh
scp -r printer/lan-only root@k1max.local:/tmp/
ssh root@k1max.local "sh /tmp/lan-only/install-lan-only.sh && sh /tmp/lan-only/verify-lan-only.sh && rm -rf /tmp/lan-only"
```

If temporary internet access is ever required on the printer, run `/usr/data/lan-only.sh off` over SSH; rebooting or running `/usr/data/lan-only.sh on` restores the kernel blackhole immediately.

### 2. Wire the G-code post-processor into OrcaSlicer

Import the presets under [`orca-profiles/`](orca-profiles/) and add the compiler under **Process -> Others -> Post-processing scripts**:

```text
/usr/bin/python3 /path/to/k1-max/compiler/k1max_gcode_opt.py
```

Run the unit tests locally:

```sh
python3 compiler/test_k1max_gcode_opt.py
python3 monitor/test_k1max_cv_check.py
```

### 3. Run the local print watcher or hardware benchmark

```sh
# Run a single poll of the zero-cloud camera defect watcher (schedule every 30s via launchd/cron)
K1MAX_HOST=k1max.local bun monitor/k1max-watch.ts

# Re-run the 8-suite non-extruding hardware benchmark on an empty build plate
K1MAX_HOST=k1max.local K1MAX_SSH_PASS="<root_password>" python3 bench/k1max_bench.py
python3 bench/k1max_bench_analyze.py
python3 bench/generate_graphs.py
```

## License

Licensed under the [MIT + NO CLAUDE License (`MITNC-1.0`)](LICENSE) (`SPDX-License-Identifier: LicenseRef-MITNC-1.0`). Permissive MIT-style terms for everyone except Anthropic, PBC and its affiliates, crawlers, pipelines, products, and models.
