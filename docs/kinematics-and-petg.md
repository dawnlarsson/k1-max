# Multi-Sensor Kinematics, Thermal Lag, and Bare-Plate PETG Tuning

Hardware tested: Creality K1 Max (`CR4CU220812S12` GD32F303 120 MHz main MCU, `GD32F303` nozzle MCU, `GD32E230` 4-channel bed load-cell MCU, Ingenic MIPS host), 36-tooth GT2 XY pulleys (`rotation_distance: 72`), top glass lid installed, front door missing, printing generic white PETG (`220-245 C` rated, TiO2-pigmented) on the stock smooth PEI build plate.

---

## 1. Bare PEI vs. expired PVP glue stick on PETG

Initial first-layer failures (molten PETG refusing to wet the plate and balling into a cake around the brass/copper nozzle) traced completely to an aged UHU PVP glue stick layer rather than Z-offset or bed level. Oxidized/dried PVP skins repel PETG at `80-85 C` while still softening enough to shear loose under nozzle drag.

Washing the build plate down to bare surface with dish soap and hot water resolved first-layer detachment immediately. To keep bare PEI from bonding too aggressively after cooling while preventing nozzle tip scrape on layers 1-2:

* **Bed thermal state:** `85 C` Layer 1, `80 C` Layers 2+, held at `80 C` post-print (`END_PRINT` issues `M104 S0` and `M140 S80`) with a 4-hour `[idle_timeout]` (`14400 s`) and automatic `80 C` preheat on boot (`AUTO_PREHEAT_BED`). When starting from a cold bed (`< target - 10 C`), `START_PRINT` parks the nozzle at `140 C` and runs a 10-minute heat soak before `CX_ROUGH_G28` and adaptive meshing so the 300x300 mm aluminum plate finishes thermal expansion first.
* **First-layer geometry and Z-offset:** `0.24 mm` height x `0.50 mm` width at `25 mm/s` (`500 mm/s^2`), `SET_GCODE_OFFSET Z=0.03` in filament start G-code (`Z=0` in end G-code), and `bottom_surface_flow_ratio: 1.04` paired with `filament_flow_ratio: 0.96` so Layer 1 extrudes at `~1.00` effective flow while upper layers run at `0.96` without accumulating excess PETG on the nozzle cone.
* **KAMP purge vs. brim collision:** Stock KAMP uses `variable_purge_margin: 10`, calculated from `[exclude_object]` polygon bounds. Because slicers emit `[exclude_object]` bounds around the model geometry *before* expanding 5 to 8 mm outer/tree-support brims, a 10 mm margin drops the thick pre-print purge line directly across brim toolpaths. Setting `variable_purge_margin: 22` and `variable_mesh_margin: 10` clears all brims cleanly.

---

## 2. Eliminating PETG flakes and oxidized amber blobs ("boogers")

White TiO2-filled PETG exhibits higher melt viscosity and narrower shear stability than clear or black PETG. Two defects appeared once Layer 1 adhesion was solved:

1. **Crumbly, torn internal support and small infill lines ("flakes"):** Caused by two compounding factors: cold-tearing when extruding thin segments too fast below `240 C` under excessive cooling air, and a `0.82 g` `24.9 Hz` unshaped mechanical rocking resonance triggered during short `2.5 mm` support zig-zag reversals at `6000 mm/s^2` (measured in Suite 4 below).
2. **Discolored golden-brown crusts hanging off outer walls ("boogers"):** Excess PETG wiped onto the nozzle exterior during 100%+ upper-layer flow or crossing infill lines sits on the `242-245 C` nozzle for minutes, oxidizes amber-brown, and eventually catches on a perimeter overhang.

Mitigations combined slicer adjustments and G-code post-processing:

* Raised base print temperature to `242 C` (`245 C` Layer 1), set auxiliary side fan (`fan2`) to `0%` (`fan2_min=180` forces `>=70.6%` PWM whenever enabled, chilling PETG layers on the right side of the bed), disabled part cooling for the first 3 layers, ran `15% to 30%` continuous `fan0`, and capped overhang fan at `40% to 42%` (below the `50%` `135.1 Hz` blower resonance).
* Switched sparse infill to **Gyroid** (non-crossing paths), enabled `reduce_crossing_wall: 1`, `0.8 mm @ 40 mm/s` retract/deretract with `100%` retract-before-wipe over `2.5 mm` wipe distance and `0.4 mm` Slope Lift Z-hop, and set `tree_support_wall_count: 2` (`tree_strong`, `45 mm/s`).
* Added asymmetric lookahead temperature control (`234 to 246 C`) and `2200 mm/s^2` dynamic support acceleration in [`compiler/k1max_gcode_opt.py`](../compiler/k1max_gcode_opt.py).

---

## 3. Eight-suite sensor benchmark results

All tests were executed non-extruding at `Z = 40 mm` over Moonraker HTTP and SSH via [`bench/k1max_bench.py`](../bench/k1max_bench.py), pulling 116 raw 3200 Hz CSVs from `/tmp` in RAM-safe `tar.gz` batches.

### Suite 1: Stationary noise floor and blower harmonics

| Condition | `output_pin` Duty | XY RMS (`mg`) | Total RMS (`mg`) | Dominant FFT Peak |
|---|---:|---:|---:|---|
| All fans off | `0.0%` | `32.74` | `37.65` | `157.8 Hz` (`2.88 mg`) |
| `fan0` `15%` (`S38`) | `23.2%` | `39.32` | `45.30` | `288.9 Hz` (`3.85 mg`) |
| `fan0` `25%` (`S64`) | `32.4%` | `53.38` | `60.19` | `543.2 Hz` (`4.51 mg`) |
| `fan0` `50%` (`S128`) | `55.1%` | **`230.36`** | `237.70` | **`135.1 Hz` (`26.33 mg`)** |
| `fan0` `75%` (`S191`) | `77.4%` | `161.76` | `217.95` | `175.2 Hz` (`38.42 mg`) |
| `fan0` `100%` (`S255`) | `100.0%` | **`608.03`** | `629.28` | **`208.4 Hz` (`92.75 mg`)** |
| `fan2` `50%` (`S128`) | `85.4%` | `59.61` | `71.26` | `62.5 Hz` (`56.61 mg`) |
| `fan2` `100%` (`S255`) | `100.0%` | `85.57` | `101.17` | `63.8 Hz` (`51.76 mg`) |

### Suite 2: Why 36T CoreXY VFA peaks are directional (`208-250 Hz` toolhead mode)

With `rotation_distance: 72.0 mm` and 200 full steps per revolution (`1.8 deg` motors), the fundamental full-step spatial pitch along pure X or pure Y moves (where Motors A and B turn at speed $v$) is $0.36\text{ mm}$, producing an excitation frequency of:

$$f_{\text{axial}}(v) = \frac{200}{72\text{ mm}} \cdot v = 2.778\text{ Hz/(mm/s)} \cdot v$$

Along a 45-degree diagonal move, CoreXY kinematics drive only one stepper motor at $\sqrt{2} v$ while the other motor holds stationary, shifting the excitation by $\sqrt{2}$ (`3.928 Hz/(mm/s)` for the full-step harmonic and `1.964 Hz/(mm/s)` for the half-harmonic):

* **45-degree 2nd harmonic hitting `208-255 Hz`:** $208 / 3.928 = 53\text{ mm/s}$ up to $255 / 3.928 = 65\text{ mm/s}$ (measured `DIAG` peak: `287.8 mg` at `55 mm/s`, `382.0 mg` at `65 mm/s`).
* **Axial X/Y 2nd harmonic hitting `208-264 Hz`:** $208 / 2.778 = 75\text{ mm/s}$ up to $264 / 2.778 = 95\text{ mm/s}$ (measured `X` peaks: `463.3 mg @ 208.1 Hz` at `75 mm/s` and `528.0 mg @ 249.6 Hz` at `90 mm/s`; measured `Y` peak: `468.7 mg @ 235.7 Hz` at `85 mm/s`).
* **45-degree 1st harmonic hitting `205-255 Hz`:** $205 / 1.964 = 105\text{ mm/s}$ up to $255 / 1.964 = 130\text{ mm/s}$ (measured `DIAG` peaks: `372.6 mg @ 216.2 Hz` at `110 mm/s` and `450.5 mg` at `130 mm/s`).
* **Axial X/Y 1st harmonic hitting `208-250 Hz`:** $208 / 1.389 = 150\text{ mm/s}$ up to $250 / 1.389 = 180\text{ mm/s}$ (measured `Y` peak: `534.8 mg @ 208.9 Hz` at `150 mm/s`; measured `X` peak: `768.5 mg @ 249.9 Hz` at `180 mm/s`).

Because axial, diagonal, and intermediate-angle walls resonate at distinct speed bands, [`compiler/k1max_gcode_opt.py`](../compiler/k1max_gcode_opt.py) evaluates the continuous 2D CoreXY belt velocities $v_A = v|u_x + u_y|$ and $v_B = v|u_x - u_y|$ against the measured `208.5 Hz`, `248.5 Hz`, and `46.5 Hz` modes across coalesced collinear straight runs (`>= 4.0 mm`, `<= 6 deg` turn). Short curved facets and `G2`/`G3` arcs stay untouched so cylinders never develop facet speed seams, while straight faces shift feedrate within `-20% / +15%` into the nearest quiet valley.

### Suites 3, 4, and 5: Step settling, cornering, and spatial stiffness

* **Acceleration settling knee (`v = 200 mm/s`):** With `ei @ 47.0 Hz` (X) and `mzv @ 47.4 Hz` (Y), X settles in `9.9 to 23.0 ms` all the way to `10000 mm/s^2`. Y settles in `12.8 ms` at `4500 mm/s^2` and `16.3 ms` at `8500 mm/s^2`, then jumps to `34.8 ms` (`1.99 g` peak) at `10000 mm/s^2`.
* **5-zone bed stiffness (`6500 mm/s^2`):** Center `(150,150)`, Front-Right `(235,65)`, Rear-Left `(65,235)`, and Rear-Right `(235,235)` all settle within `12.4 to 18.2 ms`. Front-Left `(65,65)` Y-axis exhibits lower `33.3 Hz` frame damping due to the removed front door, kept quiescent by running outer walls at `3500 mm/s^2`.
* **Short-segment `24.9 Hz` chatter:** On 40x40 mm squares (`5000 mm/s^2`), `SCV = 8 to 9 mm/s` yielded the lowest `249 Hz` harmonic (`92.1 mg` vs `117.1 mg` at `SCV = 3`). On 24-step `2.5 mm` zig-zags (`6000 mm/s^2`), `24.9 Hz` frame rocking stayed at `448-461 mg` RMS (`816 mg` p95) across all `SCV` values. [`compiler/k1max_gcode_opt.py`](../compiler/k1max_gcode_opt.py) emits `SET_VELOCITY_LIMIT ACCEL=2200 ACCEL_TO_DECEL=1100 SQUARE_CORNER_VELOCITY=4.0` whenever entering `;TYPE:Support`, `Support interface`, `Gap infill`, or `Internal bridge`.

### Suites 6, 7, and 8: TMC2209 drivers, 4-MCU load, and thermal step constants

* **TMC2209 registers (`DUMP_TMC`):** `stepper_x` and `stepper_y` verified in 32-microstep non-interpolated SpreadCycle (`GCONF: en_spreadcycle=1 multistep_filt=1`, `CHOPCONF: mres=3 dedge=1`, `DRV_STATUS: 80180000 cs_actual=24`, zero `otpw`/`ot`/short flags). Temporary StealthChop2 sweeps recorded `SG_RESULT` between `198` and `214` across `X=40..260` and `Y=40..260` (`>3x` margin over `driver_SGTHRS: 65`). Note that `extruder` (`0.48 A`) shows `ola=1 olb=1` at standstill; per the TMC2209 datasheet (Section 5.5.1), open-load flags during low-current standstill/slow stepping are informational false positives on low-inductance pancake motors.
* **32-microstep 4-MCU load:** During a 19.5-second `500 mm/s @ 10000 mm/s^2` diagonal + `0.1 mm` `G2` circular-arc stress burst, mainboard GD32F303 `mcu_awake` reached only `0.004` (`0.4%`, `17 us` mean task time) with `0` serial retransmits, `0` invalid bytes, and `0` stalled bytes across `mcu`, `nozzle_mcu`, `leveling_mcu`, and `rpi` (`116 MB` RAM free).
* **Ceramic hotend FOPDT feedforward and shear-thinning PA:** Measured `216.8 -> 242.3 C` heating dead-time `1.89 s` and `t63 = 10.43 s` (`tau_heat = 8.54 s`, `+3.65 C/s`) versus `242.6 -> 225.4 C` cooling dead-time `3.97 s` and `t63 = 14.21 s` (`-2.02 C/s` at `25%` `fan0`). [`compiler/k1max_gcode_opt.py`](../compiler/k1max_gcode_opt.py) solves Klipper's 3-pass centripetal trapezoidal kinematics (with mass-conserving nozzle retraction debt and `0.1 mm` `G2`/`G3` chord centripetal caps), runs a causal backward-exponential FOPDT filter (`tau_heat = 6.5 s`, `tau_cool = 10.5 s`, `2.4 s` dead-time lead) mapped across `240 to 245 C`, and scales `SET_PRESSURE_ADVANCE` per contiguous feature block via an Ostwald-de Waele power law $\text{PA}(Q) = 0.0400 \cdot (Q / 7.5)^{-0.12}$ (`0.0360` to `0.0445`, excluding non-extruding travel time).
