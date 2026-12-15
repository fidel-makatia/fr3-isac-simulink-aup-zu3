# 6G FR3 (`7.50 GHz`) Integrated Sensing & Communications (ISAC): Full-Wave Ansys HFSS Dual-Aperture Decoupler & Rotor RCS, Sionna RT Urban Canyon Twin, Full Simulink HDL Coder & Live AUP-ZU3 FPGA Co-Processor

![6G FR3 ISAC Urban UAV Micro-Doppler & 64-QAM Comms on Live AUP-ZU3](docs/isac_aup_zu3_preview.gif)

## Executive Overview

Monostatic **6G FR3 (`7.125–24.25 GHz`) Integrated Sensing and Communications (ISAC)** base stations reuse a single wideband `100 MHz` 64-QAM OFDM downlink waveform to simultaneously serve high-throughput connected vehicles while acting as a coherent radar tracking low-altitude urban UAVs and ground traffic. Bringing monostatic FR3 ISAC from theory to physical hardware requires solving three tightly coupled physics and silicon challenges:

1. **Full-Duplex TX-to-RX Self-Interference ($S_{21}$) & Dynamic Range Saturation:** Direct near-field coupling between co-located TX and RX sub-apertures injects high-power TX leakage and oscillator phase noise into the radar receiver LNA/ADC, masking weak UAV micro-Doppler echoes.
2. **Urban Street-Canyon Multipath Clutter vs. Rotating Rotor Micro-Doppler:** Downtown high-rise facades create intense zero-Doppler stationary clutter ridges, while differentiating a low-RCS quadcopter UAV from a `+8.5 dBsm` rigid-body ground vehicle requires resolving **rotor blade-flash micro-Doppler sidebands** outside the window mainlobe.
3. **Deterministic Real-Time Fixed-Point Silicon Execution:** Streaming `64 × 64` Range-Doppler maps must be thresholded and classified on FPGA fabric in tens of microseconds with zero floating-point dividers and `100%` bit-exact equivalence to golden fixed-point models.

This repository delivers an end-to-end **Electromagnetics-to-Silicon-in-the-Loop** implementation uniting **Ansys HFSS 2025 R2**, **NVIDIA Sionna RT 2.2.1**, **MATLAB R2025a & Simulink (`.slx`) + Simulink HDL Coder**, **AMD Vivado 2026.1**, **live physical execution on a Real Digital AUP-ZU3 (`XCZU3EG-2SFVC784E`) MPSoC FPGA over USB-JTAG & `COM7` UART**, and a **photorealistic Blender 5.2 Cycles OptiX** urban digital-twin film.

---

## End-to-End Architecture & Measured Scorecard

| Pipeline Stage | Physical / Hardware Domain | Tool / Hardware Platform | Key Measured Result |
| :--- | :--- | :--- | :--- |
| **Stage 1** | Full-Wave 3D FEM Dual-Aperture Decoupler & Rotor RCS | **Ansys HFSS 2025 R2** (`RO4350B`, `35 µm` Cu) | **`-24.22 → -33.55 dB`** (`+9.36 dB` mean `100 MHz` SI suppression); `4.1 dB` blade-flash RCS modulation |
| **Stage 2** | 3D Urban Canyon Ray-Tracing (`32` CPIs, Downtown Austin) | **NVIDIA Sionna RT 2.2.1** (`Congress Ave & E 4th St`) | UAV CFAR detection **`46.9% → 100.0%`**; UAV micro-Doppler acc **`93.8%`**; Vehicle acc **`90.3%`**; **`49.61 dB`** 64-QAM DL SNR (`1.83%` EVM) |
| **Stage 3** | Full Hierarchical Simulink Model & Verilog Codegen | **MATLAB R2025a + Simulink + HDL Coder** | `isac_6g_ofdm_radar.slx` → `ISAC_CFAR_Classifier_DUT.v`; **`0 / 131,072`** bit mismatches (`100.00%` match, `10`-clock pipeline latency) |
| **Stage 4** | Post-Route Implementation & Live Silicon HIL (`COM7`) | **AMD Vivado 2026.1 + Real Digital AUP-ZU3 (`XCZU3EG`)** | **`177.776 MHz`** PL clock (**`Fmax = 344.58 MHz`**, `WNS = +2.723 ns`); **`4108` clks = `23.11 µs`/CPI** (`43,275` CPIs/s); **`0 / 131,072`** silicon bit errors |
| **Stage 5–6** | IEEE Verification Suite & 3D Ray-Traced Visual Twin | **Matplotlib (300 DPI) + Blender 5.2 Cycles OptiX** | 4 multi-panel IEEE figures + `1920×1080 @ 24 fps` Downtown Austin dual-target ISAC tracking film |

---

## Stage 1 — Ansys HFSS 2025 R2: Full-Duplex ISAC Decoupler & Rotating UAV Rotor RCS

![Ansys HFSS ISAC TX-RX Isolation and UAV Rotor RCS](05_figures/fig1_hfss_isac_isolation_rotor_rcs.png)

- **Substrate & Geometry (`01_hfss_isac/run_hfss_isac.py`):** Co-located `7.50 GHz` Y-polarized TX and RX microstrip patch apertures (`11.80 × 9.20 mm`, `26.0 mm = 0.65 λ₀` center-to-center pitch) on `1.524 mm` **Rogers RO4350B** ($\varepsilon_r = 3.66$, $\tan\delta = 0.0037$, `35 µm` finite-conductivity copper).
- **Grounded Via-Curtain + Quarter-Wave Choke Baffle + Dual DGS Slots:** Suppresses both the `TM₀` substrate surface wave and grazing near-field air coupling across the `7.45–7.55 GHz` (`100 MHz`) FR3 OFDM band from **`-24.22 dB` to `-33.55 dB`** (`+9.36 dB` passive RF isolation improvement) while preserving impedance match (`|S₁₁| = -9.73 dB` at `7.50 GHz`, dipping below `-16 dB` in-band).
- **3D Radiation-Bounded UAV Rotor Backscatter Chamber:** Extracts the complex full-wave differential scattering coefficient $\Delta S_{11}(\phi_{\text{blade}})$ across blade rotation angles (`0°–360°`), exported directly to Touchstone (`isac_txrx_baseline.s2p`, `isac_txrx_ebg_decoupled.s2p`) and `hfss_uav_rotor_rcs.csv`.

---

## Stage 2 — NVIDIA Sionna RT 2.2.1: Downtown Austin Street-Canyon ISAC Digital Twin

![Sionna RT Downtown Austin Range-Doppler & Micro-Doppler Analysis](05_figures/fig2_sionna_range_doppler_clutter_si.png)

- **3D Urban Scene (`02_sionna_isac/run_sionna_isac.py`):** Ray-traces (`max_depth = 3`, specular reflections + LOS) `32` Coherent Processing Intervals (`t = 0.0 → 3.875 s`) at **Congress Ave & East 4th St** in Downtown Austin (`42` extruded LiDAR/OSM buildings up to `207 m`).
- **Wideband `100 MHz` FR3 OFDM ISAC Numerology:** `64`-subcarrier radar comb spanning `100 MHz` ($\Delta R = 1.499\text{ m}$, $R_{\max} = 95.9\text{ m}$) × `64` slow-time OFDM symbols ($T_{\text{PRI}} = 125\text{ µs}$, $\Delta v = 2.498\text{ m/s}$, $v_{\max} = \pm 80\text{ m/s}$), simultaneously delivering **`49.61 dB`** median downlink SNR (`1.83%` 64-QAM EVM) to the approaching Congress Ave vehicle while tracking the receding 4-rotor delivery UAV down East 4th St.

---

## Stage 3 — Full MATLAB R2025a & Simulink (`.slx`) Model + Simulink HDL Coder RTL

![Simulink HDL Coder ISAC CA-CFAR & Micro-Doppler Classifier](05_figures/fig3_simulink_hdl_cfar_classifier.png)

- **Programmatic Hierarchical Simulink Model (`03_simulink_rtl/build_simulink_isac.m` → `isac_6g_ofdm_radar.slx`):**
  - `ISAC_CFAR_Classifier_DUT` is built purely from native fixed-point Simulink hardware blocks (`ufix16` / `ufix24` datapath, **zero hardware dividers**, `10`-clock pipeline latency):
    1. **17-Tap Streaming Doppler Shift Register:** `8` outer background noise reference taps (`d±5..d±8`), `4` outer micro-Doppler sideband taps (`d±3, d±4`, positioned outside the `±2`-bin Hann mainlobe skirt), `4` mainlobe guard taps (`d±1, d±2`), and centered `CUT`.
    2. **Zero-Doppler Urban Clutter Notch & Ridge Detector:** Blanks stationary skyscraper multipath clutter (`|d - 32| ≤ 3`) and enforces local Doppler ridge maxima.
    3. **Scale-Invariant Integer CA-CFAR & Rotor Classifier:** Evaluates `16 · CUT > 13 · RefSum₈` ($\alpha = 6.5\times$ noise floor) and classifies **`Class 2: Quadcopter UAV`** vs. **`Class 1: Rigid-Body Vehicle`** via `(4 · SB_Outer₄ ≥ 3 · RefSum₈) & (32 · SB_Outer₄ ≥ CUT)`.
  - Verified across all **`32 × 4,096 = 131,072`** Range-Doppler cells with **`0` bit mismatches (`100.0000%` exact)** and compiled directly to synthesizable Verilog (`ISAC_CFAR_Classifier_DUT.v`) via `makehdl`.

---

## Stage 4 — AMD Vivado 2026.1 & Live Physical Real Digital AUP-ZU3 Execution (`COM7`)

![Live AUP-ZU3 Silicon-in-the-Loop Multi-Target Tracking](05_figures/fig4_aup_zu3_silicon_isac_hil.png)

- **Post-Route Silicon Metrics (`xczu3eg-sfvc784-2-e`, `04_fpga_hil/build_zu3_isac.tcl`):**
  - **PL Fabric Clock:** `177.776 MHz` (**`WNS = +2.723 ns`**, estimated **`Fmax = 344.58 MHz`**, `0` timing violations)
  - **Resource Utilization:** `1,151` CLB LUTs (`1.63%`), `1,104` CLB FFs (`0.78%`), `2` Block RAM tiles, `0` DSP48E2 slices
  - **On-Chip Power:** `1.488 W` total (`1.175 W` dynamic, `0.313 W` static)
- **Live Hardware-in-the-Loop Verification (`04_fpga_hil/run_hil_aup_zu3.py`):**
  - Flashes `isac_zu3.bit` over USB-JTAG, runs freestanding bare-metal ARMv8 Cortex-A53 firmware out of Zynq UltraScale+ OCM (`0xFFFC0000`), streams all `32` Downtown Austin CPIs (`131,072` cells) through `isac_axi_hil_top` (`0x80000000`), captures live telemetry on **`COM7` (`115200 8N1`)** (`04_fpga_hil/export/uart_com7_isac_live.log`), and verifies **`131,072 / 131,072` (`100.00%`) bit-exact hardware decisions** in **`4108` PL clocks (`23.11 µs` per `64×64` CPI = `43,275` CPIs/s)**.

---

## Repository Structure

```text
fr3-isac-simulink-aup-zu3/
├── 01_hfss_isac/                  # Ansys HFSS 2025 R2 3D FEM TX-RX decoupler & UAV rotor RCS
│   ├── run_hfss_isac.py
│   └── export/                    # Touchstone .s2p, S-parameter & rotor RCS CSVs, JSON summary
├── 02_sionna_isac/                # NVIDIA Sionna RT 2.2.1 Downtown Austin 32-CPI ISAC ray-tracing
│   ├── run_sionna_isac.py
│   ├── scene/                     # Standalone Congress Ave & E 4th St 3D Mitsuba/GeoJSON twin
│   └── export/                    # 32-CPI trajectory tracks, detections & comms EVM CSV/JSON
├── 03_simulink_rtl/               # MATLAB R2025a + Full Simulink (.slx) + Simulink HDL Coder
│   ├── build_simulink_isac.m
│   ├── isac_6g_ofdm_radar.slx
│   ├── hdlsrc/isac_6g_ofdm_radar/ISAC_CFAR_Classifier_DUT.v
│   └── export/                    # High-DPI Simulink block diagrams, 64-QAM constellation, JSON
├── 04_fpga_hil/                   # AMD Vivado 2026.1 & Live Physical AUP-ZU3 (XCZU3EG, COM7) HIL
│   ├── rtl/isac_axi_hil_top.v
│   ├── tb/tb_isac_controller.sv
│   ├── constraints/aup_zu3_isac.xdc
│   ├── build_zu3_isac.tcl
│   ├── run_hil_aup_zu3.py
│   └── export/                    # Post-route timing/power/util reports, live COM7 UART log, CSV
├── 05_figures/                    # 4 IEEE 300-DPI publication figures
├── 06_video/                      # Low-RAM RTX 4070 Cycles OptiX 1080p film & HUD compositor scripts
├── docs/isac_aup_zu3_preview.gif  # Animated multi-act Downtown Austin ISAC showcase
└── tests/verify_project3_integrity.py
```

## Reproducing the Full Pipeline

```powershell
# 1. Full-wave Ansys HFSS 2025 R2 TX-RX decoupler & rotor RCS solve
python 01_hfss_isac/run_hfss_isac.py

# 2. NVIDIA Sionna RT 2.2.1 Downtown Austin 32-CPI ISAC ray-tracing
python 02_sionna_isac/run_sionna_isac.py

# 3. Build & simulate Simulink model (.slx) + generate Verilog RTL via HDL Coder
matlab -batch "run('03_simulink_rtl/build_simulink_isac.m')"

# 4. Synthesize & route in Vivado 2026.1, then execute live on physical AUP-ZU3 (COM7)
vivado -mode batch -source 04_fpga_hil/build_zu3_isac.tcl
python 04_fpga_hil/run_hil_aup_zu3.py

# 5. Generate 300-DPI figures & run end-to-end physical/bit-exact verification
python 05_figures/generate_isac_figures.py
python tests/verify_project3_integrity.py
```
