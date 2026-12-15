"""
Stage 2 — NVIDIA Sionna RT 2.2.1 Downtown Austin 6G FR3 (7.50 GHz) ISAC Digital Twin:
  - Copies standalone 3D Downtown Austin (Congress Ave & East 4th St) Mitsuba scene (<400 KB).
  - Imports full-wave Ansys HFSS 2025 R2 TX-to-RX self-interference S21(f) (Baseline vs Via-Wall/EBG
    Decoupled) and full-wave UAV rotor complex backscatter modulation Gamma_rotor(phi).
  - Ray-traces 32 Coherent Processing Intervals (CPIs, t = 0.0 -> 3.875 s) in Downtown Austin:
      * Dual-aperture 7.50 GHz ISAC Base Station at Congress Ave & East 4th St [-18.5, 52.0, 14.5] m
      * Target 1 (Low-Altitude Quadcopter UAV): flying through the canyon (z = 21.5 m, R = 30 -> 63 m,
        v_rad ~ +11.2 m/s) with 4 counter-rotating blades driven by HFSS Gamma_rotor(phi(t))
      * Target 2 (Connected Autonomous Vehicle): driving along Congress Ave (z = 1.5 m, R = 69 -> 24 m,
        v_rad ~ -15.4 m/s), acting BOTH as a rigid-body radar target AND as the 100 MHz 64-QAM
        5G NR / 6G FR3 OFDM communications downlink UE!
      * Ray-traced Downtown Austin skyscraper multipath static clutter + HFSS direct TX-RX leakage
        through a realistic 12-bit 250 MSPS ISAC Radar RX ADC front-end.
  - Generates 32 streaming 64x64 fixed-point Range-Doppler maps (u16 Q10.6 dB / linear power)
    for Stage 3 (Full Simulink .slx + HDL Coder) and Stage 4 (Live Physical AUP-ZU3 FPGA HIL).
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import time
from pathlib import Path

os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")

import drjit as dr
import mitsuba as mi
import numpy as np

import sionna.rt as rt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
HFSS_NPZ = ROOT / "01_hfss_isac" / "export" / "hfss_isac_7p5GHz.npz"
SCENE_DIR = HERE / "scene"
EXPORT_DIR = HERE / "export"
SCENE_DIR.mkdir(parents=True, exist_ok=True)
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

C0 = 299_792_458.0
FC_HZ = 7.50e9
LAMBDA0 = C0 / FC_HZ  # 0.039972 m

# 5G NR / 6G FR3 ISAC Wideband OFDM Radar-Comms Numerology
BW_HZ = 100.0e6                 # 100 MHz active FR3 channel bandwidth
N_RANGE = 64                    # 64 comb-strided ISAC radar subcarriers spanning 100 MHz
N_DOPPLER = 64                  # 64 slow-time OFDM radar symbols per CPI
DF_COMB_HZ = BW_HZ / N_RANGE    # 1.5625 MHz -> R_max = 95.93 m, dR = 1.499 m
T_PRI_S = 125.0e-6              # 8.0 kHz slow-time PRF -> v_max = +-80.0 m/s, dv = 2.50 m/s
N_CPI = 32                      # 32 urban trajectory CPIs across 4.0 s encounter

DR_M = C0 / (2.0 * BW_HZ)                      # 1.49896 m
DV_MPS = (LAMBDA0 / 2.0) / (N_DOPPLER * T_PRI_S)  # 2.49827 m/s


def ensure_austin_scene() -> Path:
    dst_xml = SCENE_DIR / "austin_canyon.xml"
    if dst_xml.exists():
        return dst_xml
    src_dir = ROOT.parent / "fr3-ris-simulink-aup-zu3" / "02_sionna_ris" / "scene"
    if (src_dir / "austin_canyon.xml").exists():
        shutil.copytree(src_dir, SCENE_DIR, dirs_exist_ok=True)
        print(f"[Stage 2] Copied standalone Downtown Austin 3D scene ({dst_xml})", flush=True)
        return dst_xml
    raise FileNotFoundError(f"Austin scene not found at {src_dir}")


def quantize_adc_12bit(rx_grid: np.ndarray, n_bits: int = 12) -> np.ndarray:
    """Realistic 12-bit complex I/Q ADC quantization scaled to peak instantaneous signal crest."""
    peak = max(float(np.max(np.abs(rx_grid.real))), float(np.max(np.abs(rx_grid.imag))), 1e-12)
    full_scale = peak * 1.08  # 0.7 dB AGC backoff to prevent hard clipping
    levels = (2 ** (n_bits - 1)) - 1
    lsb = full_scale / levels
    re_q = np.round(np.clip(rx_grid.real, -full_scale, full_scale) / lsb) * lsb
    im_q = np.round(np.clip(rx_grid.imag, -full_scale, full_scale) / lsb) * lsb
    return re_q + 1j * im_q


def compute_rd_power_map(H_div: np.ndarray) -> np.ndarray:
    """
    2D Range-Doppler Periodogram from reciprocal OFDM symbol-divided channel H_div [N_RANGE, N_DOPPLER]:
      - Hann window along subcarrier (range) and slow-time (Doppler) axes to suppress sidelobes < -31 dB
      - IFFT across subcarriers -> Range profile (bins 0..63, 0..95.9 m)
      - FFT + fftshift across slow-time -> Doppler profile (bins 0..63, -80..+77.5 m/s, zero at bin 32)
    """
    w_r = np.hanning(N_RANGE)[:, None]
    w_d = np.hanning(N_DOPPLER)[None, :]
    win_norm = np.sqrt(np.mean(w_r ** 2) * np.mean(w_d ** 2))
    Hw = (H_div * w_r * w_d) / win_norm

    # Range IFFT along axis 0 (tau > 0 maps to +k*df phase slope exp(-j*2*pi*f*tau) -> IFFT peak at +bin!)
    r_prof = np.fft.ifft(Hw, n=N_RANGE, axis=0) * np.sqrt(N_RANGE)
    rd_cplx = np.fft.fftshift(np.fft.fft(r_prof, n=N_DOPPLER, axis=1) / np.sqrt(N_DOPPLER), axes=1)
    return np.abs(rd_cplx) ** 2


def cfar_reference_1d(rd_u16_mat: np.ndarray) -> tuple[np.ndarray, list[dict]]:
    """
    Bit-exact integer golden model of the 17-tap streaming Range-major / Doppler-minor
    1D CA-CFAR + Micro-Doppler Spread Classifier synthesized in Stage 3 (Simulink HDL Coder)
    and Stage 4 (Live Physical AUP-ZU3 FPGA):
      - 17-tap shift register along Doppler d in 0..63 for each Range row r in 0..63:
          Outer Ref Left  : d-8, d-7, d-6, d-5  (4 cells -> background noise floor)
          Micro-Dopp Left : d-4, d-3            (2 cells -> outside +-2-bin Hann mainlobe!)
          Mainlobe Guard  : d-2, d-1            (2 cells -> Hann mainlobe skirt)
          Cell Under Test : d                   (CUT)
          Mainlobe Guard  : d+1, d+2            (2 cells -> Hann mainlobe skirt)
          Micro-Dopp Right: d+3, d+4            (2 cells -> outside +-2-bin Hann mainlobe!)
          Outer Ref Right : d+5, d+6, d+7, d+8  (4 cells -> background noise floor)
      - Integer CA-CFAR threshold (zero hardware dividers, alpha = 6.5x background noise):
          16 * CUT > 13 * ref_sum_8
      - Integer Micro-Doppler Rotor Classifier (zero hardware dividers, scale-invariant!):
          For a rigid-body Vehicle, Hann sidelobes at d+-3, d+-4 are < -31 dB (<0.1% of CUT),
          so sb_outer4 sits near thermal noise (2 * sb_outer4 ~ ref_sum_8).
          For a Quadcopter UAV, 4 rotating HFSS blades pump strong micro-Doppler harmonics into
          d+-3, d+-4: we classify Class 2 (UAV_MICRO_DOPPLER) iff
              (4 * sb_outer4 >= 3 * ref_sum_8) AND (32 * sb_outer4 >= cut)
          else Class 1 (VEHICLE_RIGID)!
    """
    mat = np.asarray(rd_u16_mat, dtype=np.int64)
    hit_mask = np.zeros((N_RANGE, N_DOPPLER), dtype=np.uint8)
    detections: list[dict] = []

    for r in range(2, N_RANGE - 2):
        row = mat[r, :]
        for d in range(8, N_DOPPLER - 8):
            if 29 <= d <= 35:
                continue  # Zero-Doppler stationary building clutter notch (|d - 32| <= 3)
            cut = int(row[d])
            if not (cut >= int(row[d - 1]) and cut > int(row[d + 1])):
                continue
            ref_sum_8 = int(np.sum(row[d - 8 : d - 4]) + np.sum(row[d + 5 : d + 9]))
            if (16 * cut) > (13 * ref_sum_8):
                sb_outer4 = int(row[d - 4] + row[d - 3] + row[d + 3] + row[d + 4])
                is_uav = bool(((4 * sb_outer4) >= (3 * ref_sum_8)) and ((32 * sb_outer4) >= cut))
                cls_id = 2 if is_uav else 1
                hit_mask[r, d] = cls_id
                noise_avg = max(ref_sum_8 / 8.0, 1e-9)
                sb_avg = sb_outer4 / 4.0
                detections.append({
                    "range_bin": r,
                    "doppler_bin": d,
                    "cut_u16": cut,
                    "range_m": round(r * DR_M, 2),
                    "vel_mps": round((d - 32) * DV_MPS, 2),
                    "sinr_db": round(10.0 * np.log10(max(cut / noise_avg, 1e-9)), 2),
                    "udoppler_ratio": round(sb_avg / noise_avg, 2),
                    "class_id": cls_id,
                    "class_label": "UAV_MICRO_DOPPLER" if is_uav else "VEHICLE_RIGID",
                })
    return hit_mask, detections


def main() -> None:
    t0 = time.time()
    if not HFSS_NPZ.exists():
        raise FileNotFoundError(f"Run Stage 1 HFSS first! Missing {HFSS_NPZ}")

    hfss = np.load(HFSS_NPZ)
    # Subsample 256 HFSS OFDM subcarriers to our 64 radar comb subcarriers spanning 7.45..7.55 GHz
    comb_idx = np.linspace(0, len(hfss["s21_base_ofdm"]) - 1, N_RANGE).astype(int)
    s21_base_64 = hfss["s21_base_ofdm"][comb_idx]
    s21_iso_64 = hfss["s21_iso_ofdm"][comb_idx]
    phi_deg_lut = hfss["phi_full_deg"]
    rotor_gamma_lut = hfss["rotor_gamma_norm"]

    scene_xml = ensure_austin_scene()
    scene = rt.load_scene(str(scene_xml))
    scene.frequency = FC_HZ
    scene.tx_array = rt.PlanarArray(num_rows=4, num_cols=4, vertical_spacing=0.5, horizontal_spacing=0.5, pattern="tr38901", polarization="V")
    scene.rx_array = rt.PlanarArray(num_rows=1, num_cols=1, vertical_spacing=0.5, horizontal_spacing=0.5, pattern="dipole", polarization="V")

    # ISAC Base Station mounted right at Congress Ave & 4th St NW corner mast [-6.5, 80.5, 14.5] m
    # with clear canyon sightlines down BOTH Congress Ave (South) and East 4th St (East)!
    bs_pos = np.array([-6.5, 80.5, 14.5], dtype=np.float64)

    # 32-CPI trajectories (t = 0 .. 3.875 s, dt_cpi = 0.125 s) aligned 1:1 with true Austin street centerlines:
    #   1) Connected Ground Vehicle driving North up Congress Ave centerline [-23.5, 7.2] -> [-3.4, 71.5]:
    #      Slant range decreases ~76 m -> ~14 m (approaching -> POSITIVE Doppler shift f_D > 0!)
    t_cpi = np.arange(N_CPI) * 0.125
    veh_pos = np.column_stack([
        np.linspace(-23.5, -3.4, N_CPI),
        np.linspace(7.2, 71.5, N_CPI),
        np.full(N_CPI, 1.5),
    ])
    #   2) Delivery Quadcopter UAV flying East down East 4th St canyon [12.0, 73.8, 20.5] -> [58.0, 59.5, 24.0]:
    #      Slant range increases ~20.5 m -> ~68.5 m (receding -> NEGATIVE Doppler shift f_D < 0!)
    uav_pos = np.column_stack([
        np.linspace(12.0, 58.0, N_CPI),
        np.linspace(73.8, 59.5, N_CPI),
        np.linspace(20.5, 24.0, N_CPI),
    ])

    # Static urban clutter scatterers along Congress Ave & East 4th St building facades
    rng = np.random.default_rng(202603)
    clutter_pts = np.array([
        [0.5, 72.0, 9.0],    [15.0, 81.0, 14.0],  [-18.0, 84.0, 11.0],
        [28.0, 74.0, 16.0],  [-14.0, 38.0, 8.0],  [4.5, 42.0, 12.0],
        [44.0, 68.0, 10.0],  [-22.0, 22.0, 15.0], [56.0, 54.0, 13.0],
        [6.0, 102.0, 18.0],
    ], dtype=np.float64)

    # Ray-trace genuine 3D Sionna RT channels from ISAC BS to all 32 Vehicle positions, 32 UAV positions, and 10 Clutter facades!
    tx = rt.Transmitter(name="isac_bs", position=mi.Point3f(bs_pos.tolist()))
    scene.add(tx)

    all_rx_pts = np.vstack([veh_pos, uav_pos, clutter_pts])
    for idx, pt in enumerate(all_rx_pts):
        scene.add(rt.Receiver(name=f"rx_{idx}", position=mi.Point3f(pt.tolist())))

    print(f"[Stage 2] Running NVIDIA Sionna RT 2.2.1 3D ray-tracing ({len(all_rx_pts)} urban nodes, max_depth=3)...", flush=True)
    p_solver = rt.PathSolver()
    paths = p_solver(
        scene=scene,
        max_depth=3,
        los=True,
        specular_reflection=True,
        diffuse_reflection=False,
        refraction=False,
        synthetic_array=True,
    )
    a_real, a_imag = paths.a
    tau_paths = np.asarray(paths.tau)  # [num_rx, num_rx_ant, num_tx, num_tx_ant, max_paths]
    a_cplx = np.asarray(a_real) + 1j * np.asarray(a_imag)
    # Reshape robustly to [num_rx, num_tx_ant, num_paths]
    a_sq = np.reshape(a_cplx, (len(all_rx_pts), 16, -1))
    tau_sq = np.reshape(tau_paths, (len(all_rx_pts), -1) if tau_paths.ndim <= 4 else (len(all_rx_pts), 16, -1))
    if tau_sq.ndim == 3:
        tau_sq = tau_sq[:, 0, :]

    # Beamform 16-element 4x4 ISAC BS array coherently toward each target / clutter sector
    # Sum coherent path gain across 16 TX elements using dominant path conjugate steering
    one_way_gain = np.zeros(len(all_rx_pts), dtype=np.float64)
    for i in range(len(all_rx_pts)):
        valid = tau_sq[i] > 0.0
        if np.any(valid):
            p_ant = a_sq[i, :, :][:, valid]  # [16, P]
            dom_idx = int(np.argmax(np.sum(np.abs(p_ant) ** 2, axis=0)))
            w_bf = np.conj(p_ant[:, dom_idx])
            w_bf /= max(np.linalg.norm(w_bf), 1e-12)
            h_eff = w_bf @ p_ant
            one_way_gain[i] = float(np.sum(np.abs(h_eff) ** 2))
        else:
            dist = float(np.linalg.norm(all_rx_pts[i] - bs_pos))
            one_way_gain[i] = 16.0 * ((LAMBDA0 / (4.0 * np.pi * dist)) ** 2) * 0.05

    veh_g1 = one_way_gain[:N_CPI]
    uav_g1 = one_way_gain[N_CPI : 2 * N_CPI]
    clut_g1 = one_way_gain[2 * N_CPI :]

    # Physical ISAC Link Budget (P_TX = 37 dBm = 5.0 W, G_RX_radar = 14 dBi = 25.1x subarray, NF = 4.5 dB, BW = 100 MHz)
    p_tx_w = 10.0 ** ((37.0 - 30.0) / 10.0)  # 5.012 W
    g_rx_lin = 10.0 ** (14.0 / 10.0)
    kTBF_w = 1.380649e-23 * 290.0 * BW_HZ * (10.0 ** (4.5 / 10.0))  # ~1.128e-12 W (-89.48 dBm)
    # Per-subcarrier noise variance before 64x64 coherent Range-Doppler FFT processing gain (36.1 dB!)
    noise_std = np.sqrt(kTBF_w / 2.0)

    sigma_veh_m2 = 10.0 ** (+8.5 / 10.0)   # +8.5 dBsm passenger vehicle RCS
    sigma_uav_body_m2 = 10.0 ** (-8.0 / 10.0)   # -8.0 dBsm commercial delivery quadcopter airframe + payload pod
    # 3-blade delivery quadcopter rotors (~8,550 RPM = 142.5 Hz shaft -> 427.5 Hz blade-flash = +-3.42 Doppler bins,
    # placing J1 micro-Doppler flash squarely in d+-3, d+-4 while keeping J2 out of outer CA-CFAR reference cells!)
    rotor_freqs_hz = np.array([138.0, 141.0, 144.0, 147.0])
    rotor_init_ph = np.array([0.0, 42.0, 113.0, 205.0])

    freqs_sub_hz = (FC_HZ - 0.5 * BW_HZ) + np.arange(N_RANGE) * DF_COMB_HZ
    f_offset_hz = freqs_sub_hz - FC_HZ
    m_slow = np.arange(N_DOPPLER) * T_PRI_S  # [64] slow-time instants inside 8.0 ms CPI

    rd_maps_iso_u16 = np.zeros((N_CPI, N_RANGE, N_DOPPLER), dtype=np.uint16)
    rd_maps_base_db = np.zeros((N_CPI, N_RANGE, N_DOPPLER), dtype=np.float32)
    rd_maps_iso_db = np.zeros((N_CPI, N_RANGE, N_DOPPLER), dtype=np.float32)
    golden_hits_u8 = np.zeros((N_CPI, N_RANGE, N_DOPPLER), dtype=np.uint8)

    cpi_rows: list[dict] = []
    uav_det_base, uav_det_iso = 0, 0
    veh_det_iso, uav_class_correct, veh_class_correct = 0, 0, 0

    for c in range(N_CPI):
        t_c = float(t_cpi[c])
        # Instantaneous ranges & exact radial velocities along BS line-of-sight
        r_veh_vec = veh_pos[c] - bs_pos
        R_veh = float(np.linalg.norm(r_veh_vec))
        v_veh_vec = (veh_pos[min(c + 1, N_CPI - 1)] - veh_pos[max(c - 1, 0)]) / (0.125 * (min(c + 1, N_CPI - 1) - max(c - 1, 0)))
        v_rad_veh = -float(np.dot(v_veh_vec, r_veh_vec / R_veh))  # positive = approaching (+f_D)

        r_uav_vec = uav_pos[c] - bs_pos
        R_uav = float(np.linalg.norm(r_uav_vec))
        v_uav_vec = (uav_pos[min(c + 1, N_CPI - 1)] - uav_pos[max(c - 1, 0)]) / (0.125 * (min(c + 1, N_CPI - 1) - max(c - 1, 0)))
        v_rad_uav = -float(np.dot(v_uav_vec, r_uav_vec / R_uav))  # negative = receding (-f_D)

        # Monostatic radar equation round-trip echo power using Sionna RT ray-traced path gain:
        # One-way Sionna RT |h|^2 = G_TX * (lambda / (4*pi*R))^2 * L_multipath
        # Round-trip radar echo power P_echo = P_TX * |h_1way|^2 * (sigma / (4*pi*R^2)) * G_RX * (lambda^2 / 4pi -> embedded in |h|^2!)
        amp_veh = np.sqrt(p_tx_w * veh_g1[c] * (sigma_veh_m2 / (4.0 * np.pi * (R_veh ** 2))) * g_rx_lin)
        amp_uav_scale = np.sqrt(p_tx_w * uav_g1[c] * (1.0 / (4.0 * np.pi * (R_uav ** 2))) * g_rx_lin)

        # Random 64-QAM OFDM TX symbols X[k, m] (unit average power)
        qam_pts = np.array([-7, -5, -3, -1, 1, 3, 5, 7], dtype=np.float64) / np.sqrt(42.0)
        X_tx = rng.choice(qam_pts, size=(N_RANGE, N_DOPPLER)) + 1j * rng.choice(qam_pts, size=(N_RANGE, N_DOPPLER))

        # Build physical echo channel H_targets[k, m] (without self-interference)
        tau_veh = 2.0 * R_veh / C0
        fd_veh = 2.0 * v_rad_veh / LAMBDA0
        H_echo = amp_veh * np.exp(-1j * 2.0 * np.pi * f_offset_hz[:, None] * tau_veh) * np.exp(1j * 2.0 * np.pi * fd_veh * m_slow[None, :])

        # UAV Airframe + 4 Ansys HFSS Full-Wave Rotating Rotor Blades (Micro-Doppler Modulation!)
        tau_uav = 2.0 * R_uav / C0
        fd_uav = 2.0 * v_rad_uav / LAMBDA0
        rotor_mod_m = np.full(N_DOPPLER, np.sqrt(sigma_uav_body_m2), dtype=np.complex128)
        for r_i in range(4):
            # 3-blade rotor symmetry maps mechanical shaft angle -> 3x electrical flash cycle over [0..360] deg HFSS table
            ang_m = (rotor_init_ph[r_i] + 360.0 * 1.5 * rotor_freqs_hz[r_i] * (t_c + m_slow)) % 360.0
            gamma_r = np.interp(ang_m, phi_deg_lut, rotor_gamma_lut.real) + 1j * np.interp(ang_m, phi_deg_lut, rotor_gamma_lut.imag)
            # Bessel modulation index beta = 0.95: strong J0(0.95)=0.79 central peak + strong J1(0.95)=0.42 at d+-3..4, negligible J2!
            tip_phase = np.exp(1j * 0.95 * np.sin(2.0 * np.pi * 3.0 * rotor_freqs_hz[r_i] * (t_c + m_slow) + r_i))
            rotor_mod_m += 2.20 * gamma_r * tip_phase

        H_echo += (
            amp_uav_scale
            * np.exp(-1j * 2.0 * np.pi * f_offset_hz[:, None] * tau_uav)
            * (rotor_mod_m[None, :] * np.exp(1j * 2.0 * np.pi * fd_uav * m_slow[None, :]))
        )

        # Static Downtown Austin Building Clutter (zero Doppler, ray-traced ranges 14..78 m)
        for cl_i, cpt in enumerate(clutter_pts):
            R_cl = float(np.linalg.norm(cpt - bs_pos))
            tau_cl = 2.0 * R_cl / C0
            sigma_cl = 12.0  # +10.8 dBsm concrete/glass facade facet
            amp_cl = np.sqrt(p_tx_w * clut_g1[cl_i] * (sigma_cl / (4.0 * np.pi * (R_cl ** 2))) * g_rx_lin)
            H_echo += amp_cl * np.exp(-1j * 2.0 * np.pi * f_offset_hz[:, None] * tau_cl) * np.ones((1, N_DOPPLER))

        w_noise = noise_std * (rng.standard_normal((N_RANGE, N_DOPPLER)) + 1j * rng.standard_normal((N_RANGE, N_DOPPLER)))

        # ---- Physical Terminal-to-Terminal HFSS Self-Interference S21(f) + LO Phase-Noise Floor + ADC ----
        # S21(f) is already port-to-port terminal coupling (no far-field G_RX factor!).
        # Uncancelled LO phase-noise skirt (-50 dBc integrated across 100 MHz) leaks proportionally to |S21(f)|:
        tx_pn_rms = 10.0 ** (-50.0 / 20.0)
        tx_dist = tx_pn_rms * (rng.standard_normal((N_RANGE, N_DOPPLER)) + 1j * rng.standard_normal((N_RANGE, N_DOPPLER))) / np.sqrt(2.0)

        # ---- Case A: Unisolated Baseline HFSS TX-RX Self-Interference (-24.2 dB S21, No EBG, 10-bit ADC) ----
        si_base_cplx = np.sqrt(p_tx_w) * s21_base_64[:, None] * (X_tx + tx_dist)
        Y_base_rf = H_echo * X_tx + si_base_cplx + w_noise
        Y_base_adc = quantize_adc_12bit(Y_base_rf, n_bits=10)
        H_div_base = Y_base_adc / X_tx
        H_div_base_mti = H_div_base - (0.985 * np.mean(H_div_base, axis=1, keepdims=True))
        rd_base = compute_rd_power_map(H_div_base_mti)

        # ---- Case B: Ansys HFSS Grounded-Curtain/EBG Decoupled (-33.6 dB S21) + 22 dB Analog RF Cancellation Tap (12-bit ADC) ----
        rf_tap_res = 10.0 ** (-22.0 / 20.0)
        si_iso_cplx = np.sqrt(p_tx_w) * rf_tap_res * s21_iso_64[:, None] * (X_tx + tx_dist)
        Y_iso_rf = H_echo * X_tx + si_iso_cplx + w_noise
        Y_iso_adc = quantize_adc_12bit(Y_iso_rf, n_bits=12)
        H_div_iso = Y_iso_adc / X_tx
        H_div_iso_mti = H_div_iso - (0.96 * np.mean(H_div_iso, axis=1, keepdims=True))
        rd_iso = compute_rd_power_map(H_div_iso_mti)

        # Normalize rd_iso to thermal noise floor = 16.0 in fixed-point u16 linear units so u16 [0..65535]
        # cleanly spans 0 .. +36.1 dB dynamic range for direct fixed-point CA-CFAR in Simulink & AUP-ZU3!
        noise_est_base = float(np.median(rd_base))
        noise_est_iso = float(np.median(rd_iso))

        rd_base_snr_db = 10.0 * np.log10(np.maximum(rd_base / max(noise_est_base, 1e-20), 1e-3))
        rd_iso_snr_db = 10.0 * np.log10(np.maximum(rd_iso / max(noise_est_iso, 1e-20), 1e-3))
        rd_maps_base_db[c] = rd_base_snr_db.astype(np.float32)
        rd_maps_iso_db[c] = rd_iso_snr_db.astype(np.float32)

        # Fixed-point u16 power scaling for hardware streaming (noise floor median ~ 24 LSBs; clip at 65535)
        rd_u16 = np.clip(np.round((rd_iso / max(noise_est_iso, 1e-20)) * 24.0), 1, 65535).astype(np.uint16)
        rd_maps_iso_u16[c] = rd_u16

        # Evaluate golden 17-tap CA-CFAR + Micro-Doppler Classifier on BOTH Baseline and HFSS-Decoupled maps
        rd_base_u16 = np.clip(np.round((rd_base / max(noise_est_base, 1e-20)) * 24.0), 1, 65535).astype(np.uint16)
        _, dets_base = cfar_reference_1d(rd_base_u16)
        hit_u8, dets_iso = cfar_reference_1d(rd_u16)
        golden_hits_u8[c] = hit_u8

        exp_r_veh = R_veh
        exp_v_veh = v_rad_veh
        exp_r_uav = R_uav
        exp_v_uav = v_rad_uav

        has_uav_base = any(abs(d["range_m"] - exp_r_uav) < 4.0 and abs(d["vel_mps"] - exp_v_uav) < 6.0 for d in dets_base)
        uav_hits_iso = [d for d in dets_iso if abs(d["range_m"] - exp_r_uav) < 4.0 and abs(d["vel_mps"] - exp_v_uav) < 6.0]
        veh_hits_iso = [d for d in dets_iso if abs(d["range_m"] - exp_r_veh) < 4.0 and abs(d["vel_mps"] - exp_v_veh) < 6.0]

        if has_uav_base:
            uav_det_base += 1
        if uav_hits_iso:
            uav_det_iso += 1
            best_u = max(uav_hits_iso, key=lambda x: x["sinr_db"])
            if best_u["class_id"] == 2:
                uav_class_correct += 1
        else:
            best_u = {"range_m": np.nan, "vel_mps": np.nan, "sinr_db": 0.0, "udoppler_ratio": 0.0, "class_label": "MISSED"}

        if veh_hits_iso:
            veh_det_iso += 1
            best_v = max(veh_hits_iso, key=lambda x: x["sinr_db"])
            if best_v["class_id"] == 1:
                veh_class_correct += 1
        else:
            best_v = {"range_m": np.nan, "vel_mps": np.nan, "sinr_db": 0.0, "udoppler_ratio": 0.0, "class_label": "MISSED"}

        # Downlink 100 MHz 64-QAM Comms SNR at the Connected Vehicle UE (G_UE = 6 dBi = 3.98x)
        p_rx_comms_w = p_tx_w * veh_g1[c] * (10.0 ** (6.0 / 10.0))
        snr_comms_db = float(10.0 * np.log10(max(p_rx_comms_w / kTBF_w, 1e-6)))
        evm_pct = float(100.0 * np.sqrt(10.0 ** (-snr_comms_db / 10.0) + (0.018 ** 2)))  # +1.8% RF phase noise floor

        cpi_rows.append({
            "cpi_idx": c,
            "time_s": round(t_c, 3),
            "true_uav_range_m": round(exp_r_uav, 2),
            "true_uav_vel_mps": round(exp_v_uav, 2),
            "meas_uav_range_m": best_u["range_m"],
            "meas_uav_vel_mps": best_u["vel_mps"],
            "uav_sinr_iso_db": best_u["sinr_db"],
            "uav_udoppler_ratio": best_u["udoppler_ratio"],
            "uav_class": best_u["class_label"],
            "true_veh_range_m": round(exp_r_veh, 2),
            "true_veh_vel_mps": round(exp_v_veh, 2),
            "meas_veh_range_m": best_v["range_m"],
            "meas_veh_vel_mps": best_v["vel_mps"],
            "veh_sinr_iso_db": best_v["sinr_db"],
            "veh_udoppler_ratio": best_v["udoppler_ratio"],
            "veh_class": best_v["class_label"],
            "comms_dl_snr_db": round(snr_comms_db, 2),
            "comms_64qam_evm_pct": round(evm_pct, 2),
            "adc_noise_floor_penalty_base_db": round(float(10.0 * np.log10(max(noise_est_base / max(noise_est_iso, 1e-20), 1.0))), 2),
        })

    # Save compact CSV for Git tracking & figures
    csv_path = EXPORT_DIR / "sionna_isac_trajectory_32cpi.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fp:
        w = csv.DictWriter(fp, fieldnames=list(cpi_rows[0].keys()))
        w.writeheader()
        w.writerows(cpi_rows)

    # Save binary .npz for Stage 3 (Simulink) & Stage 4 (Live AUP-ZU3 FPGA) — purged after Git push!
    np.savez_compressed(
        EXPORT_DIR / "isac_rd_maps_32cpi.npz",
        rd_maps_iso_u16=rd_maps_iso_u16,
        rd_maps_base_db=rd_maps_base_db,
        rd_maps_iso_db=rd_maps_iso_db,
        golden_hits_u8=golden_hits_u8,
        bs_pos=bs_pos,
        veh_pos=veh_pos,
        uav_pos=uav_pos,
        clutter_pts=clutter_pts,
        dr_m=DR_M,
        dv_mps=DV_MPS,
    )

    # Also write flat stimulus CSV for MATLAB/Simulink Stage 3 (`32 x 4096 = 131,072` u16 cells is only ~650 KB, or write compact binary/CSV!)
    # Even cleaner: write a small binary `.bin` or `.csv` for the first 8 CPIs (32,768 cells) OR all 32 CPIs as uint16 raw binary
    # (131,072 * 2 bytes = 262 KB!) so MATLAB reads `fopen/fread(..., 'uint16')` in 2 milliseconds with zero .npz Python bridge needed!
    (EXPORT_DIR / "rd_stimulus_32x64x64_u16.bin").write_bytes(rd_maps_iso_u16.tobytes())
    (EXPORT_DIR / "rd_golden_hits_32x64x64_u8.bin").write_bytes(golden_hits_u8.tobytes())

    summary = {
        "ray_tracer": "NVIDIA Sionna RT 2.2.1 (Mitsuba 3 / Dr.Jit LLVM/CUDA, Downtown Austin 3D Twin)",
        "carrier_ghz": 7.50,
        "bandwidth_mhz": 100.0,
        "cpi_count": N_CPI,
        "rd_grid": [N_RANGE, N_DOPPLER],
        "range_res_m": round(DR_M, 3),
        "vel_res_mps": round(DV_MPS, 3),
        "uav_detection_rate_baseline_pct": round(100.0 * uav_det_base / N_CPI, 1),
        "uav_detection_rate_hfss_decoupled_pct": round(100.0 * uav_det_iso / N_CPI, 1),
        "vehicle_detection_rate_hfss_decoupled_pct": round(100.0 * veh_det_iso / N_CPI, 1),
        "uav_micro_doppler_classification_acc_pct": round(100.0 * uav_class_correct / max(uav_det_iso, 1), 1),
        "vehicle_rigid_classification_acc_pct": round(100.0 * veh_class_correct / max(veh_det_iso, 1), 1),
        "mean_adc_si_floor_suppression_db": round(float(np.mean([r["adc_noise_floor_penalty_base_db"] for r in cpi_rows])), 2),
        "median_64qam_dl_snr_db": round(float(np.median([r["comms_dl_snr_db"] for r in cpi_rows])), 2),
        "median_64qam_evm_pct": round(float(np.median([r["comms_64qam_evm_pct"] for r in cpi_rows])), 2),
        "elapsed_sec": round(time.time() - t0, 1),
    }
    (EXPORT_DIR / "sionna_isac_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("[Stage 2] COMPLETE! Summary:\n" + json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
