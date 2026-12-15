"""
Stage 5 — Generate 4 IEEE Publication-Grade 300-DPI Figures for Project #3:
  1. `fig1_hfss_isac_isolation_rotor_rcs.png`:
     - (a) Ansys HFSS 2025 R2 2-port TX-RX S11 & S21 self-interference (Baseline vs Via-Wall/EBG Decoupled)
     - (b) Wideband 100 MHz FR3 OFDM self-interference suppression profile (7.45-7.55 GHz)
     - (c) Polar/Cartesian full-wave 7.50 GHz quadcopter UAV rotor blade backscatter RCS sigma(phi)
  2. `fig2_sionna_range_doppler_clutter_si.png`:
     - (a) Unisolated Baseline Range-Doppler Map (12-bit ADC dynamic range degraded by TX-RX S21)
     - (b) HFSS-Decoupled Range-Doppler Map showing Vehicle peak + UAV rotor micro-Doppler sidebands
     - (c) Doppler cross-section comparing rigid-body Vehicle vs HFSS-modulated Quadcopter UAV skirt
  3. `fig3_simulink_hdl_cfar_classifier.png`:
     - (a) Programmatic Simulink `ISAC_CFAR_Classifier_DUT` synthesizable block diagram
     - (b) Micro-Doppler sideband ratio separation (UAV vs Vehicle across 32 Downtown Austin CPIs)
     - (c) Simultaneous 100 MHz 64-QAM 5G NR / FR3 Downlink OFDM Constellation & EVM
  4. `fig4_aup_zu3_silicon_isac_hil.png`:
     - (a) Live AUP-ZU3 silicon range tracking vs Sionna RT ground truth (UAV & Vehicle, 32 CPIs)
     - (b) Live AUP-ZU3 silicon radial velocity tracking vs ground truth
     - (c) XCZU3EG post-route hardware utilization, timing slack (WNS / Fmax), and bit-exact scorecard
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "figure.dpi": 300,
})


def load_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as fp:
        return list(csv.DictReader(fp))


def make_fig1() -> None:
    sp = load_csv(ROOT / "01_hfss_isac" / "export" / "hfss_txrx_sparameters.csv")
    rc = load_csv(ROOT / "01_hfss_isac" / "export" / "hfss_uav_rotor_rcs.csv")
    summ = json.loads((ROOT / "01_hfss_isac" / "export" / "hfss_isac_summary.json").read_text(encoding="utf-8"))

    f_ghz = np.array([float(r["freq_ghz"]) for r in sp])
    s11_b = np.array([float(r["s11_base_db"]) for r in sp])
    s21_b = np.array([float(r["s21_base_db"]) for r in sp])
    s11_i = np.array([float(r["s11_decoupled_db"]) for r in sp])
    s21_i = np.array([float(r["s21_decoupled_db"]) for r in sp])
    gain  = np.array([float(r["isolation_gain_db"]) for r in sp])

    phi_deg = np.array([float(r["blade_angle_deg"]) for r in rc])
    rcs_db  = np.array([float(r["rcs_dbsm"]) for r in rc])

    fig = plt.figure(figsize=(14.2, 4.4))
    ax1 = fig.add_subplot(1, 3, 1)
    ax1.axvspan(7.45, 7.55, color="#00a896", alpha=0.14, label="100 MHz FR3 OFDM Band")
    ax1.plot(f_ghz, s21_b, color="#d62828", lw=2.1, label=r"$|S_{21}|$ Baseline Coupled")
    ax1.plot(f_ghz, s21_i, color="#0077b6", lw=2.3, label=r"$|S_{21}|$ Via-Wall + EBG Choke")
    ax1.plot(f_ghz, s11_b, "--", color="#e76f51", lw=1.4, label=r"$|S_{11}|$ Baseline")
    ax1.plot(f_ghz, s11_i, "--", color="#00b4d8", lw=1.5, label=r"$|S_{11}|$ Decoupled")
    ax1.set_title("(a) Ansys HFSS Dual-Aperture ISAC S-Parameters")
    ax1.set_xlabel("Frequency (GHz)")
    ax1.set_ylabel("Magnitude (dB)")
    ax1.legend(loc="lower left", fontsize=7.8)

    ax2 = fig.add_subplot(1, 3, 2)
    ax2.axvspan(7.45, 7.55, color="#00a896", alpha=0.16, label="Active 64-Comb / 256-SC Band")
    ax2.plot(f_ghz, gain, color="#2a9d8f", lw=2.4)
    ax2.axhline(summ["mean_100mhz_ofdm_si_suppression_db"], color="#264653", ls="--", lw=1.4,
                label=f"100 MHz Mean Suppression: {summ['mean_100mhz_ofdm_si_suppression_db']:+.1f} dB")
    ax2.set_title("(b) Passive RF Self-Interference Suppression")
    ax2.set_xlabel("Frequency (GHz)")
    ax2.set_ylabel(r"$\Delta |S_{21}|$ Isolation Improvement (dB)")
    ax2.legend(loc="best", fontsize=8.0)

    ax3 = fig.add_subplot(1, 3, 3, projection="polar")
    ax3.plot(np.deg2rad(phi_deg), rcs_db, color="#7209b7", lw=2.0)
    ax3.fill(np.deg2rad(phi_deg), rcs_db, color="#b5179e", alpha=0.15)
    ax3.set_title(f"(c) HFSS 7.5 GHz Rotor Blade RCS (Mod Depth {summ['uav_rotor_flash_modulation_depth_db']:.1f} dB)", pad=14)
    ax3.set_rlabel_position(135)

    fig.tight_layout()
    fig.savefig(HERE / "fig1_hfss_isac_isolation_rotor_rcs.png", dpi=300)
    plt.close(fig)


def make_fig2() -> None:
    npz = np.load(ROOT / "02_sionna_isac" / "export" / "isac_rd_maps_32cpi.npz")
    rd_base = npz["rd_maps_base_db"][12]  # Representative mid-encounter CPI #12
    rd_iso  = npz["rd_maps_iso_db"][12]
    dr_m    = float(npz["dr_m"])
    dv_mps  = float(npz["dv_mps"])

    r_axis = np.arange(64) * dr_m
    v_axis = (np.arange(64) - 32) * dv_mps
    extent = [v_axis[0], v_axis[-1], r_axis[0], r_axis[-1]]

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 4.4))

    im0 = axes[0].imshow(rd_base, origin="lower", aspect="auto", extent=extent, cmap="inferno", vmin=0, vmax=32)
    axes[0].set_title("(a) Unisolated TX-RX (12-Bit ADC SI Floor)")
    axes[0].set_xlabel("Radial Velocity (m/s)")
    axes[0].set_ylabel("Slant Range (m)")
    fig.colorbar(im0, ax=axes[0], fraction=0.046, pad=0.03, label="SNR above Floor (dB)")

    im1 = axes[1].imshow(rd_iso, origin="lower", aspect="auto", extent=extent, cmap="inferno", vmin=0, vmax=32)
    axes[1].set_title("(b) HFSS Via-Wall/EBG Decoupled ISAC Map")
    axes[1].set_xlabel("Radial Velocity (m/s)")
    axes[1].set_ylabel("Slant Range (m)")
    fig.colorbar(im1, ax=axes[1], fraction=0.046, pad=0.03, label="SNR above Floor (dB)")

    # Extract Doppler slices through Vehicle range row and UAV range row at CPI #12
    traj = load_csv(ROOT / "02_sionna_isac" / "export" / "sionna_isac_trajectory_32cpi.csv")[12]
    r_uav_bin = int(round(float(traj["true_uav_range_m"]) / dr_m))
    r_veh_bin = int(round(float(traj["true_veh_range_m"]) / dr_m))

    axes[2].plot(v_axis, rd_iso[r_veh_bin, :], color="#0077b6", lw=2.1,
                 label=f"Ground Vehicle (R={r_veh_bin*dr_m:.1f} m, Rigid Peak)")
    axes[2].plot(v_axis, rd_iso[r_uav_bin, :], color="#d62828", lw=2.1,
                 label=f"Quadcopter UAV (R={r_uav_bin*dr_m:.1f} m, Rotor Sidebands)")
    axes[2].axvspan(-3.5 * dv_mps, 3.5 * dv_mps, color="gray", alpha=0.18, label="Zero-Doppler Clutter Notch")
    axes[2].set_title("(c) Micro-Doppler Rotor Skirt vs Rigid Vehicle")
    axes[2].set_xlabel("Radial Velocity (m/s)")
    axes[2].set_ylabel("Normalized Power (dB)")
    axes[2].set_ylim(-2, 35)
    axes[2].legend(loc="upper right", fontsize=7.8)

    fig.tight_layout()
    fig.savefig(HERE / "fig2_sionna_range_doppler_clutter_si.png", dpi=300)
    plt.close(fig)


def make_fig3() -> None:
    traj = load_csv(ROOT / "02_sionna_isac" / "export" / "sionna_isac_trajectory_32cpi.csv")
    qam  = load_csv(ROOT / "03_simulink_rtl" / "export" / "isac_64qam_constellation.csv")
    sim_s = json.loads((ROOT / "03_simulink_rtl" / "export" / "simulink_isac_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.5))

    dut_png = ROOT / "03_simulink_rtl" / "export" / "simulink_isac_dut.png"
    if dut_png.exists():
        img = plt.imread(str(dut_png))
        axes[0].imshow(img)
        axes[0].axis("off")
    axes[0].set_title("(a) Simulink HDL Coder `ISAC_CFAR_Classifier_DUT`")

    cpis = [int(r["cpi_idx"]) for r in traj]
    u_rat = [float(r["uav_udoppler_ratio"]) for r in traj]
    v_rat = [float(r["veh_udoppler_ratio"]) for r in traj]
    axes[1].plot(cpis, u_rat, "o-", color="#d62828", ms=4, lw=1.9, label="Quadcopter UAV (4 HFSS Rotors)")
    axes[1].plot(cpis, v_rat, "s-", color="#0077b6", ms=4, lw=1.9, label="Ground Vehicle (Rigid Body)")
    axes[1].axhline(1.50, color="#2a9d8f", ls="--", lw=2.0, label="Hardware Outer-Sideband Gate (1.50x Noise & -15 dBc)")
    axes[1].set_title("(b) Divider-Free Fixed-Point Micro-Doppler Ratio")
    axes[1].set_xlabel("Urban Encounter CPI Index (0 .. 31)")
    axes[1].set_ylabel("Sideband-to-Noise Ratio (SB_avg / Noise_avg)")
    axes[1].legend(loc="best", fontsize=7.8)

    rx_i = [float(r["rx_I"]) for r in qam]
    rx_q = [float(r["rx_Q"]) for r in qam]
    id_i = [float(r["ideal_I"]) for r in qam]
    id_q = [float(r["ideal_Q"]) for r in qam]
    axes[2].scatter(rx_i, rx_q, s=7, alpha=0.45, color="#0077b6", label=f"RX 64-QAM (EVM={sim_s['dl_64qam_evm_pct']:.2f}%)")
    axes[2].scatter(id_i[:64], id_q[:64], s=18, marker="+", color="#d62828", label="Ideal 64-QAM Grid")
    axes[2].set_title(f"(c) Simultaneous 100 MHz FR3 Comms (SNR={sim_s['dl_64qam_median_snr_db']:.1f} dB)")
    axes[2].set_xlabel("In-Phase (I)")
    axes[2].set_ylabel("Quadrature (Q)")
    axes[2].set_aspect("equal", "box")
    axes[2].legend(loc="upper right", fontsize=7.8)

    fig.tight_layout()
    fig.savefig(HERE / "fig3_simulink_hdl_cfar_classifier.png", dpi=300)
    plt.close(fig)


def make_fig4() -> None:
    traj = load_csv(ROOT / "02_sionna_isac" / "export" / "sionna_isac_trajectory_32cpi.csv")
    hw   = load_csv(ROOT / "04_fpga_hil" / "export" / "fpga_silicon_32cpi_tracks.csv")
    hil  = json.loads((ROOT / "04_fpga_hil" / "export" / "hardware_hil_summary.json").read_text(encoding="utf-8"))

    t_s = [float(r["time_s"]) for r in traj]
    tr_ur = [float(r["true_uav_range_m"]) for r in traj]
    tr_vr = [float(r["true_veh_range_m"]) for r in traj]
    tr_uv = [float(r["true_uav_vel_mps"]) for r in traj]
    tr_vv = [float(r["true_veh_vel_mps"]) for r in traj]

    hw_ur = [float(r["uav_range_m"]) if int(r["uav_hit_cells"]) > 0 else np.nan for r in hw]
    hw_vr = [float(r["veh_range_m"]) if int(r["veh_hit_cells"]) > 0 else np.nan for r in hw]
    hw_uv = [float(r["uav_vel_mps"]) if int(r["uav_hit_cells"]) > 0 else np.nan for r in hw]
    hw_vv = [float(r["veh_vel_mps"]) if int(r["veh_hit_cells"]) > 0 else np.nan for r in hw]

    fig, axes = plt.subplots(1, 3, figsize=(14.4, 4.4))

    axes[0].plot(t_s, tr_ur, "--", color="#9d0208", lw=1.6, label="Sionna True UAV Range")
    axes[0].scatter(t_s, hw_ur, color="#e63946", s=26, zorder=4, label="Live AUP-ZU3 UAV Track")
    axes[0].plot(t_s, tr_vr, "--", color="#023e8a", lw=1.6, label="Sionna True Vehicle Range")
    axes[0].scatter(t_s, hw_vr, color="#0096c7", marker="s", s=24, zorder=4, label="Live AUP-ZU3 Vehicle Track")
    axes[0].set_title("(a) Live AUP-ZU3 Silicon Range Tracking (COM7)")
    axes[0].set_xlabel("Encounter Time (s)")
    axes[0].set_ylabel("Slant Range (m)")
    axes[0].legend(loc="best", fontsize=7.6)

    axes[1].plot(t_s, tr_uv, "--", color="#9d0208", lw=1.6, label="True UAV Radial Vel")
    axes[1].scatter(t_s, hw_uv, color="#e63946", s=26, zorder=4, label="Live AUP-ZU3 UAV Vel")
    axes[1].plot(t_s, tr_vv, "--", color="#023e8a", lw=1.6, label="True Vehicle Radial Vel")
    axes[1].scatter(t_s, hw_vv, color="#0096c7", marker="s", s=24, zorder=4, label="Live AUP-ZU3 Vehicle Vel")
    axes[1].axhline(0, color="gray", lw=1.0, ls=":")
    axes[1].set_title("(b) Live AUP-ZU3 Silicon Doppler Velocity Tracking")
    axes[1].set_xlabel("Encounter Time (s)")
    axes[1].set_ylabel("Radial Velocity (m/s)")
    axes[1].legend(loc="best", fontsize=7.6)

    axes[2].axis("off")
    card_lines = [
        "LIVE REAL DIGITAL AUP-ZU3 SILICON SCORECARD",
        "----------------------------------------------",
        f"FPGA Device      : XCZU3EG-2SFVC784E (COM7)",
        f"PL Clock / Fmax  : {hil['pl_clock_mhz']:.2f} MHz / {hil['estimated_fmax_mhz']:.1f} MHz",
        f"Post-Route WNS   : +{hil['wns_ns']:.3f} ns (0 Timing Violations)",
        f"CLB LUTs / FFs   : {hil['system_clb_luts']} ({hil['system_clb_luts_pct']}%) / {hil['system_clb_ffs']} ({hil['system_clb_ffs_pct']}%)",
        f"Block RAM / DSPs : {hil['system_bram_tiles']} BRAM / {hil['system_dsp48e2']} DSP48E2",
        f"On-Chip Power    : {hil['total_onchip_power_w']:.3f} W (Dyn {hil['dynamic_power_w']:.3f} W)",
        f"Cells Verified   : {hil['total_cells_verified_on_silicon']:,} (32 x 64x64 CPIs)",
        f"Bit Mismatches   : {hil['bit_mismatches_vs_simulink']} / {hil['total_cells_verified_on_silicon']:,} ({hil['bit_exact_match_pct']:.2f}%)",
        f"64x64 CPI Latency: {hil['measured_pl_cycles_per_cpi_max']} clks = {hil['measured_cpi_compute_latency_us']:.2f} us",
        f"Throughput       : {hil['cpis_per_second_throughput']:,} CPIs/sec",
    ]
    axes[2].text(
        0.03, 0.95, "\n".join(card_lines),
        va="top", ha="left", family="monospace", fontsize=8.8,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#f1faee", edgecolor="#1d3557", lw=1.5),
    )
    axes[2].set_title("(c) Post-Route Silicon Telemetry & Verification")

    fig.tight_layout()
    fig.savefig(HERE / "fig4_aup_zu3_silicon_isac_hil.png", dpi=300)
    plt.close(fig)


def main() -> None:
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    print("[Stage 5] Generated all 4 300-DPI IEEE figures in 05_figures/", flush=True)


if __name__ == "__main__":
    main()
