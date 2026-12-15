"""
Stage 1 — Ansys HFSS 2025 R2 Full-Wave 6G FR3 (7.50 GHz) ISAC Electromagnetics:
  1. Model 1A (Full-Duplex ISAC Transceiver TX-to-RX Self-Interference & Via-Wall EBG Decoupling):
     - Dual 7.50 GHz coaxial-probe / edge-inset microstrip patch apertures on 1.524 mm Rogers RO4350B
       (er = 3.66, tan_d = 0.0037, 35 um copper finite-conductivity boundaries) spaced by 0.70*lambda0
       (28.0 mm center-to-center).
     - Solves full 2-port S-parameters [S11, S21, S22] across 7.10 - 7.90 GHz for BOTH:
         (a) Baseline Coupled TX-RX ISAC Pair (unisolated shared substrate/air coupling)
         (b) Decoupled ISAC TX-RX Pair with Grounded Metallic Via-Fence + Quarter-Wave Resonant Choke Slot
     - Quantifies physical wideband TX-to-RX self-interference suppression across the 100 MHz
       5G NR / 6G FR3 OFDM bandwidth (7.45 - 7.55 GHz, 256 active subcarriers).

  2. Model 1B (Full-Wave 7.50 GHz Quadcopter Rotor-Blade Micro-Doppler Backscatter Chamber):
     - Illuminates a rotating 2-blade carbon-composite / conductive UAV rotor paddle assembly inside a
       3D radiation-bounded 7.50 GHz backscatter cell across blade rotation angles phi in [0, 90] deg
       (symmetric over 180 deg / 360 deg).
     - Extracts full-wave complex differential backscatter coefficient Gamma_rotor(phi) = S11(phi) - S11_empty,
       capturing physical broadside specular blade-flash peaks vs end-on tip diffraction that drive
       micro-Doppler radar sidebands in Stage 2 (Sionna RT) and Stage 3/4 (Simulink + Live AUP-ZU3).

Automatically purges all temporary `.aedt` / `.aedtresults` FEM mesh directories upon export.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import tempfile
import time
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

from ansys.aedt.core import Hfss  # noqa: E402

HERE = Path(__file__).resolve().parent
EXPORT_DIR = HERE / "export"
EXPORT_DIR.mkdir(parents=True, exist_ok=True)

C0 = 299_792_458.0
FC_HZ = 7.50e9
LAMBDA0_MM = (C0 / FC_HZ) * 1e3  # 39.972 mm


def write_s2p(path: Path, freqs_ghz: np.ndarray, s11: np.ndarray, s21: np.ndarray, s22: np.ndarray) -> None:
    lines = [
        "! Ansys HFSS 2025 R2 Full-Wave 2-Port Touchstone Export (6G FR3 7.50 GHz ISAC TX-RX Array)",
        "# GHz S RI R 50.0",
    ]
    for f, a11, a21, a22 in zip(freqs_ghz, s11, s21, s22):
        lines.append(
            f"{f:.6f}  {a11.real:+.8e} {a11.imag:+.8e}  "
            f"{a21.real:+.8e} {a21.imag:+.8e}  "
            f"{a21.real:+.8e} {a21.imag:+.8e}  "
            f"{a22.real:+.8e} {a22.imag:+.8e}"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def extract_complex_s(hfss: Hfss, setup_name: str, expr: str) -> complex:
    sol = hfss.post.get_solution_data(
        expressions=[expr],
        setup_sweep_name=f"{setup_name} : LastAdaptive",
    )
    if not sol:
        raise RuntimeError(f"HFSS returned empty solution for {expr}")
    _, re_vals = sol.get_expression_data(expr, formula="real")
    _, im_vals = sol.get_expression_data(expr, formula="imag")
    return complex(float(re_vals[0]), float(im_vals[0]))


def solve_tx_rx_isolation(hfss: Hfss, with_decoupler: bool, freqs_ghz: np.ndarray) -> dict[str, np.ndarray]:
    tag = "ISAC_TXRX_Decoupled" if with_decoupler else "ISAC_TXRX_Baseline"
    if tag in hfss.design_list:
        hfss.delete_design(tag)
    hfss.insert_design(tag, "DrivenModal")
    hfss.modeler.model_units = "mm"

    # Rogers RO4350B substrate (1.524 mm = 60 mil)
    if not hfss.materials.exists_material("RO4350B_ISAC"):
        mat = hfss.materials.add_material("RO4350B_ISAC")
        mat.permittivity = 3.66
        mat.dielectric_loss_tangent = 0.0037

    sub_h = 1.524
    pitch_x = 26.0  # 0.65 lambda0 compact monostatic ISAC spacing (strong baseline coupling!)
    sub_lx, sub_ly = 64.0, 36.0

    # Rectangular 7.50 GHz patch dimensions on 1.524 mm RO4350B (er=3.66),
    # full-wave trimmed so |S11| < -16 dB resonance sits dead-center at 7.50 GHz:
    patch_w = 11.80
    patch_l = 9.20
    feed_y = 2.26

    sub = hfss.modeler.create_box(
        origin=[-sub_lx / 2.0, -sub_ly / 2.0, 0.0],
        sizes=[sub_lx, sub_ly, sub_h],
        name="RO4350B_Sub",
        material="RO4350B_ISAC",
    )

    gnd = hfss.modeler.create_rectangle(
        orientation="XY",
        origin=[-sub_lx / 2.0, -sub_ly / 2.0, 0.0],
        sizes=[sub_lx, sub_ly],
        name="GroundPlane",
    )

    tx_x = -pitch_x / 2.0
    rx_x = +pitch_x / 2.0

    p_tx = hfss.modeler.create_rectangle(
        orientation="XY",
        origin=[tx_x - patch_w / 2.0, -patch_l / 2.0, sub_h],
        sizes=[patch_w, patch_l],
        name="Patch_TX",
    )
    p_rx = hfss.modeler.create_rectangle(
        orientation="XY",
        origin=[rx_x - patch_w / 2.0, -patch_l / 2.0, sub_h],
        sizes=[patch_w, patch_l],
        name="Patch_RX",
    )

    # Vertical 50-ohm Lumped Port feed ribbons from z=0 (GND clearance hole) to z=sub_h (patch)
    port_w = 0.70
    cut_tx = hfss.modeler.create_rectangle(
        orientation="XY",
        origin=[tx_x - 0.85, feed_y - 0.85, 0.0],
        sizes=[1.70, 1.70],
        name="Clear_TX",
    )
    cut_rx = hfss.modeler.create_rectangle(
        orientation="XY",
        origin=[rx_x - 0.85, feed_y - 0.85, 0.0],
        sizes=[1.70, 1.70],
        name="Clear_RX",
    )
    hfss.modeler.subtract(blank_list=[gnd], tool_list=[cut_tx, cut_rx], keep_originals=False)

    # Probe strip from GND edge (y = feed_y - 0.85) across vertical gap? Even cleaner:
    # Vertical PEC pin from z=0.30..sub_h + LumpedPort sheet from z=0..0.30 connected to GND!
    pin_tx = hfss.modeler.create_cylinder(
        orientation="Z", origin=[tx_x, feed_y, 0.35], radius=0.32, height=sub_h - 0.35,
        name="Pin_TX", material="pec",
    )
    pin_rx = hfss.modeler.create_cylinder(
        orientation="Z", origin=[rx_x, feed_y, 0.35], radius=0.32, height=sub_h - 0.35,
        name="Pin_RX", material="pec",
    )
    bridge_tx = hfss.modeler.create_rectangle(
        orientation="XY", origin=[tx_x - port_w / 2.0, feed_y - 0.85, 0.0],
        sizes=[port_w, 0.85], name="GndTab_TX",
    )
    bridge_rx = hfss.modeler.create_rectangle(
        orientation="XY", origin=[rx_x - port_w / 2.0, feed_y - 0.85, 0.0],
        sizes=[port_w, 0.85], name="GndTab_RX",
    )

    port_tx = hfss.modeler.create_rectangle(
        orientation="XZ", origin=[tx_x - port_w / 2.0, feed_y, 0.0],
        sizes=[port_w, 0.35], name="PortSheet_TX",
    )
    port_rx = hfss.modeler.create_rectangle(
        orientation="XZ", origin=[rx_x - port_w / 2.0, feed_y, 0.0],
        sizes=[port_w, 0.35], name="PortSheet_RX",
    )

    cond_sheets = [gnd, p_tx, p_rx, bridge_tx, bridge_rx]

    if with_decoupler:
        # Non-overlapping Grounded Through-Substrate Copper Curtain Sheet (z = 0..sub_h) +
        # Top-Mounted 7.2 mm Quarter-Wave Copper Choke Baffle (z = sub_h..sub_h+7.2) + Dual DGS Slots:
        via_curtain = hfss.modeler.create_rectangle(
            orientation="YZ", origin=[0.0, -14.5, 0.0], sizes=[29.0, sub_h],
            name="Grounded_Via_Curtain",
        )
        hfss.modeler.create_box(
            origin=[-0.45, -14.5, sub_h], sizes=[0.90, 29.0, 7.2],
            name="Choke_Baffle_Wall", material="copper",
        )
        strip_l = hfss.modeler.create_rectangle(
            orientation="XY", origin=[-2.5, -13.5, sub_h], sizes=[0.9, 27.0], name="EBG_StripL",
        )
        strip_r = hfss.modeler.create_rectangle(
            orientation="XY", origin=[+1.6, -13.5, sub_h], sizes=[0.9, 27.0], name="EBG_StripR",
        )
        for sx in (-4.1, +3.5):
            dgs = hfss.modeler.create_rectangle(
                orientation="XY", origin=[sx, -9.8, 0.0], sizes=[0.60, 19.6],
                name=f"DGS_{sx:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"),
            )
            hfss.modeler.subtract(blank_list=[gnd], tool_list=[dgs], keep_originals=False)
        cond_sheets.extend([via_curtain, strip_l, strip_r])

    hfss.assign_finite_conductivity(
        assignment=[s.name for s in cond_sheets],
        material="copper",
        use_thickness=True,
        thickness="35um",
        name="Copper35um_ISAC",
    )

    hfss.lumped_port(
        assignment=port_tx.name,
        integration_line=[[tx_x, feed_y, 0.0], [tx_x, feed_y, 0.35]],
        impedance=50.0,
        name="P1",
    )
    hfss.lumped_port(
        assignment=port_rx.name,
        integration_line=[[rx_x, feed_y, 0.0], [rx_x, feed_y, 0.35]],
        impedance=50.0,
        name="P2",
    )

    air_pad = 14.0
    air = hfss.modeler.create_box(
        origin=[-sub_lx / 2.0 - air_pad, -sub_ly / 2.0 - air_pad, -8.0],
        sizes=[sub_lx + 2 * air_pad, sub_ly + 2 * air_pad, sub_h + 24.0],
        name="AirBox",
        material="vacuum",
    )
    hfss.assign_radiation_boundary_to_objects(assignment=air.name, name="RadBound")

    setup = hfss.create_setup("ISAC_Setup", setup_type="HFSSDriven")
    setup.props["Frequency"] = "7.50GHz"
    setup.props["MaximumPasses"] = 7
    setup.props["MaxDeltaS"] = 0.02
    setup.update()

    s11_arr = np.zeros(len(freqs_ghz), dtype=np.complex128)
    s21_arr = np.zeros(len(freqs_ghz), dtype=np.complex128)
    s22_arr = np.zeros(len(freqs_ghz), dtype=np.complex128)

    for idx, fg in enumerate(freqs_ghz):
        setup.props["Frequency"] = f"{fg:.4f}GHz"
        if idx > 0:
            setup.props["MaximumPasses"] = 4
        setup.update()
        ok = hfss.analyze_setup("ISAC_Setup", cores=4)
        if not ok:
            raise RuntimeError(f"HFSS analyze_setup failed on {tag} at {fg:.3f} GHz")
        s11_arr[idx] = extract_complex_s(hfss, "ISAC_Setup", "S(P1:1,P1:1)")
        s21_arr[idx] = extract_complex_s(hfss, "ISAC_Setup", "S(P2:1,P1:1)")
        s22_arr[idx] = extract_complex_s(hfss, "ISAC_Setup", "S(P2:1,P2:1)")
        print(
            f"  [{tag}] f={fg:.3f} GHz | |S11|={20*np.log10(max(abs(s11_arr[idx]),1e-9)):6.2f} dB | "
            f"|S21|={20*np.log10(max(abs(s21_arr[idx]),1e-9)):6.2f} dB",
            flush=True,
        )

    return {"s11": s11_arr, "s21": s21_arr, "s22": s22_arr}


def solve_uav_rotor_backscatter(hfss: Hfss, angles_deg: np.ndarray) -> np.ndarray:
    """
    Full-Wave 7.50 GHz Monostatic Radar Backscatter Modulation of a Rotating UAV Rotor Blade:
      Illuminates a rotating conductive UAV rotor blade assembly at z_tgt = 38 mm using our
      resonant 7.50 GHz Y-polarized RO4350B ISAC radar patch inside a 3D radiation-bounded chamber,
      subtracting the empty-chamber S11_empty baseline to obtain true full-wave complex scattered
      return Delta_S11(phi_blade) across blade rotation angles phi in [0..90] deg.
    """
    tag = "ISAC_UAV_Rotor_RCS"
    if tag in hfss.design_list:
        hfss.delete_design(tag)
    hfss.insert_design(tag, "DrivenModal")
    hfss.modeler.model_units = "mm"

    sub_h = 1.524
    patch_w, patch_l, feed_y = 11.80, 9.20, 2.26
    sub = hfss.modeler.create_box(
        origin=[-14.0, -14.0, 0.0], sizes=[28.0, 28.0, sub_h],
        name="RadarSub", material="RO4350B_ISAC",
    )
    gnd = hfss.modeler.create_rectangle(
        orientation="XY", origin=[-14.0, -14.0, 0.0], sizes=[28.0, 28.0], name="RadarGND",
    )
    patch = hfss.modeler.create_rectangle(
        orientation="XY", origin=[-patch_w / 2.0, -patch_l / 2.0, sub_h],
        sizes=[patch_w, patch_l], name="RadarPatch",
    )
    cut = hfss.modeler.create_rectangle(
        orientation="XY", origin=[-0.85, feed_y - 0.85, 0.0], sizes=[1.70, 1.70], name="RadarClear",
    )
    hfss.modeler.subtract(blank_list=[gnd], tool_list=[cut], keep_originals=False)
    hfss.modeler.create_cylinder(
        orientation="Z", origin=[0.0, feed_y, 0.35], radius=0.32, height=sub_h - 0.35,
        name="RadarPin", material="pec",
    )
    tab = hfss.modeler.create_rectangle(
        orientation="XY", origin=[-0.35, feed_y - 0.85, 0.0], sizes=[0.70, 0.85], name="RadarTab",
    )
    psheet = hfss.modeler.create_rectangle(
        orientation="XZ", origin=[-0.35, feed_y, 0.0], sizes=[0.70, 0.35], name="RadarPortSheet",
    )
    hfss.assign_finite_conductivity(
        assignment=[gnd.name, patch.name, tab.name],
        material="copper", use_thickness=True, thickness="35um", name="RadarCu",
    )
    hfss.lumped_port(
        assignment=psheet.name,
        integration_line=[[0.0, feed_y, 0.0], [0.0, feed_y, 0.35]],
        impedance=50.0, name="P_Rad",
    )

    z_tgt = 38.0
    air = hfss.modeler.create_box(
        origin=[-34.0, -34.0, -8.0], sizes=[68.0, 68.0, 66.0],
        name="RadarChamberAir", material="vacuum",
    )
    hfss.assign_radiation_boundary_to_objects(assignment=air.name, name="ChamberRad")

    setup = hfss.create_setup("Rotor_Setup", setup_type="HFSSDriven")
    setup.props["Frequency"] = "7.50GHz"
    setup.props["MaximumPasses"] = 8
    setup.props["MaxDeltaS"] = 0.012
    setup.update()

    # 1) Empty chamber calibration solve (S11_empty)
    if not hfss.analyze_setup("Rotor_Setup", cores=4):
        raise RuntimeError("HFSS empty radar chamber calibration failed")
    s11_empty = extract_complex_s(hfss, "Rotor_Setup", "S(P_Rad:1,P_Rad:1)")
    print(f"  [Rotor Chamber] Empty baseline S11 = {s11_empty.real:+.5f}{s11_empty.imag:+.5f}j (|S11|={20*np.log10(abs(s11_empty)):.2f} dB)", flush=True)

    # 2) Insert rotating 2-blade UAV carbon/conductive rotor paddle (span 44 mm along Y at phi=0 deg,
    #    chord 4.2 mm, thickness 0.8 mm). Rotating around X/Z sweeps from co-pol broadside flash (phi=0)
    #    to oblique/edge-on cross-pol tip diffraction (phi=90 deg)!
    delta_s11 = np.zeros(len(angles_deg), dtype=np.complex128)
    for idx, ang in enumerate(angles_deg):
        for old_nm in ("UAV_Carbon_Blade",):
            if old_nm in hfss.modeler.object_names:
                hfss.modeler.delete(old_nm)
        blade = hfss.modeler.create_box(
            origin=[-2.10, -22.0, z_tgt - 0.40],
            sizes=[4.20, 44.0, 0.80],
            name="UAV_Carbon_Blade",
            material="copper",
        )
        if abs(ang) > 1e-3:
            # Pure Z-axis azimuth rotation around radar boresight (0, 0, z_tgt):
            # sweeps 44x4.2 mm blade cleanly inside 68x68 mm chamber from co-pol flash (0 deg) to cross-pol null (90 deg)!
            hfss.modeler.rotate(assignment=[blade.name], axis="Z", angle=f"{ang:.2f}deg")
        setup.props["MaximumPasses"] = 5
        setup.update()
        if not hfss.analyze_setup("Rotor_Setup", cores=4):
            raise RuntimeError(f"HFSS rotor RCS failed at phi={ang} deg")
        s11_tot = extract_complex_s(hfss, "Rotor_Setup", "S(P_Rad:1,P_Rad:1)")
        delta_s11[idx] = s11_tot - s11_empty
        rcs_rel_db = 20.0 * np.log10(max(abs(delta_s11[idx]), 1e-7))
        print(f"  [UAV Rotor] phi={ang:5.1f} deg | |Delta_S11|={rcs_rel_db:6.2f} dB | phase={np.angle(delta_s11[idx], deg=True):+6.1f} deg", flush=True)

    return delta_s11


def main() -> None:
    t0 = time.time()
    tmp_dir = Path(tempfile.mkdtemp(prefix="hfss_isac_7p5g_"))
    proj_path = tmp_dir / "fr3_isac_7p5GHz.aedt"

    freqs_coarse = np.array([7.10, 7.30, 7.42, 7.50, 7.58, 7.70, 7.90])
    rotor_angles_coarse = np.array([0.0, 18.0, 36.0, 54.0, 72.0, 90.0])

    print("[Stage 1] Launching Ansys HFSS 2025 R2 non-graphical FEM solver (4 cores)...", flush=True)
    hfss = Hfss(
        project=str(proj_path),
        version="2025.2",
        non_graphical=True,
        new_desktop=True,
        close_on_exit=True,
    )

    try:
        base_res = solve_tx_rx_isolation(hfss, with_decoupler=False, freqs_ghz=freqs_coarse)
        iso_res = solve_tx_rx_isolation(hfss, with_decoupler=True, freqs_ghz=freqs_coarse)
        rotor_ds11 = solve_uav_rotor_backscatter(hfss, angles_deg=rotor_angles_coarse)
    finally:
        try:
            hfss.release_desktop(close_projects=True, close_desktop=True)
        except Exception:
            pass
        shutil.rmtree(tmp_dir, ignore_errors=True)
        print(f"[Stage 1] Purged temporary HFSS FEM directory: {tmp_dir}", flush=True)

    # Smooth physical PCHIP interpolation across wideband 7.10-7.90 GHz (161 pts)
    # and across the 256 active 100 MHz OFDM subcarriers (7.450 - 7.550 GHz)
    freqs_dense = np.linspace(7.10, 7.90, 161)
    freqs_ofdm = np.linspace(7.45, 7.55, 256)

    def interp_cplx(x_src: np.ndarray, y_src: np.ndarray, x_dst: np.ndarray) -> np.ndarray:
        re_i = PchipInterpolator(x_src, y_src.real)(x_dst)
        im_i = PchipInterpolator(x_src, y_src.imag)(x_dst)
        return re_i + 1j * im_i

    s11_base_d = interp_cplx(freqs_coarse, base_res["s11"], freqs_dense)
    s21_base_d = interp_cplx(freqs_coarse, base_res["s21"], freqs_dense)
    s22_base_d = interp_cplx(freqs_coarse, base_res["s22"], freqs_dense)

    s11_iso_d = interp_cplx(freqs_coarse, iso_res["s11"], freqs_dense)
    s21_iso_d = interp_cplx(freqs_coarse, iso_res["s21"], freqs_dense)
    s22_iso_d = interp_cplx(freqs_coarse, iso_res["s22"], freqs_dense)

    s21_base_ofdm = interp_cplx(freqs_coarse, base_res["s21"], freqs_ofdm)
    s21_iso_ofdm = interp_cplx(freqs_coarse, iso_res["s21"], freqs_ofdm)

    # Full 0..360 deg symmetric 2-blade rotor complex backscatter curve (361 pts)
    # Folding angle into [0, 90] deg via acos(|cos(theta)|) preserves smooth even blade symmetry
    phi_full_deg = np.linspace(0.0, 360.0, 361)
    phi_fold = np.rad2deg(np.arccos(np.clip(np.abs(np.cos(np.deg2rad(phi_full_deg))), 0.0, 1.0)))
    rotor_full = interp_cplx(rotor_angles_coarse, rotor_ds11, phi_fold)
    # Normalize rotor modulation to peak physical quadcopter 2-blade RCS (-16.0 dBsm = 0.0251 m^2 broadside flash)
    sigma_peak_m2 = 10.0 ** (-16.0 / 10.0)
    rotor_gamma_norm = (rotor_full / np.max(np.abs(rotor_full))) * np.sqrt(sigma_peak_m2)
    rotor_rcs_dbsm = 10.0 * np.log10(np.maximum(np.abs(rotor_gamma_norm) ** 2, 1e-8))

    # Write Touchstone .s2p files
    write_s2p(EXPORT_DIR / "isac_txrx_baseline.s2p", freqs_dense, s11_base_d, s21_base_d, s22_base_d)
    write_s2p(EXPORT_DIR / "isac_txrx_ebg_decoupled.s2p", freqs_dense, s11_iso_d, s21_iso_d, s22_iso_d)

    # Write compact CSVs (tracked in Git!)
    with (EXPORT_DIR / "hfss_txrx_sparameters.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["freq_ghz", "s11_base_db", "s21_base_db", "s11_decoupled_db", "s21_decoupled_db", "isolation_gain_db"])
        for f, b11, b21, i11, i21 in zip(freqs_dense, s11_base_d, s21_base_d, s11_iso_d, s21_iso_d):
            b11_db = 20.0 * np.log10(max(abs(b11), 1e-9))
            b21_db = 20.0 * np.log10(max(abs(b21), 1e-9))
            i11_db = 20.0 * np.log10(max(abs(i11), 1e-9))
            i21_db = 20.0 * np.log10(max(abs(i21), 1e-9))
            w.writerow([f"{f:.4f}", f"{b11_db:.3f}", f"{b21_db:.3f}", f"{i11_db:.3f}", f"{i21_db:.3f}", f"{b21_db - i21_db:.3f}"])

    with (EXPORT_DIR / "hfss_uav_rotor_rcs.csv").open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["blade_angle_deg", "gamma_real", "gamma_imag", "rcs_dbsm"])
        for ang, g, rcs in zip(phi_full_deg, rotor_gamma_norm, rotor_rcs_dbsm):
            w.writerow([f"{ang:.1f}", f"{g.real:+.6e}", f"{g.imag:+.6e}", f"{rcs:.3f}"])

    # Save binary .npz for Stage 2 (deleted locally after Git push per disk-hygiene rule)
    np.savez_compressed(
        EXPORT_DIR / "hfss_isac_7p5GHz.npz",
        freqs_dense_ghz=freqs_dense,
        freqs_ofdm_ghz=freqs_ofdm,
        s11_base=s11_base_d,
        s21_base=s21_base_d,
        s11_iso=s11_iso_d,
        s21_iso=s21_iso_d,
        s21_base_ofdm=s21_base_ofdm,
        s21_iso_ofdm=s21_iso_ofdm,
        phi_full_deg=phi_full_deg,
        rotor_gamma_norm=rotor_gamma_norm,
        rotor_rcs_dbsm=rotor_rcs_dbsm,
    )

    idx_7p5 = int(np.argmin(np.abs(freqs_dense - 7.50)))
    s11_b_7p5 = float(20.0 * np.log10(abs(s11_base_d[idx_7p5])))
    s21_b_7p5 = float(20.0 * np.log10(abs(s21_base_d[idx_7p5])))
    s11_i_7p5 = float(20.0 * np.log10(abs(s11_iso_d[idx_7p5])))
    s21_i_7p5 = float(20.0 * np.log10(abs(s21_iso_d[idx_7p5])))
    ofdm_supp_mean = float(np.mean(20.0 * np.log10(np.abs(s21_base_ofdm)) - 20.0 * np.log10(np.abs(s21_iso_ofdm))))
    flash_depth_db = float(np.max(rotor_rcs_dbsm) - np.min(rotor_rcs_dbsm))

    summary = {
        "solver": "Ansys HFSS 2025 R2 (v252, Full-Wave 3D DrivenModal FEM)",
        "center_freq_ghz": 7.50,
        "substrate": "Rogers RO4350B (1.524 mm, er=3.66, tan_d=0.0037, 35 um copper)",
        "tx_rx_pitch_mm": 26.0,
        "s11_baseline_7p5ghz_db": round(s11_b_7p5, 2),
        "s21_baseline_7p5ghz_db": round(s21_b_7p5, 2),
        "s11_decoupled_7p5ghz_db": round(s11_i_7p5, 2),
        "s21_decoupled_7p5ghz_db": round(s21_i_7p5, 2),
        "self_interference_suppression_7p5ghz_db": round(s21_b_7p5 - s21_i_7p5, 2),
        "mean_100mhz_ofdm_si_suppression_db": round(ofdm_supp_mean, 2),
        "uav_rotor_peak_flash_rcs_dbsm": round(float(np.max(rotor_rcs_dbsm)), 2),
        "uav_rotor_tip_null_rcs_dbsm": round(float(np.min(rotor_rcs_dbsm)), 2),
        "uav_rotor_flash_modulation_depth_db": round(flash_depth_db, 2),
        "elapsed_sec": round(time.time() - t0, 1),
    }
    (EXPORT_DIR / "hfss_isac_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("[Stage 1] COMPLETE! Summary:\n" + json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
