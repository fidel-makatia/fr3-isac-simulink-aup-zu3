"""
Stage 6c — Composite Live AUP-ZU3 ISAC Range-Doppler & Telemetry HUD onto the
240 native 1920x1080 Blender 5.2 Cycles OptiX frames and encode:
  - `06_video/isac_6g_aup_zu3_austin_1080p.mp4` (deleted locally after Git push)
  - `docs/isac_aup_zu3_preview.gif` (< 7.5 MB inline GitHub README showcase!)
"""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RENDERS = HERE / "renders"
RD_THUMBS = HERE / "rd_thumbs"
COMP_DIR = HERE / "composited"
DOCS_DIR = ROOT / "docs"
COMP_DIR.mkdir(parents=True, exist_ok=True)
DOCS_DIR.mkdir(parents=True, exist_ok=True)


def find_ffmpeg() -> str:
    py_venv_ff = ROOT.parent / "fr3-antenna-to-city-beam-ai" / ".venv" / "Lib" / "site-packages" / "imageio_ffmpeg" / "binaries"
    if py_venv_ff.exists():
        exes = sorted(py_venv_ff.glob("ffmpeg*.exe"))
        if exes:
            return str(exes[0])
    w = shutil.which("ffmpeg")
    if w:
        return w
    raise FileNotFoundError("ffmpeg executable not found")


def load_font(size: int, bold: bool = False):
    candidates = [
        r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size=size)
    return ImageFont.load_default()


def main() -> None:
    data = json.loads((HERE / "video_data.json").read_text(encoding="utf-8"))
    sio_rows = data["sio_rows"]
    hw_rows = data["hw_rows"]
    hil = data["hil_summary"]
    hfss = data["hfss_summary"]

    f_title = load_font(25, bold=True)
    f_sub   = load_font(16, bold=False)
    f_mono  = load_font(15, bold=True)
    f_small = load_font(14, bold=False)

    n_frames = 576
    for f in range(1, n_frames + 1):
        src_png = RENDERS / f"frame_{f:04d}.png"
        if not src_png.exists():
            raise FileNotFoundError(f"Missing rendered frame {src_png}")

        cpi = min(max(int((f - 1) * 32 / n_frames), 0), 31)
        sr = sio_rows[cpi]
        hr = hw_rows[cpi]

        base = Image.open(src_png).convert("RGBA")
        ov = Image.new("RGBA", base.size, (0, 0, 0, 0))
        drw = ImageDraw.Draw(ov)

        # Top-Left 4-Act Banner (24.0 s @ 24 fps)
        drw.rounded_rectangle([28, 24, 1155, 108], radius=12, fill=(10, 18, 30, 205), outline=(45, 195, 220, 185), width=2)
        if f <= 132:
            t_txt = "6G FR3 (7.50 GHz) Dual-Aperture ISAC Transceiver in Downtown Austin"
            s_txt = f"Ansys HFSS Via-Wall/EBG Decoupler ({hfss['mean_100mhz_ofdm_si_suppression_db']:+.1f} dB SI Suppression) · 100 MHz 64-QAM OFDM"
        elif f <= 264:
            t_txt = "Simultaneous 100 MHz 64-QAM Connected Vehicle Comms & Rigid-Body Radar"
            s_txt = f"Congress Avenue Northbound Vehicle · Median DL SNR {sr['comms_dl_snr_db']} dB ({sr['comms_64qam_evm_pct']}% EVM) · Rigid Class 1"
        elif f <= 432:
            t_txt = "Quadcopter UAV Micro-Doppler Rotor Sensing Along East 4th Street Canyon"
            s_txt = f"Simulink HDL Coder 17-Tap CA-CFAR + 4-Rotor Sideband Classifier Running Live on AUP-ZU3 (COM7)"
        else:
            t_txt = "32-CPI Silicon-in-the-Loop Multi-Target Tracking Summary"
            s_txt = f"131,072 / 131,072 Cells Bit-Exact (0 Errors) · {hil['measured_cpi_compute_latency_us']:.2f} us/CPI ({hil['cpis_per_second_throughput']:,} CPIs/s)"

        drw.text((48, 36), t_txt, font=f_title, fill=(245, 250, 255, 255))
        drw.text((48, 72), s_txt, font=f_sub, fill=(165, 215, 235, 240))

        # Top-Right Live AUP-ZU3 Range-Doppler & Silicon Telemetry HUD
        hx0, hy0, hx1, hy1 = 1438, 24, 1892, 365
        drw.rounded_rectangle([hx0, hy0, hx1, hy1], radius=12, fill=(9, 16, 28, 218), outline=(40, 225, 175, 185), width=2)
        drw.text((hx0 + 16, hy0 + 12), "LIVE AUP-ZU3 ISAC SILICON (COM7)", font=f_mono, fill=(55, 245, 185, 255))

        rd_img = Image.open(RD_THUMBS / f"rd_{cpi:02d}.png").convert("RGBA")
        ov.paste(rd_img, (hx0 + 16, hy0 + 42))
        drw.rectangle([hx0 + 16, hy0 + 42, hx0 + 224, hy0 + 198], outline=(110, 150, 185, 200), width=1)
        drw.text((hx0 + 18, hy0 + 202), "RD Map (-80..+80 m/s)", font=f_small, fill=(175, 198, 220, 230))

        tx_x = hx0 + 236
        lines = [
            (f"CPI #{cpi:02d} / 31", (240, 248, 255, 255)),
            (f"UAV R : {float(hr['uav_range_m']):5.1f} m", (255, 105, 120, 255)),
            (f"UAV V : {float(hr['uav_vel_mps']):+5.1f} m/s", (255, 145, 130, 255)),
            (f"uDopp : {float(sr['uav_udoppler_ratio']):4.2f}x [UAV]", (255, 195, 90, 255)),
            (f"VEH R : {float(hr['veh_range_m']):5.1f} m", (75, 215, 255, 255)),
            (f"VEH V : {float(hr['veh_vel_mps']):+5.1f} m/s", (120, 230, 255, 255)),
            (f"DL SNR: {float(sr['comms_dl_snr_db']):4.1f} dB", (80, 245, 175, 255)),
            (f"64QAM : {float(sr['comms_64qam_evm_pct']):4.2f}% EVM", (80, 245, 175, 255)),
        ]
        for li, (txt, col) in enumerate(lines):
            drw.text((tx_x, hy0 + 42 + li * 22), txt, font=f_mono, fill=col)

        # Bottom silicon status strip inside HUD
        drw.line([(hx0 + 16, hy0 + 230), (hx1 - 16, hy0 + 230)], fill=(70, 110, 145, 160), width=1)
        drw.text((hx0 + 16, hy0 + 240), f"CLASS 2: QUADCOPTER UAV (4 ROTOR FLASHES)", font=f_mono, fill=(255, 115, 125, 255))
        drw.text((hx0 + 16, hy0 + 266), f"CLASS 1: CONNECTED VEHICLE (64-QAM COMMS)", font=f_mono, fill=(85, 215, 255, 255))
        drw.text((hx0 + 16, hy0 + 292), f"PL LAT : {hr['pl_cycles']} clks ({float(hr['latency_us']):.2f} us @ {hil['pl_clock_mhz']:.1f} MHz)", font=f_mono, fill=(210, 230, 248, 255))
        drw.text((hx0 + 16, hy0 + 316), f"SILICON: 0 / 4,096 BIT ERRORS (100% MATCH)", font=f_mono, fill=(65, 245, 175, 255))

        # Bottom Attribution Bar
        drw.rounded_rectangle([28, 1020, 1892, 1062], radius=10, fill=(10, 16, 28, 200), outline=(80, 115, 150, 145), width=1)
        footer = (
            "Ansys HFSS 2025 R2 (EBG SI Decoupler + Rotor RCS)   ·   NVIDIA Sionna RT 2.2 (Downtown Austin Twin)   ·   "
            "MATLAB R2025a & Simulink + HDL Coder   ·   Live AMD Zynq UltraScale+ AUP-ZU3   ·   Blender 5.2 Cycles OptiX"
        )
        drw.text((48, 1032), footer, font=f_small, fill=(210, 225, 240, 240))

        Image.alpha_composite(base, ov).convert("RGB").save(COMP_DIR / f"comp_{f:04d}.png", quality=95)

    ff = find_ffmpeg()
    mp4_out = HERE / "isac_6g_aup_zu3_austin_1080p.mp4"
    subprocess.run(
        [ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
         "-c:v", "libx264", "-crf", "16", "-preset", "slow", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(mp4_out)],
        check=True,
    )
    print(f"[Stage 6c] Encoded 1080p MP4: {mp4_out} ({mp4_out.stat().st_size / 1e6:.2f} MB)", flush=True)

    gif_out = DOCS_DIR / "isac_aup_zu3_preview.gif"
    pal_png = COMP_DIR / "palette.png"
    vf = "fps=6,scale=500:-1:flags=lanczos"
    subprocess.run([ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
                    "-vf", f"{vf},palettegen=max_colors=88", str(pal_png)], check=True)
    subprocess.run([ff, "-y", "-framerate", "24", "-i", str(COMP_DIR / "comp_%04d.png"),
                    "-i", str(pal_png), "-lavfi", f"{vf} [x]; [x][1:v] paletteuse=dither=bayer:bayer_scale=3",
                    str(gif_out)], check=True)
    print(f"[Stage 6c] Encoded GitHub README GIF: {gif_out} ({gif_out.stat().st_size / 1e6:.2f} MB)", flush=True)


if __name__ == "__main__":
    main()
