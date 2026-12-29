#!/usr/bin/env python3
"""Generate official Bab 3 diagrams (Gambar 3.1 Wiring & Gambar 3.3 Flowchart PID)."""

from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, FancyArrowPatch, FancyBboxPatch, Polygon


OUT_DIR = Path(__file__).resolve().parent / "plots"


def _add_box(
    ax: plt.Axes,
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    body: str = "",
    facecolor: str = "#F8FAFC",
    edgecolor: str = "#1E293B",
    title_color: str = "#0F172A",
    body_color: str = "#334155",
    lw: float = 1.6,
    radius: float = 0.015,
    title_fs: float = 9.5,
    body_fs: float = 7.6,
    linestyle: str = "-",
    zorder: int = 3,
    title_offset: float = 0.0,
) -> FancyBboxPatch:
    patch = FancyBboxPatch(
        (x, y),
        w,
        h,
        boxstyle=f"round,pad=0.0,rounding_size={radius}",
        facecolor=facecolor,
        edgecolor=edgecolor,
        linewidth=lw,
        linestyle=linestyle,
        zorder=zorder,
    )
    ax.add_patch(patch)
    cx = x + w / 2.0
    if body:
        ty = y + h - h * 0.24 + title_offset
        by = y + h * 0.36
        ax.text(
            cx, ty, title,
            ha="center", va="center",
            fontsize=title_fs, fontweight="bold", color=title_color,
            zorder=zorder + 1,
        )
        ax.text(
            cx, by, body,
            ha="center", va="center",
            fontsize=body_fs, color=body_color, linespacing=1.35,
            zorder=zorder + 1,
        )
    else:
        ax.text(
            cx, y + h / 2.0, title,
            ha="center", va="center",
            fontsize=title_fs, fontweight="bold", color=title_color,
            zorder=zorder + 1,
        )
    return patch


def _add_diamond(
    ax: plt.Axes,
    cx: float,
    cy: float,
    w: float,
    h: float,
    text: str,
    facecolor: str = "#FEF3C7",
    edgecolor: str = "#B45309",
    text_color: str = "#78350F",
    fs: float = 7.9,
    lw: float = 1.6,
    zorder: int = 3,
) -> Polygon:
    pts = [
        (cx, cy + h / 2.0),
        (cx + w / 2.0, cy),
        (cx, cy - h / 2.0),
        (cx - w / 2.0, cy),
    ]
    poly = Polygon(
        pts,
        closed=True,
        facecolor=facecolor,
        edgecolor=edgecolor,
        linewidth=lw,
        zorder=zorder,
    )
    ax.add_patch(poly)
    ax.text(
        cx, cy, text,
        ha="center", va="center",
        fontsize=fs, fontweight="bold", color=text_color,
        linespacing=1.25, zorder=zorder + 1,
    )
    return poly


def _add_ellipse(
    ax: plt.Axes,
    cx: float,
    cy: float,
    w: float,
    h: float,
    text: str,
    facecolor: str = "#DCFCE7",
    edgecolor: str = "#15803D",
    text_color: str = "#14532D",
    fs: float = 8.6,
    lw: float = 1.7,
    zorder: int = 3,
) -> Ellipse:
    el = Ellipse(
        (cx, cy), w, h,
        facecolor=facecolor, edgecolor=edgecolor,
        linewidth=lw, zorder=zorder,
    )
    ax.add_patch(el)
    ax.text(
        cx, cy, text,
        ha="center", va="center",
        fontsize=fs, fontweight="bold", color=text_color,
        zorder=zorder + 1,
    )
    return el


def _draw_wire(
    ax: plt.Axes,
    points: list[tuple[float, float]],
    color: str,
    lw: float = 1.9,
    ls: str = "-",
    arrow: str = "->",
    zorder: int = 2,
    mutation_scale: float = 12,
) -> None:
    if len(points) < 2:
        return
    if len(points) > 2:
        xs, ys = zip(*points[:-1])
        ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, solid_capstyle="round", solid_joinstyle="round", zorder=zorder)
    p0, p1 = points[-2], points[-1]
    if arrow == "none":
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=color, linewidth=lw, linestyle=ls, solid_capstyle="round", zorder=zorder)
    else:
        arr = FancyArrowPatch(
            p0, p1,
            arrowstyle=arrow,
            color=color,
            linewidth=lw,
            linestyle=ls,
            mutation_scale=mutation_scale,
            shrinkA=0,
            shrinkB=0,
            zorder=zorder,
        )
        ax.add_patch(arr)


def _wire_label(
    ax: plt.Axes,
    x: float,
    y: float,
    text: str,
    color: str = "#0F172A",
    fs: float = 6.9,
    ha: str = "center",
    va: str = "center",
    weight: str = "bold",
    bg: str = "#FFFFFF",
    zorder: int = 5,
) -> None:
    ax.text(
        x, y, text,
        ha=ha, va=va, fontsize=fs, fontweight=weight, color=color,
        bbox={"boxstyle": "round,pad=0.14", "facecolor": bg, "edgecolor": "none", "alpha": 0.92},
        zorder=zorder,
    )


def generate_wiring_diagram(out_path: Path) -> None:
    """Gambar 3.1: Skema Rangkaian dan Wiring Sistem Kendali Kecepatan PID Motor DC TT (4WD)."""
    fig, ax = plt.subplots(figsize=(13.2, 7.6), dpi=300)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.0)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    # Colors
    C_PWR = "#DC2626"   # Merah: Daya / VCC
    C_GND = "#334155"   # Abu gelap: GND
    C_SIG = "#2563EB"   # Biru: Sinyal Sensor / Interupsi
    C_MOT = "#0D9488"   # Teal/Hijau: Kendali Motor / PWM
    C_COM = "#7C3AED"   # Ungu: Komunikasi Serial / Bluetooth

    # Title
    ax.text(
        0.50, 0.955,
        "Skema Rangkaian dan Wiring Sistem Kendali Kecepatan PID Motor DC TT (4WD)",
        ha="center", va="center", fontsize=13.2, fontweight="bold", color="#0F172A",
    )
    ax.text(
        0.50, 0.922,
        "Pemetaan pin sesuai firmware pid_motor_tt.ino & konfigurasi perangkat keras v0.2 autocar.cpp",
        ha="center", va="center", fontsize=8.8, color="#475569",
    )

    # Stacked controller group container
    stack_bg = FancyBboxPatch(
        (0.325, 0.235), 0.350, 0.560,
        boxstyle="round,pad=0.0,rounding_size=0.020",
        facecolor="#F1F5F9", edgecolor="#64748B", linewidth=1.4, linestyle="--", zorder=1,
    )
    ax.add_patch(stack_bg)
    ax.text(
        0.50, 0.774,
        "Unit Kendali Utama (Stacked)",
        ha="center", va="center", fontsize=8.4, fontweight="bold", color="#334155", zorder=2,
    )

    # L293D Motor Driver Shield (top of stack)
    _add_box(
        ax, 0.355, 0.525, 0.290, 0.220,
        title="L293D Motor Driver Shield v1",
        body=(
            "Dual IC L293D + 74HC595 Shift Register\n"
            "Pustaka: AFMotor.h (4 kanal H-Bridge)\n"
            "Jumper daya (PWR): DILEPAS (rel daya terpisah)\n"
            "Arus kontinu: 0.6 A/kanal (puncak 1.2 A)\n"
            "Rugi tegangan Darlington ≈ 1.4 V\n"
            "Tegangan efektif motor: Va ∈ [0, 6.0] V"
        ),
        facecolor="#CCFBF1", edgecolor="#0F766E", title_color="#115E59",
        body_color="#134E4A", title_fs=9.6, body_fs=7.3, title_offset=-0.015,
    )

    # Stack connector indicator between shield & Uno
    ax.annotate(
        "", xy=(0.50, 0.523), xytext=(0.50, 0.467),
        arrowprops={"arrowstyle": "<->", "color": "#475569", "lw": 1.6, "ls": "-"},
        zorder=4,
    )
    _wire_label(ax, 0.50, 0.495, "Header Shield (Stacked: PWM, 5V Logika, Common GND)", color="#334155", fs=6.4, bg="#F1F5F9")

    # Arduino Uno R3 (bottom of stack)
    _add_box(
        ax, 0.355, 0.250, 0.290, 0.215,
        title="Arduino Uno R3 (ATmega328P)",
        body=(
            "Clock: 16 MHz  |  Logika: 5 V  |  PWM: 8-bit (0–255)\n"
            "Periode sampling PID diskrit: Ta = 20 ms (50 Hz)\n"
            "D2 (INT0) : Interupsi Encoder (RISING)\n"
            "A1 (RX) / A0 (TX) : SoftwareSerial BT (9600 baud)\n"
            "USB Serial : 115200 baud (telemetri CSV 50 Hz)"
        ),
        facecolor="#DBEAFE", edgecolor="#1D4ED8", title_color="#1E3A8A",
        body_color="#1E3A8A", title_fs=9.6, body_fs=7.2, title_offset=-0.012,
    )

    # Battery 2S #1 — Daya Motor (top-left)
    _add_box(
        ax, 0.040, 0.610, 0.210, 0.140,
        title="Baterai 2S #1 (Daya Motor)",
        body=(
            "2× Li-Ion 18650 seri\n"
            "Tegangan: 7.4 V nom. (8.4 V penuh)\n"
            "Catu daya khusus aktuator motor"
        ),
        facecolor="#FEE2E2", edgecolor="#B91C1C", title_color="#991B1B",
        body_color="#7F1D1D", title_fs=8.9, body_fs=7.1, title_offset=-0.008,
    )

    # Wires: Battery #1 -> L293D EXT_PWR
    _draw_wire(ax, [(0.250, 0.700), (0.355, 0.700)], color=C_PWR, lw=2.3)
    _wire_label(ax, 0.302, 0.727, "+ (7.4–8.4 V)\n→ EXT_PWR+", color=C_PWR, fs=6.2)
    _draw_wire(ax, [(0.250, 0.652), (0.355, 0.652)], color=C_GND, lw=2.3)
    _wire_label(ax, 0.302, 0.628, "GND → EXT_PWR−", color=C_GND, fs=6.1)

    # Battery 2S #2 — Daya Logika (middle-left)
    _add_box(
        ax, 0.040, 0.425, 0.210, 0.135,
        title="Baterai 2S #2 (Daya Logika)",
        body=(
            "2× Li-Ion 18650 seri\n"
            "Tegangan: 7.4 V nom. (8.4 V penuh)\n"
            "Catu daya terpisah Arduino Uno"
        ),
        facecolor="#FEE2E2", edgecolor="#B91C1C", title_color="#991B1B",
        body_color="#7F1D1D", title_fs=8.9, body_fs=7.1, title_offset=-0.008,
    )

    # Wires: Battery #2 -> Arduino Uno VIN / DC Jack
    _draw_wire(ax, [(0.250, 0.508), (0.282, 0.508), (0.282, 0.445), (0.355, 0.445)], color=C_PWR, lw=2.1)
    _wire_label(ax, 0.312, 0.474, "+ (7.4–8.4 V)\n→ VIN / DC Jack", color=C_PWR, fs=5.9)
    _draw_wire(ax, [(0.250, 0.458), (0.268, 0.458), (0.268, 0.402), (0.355, 0.402)], color=C_GND, lw=2.1)
    _wire_label(ax, 0.312, 0.417, "GND → GND", color=C_GND, fs=6.0)

    # Optocoupler LM393 + Encoder Disk (bottom-left)
    _add_box(
        ax, 0.040, 0.215, 0.210, 0.175,
        title="Sensor Optocoupler LM393",
        body=(
            "Modul: MH-Sensor-Series (IR)\n"
            "+ Cakram Encoder 20-Slot\n"
            "(terpasang pada poros roda motor)\n"
            "Keluaran DO: sinyal TTL 5 V\n"
            "Resolusi: 20 pulsa / putaran"
        ),
        facecolor="#E0F2FE", edgecolor="#0369A1", title_color="#0C4A6E",
        body_color="#0C4A6E", title_fs=8.9, body_fs=7.1, title_offset=-0.010,
    )

    # Wires: LM393 <-> Arduino
    _draw_wire(ax, [(0.355, 0.356), (0.250, 0.356)], color=C_PWR, lw=1.9)
    _wire_label(ax, 0.302, 0.371, "5V → VCC", color=C_PWR, fs=6.5)

    _draw_wire(ax, [(0.355, 0.314), (0.250, 0.314)], color=C_GND, lw=1.9)
    _wire_label(ax, 0.302, 0.299, "GND → GND", color=C_GND, fs=6.5)

    _draw_wire(ax, [(0.250, 0.272), (0.355, 0.272)], color=C_SIG, lw=2.1)
    _wire_label(ax, 0.302, 0.257, "DO → D2 (INT0)", color=C_SIG, fs=6.5)

    # 4x Motor DC Gearbox TT (top-right)
    motor_specs = [
        ("Motor TT 1 (M1)", 0.720),
        ("Motor TT 2 (M2)", 0.635),
        ("Motor TT 3 (M3)", 0.550),
        ("Motor TT 4 (M4)", 0.465),
    ]
    for label, my in motor_specs:
        _add_box(
            ax, 0.755, my, 0.195, 0.068,
            title=label,
            body="Gearbox 1:48 | Roda Ø 66.10 mm",
            facecolor="#ECFDF5", edgecolor="#047857", title_color="#065F46",
            body_color="#065F46", title_fs=8.4, body_fs=6.8, radius=0.012,
        )

    # Channel wires: L293D -> M1..M4
    shield_ports = [0.700, 0.650, 0.600, 0.550]
    motor_mid_y = [m[1] + 0.034 for m in motor_specs]
    knee_x = [0.684, 0.698, 0.712, 0.726]
    ch_names = ["M1", "M2", "M3", "M4"]
    for sy, my, kx, ch in zip(shield_ports, motor_mid_y, knee_x, ch_names):
        _draw_wire(ax, [(0.645, sy), (kx, sy), (kx, my), (0.755, my)], color=C_MOT, lw=1.9)
        ax.text(0.652, sy + 0.012, ch, fontsize=6.5, fontweight="bold", color="#0F766E", zorder=5)

    _wire_label(ax, 0.852, 0.815, "4× Aktuator Motor DC Gearbox TT\nTegangan efektif Va ∈ [0, 6.0] V (PWM)", color="#065F46", fs=7.2, bg="#ECFDF5")

    # Bluetooth HC-05 / BLE (bottom-right)
    _add_box(
        ax, 0.755, 0.250, 0.195, 0.175,
        title="Modul Bluetooth (Opsional)",
        body=(
            "HC-05 / HC-06 / BLE UART\n"
            "Baud rate: 9600 bps\n"
            "TX modul → Pin A1 (RX)\n"
            "RX modul → Pin A0 (TX)\n"
            "Stream CSV (10–12.5 Hz)"
        ),
        facecolor="#F3E8FF", edgecolor="#6D28D9", title_color="#5B21B6",
        body_color="#4C1D95", title_fs=8.8, body_fs=7.0, linestyle="--", title_offset=-0.010,
    )

    # Wires: Arduino <-> Bluetooth
    _draw_wire(ax, [(0.645, 0.400), (0.755, 0.400)], color=C_PWR, lw=1.6, ls="--")
    _wire_label(ax, 0.700, 0.417, "5V → VCC", color=C_PWR, fs=6.4)

    _draw_wire(ax, [(0.645, 0.362), (0.755, 0.362)], color=C_GND, lw=1.6, ls="--")
    _wire_label(ax, 0.700, 0.346, "GND → GND", color=C_GND, fs=6.4)

    _draw_wire(ax, [(0.755, 0.318), (0.645, 0.318)], color=C_COM, lw=1.8, ls="--")
    _wire_label(ax, 0.700, 0.303, "TX → A1 (RX)", color=C_COM, fs=6.4)

    _draw_wire(ax, [(0.645, 0.278), (0.755, 0.278)], color=C_COM, lw=1.8, ls="--")
    _wire_label(ax, 0.700, 0.262, "A0 (TX) → RX", color=C_COM, fs=6.4)

    # Clean mechanical feedback link note between encoder and motor shaft
    _wire_label(
        ax, 0.145, 0.190,
        "Kopling mekanik: poros roda motor → cakram 20-slot",
        color="#475569", fs=6.4, weight="normal", bg="#F8FAFC",
    )

    # PC / Laptop Data Logger (bottom-center)
    _add_box(
        ax, 0.365, 0.088, 0.270, 0.095,
        title="PC / Laptop (Data Logger Python)",
        body=(
            "analisis_hardware_tahap2.py\n"
            "Perekaman CSV, analisis transien, & plotting grafik"
        ),
        facecolor="#FFF7ED", edgecolor="#C2410C", title_color="#9A3412",
        body_color="#7C2D12", title_fs=9.0, body_fs=7.2, title_offset=-0.005,
    )

    # USB Serial bidirectional wire Arduino <-> PC
    _draw_wire(ax, [(0.500, 0.250), (0.500, 0.183)], color=C_COM, lw=2.3, arrow="<->")
    _wire_label(ax, 0.500, 0.217, "Kabel USB Serial\n115200 baud | CSV 50 Hz", color=C_COM, fs=6.8)

    # Optional BLE link PC <-> Bluetooth module
    _draw_wire(ax, [(0.852, 0.250), (0.852, 0.135), (0.635, 0.135)], color=C_COM, lw=1.6, ls="--", arrow="<->")
    _wire_label(ax, 0.760, 0.153, "BLE / SPP Nirkabel (10–12.5 Hz)", color=C_COM, fs=6.5)

    # Wire color legend box at bottom
    leg_bg = FancyBboxPatch(
        (0.045, 0.020), 0.910, 0.046,
        boxstyle="round,pad=0.0,rounding_size=0.010",
        facecolor="#F8FAFC", edgecolor="#CBD5E1", linewidth=1.1, zorder=2,
    )
    ax.add_patch(leg_bg)
    legend_items = [
        (0.070, C_PWR, "-", "Daya / VCC (7.4 V / 5 V)"),
        (0.275, C_GND, "-", "Ground (GND)"),
        (0.415, C_SIG, "-", "Sinyal Sensor / Interupsi (D2)"),
        (0.625, C_MOT, "-", "Kendali Motor / PWM (M1–M4)"),
        (0.820, C_COM, "-", "Serial USB / BT"),
    ]
    for lx, col, ls, lbl in legend_items:
        ax.plot([lx, lx + 0.028], [0.043, 0.043], color=col, linewidth=2.4, linestyle=ls, zorder=3)
        ax.text(lx + 0.034, 0.043, lbl, ha="left", va="center", fontsize=7.4, color="#1E293B", fontweight="bold", zorder=3)

    plt.tight_layout(pad=0.3)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"Tersimpan: {out_path}")


def generate_flowchart_diagram(out_path: Path) -> None:
    """Gambar 3.3: Diagram Alir Program Kendali PID Diskrit pada Arduino Uno (Ta = 20 ms)."""
    fig, ax = plt.subplots(figsize=(13.0, 9.2), dpi=300)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.0)
    ax.axis("off")
    fig.patch.set_facecolor("white")

    # Title
    ax.text(
        0.50, 0.968,
        "Diagram Alir Program Kendali PID Diskrit pada Arduino Uno (Ta = 20 ms)",
        ha="center", va="center", fontsize=13.2, fontweight="bold", color="#0F172A",
    )
    ax.text(
        0.50, 0.938,
        "Implementasi firmware pid_motor_tt.ino: loop utama tetap 50 Hz (kiri) dan interupsi eksternal encoder D2 (kanan)",
        ha="center", va="center", fontsize=8.8, color="#475569",
    )

    # Panel backgrounds
    main_bg = FancyBboxPatch(
        (0.025, 0.025), 0.615, 0.885,
        boxstyle="round,pad=0.0,rounding_size=0.018",
        facecolor="#F8FAFC", edgecolor="#94A3B8", linewidth=1.3, linestyle="--", zorder=0,
    )
    ax.add_patch(main_bg)
    ax.text(
        0.332, 0.888,
        "Program Utama: setup() & loop() (Fixed Timestep 50 Hz)",
        ha="center", va="center", fontsize=9.2, fontweight="bold", color="#1E3A8A", zorder=1,
    )

    isr_bg = FancyBboxPatch(
        (0.675, 0.340), 0.300, 0.570,
        boxstyle="round,pad=0.0,rounding_size=0.018",
        facecolor="#EFF6FF", edgecolor="#3B82F6", linewidth=1.3, linestyle="--", zorder=0,
    )
    ax.add_patch(isr_bg)
    ax.text(
        0.825, 0.888,
        "ISR Perangkat Keras: isrEncoder()",
        ha="center", va="center", fontsize=9.2, fontweight="bold", color="#1D4ED8", zorder=1,
    )

    C_ARR = "#334155"
    C_YES = "#15803D"
    C_NO = "#B91C1C"

    cx = 0.330  # center x of main column

    # 1. Mulai
    _add_ellipse(ax, cx, 0.835, 0.145, 0.052, "Mulai", facecolor="#DCFCE7", edgecolor="#15803D", text_color="#14532D")

    # 2. setup()
    _add_box(
        ax, cx - 0.220, 0.720, 0.440, 0.080,
        title="Inisialisasi setup()",
        body=(
            "Serial 115200 baud | Bluetooth 9600 baud (A1/A0)\n"
            "pinMode(D2, INPUT) | attachInterrupt(D2, isrEncoder, RISING)\n"
            "Reset variabel PID, encoder, dan motor (MODE_IDLE)"
        ),
        facecolor="#DBEAFE", edgecolor="#1D4ED8", title_color="#1E3A8A", body_color="#1E3A8A",
        title_fs=8.7, body_fs=6.9, title_offset=-0.005,
    )

    # 3. Baca Perintah & Pompa TX BT
    _add_box(
        ax, cx - 0.220, 0.628, 0.440, 0.062,
        title="Baca Perintah Serial / BT & Pompa TX BT",
        body="PWM, LIN, PID, GAIN, MOTOR, STOP, INFO, DBG, BT (non-blocking)",
        facecolor="#E0F2FE", edgecolor="#0369A1", title_color="#0C4A6E", body_color="#0C4A6E",
        title_fs=8.4, body_fs=6.9, title_offset=-0.003,
    )

    # 4. Decision: nowMs - lastSampleMs >= 20 ms?
    _add_diamond(
        ax, cx, 0.548, 0.310, 0.072,
        "nowMs − lastSampleMs\n≥ 20 ms?",
        facecolor="#FEF3C7", edgecolor="#B45309", text_color="#78350F", fs=7.7,
    )

    # 5. Decision: Mode aktif == IDLE?
    _add_diamond(
        ax, cx, 0.448, 0.260, 0.066,
        "Mode aktif\n== IDLE?",
        facecolor="#FEF3C7", edgecolor="#B45309", text_color="#78350F", fs=7.7,
    )

    # 6. Baca RPM Encoder + Filter EMA
    _add_box(
        ax, cx - 0.225, 0.322, 0.450, 0.074,
        title="Baca RPM Encoder & Filter EMA",
        body=(
            "RPM = 60.000.000 / (20 × effectivePeriodUs);  0 jika timeout > 250 ms\n"
            "filtRpm = 0.35 × rawRpm + 0.65 × filtRpm_prev"
        ),
        facecolor="#E0E7FF", edgecolor="#4338CA", title_color="#312E81", body_color="#312E81",
        title_fs=8.5, body_fs=6.9, title_offset=-0.004,
    )

    # 7. Branch: MODE_PID (left) & OPEN_LOOP / LINEARITY (right)
    _add_box(
        ax, 0.048, 0.138, 0.320, 0.140,
        title="MODE_PID (Kendali Tertutup)",
        body=(
            "• e_k = R − y_k   |   P = Kp · e_k\n"
            "• I_cand = I + Ki · Ta · e_k\n"
            "• D = −Kd · (y_k − y_{k−1}) / Ta\n"
            "• Anti-windup clamping & saturasi u_k ∈ [0, 6.0] V\n"
            "• PWM = round((u_k / 6.0) × 255) → AFMotor (M1–M4)"
        ),
        facecolor="#CCFBF1", edgecolor="#0F766E", title_color="#115E59", body_color="#134E4A",
        title_fs=8.3, body_fs=6.8, title_offset=-0.007,
    )

    _add_box(
        ax, 0.398, 0.158, 0.218, 0.100,
        title="OPEN_LOOP / LINEARITY",
        body=(
            "• OPEN_LOOP: PWM konstan\n"
            "• LINEARITY: sweep otomatis\n"
            "  10%, 25%, 50%, 75%, 100%\n"
            "  (4 s/level, rata-rata 2 s akhir)"
        ),
        facecolor="#F3E8FF", edgecolor="#6D28D9", title_color="#5B21B6", body_color="#4C1D95",
        title_fs=7.9, body_fs=6.6, title_offset=-0.006,
    )

    # 8. Kirim Data CSV
    _add_box(
        ax, cx - 0.235, 0.046, 0.470, 0.056,
        title="Kirim Data CSV & Perbarui State",
        body="time_ms, mode, setpoint_rpm, raw_rpm, filt_rpm, u_volts, pwm  →  USB 50 Hz (+ BT 10 Hz)",
        facecolor="#FFF7ED", edgecolor="#C2410C", title_color="#9A3412", body_color="#7C2D12",
        title_fs=8.2, body_fs=6.6, title_offset=-0.002,
    )

    # Arrows: Main column
    _draw_wire(ax, [(cx, 0.809), (cx, 0.800)], color=C_ARR, lw=1.7)
    _draw_wire(ax, [(cx, 0.720), (cx, 0.690)], color=C_ARR, lw=1.7)
    _draw_wire(ax, [(cx, 0.628), (cx, 0.584)], color=C_ARR, lw=1.7)

    # Decision 1 -> NO (loop back to Baca Perintah)
    _draw_wire(ax, [(cx - 0.155, 0.548), (0.068, 0.548), (0.068, 0.659), (cx - 0.220, 0.659)], color=C_NO, lw=1.6)
    _wire_label(ax, 0.125, 0.562, "Tidak", color=C_NO, fs=6.9, bg="#F8FAFC")

    # Decision 1 -> YES (to Decision 2)
    _draw_wire(ax, [(cx, 0.512), (cx, 0.481)], color=C_YES, lw=1.7)
    _wire_label(ax, cx + 0.025, 0.497, "Ya", color=C_YES, fs=6.9, bg="#F8FAFC")

    # Decision 2 -> YES (loop back to Baca Perintah)
    _draw_wire(ax, [(cx - 0.130, 0.448), (0.045, 0.448), (0.045, 0.659), (cx - 0.220, 0.659)], color=C_NO, lw=1.5, ls="-")
    _wire_label(ax, 0.125, 0.462, "Ya (diam)", color=C_NO, fs=6.7, bg="#F8FAFC")

    # Decision 2 -> NO (to Baca RPM)
    _draw_wire(ax, [(cx, 0.415), (cx, 0.396)], color=C_YES, lw=1.7)
    _wire_label(ax, cx + 0.032, 0.405, "Tidak", color=C_YES, fs=6.9, bg="#F8FAFC")

    # Baca RPM -> split to MODE_PID and OPEN_LOOP/LIN
    _draw_wire(ax, [(cx, 0.322), (cx, 0.300), (0.208, 0.300), (0.208, 0.278)], color=C_ARR, lw=1.6)
    _draw_wire(ax, [(cx, 0.300), (0.507, 0.300), (0.507, 0.258)], color=C_ARR, lw=1.6)

    # MODE_PID / OPEN_LOOP -> Kirim Data CSV
    _draw_wire(ax, [(0.208, 0.138), (0.208, 0.102)], color=C_ARR, lw=1.6)
    _draw_wire(ax, [(0.507, 0.158), (0.507, 0.102)], color=C_ARR, lw=1.6)

    # Kirim Data CSV -> Loop back right edge to Baca Perintah
    _draw_wire(ax, [(cx + 0.235, 0.074), (0.625, 0.074), (0.625, 0.659), (cx + 0.220, 0.659)], color="#2563EB", lw=1.7)
    _wire_label(ax, 0.594, 0.392, "Loop 50 Hz", color="#1D4ED8", fs=6.7, bg="#F8FAFC")

    # =========================================================================
    # Right side: ISR isrEncoder()
    # =========================================================================
    icx = 0.825

    _add_ellipse(
        ax, icx, 0.820, 0.235, 0.060,
        "Tepi Naik (RISING)\nPin D2 (INT0)",
        facecolor="#DBEAFE", edgecolor="#1D4ED8", text_color="#1E3A8A", fs=7.7,
    )

    _add_box(
        ax, icx - 0.125, 0.692, 0.250, 0.072,
        title="Hitung Selang Pulsa",
        body="nowUs = micros()\ndtUs = nowUs − isrLastPulseUs",
        facecolor="#FFFFFF", edgecolor="#2563EB", title_color="#1E3A8A", body_color="#1E293B",
        title_fs=8.2, body_fs=6.9, title_offset=-0.004,
    )

    _add_diamond(
        ax, icx, 0.595, 0.215, 0.072,
        "dtUs ≥ 3000 µs?\n(debounce >1000 RPM)",
        facecolor="#FEF3C7", edgecolor="#B45309", text_color="#78350F", fs=6.8,
    )

    _add_box(
        ax, icx - 0.125, 0.456, 0.250, 0.076,
        title="Perbarui Data Encoder",
        body=(
            "isrLastPeriodUs = dtUs\n"
            "isrLastPulseUs = nowUs\n"
            "isrPulseCount++"
        ),
        facecolor="#DCFCE7", edgecolor="#15803D", title_color="#14532D", body_color="#14532D",
        title_fs=8.0, body_fs=6.9, title_offset=-0.006,
    )

    _add_ellipse(
        ax, icx, 0.388, 0.215, 0.052,
        "Kembali (RETI)",
        facecolor="#E2E8F0", edgecolor="#475569", text_color="#1E293B", fs=7.8,
    )

    # ISR arrows
    _draw_wire(ax, [(icx, 0.790), (icx, 0.764)], color=C_ARR, lw=1.6)
    _draw_wire(ax, [(icx, 0.692), (icx, 0.631)], color=C_ARR, lw=1.6)
    _draw_wire(ax, [(icx, 0.559), (icx, 0.532)], color=C_YES, lw=1.6)
    _wire_label(ax, icx + 0.024, 0.546, "Ya", color=C_YES, fs=6.7, bg="#EFF6FF")
    _draw_wire(ax, [(icx, 0.456), (icx, 0.414)], color=C_ARR, lw=1.6)

    # NO bypass -> RETI
    _draw_wire(ax, [(icx + 0.107, 0.595), (0.957, 0.595), (0.957, 0.388), (icx + 0.107, 0.388)], color=C_NO, lw=1.5)
    _wire_label(ax, 0.946, 0.612, "Tidak", color=C_NO, fs=6.5, bg="#EFF6FF")

    # Shared volatile variable link (ISR -> readEncoderRpm)
    _draw_wire(
        ax,
        [(icx - 0.125, 0.494), (0.656, 0.494), (0.656, 0.359), (cx + 0.225, 0.359)],
        color="#0369A1", lw=1.6, ls="--",
    )
    _wire_label(ax, 0.825, 0.295, "Catatan Variabel Bersama (volatile):\nisrLastPeriodUs, isrLastPulseUs, isrPulseCount\ndibaca atomik dengan noInterrupts()/interrupts()", color="#0C4A6E", fs=6.8, bg="#E0F2FE")

    # Key timing box at bottom right
    _add_box(
        ax, 0.675, 0.060, 0.300, 0.185,
        title="Ringkasan Parameter Firmware",
        body=(
            "• Periode sampling (Ta) : 20 ms (50 Hz)\n"
            "• Cakram encoder        : 20 slot/putaran\n"
            "• Filter kecepatan      : EMA (α = 0.35)\n"
            "• Timeout berhenti      : 250 ms → 0 RPM\n"
            "• Debounce interupsi    : 3000 µs (3 ms)\n"
            "• Gain awal (Tahap 1)   : Kp=0.08, Ki=0.65,\n"
            "                          Kd=0.001\n"
            "• Batas tegangan efektif: [0.0, 6.0] V"
        ),
        facecolor="#F8FAFC", edgecolor="#64748B", title_color="#0F172A", body_color="#334155",
        title_fs=8.5, body_fs=6.8, title_offset=-0.006,
    )

    plt.tight_layout(pad=0.3)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"Tersimpan: {out_path}")


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    generate_wiring_diagram(OUT_DIR / "gambar_3_1_skema_wiring.png")
    generate_flowchart_diagram(OUT_DIR / "gambar_3_3_flowchart_pid.png")


if __name__ == "__main__":
    main()
