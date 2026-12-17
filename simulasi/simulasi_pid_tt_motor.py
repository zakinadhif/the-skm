"""
Simulasi Sistem Kendali Kecepatan Motor DC TT (4WD Mobile Robot) dengan PID Diskrit
Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3) - Tahap 1

Model Plant (pendekatan orde-1):
    G(s) = N(s) / V_a(s) = K / (tau * s + 1) = 33.33 / (0.15 * s + 1)  [RPM / V]

Aktuator (Driver L293D + Baterai 2S 18650 7.4V nominal, rugi-rugi ~1.4V):
    V_a dibatasi pada [0.0, 6.0] V (saturasi PWM 0..255)

Kontroler PID Diskrit (T_a = 0.02 s, 50 Hz):
    u_k = K_p * e_k + I_k + D_k
    dengan:
      - Integral Backward Euler + Anti-Windup (clamping)
      - Derivatif pada pengukuran untuk menghindari derivative kick saat k=0:
        D_k = -K_d * (y_k - y_{k-1}) / T_a  (identik dengan K_d * (e_k - e_{k-1})/T_a untuk k >= 1)
"""

from __future__ import annotations

import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches


# ==============================================================================
# 1. PARAMETER SISTEM & SIMULASI
# ==============================================================================
K_PLANT = 33.3333       # Gain statis plant [RPM/V] (~200 RPM @ 6.0 V)
TAU_PLANT = 0.15        # Konstanta waktu mekanik-elektrik pendekatan [detik]
V_MIN = 0.0             # Batas bawah tegangan motor [V]
V_MAX = 6.0             # Batas atas tegangan efektif motor (2S 18650 - drop L293D) [V]

SETPOINT_RPM = 120.0    # Target kecepatan [RPM] (60% kapasitas maksimum)
T_A = 0.02              # Periode sampling PID diskrit [detik] (50 Hz)
T_END = 2.5             # Durasi simulasi [detik]
SUBSTEPS = 40           # Sub-langkah kontinu per T_a (dt = 0.0005 s)

OUT_DIR = Path(__file__).resolve().parent / "output"
OUT_DIR.mkdir(parents=True, exist_ok=True)


# ==============================================================================
# 2. FUNGSI SIMULASI PLANT + PID DISKRIT
# ==============================================================================
def simulate_open_loop(v_const: float = SETPOINT_RPM / K_PLANT) -> dict:
    """Simulasi open-loop (tanpa feedback PID) dengan input tegangan konstan."""
    dt = T_A / SUBSTEPS
    n_steps = int(round(T_END / T_A))
    t_arr = [0.0]
    y_arr = [0.0]
    u_arr = [v_const]

    y = 0.0
    decay = np.exp(-dt / TAU_PLANT)
    gain_step = K_PLANT * (1.0 - decay)

    for k in range(n_steps):
        u_clamped = float(np.clip(v_const, V_MIN, V_MAX))
        for s in range(SUBSTEPS):
            y = y * decay + u_clamped * gain_step
            t_now = (k * SUBSTEPS + s + 1) * dt
            t_arr.append(t_now)
            y_arr.append(y)
            u_arr.append(u_clamped)

    return {
        "name": "Open-Loop (Tanpa PID)",
        "kp": 0.0,
        "ki": 0.0,
        "kd": 0.0,
        "t": np.array(t_arr),
        "y": np.array(y_arr),
        "u": np.array(u_arr),
    }


def simulate_pid(name: str, kp: float, ki: float, kd: float) -> dict:
    """Simulasi closed-loop motor DC orde-1 kontinu dengan PID diskrit + anti-windup."""
    dt = T_A / SUBSTEPS
    n_steps = int(round(T_END / T_A))

    t_arr = [0.0]
    y_arr = [0.0]
    u_arr = []

    y = 0.0
    y_prev = 0.0
    integral_sum = 0.0
    decay = np.exp(-dt / TAU_PLANT)
    gain_step = K_PLANT * (1.0 - decay)

    for k in range(n_steps):
        e_k = SETPOINT_RPM - y
        p_term = kp * e_k

        # Kandidat suku integral (Backward Euler)
        i_cand = integral_sum + ki * T_A * e_k

        # Suku derivatif (pada k=0, y_prev == y sehingga D_0 = 0; untuk k>=1 identik d(e)/dt)
        d_term = -kd * (y - y_prev) / T_A

        u_unsat = p_term + i_cand + d_term

        # Clamping anti-windup: tetap izinkan integral mengisi hingga batas saturasi,
        # namun cegah windup berlebih saat aktuator jenuh dan error searah
        if u_unsat > V_MAX and e_k > 0.0:
            integral_sum = min(i_cand, max(integral_sum, V_MAX - p_term - d_term))
        elif u_unsat < V_MIN and e_k < 0.0:
            integral_sum = max(i_cand, min(integral_sum, V_MIN - p_term - d_term))
        else:
            integral_sum = i_cand

        u_k = float(np.clip(u_unsat, V_MIN, V_MAX))
        if k == 0:
            u_arr.append(u_k)

        y_prev = y
        for s in range(SUBSTEPS):
            y = y * decay + u_k * gain_step
            t_now = (k * SUBSTEPS + s + 1) * dt
            t_arr.append(t_now)
            y_arr.append(y)
            u_arr.append(u_k)

    return {
        "name": name,
        "kp": kp,
        "ki": ki,
        "kd": kd,
        "t": np.array(t_arr),
        "y": np.array(y_arr),
        "u": np.array(u_arr),
    }


# ==============================================================================
# 3. PERHITUNGAN METRIK RESPONS TRANSIEN
# ==============================================================================
def compute_metrics(res: dict, tol: float = 0.02) -> dict:
    """Menghitung Td, Tr, Tp, Ts (pita +/-2% terhadap y_ss), Mp, dan e_ss."""
    t = res["t"]
    y = res["y"]
    y_ss = float(np.mean(y[-int(0.1 * len(y)):]))  # rata-rata 10% akhir
    y_max = float(np.max(y))
    idx_max = int(np.argmax(y))

    # Delay time (Td): waktu pertama mencapai 50% dari y_ss
    idx_50 = np.where(y >= 0.50 * y_ss)[0]
    td = float(t[idx_50[0]]) if len(idx_50) > 0 else np.nan

    # Rise time (Tr): waktu dari 10% ke 90% dari y_ss
    idx_10 = np.where(y >= 0.10 * y_ss)[0]
    idx_90 = np.where(y >= 0.90 * y_ss)[0]
    tr = float(t[idx_90[0]] - t[idx_10[0]]) if (len(idx_10) > 0 and len(idx_90) > 0) else np.nan

    # Maximum Overshoot (Mp) relatif terhadap y_ss
    mp = max(0.0, (y_max - y_ss) / y_ss * 100.0) if y_ss > 1e-6 else 0.0

    # Peak time (Tp): hanya bermakna jika ada overshoot nyata (>= 0.1%)
    tp = float(t[idx_max]) if mp >= 0.1 else None

    # Settling time (Ts): waktu terakhir keluar dari pita +/-2% di sekitar y_ss
    band_low = (1.0 - tol) * y_ss
    band_high = (1.0 + tol) * y_ss
    outside = np.where((y < band_low) | (y > band_high))[0]
    if len(outside) == 0:
        ts = 0.0
    elif outside[-1] + 1 < len(t):
        ts = float(t[outside[-1] + 1])
    else:
        ts = float(t[-1])  # belum settle hingga akhir simulasi

    # Settling time terhadap Setpoint (120 RPM +/- 2%) untuk cek target spesifikasi
    sp_low = (1.0 - tol) * SETPOINT_RPM
    sp_high = (1.0 + tol) * SETPOINT_RPM
    outside_sp = np.where((y < sp_low) | (y > sp_high))[0]
    if len(outside_sp) == 0:
        ts_sp = 0.0
    elif outside_sp[-1] + 1 < len(t):
        ts_sp = float(t[outside_sp[-1] + 1])
    else:
        ts_sp = None  # gagal mencapai pita +/-2% setpoint

    # Steady-state error relatif terhadap Setpoint
    e_ss = abs(SETPOINT_RPM - y_ss) / SETPOINT_RPM * 100.0

    return {
        "name": res["name"],
        "kp": res["kp"],
        "ki": res["ki"],
        "kd": res["kd"],
        "y_ss": y_ss,
        "td": td,
        "tr": tr,
        "tp": tp,
        "ts": ts,
        "ts_sp": ts_sp,
        "mp": mp,
        "e_ss": e_ss,
    }


# ==============================================================================
# 4. GENERASI GAMBAR 2.1: DIAGRAM BLOK CLOSED-LOOP
# ==============================================================================
def draw_block_diagram(save_path: Path) -> None:
    """Menggambar Diagram Blok Closed-Loop lengkap (Gambar 2.1)."""
    fig, ax = plt.subplots(figsize=(13.5, 5.8), dpi=300)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 44)
    ax.axis("off")

    def box(x, y, w, h, title, subtitle="", fc="#EFF6FF", ec="#1D4ED8"):
        rect = patches.FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.4,rounding_size=1.0",
            linewidth=1.8, edgecolor=ec, facecolor=fc
        )
        ax.add_patch(rect)
        if subtitle:
            ax.text(x + w / 2, y + h * 0.63, title, ha="center", va="center",
                    fontsize=9.5, fontweight="bold", color="#0F172A")
            ax.text(x + w / 2, y + h * 0.28, subtitle, ha="center", va="center",
                    fontsize=8.2, color="#334155")
        else:
            ax.text(x + w / 2, y + h / 2, title, ha="center", va="center",
                    fontsize=9.5, fontweight="bold", color="#0F172A")

    def arrow(x1, y1, x2, y2, label="", lx=None, ly=None, ha="center"):
        ax.annotate(
            "", xy=(x2, y2), xytext=(x1, y1),
            arrowprops=dict(arrowstyle="-|>,head_width=0.45,head_length=0.7",
                            lw=1.7, color="#1E293B")
        )
        if label:
            tx = (x1 + x2) / 2 if lx is None else lx
            ty = (y1 + y2) / 2 + 1.5 if ly is None else ly
            ax.text(tx, ty, label, ha=ha, va="center", fontsize=8.8, color="#0F172A",
                    fontweight="bold")

    # Judul gambar
    ax.text(50, 41.8, "Diagram Blok Sistem Kendali Kecepatan Motor DC TT (Closed-Loop PID Digital)",
            ha="center", va="center", fontsize=12, fontweight="bold", color="#0F172A")

    y_main = 26.5

    # Summing junction 1 (Error)
    sum1 = patches.Circle((15, y_main), 2.3, fc="#FFFFFF", ec="#0F172A", lw=1.8)
    ax.add_patch(sum1)
    ax.text(15, y_main, "Σ", ha="center", va="center", fontsize=11, fontweight="bold")
    ax.text(11.9, y_main + 1.4, "+", fontsize=10, fontweight="bold", color="#16A34A")
    ax.text(16.1, y_main - 3.6, "−", fontsize=11, fontweight="bold", color="#DC2626")

    # Blok-blok lintasan maju
    box(23, y_main - 4.0, 17, 8.0, "Kontroler PID Diskrit",
        r"$G_c(z):\ K_p, K_i, K_d$" + "\n(Arduino Uno, $T_a=20$ ms)",
        fc="#EEF2FF", ec="#4338CA")
    box(44.5, y_main - 4.0, 16.5, 8.0, "Aktuator / Driver",
        "L293D Shield + PWM\n" + r"($V_a \in [0,\ 6.0]\ \mathrm{V}$)",
        fc="#ECFDF5", ec="#047857")

    # Summing junction 2 (Gangguan)
    sum2 = patches.Circle((67.5, y_main), 2.1, fc="#FFFFFF", ec="#0F172A", lw=1.8)
    ax.add_patch(sum2)
    ax.text(67.5, y_main, "Σ", ha="center", va="center", fontsize=10.5, fontweight="bold")
    ax.text(64.5, y_main + 1.3, "+", fontsize=10, fontweight="bold", color="#16A34A")
    ax.text(68.6, y_main + 3.2, "−", fontsize=11, fontweight="bold", color="#DC2626")

    # Blok Plant
    box(73.5, y_main - 4.0, 17.5, 8.0, "Plant Motor DC TT",
        r"$G(s) = \frac{33.33}{0.15s + 1}$" + "\n(Gearbox 1:48 + Roda)",
        fc="#FFF7ED", ec="#C2410C")

    # Blok Feedback Sensor
    box(41.5, 6.0, 24.5, 7.5, "Sensor Feedback Kecepatan",
        r"$H(s)$: Optocoupler LM393 + Cakram 20-Slot",
        fc="#FEF2F2", ec="#B91C1C")

    # Panah lintasan maju
    arrow(2.0, y_main, 12.7, y_main, r"Setpoint $R(s)$" + "\n(120 RPM)", lx=6.8, ly=y_main + 3.2)
    arrow(17.3, y_main, 23.0, y_main, r"$E(s)$", lx=20.1, ly=y_main + 2.0)
    arrow(40.0, y_main, 44.5, y_main, r"$U(s)$", lx=42.2, ly=y_main + 2.0)
    arrow(61.0, y_main, 65.4, y_main, r"$V_a(s)$", lx=63.2, ly=y_main + 2.0)
    arrow(69.6, y_main, 73.5, y_main, "", lx=71.5, ly=y_main + 2.0)
    arrow(91.0, y_main, 98.0, y_main, r"Output $Y(s)$" + "\n(RPM Aktual)", lx=94.5, ly=y_main + 3.2)

    # Panah Gangguan D(s) dari atas
    arrow(67.5, 37.5, 67.5, y_main + 2.1, r"Gangguan Mekanik $D(s)$" + "\n(Beban / Gesekan)",
          lx=67.5, ly=39.2)

    # Lintasan umpan balik (Feedback)
    ax.plot([94.0, 94.0], [y_main, 9.75], lw=1.7, color="#1E293B")
    ax.plot(94.0, y_main, marker="o", markersize=5, color="#1E293B")
    arrow(94.0, 9.75, 66.0, 9.75, r"Kecepatan Terukur $\omega_{\mathrm{ukur}}$", lx=80.0, ly=11.6)
    ax.plot([41.5, 15.0], [9.75, 9.75], lw=1.7, color="#1E293B")
    arrow(15.0, 9.75, 15.0, y_main - 2.3, r"Sinyal Feedback $B(s)$", lx=24.0, ly=16.5)

    plt.tight_layout()
    fig.savefig(save_path, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ==============================================================================
# 5. GENERASI GAMBAR 2.2 & 2.3: STEP RESPONSE & SINYAL KENDALI
# ==============================================================================
def plot_step_responses(results: list[dict], save_all: Path, save_zoom: Path) -> None:
    colors = ["#64748B", "#F59E0B", "#EA580C", "#DC2626", "#7C3AED", "#059669"]
    styles = [":", "--", "-.", "-", "-", "-"]
    widths = [1.8, 1.9, 1.9, 2.0, 2.1, 2.6]

    # --- Gambar 2.2: Seluruh Variasi + Sinyal Kendali ---
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 8.2), dpi=300, sharex=True,
                                   gridspec_kw={"height_ratios": [1.55, 1.0]})

    # Pita toleransi +/-2% setpoint
    ax1.axhspan(0.98 * SETPOINT_RPM, 1.02 * SETPOINT_RPM, color="#10B981", alpha=0.12,
                label="Pita Kestabilan ±2% (117.6–122.4 RPM)")
    ax1.axhline(SETPOINT_RPM, color="#0F172A", linestyle="--", linewidth=1.2, label="Setpoint (120 RPM)")

    for res, col, ls, lw in zip(results, colors, styles, widths):
        label_str = f"{res['name']} (Kp={res['kp']}, Ki={res['ki']}, Kd={res['kd']})"
        if res["kp"] == 0 and res["ki"] == 0 and res["kd"] == 0:
            label_str = f"{res['name']} (Va = 3.60 V konstan)"
        ax1.plot(res["t"], res["y"], color=col, linestyle=ls, linewidth=lw, label=label_str)
        ax2.step(res["t"], res["u"], where="post", color=col, linestyle=ls, linewidth=lw - 0.2, label=res["name"])

    ax1.set_title("Simulasi Step Response Kendali Kecepatan Motor DC TT (Setpoint = 120 RPM, $T_a = 0.02$ s)",
                  fontsize=12, fontweight="bold", pad=10)
    ax1.set_ylabel("Kecepatan Putar $N(t)$ [RPM]", fontsize=10.5, fontweight="bold")
    ax1.set_ylim(-5, 165)
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="lower right", fontsize=8.3, ncol=1, framealpha=0.95)

    ax2.axhline(V_MAX, color="#B91C1C", linestyle="--", linewidth=1.2, label="Batas Saturasi L293D (6.0 V)")
    ax2.set_ylabel("Tegangan Aktuator $V_a(t)$ [V]", fontsize=10.5, fontweight="bold")
    ax2.set_xlabel("Waktu $t$ [detik]", fontsize=10.5, fontweight="bold")
    ax2.set_ylim(-0.3, 6.7)
    ax2.set_xlim(0, T_END)
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="upper right", fontsize=8.0, ncol=2, framealpha=0.95)

    plt.tight_layout()
    fig.savefig(save_all, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)

    # --- Gambar 2.3: Zoom Perbandingan & Anotasi Parameter Transien PID Optimal ---
    fig2, ax = plt.subplots(figsize=(10.5, 5.4), dpi=300)
    ax.axhspan(0.98 * SETPOINT_RPM, 1.02 * SETPOINT_RPM, color="#10B981", alpha=0.14,
               label="Pita Kestabilan ±2% (117.6–122.4 RPM)")
    ax.axhline(SETPOINT_RPM, color="#0F172A", linestyle="--", linewidth=1.2, label="Setpoint (120 RPM)")

    focus_indices = [2, 3, 4, 5]  # P-Tinggi, PI-Agresif, PID-Redaman, PID-Optimal
    for idx in focus_indices:
        res = results[idx]
        ax.plot(res["t"], res["y"], color=colors[idx], linestyle=styles[idx],
                linewidth=widths[idx], label=f"{res['name']} (Kp={res['kp']}, Ki={res['ki']}, Kd={res['kd']})")

    opt = results[5]
    m_opt = compute_metrics(opt)
    # Penanda settling time Ts pada PID Optimal
    ax.axvline(m_opt["ts"], color="#059669", linestyle=":", linewidth=1.5)
    ax.annotate(f"PID Optimal: Ts = {m_opt['ts']:.2f} s\n(Mp = {m_opt['mp']:.2f}%, ess = {m_opt['e_ss']:.2f}%)",
                xy=(m_opt["ts"], 120.0), xytext=(m_opt["ts"] + 0.16, 78.0),
                fontsize=8.8, fontweight="bold", color="#065F46",
                bbox=dict(boxstyle="round,pad=0.35", fc="#ECFDF5", ec="#059669"),
                arrowprops=dict(arrowstyle="->", color="#059669", lw=1.4))

    # Penanda puncak overshoot PI Osilasi
    pi_osc = results[3]
    idx_pk_pi = int(np.argmax(pi_osc["y"]))
    ax.annotate(f"PI Osilasi: Tp = {pi_osc['t'][idx_pk_pi]:.2f} s\nMp = {compute_metrics(pi_osc)['mp']:.1f}%",
                xy=(pi_osc["t"][idx_pk_pi], pi_osc["y"][idx_pk_pi]),
                xytext=(pi_osc["t"][idx_pk_pi] + 0.35, pi_osc["y"][idx_pk_pi] - 6.0),
                fontsize=8.6, fontweight="bold", color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.35", fc="#FEF2F2", ec="#DC2626"),
                arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.4))

    # Penanda puncak overshoot PID Kd Berlebih
    pid_kd = results[4]
    idx_pk_kd = int(np.argmax(pid_kd["y"]))
    ax.annotate(f"PID Kd Berlebih: Tp = {pid_kd['t'][idx_pk_kd]:.2f} s\nMp = {compute_metrics(pid_kd)['mp']:.1f}% (redaman turun)",
                xy=(pid_kd["t"][idx_pk_kd], pid_kd["y"][idx_pk_kd]),
                xytext=(pid_kd["t"][idx_pk_kd] + 0.28, pid_kd["y"][idx_pk_kd] + 4.5),
                fontsize=8.6, fontweight="bold", color="#5B21B6",
                bbox=dict(boxstyle="round,pad=0.35", fc="#F5F3FF", ec="#7C3AED"),
                arrowprops=dict(arrowstyle="->", color="#7C3AED", lw=1.4))

    # Penanda residual error P Tinggi
    p_hi = results[2]
    m_phi = compute_metrics(p_hi)
    ax.annotate(f"P Tinggi: y_ss = {m_phi['y_ss']:.1f} RPM\n(ess = {m_phi['e_ss']:.1f}% tanpa I)",
                xy=(1.55, m_phi["y_ss"]), xytext=(0.95, 62.0),
                fontsize=8.5, fontweight="bold", color="#9A3412",
                bbox=dict(boxstyle="round,pad=0.35", fc="#FFF7ED", ec="#EA580C"),
                arrowprops=dict(arrowstyle="->", color="#EA580C", lw=1.4))

    ax.set_title("Perbandingan Detail Respons Transien: Efek P, I, dan D pada Plant Orde-1",
                 fontsize=11.5, fontweight="bold", pad=10)
    ax.set_xlabel("Waktu $t$ [detik]", fontsize=10.5, fontweight="bold")
    ax.set_ylabel("Kecepatan Putar $N(t)$ [RPM]", fontsize=10.5, fontweight="bold")
    ax.set_xlim(0, 2.0)
    ax.set_ylim(0, 172)
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend(loc="lower right", fontsize=8.3, framealpha=0.95)

    plt.tight_layout()
    fig2.savefig(save_zoom, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig2)


# ==============================================================================
# 6. EKSEKUSI UTAMA
# ==============================================================================
def main() -> None:
    scenarios = [
        simulate_open_loop(),
        simulate_pid("Variasi 1 (P Rendah)",       kp=0.04, ki=0.00, kd=0.000),
        simulate_pid("Variasi 2 (P Tinggi)",       kp=0.20, ki=0.00, kd=0.000),
        simulate_pid("Variasi 3 (PI Osilasi)",     kp=0.01, ki=1.50, kd=0.000),
        simulate_pid("Variasi 4 (PID Kd Berlebih)",kp=0.01, ki=1.50, kd=0.003),
        simulate_pid("Variasi 5 (PID Optimal)",    kp=0.08, ki=0.65, kd=0.001),
    ]

    metrics_list = [compute_metrics(r) for r in scenarios]

    # Simpan CSV
    csv_path = OUT_DIR / "hasil_simulasi.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["Variasi", "Kp", "Ki", "Kd", "y_ss_RPM", "Td_s", "Tr_s", "Tp_s",
                         "Ts_yss_s", "Ts_setpoint_s", "Mp_pct", "ess_pct"])
        for m in metrics_list:
            writer.writerow([
                m["name"], m["kp"], m["ki"], m["kd"],
                f"{m['y_ss']:.2f}", f"{m['td']:.3f}", f"{m['tr']:.3f}",
                f"{m['tp']:.3f}" if m["tp"] is not None else "-",
                f"{m['ts']:.3f}",
                f"{m['ts_sp']:.3f}" if m["ts_sp"] is not None else "Tidak tercapai",
                f"{m['mp']:.2f}", f"{m['e_ss']:.2f}",
            ])

    # Cetak tabel Markdown ke stdout
    print("\n=== HASIL SIMULASI RESPONS TRANSIEN (Setpoint = 120 RPM, Pita ±2%) ===")
    header = "| Variasi | Kp | Ki | Kd | y_ss (RPM) | Td (s) | Tr (s) | Tp (s) | Ts ±2% y_ss (s) | Ts ±2% SP (s) | Mp (%) | ess (%) |"
    print(header)
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for m in metrics_list:
        tp_str = f"{m['tp']:.3f}" if m["tp"] is not None else "—"
        tssp_str = f"{m['ts_sp']:.3f}" if m["ts_sp"] is not None else "Tidak tercapai"
        print(
            f"| {m['name']} | {m['kp']:.2f} | {m['ki']:.2f} | {m['kd']:.3f} | "
            f"{m['y_ss']:.2f} | {m['td']:.3f} | {m['tr']:.3f} | {tp_str} | "
            f"{m['ts']:.3f} | {tssp_str} | {m['mp']:.2f} | {m['e_ss']:.2f} |"
        )

    draw_block_diagram(OUT_DIR / "gambar_2_1_diagram_blok.png")
    plot_step_responses(
        scenarios,
        OUT_DIR / "gambar_2_2_step_response_pid.png",
        OUT_DIR / "gambar_2_3_detail_pid_optimal.png",
    )
    print(f"\nFile output tersimpan di: {OUT_DIR}")


if __name__ == "__main__":
    main()
