"""
Logger Serial & Pengolah Data Pengujian Hardware (Tahap 2)
Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3)

Fitur utama:
  1. --list-ports       : Cek daftar port COM Arduino yang tersedia
  2. --record           : Kirim perintah uji ke Arduino & simpan stream CSV ke file
  3. --analyze          : Hitung Td, Tr, Tp, Ts, Mp, ess dari satu file CSV pengujian
  4. --compare          : Bandingkan Open-Loop + variasi tuning PID (Gambar 3.6 & Tabel 3.3.2)
  5. --repeatability    : Hitung rata-rata (mu) & standar deviasi (sigma) uji repetisi N >= 5 (Subbab 3.4)
  6. --disturbance      : Hitung Recovery Time & penyimpangan maksimum uji gangguan (Subbab 3.5 & Gambar 3.7)
  7. --self-test        : Uji unit internal pada data sintetis di memori (tanpa menulis file data)
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import serial
import serial.tools.list_ports


# ==============================================================================
# 1. SERIAL PORT & DATA RECORDING
# ==============================================================================
def list_serial_ports() -> None:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Tidak ada port serial/COM terdeteksi.")
        return
    print("Port Serial Terdeteksi:")
    for p in ports:
        print(f"  - {p.device}: {p.description} [{p.hwid}]")


def record_serial_csv(
    port: str,
    out_csv: Path,
    cmd: str | None = None,
    duration: float = 5.0,
    baud: int = 115200,
) -> int:
    """Membuka port serial, mengirim perintah opsional, dan merekam baris CSV ke file."""
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    rows: list[list[str]] = []
    header = ["time_ms", "mode", "setpoint_rpm", "raw_rpm", "filt_rpm", "u_volts", "pwm"]

    with serial.Serial(port, baudrate=baud, timeout=0.2) as ser:
        # Arduino Uno auto-reset saat DTR aktif; tunggu bootloader selesai
        time.sleep(2.0)
        ser.reset_input_buffer()

        if cmd:
            for subcmd in cmd.split(";"):
                subcmd = subcmd.strip()
                if subcmd:
                    ser.write((subcmd + "\n").encode("ascii"))
                    ser.flush()
                    time.sleep(0.05)

        t_start = time.monotonic()
        while (time.monotonic() - t_start) < duration:
            raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw_line:
                continue
            if raw_line.startswith("#"):
                print(raw_line)
                continue
            if raw_line.startswith("time_ms,"):
                continue

            parts = raw_line.split(",")
            if len(parts) == 7:
                try:
                    float(parts[0])
                    float(parts[4])
                    rows.append(parts)
                except ValueError:
                    continue

        # Hentikan motor secara aman setelah durasi selesai
        ser.write(b"STOP\n")
        ser.flush()

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)

    print(f"Terekam {len(rows)} baris data ke: {out_csv}")
    return len(rows)


# ==============================================================================
# 2. PEMBACAAN CSV & PERHITUNGAN METRIK TRANSIEN
# ==============================================================================
def load_run_csv(csv_path: Path) -> pd.DataFrame:
    """Membaca file CSV hasil rekaman Arduino dan memvalidasi kolom wajib."""
    df = pd.read_csv(csv_path)
    required = {"time_ms", "setpoint_rpm", "filt_rpm"}
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"Kolom wajib hilang di {csv_path}: {sorted(missing)}")
    df = df.sort_values("time_ms").reset_index(drop=True)
    df["t_s"] = df["time_ms"] / 1000.0
    return df


def compute_transient_metrics(
    t_s: np.ndarray,
    y_rpm: np.ndarray,
    setpoint_rpm: float | None = None,
    tol: float = 0.02,
) -> dict:
    """Menghitung Td, Tr, Tp, Ts (pita +-tol terhadap y_ss), Mp, dan e_ss."""
    if len(t_s) < 5:
        raise ValueError("Data terlalu sedikit untuk analisis transien.")

    # Nilai steady-state diambil dari rata-rata 20% akhir pengujian
    tail_start = max(1, int(0.8 * len(y_rpm)))
    y_ss = float(np.mean(y_rpm[tail_start:]))
    y_max = float(np.max(y_rpm))
    idx_max = int(np.argmax(y_rpm))

    if y_ss <= 1e-6:
        raise ValueError("Nilai steady-state y_ss <= 0; motor tidak berputar atau data kosong.")

    idx_50 = np.where(y_rpm >= 0.50 * y_ss)[0]
    td = float(t_s[idx_50[0]]) if len(idx_50) > 0 else float("nan")

    idx_10 = np.where(y_rpm >= 0.10 * y_ss)[0]
    idx_90 = np.where(y_rpm >= 0.90 * y_ss)[0]
    tr = float(t_s[idx_90[0]] - t_s[idx_10[0]]) if (len(idx_10) > 0 and len(idx_90) > 0) else float("nan")

    mp = max(0.0, (y_max - y_ss) / y_ss * 100.0)
    tp = float(t_s[idx_max]) if mp >= 0.5 else None

    band_low = (1.0 - tol) * y_ss
    band_high = (1.0 + tol) * y_ss
    outside = np.where((y_rpm < band_low) | (y_rpm > band_high))[0]
    if len(outside) == 0:
        ts = 0.0
    elif outside[-1] + 1 < len(t_s):
        ts = float(t_s[outside[-1] + 1])
    else:
        ts = float(t_s[-1])

    e_ss = abs(setpoint_rpm - y_ss) / setpoint_rpm * 100.0 if (setpoint_rpm and setpoint_rpm > 0) else 0.0

    return {
        "y_ss": y_ss,
        "td": td,
        "tr": tr,
        "tp": tp,
        "ts": ts,
        "mp": mp,
        "e_ss": e_ss,
    }


def compute_disturbance_metrics(
    t_s: np.ndarray,
    y_rpm: np.ndarray,
    setpoint_rpm: float,
    t_dist: float,
    tol: float = 0.02,
) -> dict:
    """Menghitung penyimpangan maksimum (%) dan Recovery Time sejak t_dist."""
    mask = t_s >= t_dist
    if not np.any(mask):
        raise ValueError(f"Tidak ada sampel dengan waktu >= t_dist ({t_dist} s).")

    t_post = t_s[mask]
    y_post = y_rpm[mask]

    deviations = np.abs(y_post - setpoint_rpm) / setpoint_rpm * 100.0
    max_dev_pct = float(np.max(deviations))
    idx_worst = int(np.argmax(deviations))
    t_worst = float(t_post[idx_worst])
    y_worst = float(y_post[idx_worst])

    band_low = (1.0 - tol) * setpoint_rpm
    band_high = (1.0 + tol) * setpoint_rpm
    outside = np.where((y_post < band_low) | (y_post > band_high))[0]

    if len(outside) == 0:
        recovery_time = 0.0
        t_recovered = float(t_dist)
    elif outside[-1] + 1 < len(t_post):
        t_recovered = float(t_post[outside[-1] + 1])
        recovery_time = t_recovered - t_dist
    else:
        t_recovered = float(t_post[-1])
        recovery_time = float("nan")  # belum pulih hingga akhir rekaman

    return {
        "max_dev_pct": max_dev_pct,
        "t_worst": t_worst,
        "y_worst": y_worst,
        "recovery_time": recovery_time,
        "t_recovered": t_recovered,
    }


# ==============================================================================
# 3. PLOTTING & PELAPORAN MARKDOWN
# ==============================================================================
def analyze_single_run(csv_path: Path, tol: float, plot_path: Path | None) -> None:
    df = load_run_csv(csv_path)
    sp = float(df["setpoint_rpm"].iloc[-1])
    sp_arg = sp if sp > 0 else None
    m = compute_transient_metrics(df["t_s"].to_numpy(), df["filt_rpm"].to_numpy(), sp_arg, tol)

    tp_str = f"{m['tp']:.3f}" if m["tp"] is not None else "—"
    print("\n=== HASIL ANALISIS PENGUJIAN HARDWARE ===")
    print(f"File: {csv_path}")
    print("| y_ss (RPM) | Td (s) | Tr (s) | Tp (s) | Ts (s) | Mp (%) | ess (%) |")
    print("|---:|---:|---:|---:|---:|---:|---:|")
    print(
        f"| {m['y_ss']:.2f} | {m['td']:.3f} | {m['tr']:.3f} | {tp_str} | "
        f"{m['ts']:.3f} | {m['mp']:.2f} | {m['e_ss']:.2f} |"
    )

    if plot_path:
        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(10, 4.8), dpi=300)
        if sp > 0:
            ax.axhspan((1 - tol) * sp, (1 + tol) * sp, color="#10B981", alpha=0.14,
                       label=f"Pita ±{int(tol*100)}%")
            ax.axhline(sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({sp:.0f} RPM)")
        ax.plot(df["t_s"], df["raw_rpm"], color="#94A3B8", linewidth=1.0, alpha=0.65, label="RPM Mentah")
        ax.plot(df["t_s"], df["filt_rpm"], color="#2563EB", linewidth=2.1, label="RPM Terfilter (EMA)")
        ax.set_title(f"Step Response Hardware: {csv_path.stem}", fontsize=11.5, fontweight="bold")
        ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.5)
        plt.tight_layout()
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik tersimpan ke: {plot_path}")


def compare_runs(csv_paths: list[Path], labels: list[str] | None, tol: float, plot_path: Path | None) -> None:
    if labels and len(labels) != len(csv_paths):
        raise ValueError("Jumlah --labels harus sama dengan jumlah file CSV.")
    use_labels = labels if labels else [p.stem for p in csv_paths]

    print("\n=== TABEL PERBANDINGAN STEP RESPONSE HARDWARE (Subbab 3.3.2) ===")
    print("| Variasi | y_ss (RPM) | Td (s) | Tr (s) | Tp (s) | Ts (s) | Mp (%) | ess (%) |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|")

    fig, ax = plt.subplots(figsize=(11, 5.5), dpi=300) if plot_path else (None, None)
    colors = ["#64748B", "#F59E0B", "#DC2626", "#059669", "#7C3AED", "#2563EB"]

    ref_sp = None
    for idx, (path, lbl) in enumerate(zip(csv_paths, use_labels)):
        df = load_run_csv(path)
        sp = float(df["setpoint_rpm"].iloc[-1])
        if sp > 0 and ref_sp is None:
            ref_sp = sp
        m = compute_transient_metrics(df["t_s"].to_numpy(), df["filt_rpm"].to_numpy(), sp if sp > 0 else None, tol)
        tp_str = f"{m['tp']:.3f}" if m["tp"] is not None else "—"
        print(
            f"| {lbl} | {m['y_ss']:.2f} | {m['td']:.3f} | {m['tr']:.3f} | {tp_str} | "
            f"{m['ts']:.3f} | {m['mp']:.2f} | {m['e_ss']:.2f} |"
        )
        if ax is not None:
            ax.plot(df["t_s"], df["filt_rpm"], color=colors[idx % len(colors)], linewidth=2.0, label=lbl)

    if fig is not None and ax is not None and plot_path is not None:
        if ref_sp:
            ax.axhspan((1 - tol) * ref_sp, (1 + tol) * ref_sp, color="#10B981", alpha=0.12,
                       label=f"Pita ±{int(tol*100)}%")
            ax.axhline(ref_sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({ref_sp:.0f} RPM)")
        ax.set_title("Perbandingan Step Response Hardware (Subbab 3.3)", fontsize=12, fontweight="bold")
        ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.5)
        plt.tight_layout()
        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik perbandingan tersimpan ke: {plot_path}")


def repeatability_report(csv_paths: list[Path], tol: float) -> None:
    if len(csv_paths) < 5:
        print(f"PERINGATAN: Rubrik mensyaratkan N >= 5 pengujian (saat ini N = {len(csv_paths)}).")

    ts_list, mp_list, ess_list = [], [], []
    print("\n=== UJI KONSISTENSI / REPEATABILITY (Subbab 3.4) ===")
    print("| Pengujian Ke- | Settling Time (Ts) [s] | Overshoot (Mp) [%] | Steady-State Error (ess) [%] |")
    print("|---|---:|---:|---:|")

    for i, path in enumerate(csv_paths, start=1):
        df = load_run_csv(path)
        sp = float(df["setpoint_rpm"].iloc[-1])
        m = compute_transient_metrics(df["t_s"].to_numpy(), df["filt_rpm"].to_numpy(), sp if sp > 0 else None, tol)
        ts_list.append(m["ts"])
        mp_list.append(m["mp"])
        ess_list.append(m["e_ss"])
        print(f"| Pengujian {i} ({path.name}) | {m['ts']:.3f} | {m['mp']:.2f} | {m['e_ss']:.2f} |")

    ddof = 1 if len(csv_paths) > 1 else 0
    print(
        f"| **Rata-rata ($\\mu$)** | **{np.mean(ts_list):.3f}** | "
        f"**{np.mean(mp_list):.2f}** | **{np.mean(ess_list):.2f}** |"
    )
    print(
        f"| **Standar Deviasi ($\\sigma$)** | **{np.std(ts_list, ddof=ddof):.3f}** | "
        f"**{np.std(mp_list, ddof=ddof):.2f}** | **{np.std(ess_list, ddof=ddof):.2f}** |"
    )


def disturbance_report(csv_path: Path, t_dist: float, tol: float, plot_path: Path | None) -> None:
    df = load_run_csv(csv_path)
    sp = float(df["setpoint_rpm"].iloc[-1])
    dm = compute_disturbance_metrics(df["t_s"].to_numpy(), df["filt_rpm"].to_numpy(), sp, t_dist, tol)

    rec_str = f"{dm['recovery_time']:.3f} detik" if not math.isnan(dm["recovery_time"]) else "Belum pulih"
    print("\n=== HASIL UJI KETAHANAN GANGGUAN (Subbab 3.5) ===")
    print(f"- Waktu Gangguan (t_dist)    : {t_dist:.2f} detik")
    print(f"- Waktu Pemulihan (Recovery) : {rec_str}")
    print(f"- Penyimpangan Maksimum      : {dm['max_dev_pct']:.2f} % (pada t = {dm['t_worst']:.2f} s, {dm['y_worst']:.1f} RPM)")

    if plot_path:
        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(10.5, 4.8), dpi=300)
        ax.axhspan((1 - tol) * sp, (1 + tol) * sp, color="#10B981", alpha=0.14,
                   label=f"Pita Toleransi ±{int(tol*100)}%")
        ax.axhline(sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({sp:.0f} RPM)")
        ax.axvline(t_dist, color="#DC2626", linestyle=":", linewidth=1.6, label=f"Gangguan Diberikan (t={t_dist:.2f} s)")
        if not math.isnan(dm["recovery_time"]):
            ax.axvline(dm["t_recovered"], color="#059669", linestyle=":", linewidth=1.6,
                       label=f"Pulih (t={dm['t_recovered']:.2f} s, Δt={dm['recovery_time']:.2f} s)")
        ax.plot(df["t_s"], df["filt_rpm"], color="#2563EB", linewidth=2.1, label="Kecepatan Aktual (EMA)")
        ax.set_title("Respons Uji Ketahanan Gangguan Mekanik (Disturbance Rejection)", fontsize=11.5, fontweight="bold")
        ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.3)
        plt.tight_layout()
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik gangguan tersimpan ke: {plot_path}")


# ==============================================================================
# 4. SELF-TEST INTERNAL (TIDAK MENYIMPAN DATA FIKTIF)
# ==============================================================================
def run_self_test() -> None:
    """Verifikasi algoritma perhitungan metrik menggunakan kurva sintetis di memori."""
    t = np.linspace(0.0, 2.0, 101)
    # Kurva orde-1 eksak: y(t) = 120 * (1 - exp(-t / 0.15))
    y = 120.0 * (1.0 - np.exp(-t / 0.15))
    m = compute_transient_metrics(t, y, setpoint_rpm=120.0, tol=0.02)
    assert abs(m["y_ss"] - 120.0) < 0.05, f"y_ss salah: {m['y_ss']}"
    assert abs(m["mp"]) < 0.1, f"Mp orde-1 harus ~0: {m['mp']}"
    assert m["e_ss"] < 0.05, f"ess harus ~0: {m['e_ss']}"
    assert 0.55 <= m["ts"] <= 0.65, f"Ts orde-1 (4*tau~0.60s) di luar rentang: {m['ts']}"

    # Uji gangguan sintetis pada t_dist = 1.0 s
    y_dist = np.full_like(t, 120.0)
    mask_drop = (t >= 1.0) & (t < 1.3)
    y_dist[mask_drop] = 90.0  # turun 25% selama 0.30 s, lalu kembali ke 120 RPM pada t=1.30 s
    dm = compute_disturbance_metrics(t, y_dist, setpoint_rpm=120.0, t_dist=1.0, tol=0.02)
    assert abs(dm["max_dev_pct"] - 25.0) < 1e-6, f"Deviasi gangguan salah: {dm['max_dev_pct']}"
    assert abs(dm["recovery_time"] - 0.30) < 0.025, f"Recovery time salah: {dm['recovery_time']}"

    # Uji statistik sampel (ddof=1)
    vals = np.array([0.24, 0.25, 0.26, 0.25, 0.25])
    assert abs(np.mean(vals) - 0.25) < 1e-9
    assert abs(np.std(vals, ddof=1) - math.sqrt(0.0002 / 4)) < 1e-9

    print("SELF-TEST PASSED: Seluruh fungsi metrik transien, gangguan, dan statistik valid.")


# ==============================================================================
# 5. CLI ENTRYPOINT
# ==============================================================================
def main() -> None:
    parser = argparse.ArgumentParser(
        description="Logger Serial & Pengolah Data Pengujian Hardware PID (Tahap 2)"
    )
    parser.add_argument("--list-ports", action="store_true", help="Tampilkan port COM yang tersedia")
    parser.add_argument("--record", metavar="PORT", help="Rekam data CSV dari port COM Arduino (mis. COM3)")
    parser.add_argument("--cmd", help="Perintah serial awal (pisah dengan ';' jika banyak, mis. 'GAIN 0.20 0 0; PID 120')")
    parser.add_argument("--duration", type=float, default=5.0, help="Durasi perekaman [detik] (default: 5.0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate serial (default: 115200)")
    parser.add_argument("--out", type=Path, help="Path file CSV output untuk --record")

    parser.add_argument("--analyze", type=Path, help="Analisis satu file CSV pengujian")
    parser.add_argument("--compare", nargs="+", type=Path, help="Bandingkan beberapa file CSV pengujian")
    parser.add_argument("--labels", nargs="+", help="Label legenda untuk mode --compare")
    parser.add_argument("--repeatability", nargs="+", type=Path, help="Hitung mu & sigma dari N>=5 file CSV")
    parser.add_argument("--disturbance", type=Path, help="Analisis uji gangguan mekanik dari satu file CSV")
    parser.add_argument("--t-dist", type=float, help="Waktu mulai gangguan [detik] untuk mode --disturbance")
    parser.add_argument("--tol", type=float, default=0.02, help="Pita toleransi settling/recovery (default: 0.02)")
    parser.add_argument("--plot", type=Path, help="Path output gambar PNG 300 DPI")
    parser.add_argument("--self-test", action="store_true", help="Jalankan uji unit internal")

    args = parser.parse_args()

    if args.self_test:
        run_self_test()
    elif args.list_ports:
        list_serial_ports()
    elif args.record:
        if not args.out:
            parser.error("--record membutuhkan --out <path_file.csv>")
        record_serial_csv(args.record, args.out, args.cmd, args.duration, args.baud)
    elif args.analyze:
        analyze_single_run(args.analyze, args.tol, args.plot)
    elif args.compare:
        compare_runs(args.compare, args.labels, args.tol, args.plot)
    elif args.repeatability:
        repeatability_report(args.repeatability, args.tol)
    elif args.disturbance:
        if args.t_dist is None:
            parser.error("--disturbance membutuhkan --t-dist <waktu_detik>")
        disturbance_report(args.disturbance, args.t_dist, args.tol, args.plot)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
