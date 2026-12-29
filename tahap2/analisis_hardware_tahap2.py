"""
Logger Serial & Pengolah Data Pengujian Hardware (Tahap 2)
Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3)

Fitur utama:
  1. --list-ports       : Cek daftar port COM Arduino yang tersedia
  2. --list-ble         : Pindai perangkat Bluetooth Low Energy (BLE) di sekitar
  3. --record           : Kirim perintah uji ke Arduino & simpan stream CSV via port COM
  4. --record-ble       : Kirim perintah uji ke Arduino & simpan stream CSV via BLE (HC-05 BLE/HM-10/JDY-31)
  5. --analyze          : Hitung Td, Tr, Tp, Ts, Mp, ess dari satu file CSV pengujian
  6. --compare          : Bandingkan Open-Loop + variasi tuning PID (Gambar 3.6 & Tabel 3.3.2)
  7. --repeatability    : Hitung rata-rata (mu) & standar deviasi (sigma) uji repetisi N >= 5 (Subbab 3.4)
  8. --disturbance      : Hitung Recovery Time & penyimpangan maksimum uji gangguan (Subbab 3.5 & Gambar 3.7)
  9. --self-test        : Uji unit internal pada data sintetis di memori (tanpa menulis file data)
"""

from __future__ import annotations

import argparse
import asyncio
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
# 1. SERIAL PORT, TELEMETRI CSV & DATA RECORDING
# ==============================================================================
CSV_HEADER = ["time_ms", "mode", "setpoint_rpm", "raw_rpm", "filt_rpm", "u_volts", "pwm"]
LIN_CSV_HEADER = ["duty_pct", "pwm", "v_eff_est", "avg_rpm"]


def parse_linearity_line(raw_line: str) -> list[str] | None:
    """Mem-parsing baris '# LIN_RESULT,<duty_pct>,<pwm>,<v_eff_est>,<avg_rpm>'."""
    line = raw_line.strip()
    prefix = "# LIN_RESULT,"
    if not line.startswith(prefix):
        return None
    parts = [p.strip() for p in line[len(prefix) :].split(",")]
    if len(parts) != 4:
        return None
    try:
        float(parts[0])
        int(float(parts[1]))
        float(parts[2])
        float(parts[3])
    except ValueError:
        return None
    return parts


def parse_telemetry_line(raw_line: str) -> tuple[str, list[str] | None]:
    """Mengklasifikasikan satu baris telemetri Serial/BLE."""
    line = raw_line.strip()
    if not line:
        return ("ignore", None)
    if line.startswith("#"):
        return ("comment", None)
    if line.startswith("time_ms,"):
        return ("header", None)

    parts = line.split(",")
    if len(parts) == 7:
        try:
            float(parts[0])
            float(parts[4])
            return ("row", parts)
        except ValueError:
            return ("ignore", None)
    return ("ignore", None)


class BleLineAssembler:
    """Merakit potongan chunk notifikasi BLE (MTU 20 byte) menjadi baris utuh."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes | bytearray) -> list[str]:
        self._buf.extend(chunk)
        lines: list[str] = []
        while True:
            idx = self._buf.find(b"\n")
            if idx == -1:
                break
            raw = bytes(self._buf[:idx]).rstrip(b"\r")
            del self._buf[: idx + 1]
            lines.append(raw.decode("utf-8", errors="ignore"))
        return lines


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

    with serial.Serial(port, baudrate=baud, timeout=0.2) as ser:
        # Arduino Uno auto-reset saat DTR aktif; tunggu bootloader & banner startup BT selesai
        time.sleep(2.8)
        ser.reset_input_buffer()

        if cmd:
            for subcmd in cmd.split(";"):
                subcmd = subcmd.strip()
                if subcmd:
                    ser.write((subcmd + "\n").encode("ascii"))
                    ser.flush()
                    time.sleep(0.25 if subcmd.upper().startswith("BT") else 0.12)

        t_start = time.monotonic()
        while (time.monotonic() - t_start) < duration:
            raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
            kind, parts = parse_telemetry_line(raw_line)
            if kind == "comment":
                print(raw_line)
            elif kind == "row" and parts is not None:
                rows.append(parts)

        # Hentikan motor secara aman setelah durasi selesai
        ser.write(b"STOP\n")
        ser.flush()

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        writer.writerows(rows)

    print(f"Terekam {len(rows)} baris data ke: {out_csv}")
    return len(rows)


def record_linearity_serial(
    port: str,
    out_csv: Path,
    baud: int = 115200,
    timeout: float = 30.0,
    motor_cmd: str | None = None,
    disable_bt: bool = True,
) -> int:
    """Menjalankan perintah LIN melalui port COM dan menyimpan hasil sweep ke CSV."""
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    rows: list[list[str]] = []

    with serial.Serial(port, baudrate=baud, timeout=0.2) as ser:
        time.sleep(2.8)
        ser.reset_input_buffer()
        try:
            init_cmds: list[str] = []
            if disable_bt:
                init_cmds.append("BT 0")
            if motor_cmd:
                init_cmds.extend(c.strip() for c in motor_cmd.split(";") if c.strip())
            init_cmds.append("LIN")

            for subcmd in init_cmds:
                ser.write((subcmd + "\n").encode("ascii"))
                ser.flush()
                time.sleep(0.25 if subcmd.upper().startswith("BT") else 0.12)

            t_start = time.monotonic()
            while (time.monotonic() - t_start) < timeout:
                raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
                if not raw_line:
                    continue
                if raw_line.startswith("#"):
                    print(raw_line)
                parsed = parse_linearity_line(raw_line)
                if parsed is not None:
                    rows.append(parsed)
                if "# LINEARITY_SWEEP_DONE" in raw_line:
                    break
        finally:
            try:
                ser.write(b"STOP\n")
                ser.flush()
            except Exception:
                pass

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(LIN_CSV_HEADER)
        writer.writerows(rows)

    print(f"Terekam {len(rows)} level linearitas ke: {out_csv}")
    return len(rows)


# ==============================================================================
# 1B. BLUETOOTH LOW ENERGY (BLE) SCANNING & RECORDING
# ==============================================================================
# Profil UUID UART BLE umum: (service_uuid, notify_uuids, write_uuids)
_BLE_UART_PROFILES = (
    (
        "0000ffe0-0000-1000-8000-00805f9b34fb",  # HM-10 / JDY-31 / DX-BT24 / BT04 / HC-05 BLE
        ("0000ffe1-0000-1000-8000-00805f9b34fb",),
        ("0000ffe1-0000-1000-8000-00805f9b34fb", "0000ffe2-0000-1000-8000-00805f9b34fb"),
    ),
    (
        "0000fff0-0000-1000-8000-00805f9b34fb",  # Alternate JDY / FFF0 UART clones
        ("0000fff1-0000-1000-8000-00805f9b34fb",),
        ("0000fff2-0000-1000-8000-00805f9b34fb", "0000fff1-0000-1000-8000-00805f9b34fb"),
    ),
    (
        "6e400001-b5a3-f393-e0a9-e50e24dcca9e",  # Nordic UART Service (NUS)
        ("6e400003-b5a3-f393-e0a9-e50e24dcca9e",),
        ("6e400002-b5a3-f393-e0a9-e50e24dcca9e",),
    ),
)
_STD_BLE_SERVICE_PREFIXES = ("00001800-", "00001801-", "0000180a-")


def _import_bleak():
    try:
        from bleak import BleakClient, BleakScanner
        return BleakClient, BleakScanner
    except ImportError as exc:
        raise RuntimeError(
            "Pustaka 'bleak' belum terpasang. Pasang dengan: python -m pip install bleak"
        ) from exc


def _select_ble_uart_chars(services):
    """Mencari pasangan karakteristik GATT (rx_notify, tx_write) untuk BLE UART."""
    svc_map = {str(s.uuid).lower(): s for s in services}

    for svc_uuid, rx_candidates, tx_candidates in _BLE_UART_PROFILES:
        svc = svc_map.get(svc_uuid)
        if not svc:
            continue
        char_map = {str(c.uuid).lower(): c for c in svc.characteristics}
        rx_char = None
        tx_char = None
        for u in rx_candidates:
            c = char_map.get(u)
            if c and ("notify" in c.properties or "indicate" in c.properties):
                rx_char = c
                break
        for u in tx_candidates:
            c = char_map.get(u)
            if c and ("write-without-response" in c.properties or "write" in c.properties):
                tx_char = c
                break
        if rx_char is not None and tx_char is not None:
            return rx_char, tx_char

    # Fallback: cari pada service non-standar
    rx_char = None
    tx_char = None
    for s in services:
        su = str(s.uuid).lower()
        if su.startswith(_STD_BLE_SERVICE_PREFIXES):
            continue
        for c in s.characteristics:
            props = c.properties
            if rx_char is None and ("notify" in props or "indicate" in props):
                rx_char = c
            if tx_char is None and ("write-without-response" in props or "write" in props):
                tx_char = c
        if rx_char is not None and tx_char is not None:
            return rx_char, tx_char

    discovered = []
    for s in services:
        chars = [f"{c.uuid} ({','.join(c.properties)})" for c in s.characteristics]
        discovered.append(f"  - Service {s.uuid}: " + "; ".join(chars))
    detail = "\n".join(discovered) if discovered else "  (tidak ada service terdeteksi)"
    raise RuntimeError(
        "Karakteristik BLE UART (notify/write) tidak ditemukan. Service tersedia:\n" + detail
    )


async def _list_ble_devices_async(timeout: float) -> None:
    _, BleakScanner = _import_bleak()
    results = await BleakScanner.discover(timeout=timeout, return_adv=True)
    if not results:
        print("Tidak ada perangkat BLE terdeteksi.")
        return

    items = sorted(results.values(), key=lambda pair: pair[1].rssi, reverse=True)
    print("Perangkat BLE Terdeteksi:")
    for dev, adv in items:
        name = dev.name or adv.local_name or "(tanpa nama)"
        print(f"  - {name}: {dev.address} [RSSI {adv.rssi} dBm]")


def list_ble_devices(timeout: float = 5.0) -> None:
    asyncio.run(_list_ble_devices_async(timeout))


async def _record_ble_csv_async(
    target: str,
    out_csv: Path,
    cmd: str | None,
    duration: float,
    scan_timeout: float,
) -> int:
    BleakClient, BleakScanner = _import_bleak()
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    print(f"Memindai perangkat BLE '{target}' (timeout {scan_timeout:.1f} s)...")
    devices = await BleakScanner.discover(timeout=scan_timeout)

    target_l = target.strip().lower()
    device = None
    # 1) Cocokkan alamat MAC persis
    for d in devices:
        if d.address.lower() == target_l:
            device = d
            break
    # 2) Cocokkan nama persis
    if device is None:
        for d in devices:
            if (d.name or "").strip().lower() == target_l:
                device = d
                break
    # 3) Cocokkan substring nama
    if device is None:
        for d in devices:
            if target_l in (d.name or "").strip().lower():
                device = d
                break

    if device is None:
        raise RuntimeError(
            f"Perangkat BLE '{target}' tidak ditemukan. "
            "Pastikan modul menyala dan sudah terputus (disconnected) dari aplikasi terminal HP."
        )

    rows: list[list[str]] = []
    ack_event = asyncio.Event()
    stopped_event = asyncio.Event()
    assembler = BleLineAssembler()

    def on_notify(_sender, data: bytearray) -> None:
        for raw_line in assembler.feed(data):
            kind, parts = parse_telemetry_line(raw_line)
            if kind == "comment":
                print(raw_line)
                ack_event.set()
                if "# STOPPED" in raw_line:
                    stopped_event.set()
            elif kind == "row" and parts is not None:
                rows.append(parts)

    async with BleakClient(device) as client:
        rx_char, tx_char = _select_ble_uart_chars(client.services)
        print(
            f"Terhubung ke {device.name or '(tanpa nama)'} [{device.address}] "
            f"(RX={rx_char.uuid}, TX={tx_char.uuid})"
        )
        use_response = "write-without-response" not in tx_char.properties

        async def send_ble_text(text: str) -> None:
            payload = text.encode("ascii")
            for i in range(0, len(payload), 20):
                await client.write_gatt_char(tx_char, payload[i : i + 20], response=use_response)
                if i + 20 < len(payload):
                    await asyncio.sleep(0.05)

        await client.start_notify(rx_char, on_notify)
        try:
            await asyncio.sleep(0.2)
            if cmd:
                subcmds = [s.strip() for s in cmd.split(";") if s.strip()]
                for idx, subcmd in enumerate(subcmds):
                    ack_event.clear()
                    await send_ble_text(subcmd + "\n")
                    if idx < len(subcmds) - 1:
                        try:
                            await asyncio.wait_for(ack_event.wait(), timeout=0.5)
                            await asyncio.sleep(0.08)
                        except asyncio.TimeoutError:
                            await asyncio.sleep(0.15)

            await asyncio.sleep(duration)
        finally:
            try:
                if client.is_connected:
                    stopped_event.clear()
                    for _ in range(4):
                        await send_ble_text("\nSTOP\n")
                        try:
                            await asyncio.wait_for(stopped_event.wait(), timeout=0.30)
                            break
                        except asyncio.TimeoutError:
                            continue
                    await client.stop_notify(rx_char)
            except Exception:
                pass

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        writer.writerows(rows)

    print(f"Terekam {len(rows)} baris data BLE ke: {out_csv}")
    return len(rows)


def record_ble_csv(
    target: str,
    out_csv: Path,
    cmd: str | None = None,
    duration: float = 5.0,
    scan_timeout: float = 6.0,
) -> int:
    return asyncio.run(_record_ble_csv_async(target, out_csv, cmd, duration, scan_timeout))


async def _record_linearity_ble_async(
    target: str,
    out_csv: Path,
    scan_timeout: float,
    timeout: float,
    motor_cmd: str | None,
) -> int:
    BleakClient, BleakScanner = _import_bleak()
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    print(f"Memindai perangkat BLE '{target}' (timeout {scan_timeout:.1f} s)...")
    devices = await BleakScanner.discover(timeout=scan_timeout)

    target_l = target.strip().lower()
    device = None
    for d in devices:
        if d.address.lower() == target_l:
            device = d
            break
    if device is None:
        for d in devices:
            if (d.name or "").strip().lower() == target_l:
                device = d
                break
    if device is None:
        for d in devices:
            if target_l in (d.name or "").strip().lower():
                device = d
                break

    if device is None:
        raise RuntimeError(
            f"Perangkat BLE '{target}' tidak ditemukan. "
            "Pastikan modul menyala dan sudah terputus (disconnected) dari aplikasi terminal HP."
        )

    rows: list[list[str]] = []
    ack_event = asyncio.Event()
    done_event = asyncio.Event()
    assembler = BleLineAssembler()

    def on_notify(_sender, data: bytearray) -> None:
        for raw_line in assembler.feed(data):
            if raw_line.startswith("#"):
                print(raw_line)
                ack_event.set()
            parsed = parse_linearity_line(raw_line)
            if parsed is not None:
                rows.append(parsed)
            if "# LINEARITY_SWEEP_DONE" in raw_line:
                done_event.set()

    async with BleakClient(device) as client:
        rx_char, tx_char = _select_ble_uart_chars(client.services)
        print(
            f"Terhubung ke {device.name or '(tanpa nama)'} [{device.address}] "
            f"(RX={rx_char.uuid}, TX={tx_char.uuid})"
        )
        use_response = "write-without-response" not in tx_char.properties

        async def send_ble_text(text: str) -> None:
            payload = text.encode("ascii")
            for i in range(0, len(payload), 20):
                await client.write_gatt_char(tx_char, payload[i : i + 20], response=use_response)
                if i + 20 < len(payload):
                    await asyncio.sleep(0.05)

        await client.start_notify(rx_char, on_notify)
        try:
            await asyncio.sleep(0.2)
            if motor_cmd:
                subcmds = [s.strip() for s in motor_cmd.split(";") if s.strip()]
                for subcmd in subcmds:
                    ack_event.clear()
                    await send_ble_text(subcmd + "\n")
                    try:
                        await asyncio.wait_for(ack_event.wait(), timeout=0.5)
                        await asyncio.sleep(0.08)
                    except asyncio.TimeoutError:
                        await asyncio.sleep(0.15)
            await send_ble_text("LIN\n")

            try:
                await asyncio.wait_for(done_event.wait(), timeout=timeout)
            except asyncio.TimeoutError:
                print(f"PERINGATAN: Timeout ({timeout:.1f} s) menunggu LINEARITY_SWEEP_DONE.")
        finally:
            try:
                if client.is_connected:
                    await send_ble_text("\nSTOP\n")
                    await asyncio.sleep(0.15)
                    await client.stop_notify(rx_char)
            except Exception:
                pass

    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(LIN_CSV_HEADER)
        writer.writerows(rows)

    print(f"Terekam {len(rows)} level linearitas BLE ke: {out_csv}")
    return len(rows)


def record_linearity_ble(
    target: str,
    out_csv: Path,
    scan_timeout: float = 6.0,
    timeout: float = 32.0,
    motor_cmd: str | None = None,
) -> int:
    return asyncio.run(_record_linearity_ble_async(target, out_csv, scan_timeout, timeout, motor_cmd))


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
    dwell_s: float = 0.50,
) -> dict:
    """Menghitung Td, Tr, Tp, Ts (pita +-tol terhadap y_ss, dwell kontinu >= dwell_s), Mp, dan e_ss."""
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
    inside = (y_rpm >= band_low) & (y_rpm <= band_high)
    if dwell_s > 0.0 and (t_s[-1] - t_s[0]) >= dwell_s:
        ts = float(t_s[-1])
        i = 0
        n = len(t_s)
        while i < n:
            if inside[i]:
                j = i
                while j < n and inside[j]:
                    if (t_s[j] - t_s[i]) >= dwell_s:
                        ts = float(t_s[i])
                        break
                    j += 1
                if ts < float(t_s[-1]):
                    break
                i = j + 1
            else:
                i += 1
    else:
        outside = np.where(~inside)[0]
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
def _get_control_volts(df: pd.DataFrame) -> pd.Series | None:
    """Mengambil sinyal tegangan efektif kontroler (V), atau mengonversi dari PWM."""
    if "u_volts" in df.columns:
        return df["u_volts"].astype(float)
    if "pwm" in df.columns:
        return df["pwm"].astype(float) * (6.0 / 255.0)
    return None


def _configure_control_axis(ax2, legend_loc: str = "lower right") -> None:
    """Mengonfigurasi subplot sinyal kendali dengan sumbu ganda Tegangan [V] dan PWM."""
    ax2.axhline(6.0, color="#B91C1C", linestyle="--", linewidth=1.2, label="Batas Saturasi (6.0 V / PWM 255)")
    ax2.set_ylabel("Tegangan Aktuator [V]", fontsize=10, fontweight="bold")
    ax2.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
    ax2.set_ylim(-0.3, 6.7)
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc=legend_loc, fontsize=8.3)

    ax2_pwm = ax2.twinx()
    ax2_pwm.set_ylabel("PWM [0–255]", fontsize=10, fontweight="bold")
    ax2_pwm.set_ylim(-0.3 * 255.0 / 6.0, 6.7 * 255.0 / 6.0)
    ax2_pwm.set_yticks([0, 64, 128, 191, 255])


def analyze_single_run(csv_path: Path, tol: float, plot_path: Path | None, show_control: bool = True) -> None:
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
        u_series = _get_control_volts(df) if show_control else None
        if u_series is not None:
            fig, (ax, ax2) = plt.subplots(
                2, 1, figsize=(10.5, 6.8), dpi=300, sharex=True,
                gridspec_kw={"height_ratios": [1.55, 1.0]},
            )
        else:
            fig, ax = plt.subplots(figsize=(10, 4.8), dpi=300)
            ax2 = None

        if sp > 0:
            ax.axhspan((1 - tol) * sp, (1 + tol) * sp, color="#10B981", alpha=0.14,
                       label=f"Pita ±{int(tol*100)}%")
            ax.axhline(sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({sp:.0f} RPM)")
        ax.plot(df["t_s"], df["raw_rpm"], color="#94A3B8", linewidth=1.0, alpha=0.65, label="RPM Mentah")
        ax.plot(df["t_s"], df["filt_rpm"], color="#2563EB", linewidth=2.1, label="RPM Terfilter (EMA)")
        ax.set_title(f"Step Response Hardware: {csv_path.stem}", fontsize=11.5, fontweight="bold")
        if ax2 is None:
            ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.5)

        if ax2 is not None and u_series is not None:
            ax2.step(df["t_s"], u_series, where="post", color="#EA580C", linewidth=1.9,
                     label="Sinyal Kendali u(t) / PWM")
            _configure_control_axis(ax2)

        plt.tight_layout()
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik tersimpan ke: {plot_path}")


def compare_runs(
    csv_paths: list[Path],
    labels: list[str] | None,
    tol: float,
    plot_path: Path | None,
    show_control: bool = True,
) -> None:
    if labels and len(labels) != len(csv_paths):
        raise ValueError("Jumlah --labels harus sama dengan jumlah file CSV.")
    use_labels = labels if labels else [p.stem for p in csv_paths]
    dfs = [load_run_csv(p) for p in csv_paths]
    u_series_list = [_get_control_volts(df) for df in dfs]
    has_all_control = show_control and all(u is not None for u in u_series_list)

    print("\n=== TABEL PERBANDINGAN STEP RESPONSE HARDWARE (Subbab 3.3.2) ===")
    print("| Variasi | y_ss (RPM) | Td (s) | Tr (s) | Tp (s) | Ts (s) | Mp (%) | ess (%) |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|")

    if plot_path:
        if has_all_control:
            fig, (ax, ax2) = plt.subplots(
                2, 1, figsize=(11.0, 7.2), dpi=300, sharex=True,
                gridspec_kw={"height_ratios": [1.55, 1.0]},
            )
        else:
            fig, ax = plt.subplots(figsize=(11, 5.5), dpi=300)
            ax2 = None
    else:
        fig, ax, ax2 = None, None, None

    colors = ["#64748B", "#F59E0B", "#DC2626", "#059669", "#7C3AED", "#2563EB"]

    ref_sp = None
    for idx, (df, u_series, lbl) in enumerate(zip(dfs, u_series_list, use_labels)):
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
            color = colors[idx % len(colors)]
            ax.plot(df["t_s"], df["filt_rpm"], color=color, linewidth=2.0, label=lbl)
            if ax2 is not None and u_series is not None:
                ax2.step(df["t_s"], u_series, where="post", color=color, linewidth=1.8, label=lbl)

    if fig is not None and ax is not None and plot_path is not None:
        if ref_sp:
            ax.axhspan((1 - tol) * ref_sp, (1 + tol) * ref_sp, color="#10B981", alpha=0.12,
                       label=f"Pita ±{int(tol*100)}%")
            ax.axhline(ref_sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({ref_sp:.0f} RPM)")
        ax.set_title("Perbandingan Step Response Hardware (Subbab 3.3)", fontsize=12, fontweight="bold")
        if ax2 is None:
            ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.5)

        if ax2 is not None:
            _configure_control_axis(ax2, legend_loc="lower right")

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


def disturbance_report(
    csv_path: Path,
    t_dist: float,
    tol: float,
    plot_path: Path | None,
    show_control: bool = True,
) -> None:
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
        u_series = _get_control_volts(df) if show_control else None
        if u_series is not None:
            fig, (ax, ax2) = plt.subplots(
                2, 1, figsize=(10.5, 6.8), dpi=300, sharex=True,
                gridspec_kw={"height_ratios": [1.55, 1.0]},
            )
        else:
            fig, ax = plt.subplots(figsize=(10.5, 4.8), dpi=300)
            ax2 = None

        ax.axhspan((1 - tol) * sp, (1 + tol) * sp, color="#10B981", alpha=0.14,
                   label=f"Pita Toleransi ±{int(tol*100)}%")
        ax.axhline(sp, color="#0F172A", linestyle="--", linewidth=1.2, label=f"Setpoint ({sp:.0f} RPM)")
        ax.axvline(t_dist, color="#DC2626", linestyle=":", linewidth=1.6, label=f"Gangguan Diberikan (t={t_dist:.2f} s)")
        if not math.isnan(dm["recovery_time"]):
            ax.axvline(dm["t_recovered"], color="#059669", linestyle=":", linewidth=1.6,
                       label=f"Pulih (t={dm['t_recovered']:.2f} s, Δt={dm['recovery_time']:.2f} s)")
        ax.plot(df["t_s"], df["filt_rpm"], color="#2563EB", linewidth=2.1, label="Kecepatan Aktual (EMA)")
        ax.set_title("Respons Uji Ketahanan Gangguan Mekanik (Disturbance Rejection)", fontsize=11.5, fontweight="bold")
        if ax2 is None:
            ax.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar [RPM]", fontsize=10, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        ax.legend(loc="lower right", fontsize=8.3)

        if ax2 is not None and u_series is not None:
            ax2.axvline(t_dist, color="#DC2626", linestyle=":", linewidth=1.6)
            if not math.isnan(dm["recovery_time"]):
                ax2.axvline(dm["t_recovered"], color="#059669", linestyle=":", linewidth=1.6)
            ax2.step(df["t_s"], u_series, where="post", color="#EA580C", linewidth=1.9,
                     label="Sinyal Kendali u(t) / PWM")
            _configure_control_axis(ax2)

        plt.tight_layout()
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik gangguan tersimpan ke: {plot_path}")


# ==============================================================================
# 4. SELF-TEST INTERNAL (TIDAK MENYIMPAN DATA FIKTIF)
# ==============================================================================
def compute_linearity_regression(v_eff: np.ndarray, avg_rpm: np.ndarray) -> dict:
    """Menghitung regresi linear (slope K_aktual, intercept, R^2) pada titik aktif (RPM > 0)."""
    active = avg_rpm > 0.0
    n_active = int(np.sum(active))
    if n_active < 2:
        raise ValueError("Titik aktif (avg_rpm > 0) kurang dari 2 untuk regresi linear.")

    vx = v_eff[active].astype(float)
    ry = avg_rpm[active].astype(float)
    slope, intercept = np.polyfit(vx, ry, 1)
    y_pred = slope * vx + intercept
    ss_res = float(np.sum((ry - y_pred) ** 2))
    ss_tot = float(np.sum((ry - np.mean(ry)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0 else 1.0

    # Rasio K pada titik tegangan tertinggi sebagai pembanding sederhana terhadap Tahap 1
    idx_max = int(np.argmax(v_eff))
    k_ratio_max = float(avg_rpm[idx_max] / v_eff[idx_max]) if v_eff[idx_max] > 0 else float("nan")

    return {
        "slope": float(slope),
        "intercept": float(intercept),
        "r2": float(r2),
        "k_ratio_max": k_ratio_max,
        "active_mask": active,
    }


def analyze_linearity(csv_path: Path, plot_path: Path | None) -> None:
    """Menganalisis CSV uji linearitas (LIN) dan mencetak tabel Markdown + Gambar 3.4."""
    df = pd.read_csv(csv_path)
    required = set(LIN_CSV_HEADER)
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"Kolom wajib hilang di {csv_path}: {sorted(missing)}")

    df = df.sort_values("duty_pct").reset_index(drop=True)
    duty = df["duty_pct"].to_numpy(dtype=float)
    pwm = df["pwm"].to_numpy(dtype=int)
    v_eff = df["v_eff_est"].to_numpy(dtype=float)
    rpm = df["avg_rpm"].to_numpy(dtype=float)

    reg = compute_linearity_regression(v_eff, rpm)
    slope = reg["slope"]
    intercept = reg["intercept"]
    r2 = reg["r2"]
    active = reg["active_mask"]

    print("\n=== TABEL KARAKTERISTIK OPEN-LOOP / LINEARITAS (Subbab 3.2) ===")
    print("| Duty Cycle (%) | PWM | Tegangan Efektif Est. (V) | Output Terukur (RPM) | Catatan Zona |")
    print("|---:|---:|---:|---:|---|")

    for d_val, p_val, v_val, r_val in zip(duty, pwm, v_eff, rpm):
        if r_val <= 0.5:
            note = "Deadzone (motor belum berputar)"
        else:
            pred = slope * v_val + intercept
            err_rel = abs(r_val - pred) / max(pred, 1e-6) * 100.0
            if err_rel <= 8.0:
                note = "Linear"
            elif r_val < pred:
                note = "Mendekati saturasi / rugi gesekan"
            else:
                note = "Sedikit di atas garis linear"
        print(f"| {d_val:.0f} | {p_val} | {v_val:.2f} | {r_val:.2f} | {note} |")

    print(
        f"\nRegresi Linear (titik aktif): RPM = {slope:.2f} * V_eff + ({intercept:.2f}), "
        f"R^2 = {r2:.4f} | K_rasio(100%) = {reg['k_ratio_max']:.2f} RPM/V"
    )

    if plot_path:
        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(9.8, 5.2), dpi=300)

        # Arsir zona deadzone bila ada titik RPM ~= 0
        deadzone_idx = np.where(rpm <= 0.5)[0]
        if len(deadzone_idx) > 0:
            dz_end = float(duty[deadzone_idx[-1]])
            ax.axvspan(0.0, dz_end + 4.0, color="#FEE2E2", alpha=0.55, label=f"Zona Deadzone (≤ {dz_end:.0f}%)")

        # Garis regresi linear pada rentang titik aktif
        v_fit = np.linspace(float(np.min(v_eff[active])), float(np.max(v_eff[active])), 100)
        d_fit = (v_fit / 6.0) * 100.0
        r_fit = slope * v_fit + intercept
        ax.plot(
            d_fit, r_fit,
            color="#DC2626", linestyle="--", linewidth=1.8,
            label=f"Regresi Linear (R² = {r2:.4f})",
        )

        # Titik data aktual
        ax.plot(duty, rpm, color="#2563EB", linewidth=1.5, alpha=0.65, zorder=3)
        ax.scatter(duty, rpm, color="#1D4ED8", s=65, edgecolor="white", linewidth=1.0, zorder=4, label="Data Aktual (LIN)")

        y_max = float(np.max(rpm))
        y_offset = max(4.0, y_max * 0.04)
        for d_val, r_val in zip(duty, rpm):
            ax.text(
                d_val, r_val + y_offset, f"{r_val:.1f} RPM",
                ha="center", va="bottom", fontsize=8.0, fontweight="bold", color="#0F172A",
            )

        ax.set_title("Karakteristik Open-Loop: Duty Cycle PWM vs Kecepatan Putar (Subbab 3.2)", fontsize=11.5, fontweight="bold")
        ax.set_xlabel("Duty Cycle PWM [%]", fontsize=10, fontweight="bold")
        ax.set_ylabel("Kecepatan Putar Terukur [RPM]", fontsize=10, fontweight="bold")
        ax.set_xlim(0.0, 108.0)
        ax.set_ylim(-max(8.0, y_max * 0.06), max(220.0, y_max * 1.18))
        ax.set_xticks([0, 10, 25, 50, 75, 100])
        ax.grid(True, linestyle="--", alpha=0.4)

        # Sumbu X atas: Estimasi Tegangan Efektif [V] (0 - 6.0 V)
        ax_top = ax.twiny()
        ax_top.set_xlim(0.0, 108.0 * 6.0 / 100.0)
        ax_top.set_xticks([0.0, 0.6, 1.5, 3.0, 4.5, 6.0])
        ax_top.set_xlabel("Estimasi Tegangan Efektif Motor [V]", fontsize=9.8, fontweight="bold", labelpad=8)

        # Kotak info persamaan regresi
        sign = "+" if intercept >= 0 else "−"
        info_txt = (
            f"RPM = {slope:.2f}·V_eff {sign} {abs(intercept):.2f}\n"
            f"K_aktual = {slope:.2f} RPM/V\n"
            f"R² = {r2:.4f}"
        )
        ax.text(
            0.03, 0.94, info_txt,
            transform=ax.transAxes, ha="left", va="top", fontsize=8.5,
            bbox={"boxstyle": "round,pad=0.4", "facecolor": "#F8FAFC", "edgecolor": "#94A3B8", "alpha": 0.95},
        )
        ax.legend(loc="lower right", fontsize=8.4)

        plt.tight_layout()
        fig.savefig(plot_path, dpi=300, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        print(f"Grafik linearitas tersimpan ke: {plot_path}")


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

    # Uji perakitan baris BLE (chunk MTU 20 byte) & parser telemetri CSV
    assembler = BleLineAssembler()
    stream = (
        b"# START PID sp=120.0\r\n"
        b"time_ms,mode,setpoint_rpm,raw_rpm,filt_rpm,u_volts,pwm\r\n"
        b"120,2,120.0,128.98,67.76,4.134,176\r\n"
        b"bad,line\r\n"
        b"220,2,120.0,119.71,118.17,2.477,105\n"
    )
    parsed_kinds = []
    parsed_rows = []
    for i in range(0, len(stream), 20):
        for line in assembler.feed(stream[i : i + 20]):
            kind, parts = parse_telemetry_line(line)
            parsed_kinds.append(kind)
            if kind == "row" and parts is not None:
                parsed_rows.append(parts)
    assert parsed_kinds == ["comment", "header", "row", "ignore", "row"], f"Parser salah: {parsed_kinds}"
    assert parsed_rows[0][0] == "120" and parsed_rows[1][4] == "118.17", f"Baris BLE salah: {parsed_rows}"

    # Uji parser & regresi linearitas (LIN)
    lin_parsed = parse_linearity_line("# LIN_RESULT,50,128,3.01,98.40")
    assert lin_parsed == ["50", "128", "3.01", "98.40"], f"Parser LIN salah: {lin_parsed}"
    assert parse_linearity_line("# START LINEARITY_SWEEP") is None
    assert parse_linearity_line("# LIN_RESULT,50,128") is None

    v_syn = np.array([0.61, 1.51, 3.01, 4.49, 6.00])
    r_syn = np.array([0.0, 42.0, 96.0, 150.0, 204.0])
    reg_syn = compute_linearity_regression(v_syn, r_syn)
    assert reg_syn["r2"] > 0.999, f"R^2 sintetis tidak sesuai: {reg_syn['r2']}"
    assert abs(reg_syn["slope"] - 36.0) < 0.5, f"Slope sintetis tidak sesuai: {reg_syn['slope']}"

    print("SELF-TEST PASSED: Seluruh fungsi metrik transien, gangguan, statistik, parser BLE, dan linearitas valid.")


# ==============================================================================
# 5. CLI ENTRYPOINT
# ==============================================================================
def main() -> None:
    parser = argparse.ArgumentParser(
        description="Logger Serial & Pengolah Data Pengujian Hardware PID (Tahap 2)"
    )
    parser.add_argument("--list-ports", action="store_true", help="Tampilkan port COM yang tersedia")
    parser.add_argument("--list-ble", action="store_true", help="Pindai perangkat BLE yang tersedia")
    parser.add_argument("--record", metavar="PORT", help="Rekam data CSV dari port COM Arduino (mis. COM3)")
    parser.add_argument("--record-ble", metavar="NAME_OR_MAC", help="Rekam data CSV dari modul BLE (mis. 'HC-05')")
    parser.add_argument("--record-linearity", metavar="PORT", help="Jalankan sweep LIN via port COM dan simpan CSV")
    parser.add_argument("--record-linearity-ble", metavar="NAME_OR_MAC", help="Jalankan sweep LIN via BLE dan simpan CSV")
    parser.add_argument("--linearity-plot", type=Path, help="Analisis & cetak tabel linearitas dari file CSV LIN")
    parser.add_argument("--motor-cmd", help="Perintah opsional sebelum LIN (mis. 'MOTOR 3')")
    parser.add_argument("--lin-timeout", type=float, default=32.0, help="Timeout tunggu sweep LIN [detik] (default: 32.0)")
    parser.add_argument("--ble-timeout", type=float, default=6.0, help="Timeout scan BLE [detik] (default: 6.0)")
    parser.add_argument("--cmd", help="Perintah serial awal (pisah dengan ';' jika banyak, mis. 'GAIN 0.20 0 0; PID 120')")
    parser.add_argument("--duration", type=float, default=5.0, help="Durasi perekaman [detik] (default: 5.0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate serial (default: 115200)")
    parser.add_argument("--out", type=Path, help="Path file CSV output untuk --record / --record-ble")

    parser.add_argument("--analyze", type=Path, help="Analisis satu file CSV pengujian")
    parser.add_argument("--compare", nargs="+", type=Path, help="Bandingkan beberapa file CSV pengujian")
    parser.add_argument("--labels", nargs="+", help="Label legenda untuk mode --compare")
    parser.add_argument("--repeatability", nargs="+", type=Path, help="Hitung mu & sigma dari N>=5 file CSV")
    parser.add_argument("--disturbance", type=Path, help="Analisis uji gangguan mekanik dari satu file CSV")
    parser.add_argument("--t-dist", type=float, help="Waktu mulai gangguan [detik] untuk mode --disturbance")
    parser.add_argument("--tol", type=float, default=0.02, help="Pita toleransi settling/recovery (default: 0.02)")
    parser.add_argument("--plot", type=Path, help="Path output gambar PNG 300 DPI")
    parser.add_argument("--no-control", action="store_true", help="Sembunyikan subplot sinyal kendali (u_volts/PWM) pada grafik")
    parser.add_argument("--self-test", action="store_true", help="Jalankan uji unit internal")

    args = parser.parse_args()

    if args.self_test:
        run_self_test()
    elif args.list_ports:
        list_serial_ports()
    elif args.list_ble:
        list_ble_devices(args.ble_timeout)
    elif args.record:
        if not args.out:
            parser.error("--record membutuhkan --out <path_file.csv>")
        record_serial_csv(args.record, args.out, args.cmd, args.duration, args.baud)
    elif args.record_ble:
        if not args.out:
            parser.error("--record-ble membutuhkan --out <path_file.csv>")
        record_ble_csv(args.record_ble, args.out, args.cmd, args.duration, args.ble_timeout)
    elif args.record_linearity:
        if not args.out:
            parser.error("--record-linearity membutuhkan --out <path_file.csv>")
        record_linearity_serial(
            args.record_linearity, args.out, args.baud, args.lin_timeout, motor_cmd=args.motor_cmd
        )
    elif args.record_linearity_ble:
        if not args.out:
            parser.error("--record-linearity-ble membutuhkan --out <path_file.csv>")
        record_linearity_ble(
            args.record_linearity_ble, args.out, args.ble_timeout, args.lin_timeout, motor_cmd=args.motor_cmd
        )
    elif args.linearity_plot:
        analyze_linearity(args.linearity_plot, args.plot)
    elif args.analyze:
        analyze_single_run(args.analyze, args.tol, args.plot, show_control=not args.no_control)
    elif args.compare:
        compare_runs(args.compare, args.labels, args.tol, args.plot, show_control=not args.no_control)
    elif args.repeatability:
        repeatability_report(args.repeatability, args.tol)
    elif args.disturbance:
        if args.t_dist is None:
            parser.error("--disturbance membutuhkan --t-dist <waktu_detik>")
        disturbance_report(args.disturbance, args.t_dist, args.tol, args.plot, show_control=not args.no_control)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
