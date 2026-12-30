"""
Live Plotter Real-Time untuk Video Demo Kendali Kecepatan PID Motor DC TT (4WD)
Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3) - Tahap 2

Catatan:
  Skrip ini berdiri sendiri (self-contained) dan TIDAK mengimpor
  `analisis_hardware_tahap2.py` karena file tersebut memaksa backend `Agg`.

Mode sumber data (pilih salah satu):
  --port COM8      : USB Serial (default 115200 baud, otomatis kirim 'BT 0')
  --ble "HC-05"    : Bluetooth Low Energy (via bleak, otomatis kirim 'BT 1 80')
  --simulate       : Simulator lokal FOPDT + PID 50 Hz (tanpa hardware)
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import queue
import sys
import tempfile
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

# Backend Matplotlib harus dipilih sebelum mengimpor pyplot.
import matplotlib

if "--self-test" in sys.argv:
    matplotlib.use("Agg")
else:
    try:
        matplotlib.use("TkAgg")
    except Exception:
        pass

import matplotlib.animation as animation
import matplotlib.pyplot as plt
from matplotlib.widgets import Button
import numpy as np


# ==============================================================================
# 1. KONSTANTA TELEMETRI & PROFIL BLE UART
# ==============================================================================
CSV_HEADER = ["time_ms", "mode", "setpoint_rpm", "raw_rpm", "filt_rpm", "u_volts", "pwm"]
MODE_LABELS = {0: "IDLE", 1: "OPEN-LOOP", 2: "PID", 3: "LINEARITAS"}

# Profil UUID UART BLE umum: (service_uuid, notify_uuids, write_uuids)
_BLE_UART_PROFILES = (
    (
        "0000ffe0-0000-1000-8000-00805f9b34fb",  # HM-10 / JDY-31 / DX-BT24 / HC-05 BLE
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

# Tombol preset (label, perintah firmware, warna latar tombol, warna hover)
PRESET_BUTTONS = (
    ("Open-Loop (96)", "PWM 96", "#E2E8F0", "#CBD5E1"),
    ("Var 1: Hanya P", "GAIN 0.05 0 0; PID 120", "#FEF3C7", "#FDE68A"),
    ("Var 2: PI Osilasi", "GAIN 0.01 1.50 0; PID 120", "#FFEDD5", "#FED7AA"),
    ("Var 3: PID 120", "GAIN 0.035 0.28 0.001; PID 120", "#DCFCE7", "#BBF7D0"),
    ("PID Lantai 90", "GAIN 0.035 0.28 0.001; PID 90", "#DBEAFE", "#BFDBFE"),
    ("STOP", "STOP", "#FEE2E2", "#FECACA"),
    ("Clear", "__CLEAR__", "#F1F5F9", "#E2E8F0"),
)


# ==============================================================================
# 2. PARSER TELEMETRI & PERAKIT CHUNK BLE
# ==============================================================================
def parse_telemetry_line(
    raw_line: str,
) -> tuple[str, tuple[float, int, float, float, float, float, int] | None]:
    """Mem-parsing satu baris CSV/komentar dari USB Serial atau BLE."""
    line = raw_line.strip()
    if not line:
        return ("ignore", None)
    if line.startswith("#"):
        return ("comment", None)
    if line.startswith("time_ms,"):
        return ("header", None)

    parts = [p.strip() for p in line.split(",")]
    if len(parts) != 7:
        return ("ignore", None)
    try:
        t_ms = float(parts[0])
        mode = int(float(parts[1]))
        sp = float(parts[2])
        raw_rpm = float(parts[3])
        filt_rpm = float(parts[4])
        u_volts = float(parts[5])
        pwm = int(round(float(parts[6])))
        return ("row", (t_ms, mode, sp, raw_rpm, filt_rpm, u_volts, pwm))
    except ValueError:
        return ("ignore", None)


class BleLineAssembler:
    """Merakit potongan notifikasi BLE (MTU 20 byte) menjadi baris utuh."""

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


def _has_bt_command(cmd: str | None) -> bool:
    if not cmd:
        return False
    return any(part.strip().upper().startswith("BT") for part in cmd.split(";"))


def _split_commands(cmd: str | None) -> list[str]:
    if not cmd:
        return []
    return [part.strip() for part in cmd.split(";") if part.strip()]


# ==============================================================================
# 3. SIMULATOR FOPDT + PID (50 HZ) UNTUK PRATINJAU & PENGUJIAN
# ==============================================================================
class FopdtPidSimulator:
    """Simulator plant FOPDT (K=52.04, T=0.090, L=0.040) + PID diskrit untuk pratinjau.

    Catatan: pada model linear tanpa deadzone gesekan statis, delay efektif
    diset 0.040 s (bukan 0.150 s total start-up delay) agar respons ketiga
    preset tuning mencerminkan hasil hardware di laporan (P ~87 RPM, PI
    osilasi, PID optimal tunak di 120 RPM).
    """

    def __init__(
        self,
        k_gain: float = 52.04,
        tau: float = 0.090,
        dead_time: float = 0.040,
        dt: float = 0.02,
    ) -> None:
        self.k_gain = k_gain
        self.tau = tau
        self.dead_time = dead_time
        self.dt = dt
        self.v_min = 0.0
        self.v_max = 6.0
        self.ema_alpha = 0.35

        # Parameter default = PID Optimal laporan
        self.kp = 0.035
        self.ki = 0.28
        self.kd = 0.001

        self.mode = 0  # 0=IDLE, 1=OPEN_LOOP, 2=PID
        self.setpoint = 120.0
        self.open_loop_pwm = 0
        self.disturbance_rpm = 0.0

        self.delay_steps = max(1, int(round(self.dead_time / self.dt)))
        self.reset_run_state(full=True)

    def reset_run_state(self, full: bool = False) -> None:
        self.t_ms = 0
        self.integral = 0.0
        self.prev_filt = 0.0
        self.filt_rpm = 0.0
        self.last_u = 0.0
        self.last_pwm = 0
        self.disturbance_rpm = 0.0
        if full:
            self.plant_rpm = 0.0
            self.u_buffer: deque[float] = deque([0.0] * self.delay_steps, maxlen=self.delay_steps)

    def apply_command(self, raw_cmd: str) -> str:
        cmd = raw_cmd.strip()
        if not cmd:
            return ""
        parts = cmd.split()
        head = parts[0].upper()

        if head == "STOP":
            self.mode = 0
            self.open_loop_pwm = 0
            self.integral = 0.0
            self.last_u = 0.0
            self.last_pwm = 0
            self.disturbance_rpm = 0.0
            return "# STOPPED (sim)"

        if head == "GAIN" and len(parts) >= 4:
            self.kp = float(parts[1])
            self.ki = float(parts[2])
            self.kd = float(parts[3])
            return f"# GAIN kp={self.kp:.4f} ki={self.ki:.4f} kd={self.kd:.4f}"

        if head == "PWM" and len(parts) >= 2:
            self.open_loop_pwm = int(max(0, min(255, int(float(parts[1])))))
            self.mode = 1
            self.reset_run_state(full=False)
            return f"# START OPEN_LOOP pwm={self.open_loop_pwm}"

        if head == "PID":
            self.setpoint = float(parts[1]) if len(parts) >= 2 else 120.0
            self.mode = 2
            self.reset_run_state(full=False)
            return f"# START PID sp={self.setpoint:.1f}"

        if head == "DIST":
            val = float(parts[1]) if len(parts) >= 2 else 0.0
            self.disturbance_rpm = max(0.0, min(80.0, val))
            return f"# DIST rpm_drop={self.disturbance_rpm:.1f}"

        return f"# ACK {cmd}"

    def step(self) -> tuple[float, int, float, float, float, float, int]:
        self.t_ms += int(round(self.dt * 1000))

        # Respons kecepatan plant terhadap input yang tertunda dead-time L
        u_delayed = self.u_buffer[0]
        target_rpm = max(0.0, self.k_gain * u_delayed - self.disturbance_rpm)
        self.plant_rpm += (target_rpm - self.plant_rpm) * (self.dt / self.tau)
        self.plant_rpm = max(0.0, self.plant_rpm)

        # Tambah sedikit derau realistis saat motor berputar
        rng_noise = float(np.random.normal(0.0, 1.2)) if self.plant_rpm > 5.0 else 0.0
        raw_rpm = max(0.0, self.plant_rpm + rng_noise)
        self.filt_rpm = self.ema_alpha * raw_rpm + (1.0 - self.ema_alpha) * self.filt_rpm

        if self.mode == 1:
            pwm = self.open_loop_pwm
            u = (pwm / 255.0) * self.v_max
            sp = 0.0
        elif self.mode == 2:
            sp = self.setpoint
            err = sp - self.filt_rpm
            p_term = self.kp * err
            cand_i = self.integral + self.ki * err * self.dt
            d_term = -self.kd * (self.filt_rpm - self.prev_filt) / self.dt
            u_unsat = p_term + cand_i + d_term
            u = max(self.v_min, min(self.v_max, u_unsat))
            # Anti-windup clamping
            if (u == u_unsat) or (u == self.v_max and err < 0) or (u == self.v_min and err > 0):
                self.integral = cand_i
            pwm = int(round((u / self.v_max) * 255.0))
            pwm = max(0, min(255, pwm))
        else:
            sp = 0.0
            u = 0.0
            pwm = 0

        self.prev_filt = self.filt_rpm
        self.last_u = u
        self.last_pwm = pwm
        self.u_buffer.append(u)

        return (
            float(self.t_ms),
            int(self.mode),
            round(sp, 2),
            round(raw_rpm, 2),
            round(self.filt_rpm, 2),
            round(u, 3),
            int(pwm),
        )


# ==============================================================================
# 4. WORKER THREAD (USB SERIAL / BLE / SIMULATOR)
# ==============================================================================
def serial_worker(
    port: str,
    baud: int,
    initial_cmd: str | None,
    keep_bt: bool,
    duration: float | None,
    data_q: queue.Queue,
    cmd_q: queue.Queue,
    stop_event: threading.Event,
) -> None:
    try:
        import serial
    except ImportError as exc:
        data_q.put(("error", f"pyserial belum terpasang: {exc}"))
        return

    data_q.put(("status", f"Menghubungkan USB {port} ({baud} baud)..."))
    ser = None
    try:
        ser = serial.Serial(port, baudrate=baud, timeout=0.05)
        # Arduino Uno melakukan auto-reset saat port serial dibuka
        t_wait = time.monotonic() + 2.8
        while time.monotonic() < t_wait and not stop_event.is_set():
            time.sleep(0.05)
        if stop_event.is_set():
            return

        ser.reset_input_buffer()
        data_q.put(("status", f"Terhubung USB {port}"))

        startup_cmds: list[str] = []
        if not keep_bt and not _has_bt_command(initial_cmd):
            startup_cmds.append("BT 0")
        startup_cmds.extend(_split_commands(initial_cmd))

        for subcmd in startup_cmds:
            ser.write((subcmd + "\n").encode("ascii"))
            ser.flush()
            if subcmd.upper().startswith(("PID", "PWM", "LIN")):
                data_q.put(("reset", None))
            time.sleep(0.25 if subcmd.upper().startswith("BT") else 0.12)

        t_run_start: float | None = None
        duration_done = False

        while not stop_event.is_set():
            # Kirim perintah dari tombol GUI
            while not cmd_q.empty():
                queued_cmd = cmd_q.get_nowait()
                for subcmd in _split_commands(queued_cmd):
                    ser.write((subcmd + "\n").encode("ascii"))
                    ser.flush()
                    if subcmd.upper().startswith(("PID", "PWM", "LIN")):
                        data_q.put(("reset", None))
                        t_run_start = None
                        duration_done = False
                    elif subcmd.upper() == "STOP":
                        data_q.put(("status", "Motor STOP (USB siap)"))
                    time.sleep(0.20 if subcmd.upper().startswith("BT") else 0.08)

            raw_bytes = ser.readline()
            if raw_bytes:
                line = raw_bytes.decode("utf-8", errors="ignore").strip()
                kind, payload = parse_telemetry_line(line)
                if kind == "comment":
                    data_q.put(("comment", line))
                    if line.startswith("# START"):
                        data_q.put(("reset", None))
                elif kind == "row" and payload is not None:
                    data_q.put(("row", payload))
                    if duration is not None and not duration_done:
                        if t_run_start is None:
                            t_run_start = time.monotonic()
                        elif (time.monotonic() - t_run_start) >= duration:
                            ser.write(b"STOP\n")
                            ser.flush()
                            duration_done = True
                            data_q.put(("status", "SELESAI (Motor STOP)"))
                            data_q.put(("done", None))
    except Exception as exc:
        data_q.put(("error", f"Error USB {port}: {exc}"))
    finally:
        if ser is not None:
            try:
                if ser.is_open:
                    ser.write(b"STOP\n")
                    ser.flush()
                    ser.close()
            except Exception:
                pass


def ble_worker(
    target: str,
    scan_timeout: float,
    initial_cmd: str | None,
    duration: float | None,
    data_q: queue.Queue,
    cmd_q: queue.Queue,
    stop_event: threading.Event,
) -> None:
    async def _run() -> None:
        BleakClient, BleakScanner = _import_bleak()
        data_q.put(("status", f"Memindai BLE '{target}'..."))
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
                f"Perangkat BLE '{target}' tidak ditemukan. Pastikan modul menyala & tidak terhubung ke HP."
            )

        assembler = BleLineAssembler()
        ack_event = asyncio.Event()
        stopped_event = asyncio.Event()
        t_run_start: float | None = None
        duration_done = False

        def on_notify(_sender, chunk: bytearray) -> None:
            nonlocal t_run_start
            for raw_line in assembler.feed(chunk):
                kind, payload = parse_telemetry_line(raw_line)
                if kind == "comment":
                    data_q.put(("comment", raw_line))
                    ack_event.set()
                    if raw_line.startswith("# START"):
                        data_q.put(("reset", None))
                    if "# STOPPED" in raw_line:
                        stopped_event.set()
                elif kind == "row" and payload is not None:
                    data_q.put(("row", payload))
                    if duration is not None and not duration_done and t_run_start is None:
                        t_run_start = time.monotonic()

        async with BleakClient(device) as client:
            rx_char, tx_char = _select_ble_uart_chars(client.services)
            use_response = "write-without-response" not in tx_char.properties
            name = device.name or device.address
            data_q.put(("status", f"Terhubung BLE {name}"))

            async def send_ble_text(text: str) -> None:
                raw = text.encode("ascii")
                for i in range(0, len(raw), 20):
                    await client.write_gatt_char(tx_char, raw[i : i + 20], response=use_response)
                    if i + 20 < len(raw):
                        await asyncio.sleep(0.05)

            async def send_command_group(cmd_str: str) -> None:
                nonlocal t_run_start, duration_done
                subcmds = _split_commands(cmd_str)
                for idx, subcmd in enumerate(subcmds):
                    ack_event.clear()
                    await send_ble_text(subcmd + "\n")
                    if subcmd.upper().startswith(("PID", "PWM", "LIN")):
                        data_q.put(("reset", None))
                        t_run_start = None
                        duration_done = False
                    elif subcmd.upper() == "STOP":
                        data_q.put(("status", "Motor STOP (BLE siap)"))
                    if idx < len(subcmds) - 1:
                        try:
                            await asyncio.wait_for(ack_event.wait(), timeout=0.5)
                            await asyncio.sleep(0.08)
                        except asyncio.TimeoutError:
                            await asyncio.sleep(0.15)

            await client.start_notify(rx_char, on_notify)
            try:
                await asyncio.sleep(0.2)
                startup_parts: list[str] = []
                if not _has_bt_command(initial_cmd):
                    startup_parts.append("BT 1 80")
                if initial_cmd:
                    startup_parts.append(initial_cmd)
                if startup_parts:
                    await send_command_group("; ".join(startup_parts))

                while not stop_event.is_set():
                    while not cmd_q.empty():
                        queued_cmd = cmd_q.get_nowait()
                        await send_command_group(queued_cmd)

                    if (
                        duration is not None
                        and not duration_done
                        and t_run_start is not None
                        and (time.monotonic() - t_run_start) >= duration
                    ):
                        await send_ble_text("\nSTOP\n")
                        duration_done = True
                        data_q.put(("status", "SELESAI (Motor STOP)"))
                        data_q.put(("done", None))

                    await asyncio.sleep(0.05)
            finally:
                try:
                    if client.is_connected:
                        stopped_event.clear()
                        for _ in range(3):
                            await send_ble_text("\nSTOP\n")
                            try:
                                await asyncio.wait_for(stopped_event.wait(), timeout=0.30)
                                break
                            except asyncio.TimeoutError:
                                continue
                        await client.stop_notify(rx_char)
                except Exception:
                    pass

    try:
        asyncio.run(_run())
    except Exception as exc:
        data_q.put(("error", f"Error BLE '{target}': {exc}"))


def simulator_worker(
    initial_cmd: str | None,
    duration: float | None,
    data_q: queue.Queue,
    cmd_q: queue.Queue,
    stop_event: threading.Event,
) -> None:
    sim = FopdtPidSimulator()
    data_q.put(("status", "SIMULASI FOPDT + PID (50 Hz)"))

    startup_cmds = _split_commands(initial_cmd) or ["GAIN 0.035 0.28 0.001", "PID 120"]
    for subcmd in startup_cmds:
        msg = sim.apply_command(subcmd)
        if msg:
            data_q.put(("comment", msg))
        if subcmd.upper().startswith(("PID", "PWM")):
            data_q.put(("reset", None))

    t_run_start: float | None = None
    duration_done = False
    next_tick = time.monotonic()

    while not stop_event.is_set():
        while not cmd_q.empty():
            queued_cmd = cmd_q.get_nowait()
            for subcmd in _split_commands(queued_cmd):
                msg = sim.apply_command(subcmd)
                if msg:
                    data_q.put(("comment", msg))
                if subcmd.upper().startswith(("PID", "PWM")):
                    data_q.put(("reset", None))
                    t_run_start = None
                    duration_done = False
                elif subcmd.upper() == "STOP":
                    data_q.put(("status", "Motor STOP (SIMULASI siap)"))

        if sim.mode != 0:
            row = sim.step()
            data_q.put(("row", row))
            if duration is not None and not duration_done:
                if t_run_start is None:
                    t_run_start = time.monotonic()
                elif (time.monotonic() - t_run_start) >= duration:
                    sim.apply_command("STOP")
                    duration_done = True
                    data_q.put(("status", "SELESAI (Motor STOP)"))
                    data_q.put(("done", None))

        next_tick += sim.dt
        sleep_s = next_tick - time.monotonic()
        if sleep_s > 0:
            time.sleep(sleep_s)
        else:
            next_tick = time.monotonic()


# ==============================================================================
# 5. APLIKASI GUI LIVE PLOTTER MATPLOTLIB
# ==============================================================================
class LivePlotterApp:
    def __init__(
        self,
        data_q: queue.Queue,
        cmd_q: queue.Queue,
        stop_event: threading.Event,
        window_s: float = 12.0,
        out_csv: Path | None = None,
        auto_close: bool = False,
        title: str = "Live Plotter PID Motor DC TT (4WD)",
        is_simulate: bool = False,
    ) -> None:
        self.data_q = data_q
        self.cmd_q = cmd_q
        self.stop_event = stop_event
        self.window_s = window_s
        self.out_csv = out_csv
        self.auto_close = auto_close
        self.is_simulate = is_simulate

        # Buffer tampilan grafik aktif
        self.t_buf: list[float] = []
        self.raw_buf: list[float] = []
        self.filt_buf: list[float] = []
        self.sp_buf: list[float] = []
        self.u_buf: list[float] = []
        self.pwm_buf: list[int] = []

        # Buffer rekaman CSV opsional (menyimpan semua baris sejak dijalankan)
        self.csv_rows: list[tuple[float, int, float, float, float, float, int]] = []
        self._csv_saved = False

        # State HUD
        self.status_text = "Menunggu koneksi..."
        self.last_mode = 0
        self.last_sp = 0.0
        self.last_filt = 0.0
        self.last_u = 0.0
        self.last_pwm = 0
        self.last_t_s: float | None = None
        self.dist_active = False
        self._band_artist = None

        # Buat figur & dua subplot bertumpuk
        self.fig, (self.ax_rpm, self.ax_pwm) = plt.subplots(
            2, 1, figsize=(11.5, 6.8), sharex=True, gridspec_kw={"height_ratios": [1.55, 1.0]}
        )
        self.fig.patch.set_facecolor("white")
        self.fig.canvas.manager.set_window_title(title) if self.fig.canvas.manager else None
        self.fig.subplots_adjust(left=0.075, right=0.925, top=0.84, bottom=0.175, hspace=0.16)

        # Banner judul + HUD digital
        self.fig.text(
            0.075, 0.945, title, fontsize=13.5, fontweight="bold", color="#0F172A", va="center"
        )
        self.hud_text = self.fig.text(
            0.075,
            0.892,
            "",
            fontsize=9.6,
            fontfamily="monospace",
            color="#0F172A",
            va="center",
            bbox={
                "boxstyle": "round,pad=0.38",
                "facecolor": "#F1F5F9",
                "edgecolor": "#CBD5E1",
                "linewidth": 1.0,
            },
        )

        # Subplot atas: RPM
        self.ax_rpm.set_ylabel("Kecepatan [RPM]", fontsize=10, fontweight="bold", color="#0F172A")
        self.ax_rpm.grid(True, linestyle="--", alpha=0.40)
        self.ax_rpm.set_ylim(-5.0, 210.0)
        self.ax_rpm.set_xlim(0.0, self.window_s if self.window_s > 0 else 10.0)
        (self.line_raw,) = self.ax_rpm.plot(
            [], [], color="#93C5FD", linewidth=0.95, alpha=0.65, label="RPM Mentah"
        )
        (self.line_filt,) = self.ax_rpm.plot(
            [], [], color="#2563EB", linewidth=2.3, label="RPM Terfilter (EMA)"
        )
        (self.line_sp,) = self.ax_rpm.plot(
            [], [], color="#DC2626", linestyle="--", linewidth=1.65, label="Setpoint"
        )
        self.ax_rpm.legend(loc="upper right", fontsize=8.5, ncol=3, framealpha=0.92)

        # Subplot bawah: PWM (kiri) & Tegangan Efektif (kanan)
        self.ax_pwm.set_ylabel("PWM [0–255]", fontsize=10, fontweight="bold", color="#C2410C")
        self.ax_pwm.set_xlabel("Waktu [detik]", fontsize=10, fontweight="bold", color="#0F172A")
        self.ax_pwm.grid(True, linestyle="--", alpha=0.40)
        self.ax_pwm.set_ylim(-5.0, 270.0)
        self.ax_pwm.axhline(
            255.0, color="#DC2626", linestyle=":", linewidth=1.2, alpha=0.75, label="Saturasi PWM 255"
        )
        (self.line_pwm,) = self.ax_pwm.step(
            [], [], where="post", color="#EA580C", linewidth=1.9, label="Output PWM"
        )
        self.ax_pwm.legend(loc="upper right", fontsize=8.5, ncol=2, framealpha=0.92)

        self.ax_volt = self.ax_pwm.twinx()
        self.ax_volt.set_ylabel(
            "Tegangan Efektif [V]", fontsize=9.8, fontweight="bold", color="#7C2D12"
        )
        self.ax_volt.set_ylim(-5.0 / 255.0 * 6.0, 270.0 / 255.0 * 6.0)
        self.ax_volt.set_yticks([0.0, 1.5, 3.0, 4.5, 6.0])

        # Tombol preset di bagian bawah
        self._buttons: list[Button] = []
        self._build_buttons()

        self._update_hud()
        self.fig.canvas.mpl_connect("close_event", self._on_close)

    def _build_buttons(self) -> None:
        defs = list(PRESET_BUTTONS)
        if self.is_simulate:
            defs.insert(5, ("Gangguan", "__SIM_DIST__", "#EDE9FE", "#DDD6FE"))

        n = len(defs)
        left_margin = 0.04
        right_margin = 0.04
        gap = 0.008
        usable = 1.0 - left_margin - right_margin - gap * (n - 1)
        w = usable / n
        y = 0.032
        h = 0.056

        for i, (label, cmd_str, color, hover) in enumerate(defs):
            x = left_margin + i * (w + gap)
            ax_btn = self.fig.add_axes([x, y, w, h])
            btn = Button(ax_btn, label, color=color, hovercolor=hover)
            btn.label.set_fontsize(8.4 if n > 7 else 8.8)
            btn.label.set_fontweight("bold")
            btn.on_clicked(lambda _event, c=cmd_str: self.trigger_button(c))
            self._buttons.append(btn)

    def trigger_button(self, cmd_str: str) -> None:
        """Handler tombol preset GUI (bisa dipanggil juga dari self-test)."""
        if cmd_str == "__CLEAR__":
            self.clear_plot()
            self.status_text = "Grafik dibersihkan"
            self._update_hud()
            return
        if cmd_str == "__SIM_DIST__":
            self.dist_active = not self.dist_active
            drop = 28.0 if self.dist_active else 0.0
            self.cmd_q.put(f"DIST {drop:.1f}")
            self.status_text = "Simulasi gangguan AKTIF" if self.dist_active else "Gangguan dilepas"
            self._update_hud()
            return
        self.cmd_q.put(cmd_str)
        if cmd_str == "STOP":
            self.dist_active = False

    def clear_plot(self) -> None:
        self.t_buf.clear()
        self.raw_buf.clear()
        self.filt_buf.clear()
        self.sp_buf.clear()
        self.u_buf.clear()
        self.pwm_buf.clear()
        self.last_t_s = None
        if self._band_artist is not None:
            self._band_artist.remove()
            self._band_artist = None

    def _update_hud(self) -> None:
        mode_str = MODE_LABELS.get(self.last_mode, str(self.last_mode))
        if self.last_mode == 2 and self.last_sp > 0.0:
            err_pct = abs(self.last_sp - self.last_filt) / self.last_sp * 100.0
            err_str = f"{err_pct:5.2f}%"
        else:
            err_str = "   -- "

        text = (
            f"Mode: {mode_str:<10} | SP: {self.last_sp:5.1f} RPM | "
            f"RPM: {self.last_filt:6.2f} | Err: {err_str} | "
            f"PWM: {self.last_pwm:3d} ({self.last_u:4.2f} V) | "
            f"Status: {self.status_text}"
        )
        self.hud_text.set_text(text)

    def _drain_queue(self) -> bool:
        """Membaca semua event di data_q; mengembalikan True jika ada perubahan tampilan."""
        changed = False
        while True:
            try:
                kind, payload = self.data_q.get_nowait()
            except queue.Empty:
                break

            if kind == "row":
                t_ms, mode, sp, raw_rpm, filt_rpm, u_volts, pwm = payload
                t_s = t_ms / 1000.0
                # Deteksi otomatis reset waktu (pengujian baru dimulai dari t=0)
                if self.last_t_s is not None and t_s < (self.last_t_s - 0.1):
                    self.clear_plot()

                self.last_t_s = t_s
                self.last_mode = mode
                self.last_sp = sp
                self.last_filt = filt_rpm
                self.last_u = u_volts
                self.last_pwm = pwm

                self.t_buf.append(t_s)
                self.raw_buf.append(raw_rpm)
                self.filt_buf.append(filt_rpm)
                self.sp_buf.append(sp)
                self.u_buf.append(u_volts)
                self.pwm_buf.append(pwm)
                self.csv_rows.append(payload)
                changed = True

            elif kind == "reset":
                self.clear_plot()
                changed = True

            elif kind == "status":
                self.status_text = str(payload)
                changed = True

            elif kind == "comment":
                print(payload)

            elif kind == "error":
                self.status_text = str(payload)
                print(f"[ERROR] {payload}", file=sys.stderr)
                changed = True

            elif kind == "done":
                if self.auto_close:
                    self.stop_event.set()
                    self.save_csv()
                    plt.close(self.fig)
                changed = True

        return changed

    def update_frame(self, _frame: Any = None):
        self._drain_queue()
        self._update_hud()

        if self.t_buf:
            t_arr = self.t_buf
            self.line_raw.set_data(t_arr, self.raw_buf)
            self.line_filt.set_data(t_arr, self.filt_buf)
            self.line_sp.set_data(t_arr, self.sp_buf)
            self.line_pwm.set_data(t_arr, self.pwm_buf)

            t_now = t_arr[-1]
            if self.window_s > 0:
                if t_now <= self.window_s:
                    x_min, x_max = 0.0, self.window_s
                else:
                    x_min, x_max = t_now - self.window_s, t_now + 0.3
            else:
                x_min, x_max = 0.0, max(5.0, t_now + 0.3)
            self.ax_rpm.set_xlim(x_min, x_max)

            # Autoscale sumbu Y hanya jika puncak melebihi 200 RPM
            max_y = max(max(self.filt_buf), max(self.sp_buf), max(self.raw_buf))
            self.ax_rpm.set_ylim(-5.0, max(210.0, max_y * 1.15))

            # Pita kestabilan +-2% saat mode PID aktif
            if self._band_artist is not None:
                self._band_artist.remove()
                self._band_artist = None
            if self.last_mode == 2 and self.last_sp > 0.0:
                lo = self.last_sp * 0.98
                hi = self.last_sp * 1.02
                self._band_artist = self.ax_rpm.axhspan(
                    lo, hi, color="#DCFCE7", alpha=0.65, zorder=0
                )
        else:
            self.line_raw.set_data([], [])
            self.line_filt.set_data([], [])
            self.line_sp.set_data([], [])
            self.line_pwm.set_data([], [])

        return (self.line_raw, self.line_filt, self.line_sp, self.line_pwm, self.hud_text)

    def save_csv(self) -> None:
        if self._csv_saved or self.out_csv is None:
            return
        self.out_csv.parent.mkdir(parents=True, exist_ok=True)
        with self.out_csv.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            writer.writerows(self.csv_rows)
        self._csv_saved = True
        print(f"Terekam {len(self.csv_rows)} baris data CSV ke: {self.out_csv}")

    def _on_close(self, _event: Any) -> None:
        self.stop_event.set()
        self.save_csv()

    def run(self) -> None:
        self._ani = animation.FuncAnimation(
            self.fig, self.update_frame, interval=50, blit=False, cache_frame_data=False
        )
        try:
            plt.show()
        except KeyboardInterrupt:
            pass
        finally:
            self.stop_event.set()
            self.save_csv()


# ==============================================================================
# 6. SELF-TEST INTERNAL (HEADLESS / AGG)
# ==============================================================================
def run_self_test() -> None:
    # 1) Uji parser telemetri
    k_c, p_c = parse_telemetry_line("# START PID sp=120.0")
    assert k_c == "comment" and p_c is None
    k_h, _ = parse_telemetry_line("time_ms,mode,setpoint_rpm,raw_rpm,filt_rpm,u_volts,pwm")
    assert k_h == "header"
    k_r, p_r = parse_telemetry_line("120,2,120.0,128.98,67.76,4.134,176")
    assert k_r == "row" and p_r is not None
    assert p_r[0] == 120.0 and p_r[1] == 2 and p_r[6] == 176
    k_bad, _ = parse_telemetry_line("invalid,row")
    assert k_bad == "ignore"

    # 2) Uji perakitan chunk BLE 20 byte
    asm = BleLineAssembler()
    stream = (
        b"# START PID sp=90.0\r\n"
        b"time_ms,mode,setpoint_rpm,raw_rpm,filt_rpm,u_volts,pwm\r\n"
        b"100,2,90.0,52.54,18.39,4.004,170\r\n"
        b"180,2,90.0,120.70,90.56,2.207,94\n"
    )
    rows_ble = []
    for i in range(0, len(stream), 20):
        for ln in asm.feed(stream[i : i + 20]):
            k, p = parse_telemetry_line(ln)
            if k == "row" and p is not None:
                rows_ble.append(p)
    assert len(rows_ble) == 2 and rows_ble[1][4] == 90.56

    # 3) Uji simulator FOPDT + PID
    sim = FopdtPidSimulator()
    sim.apply_command("GAIN 0.035 0.28 0.001")
    sim.apply_command("PID 120")
    sim_rows = [sim.step() for _ in range(150)]  # 3.0 detik @ 50 Hz
    final_rpm = float(np.mean([r[4] for r in sim_rows[-25:]]))
    assert 110.0 <= final_rpm <= 130.0, f"Simulasi PID tidak stabil di 120 RPM: {final_rpm:.2f}"

    # 4) Uji LivePlotterApp: render frame, auto-reset waktu mundur, tombol preset, dan simpan CSV
    dq: queue.Queue = queue.Queue()
    cq: queue.Queue = queue.Queue()
    stop_ev = threading.Event()
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_csv = Path(tmpdir) / "self_test_live.csv"
        app = LivePlotterApp(
            dq, cq, stop_ev, window_s=12.0, out_csv=tmp_csv, title="Self-Test Live", is_simulate=True
        )
        for r in sim_rows[:40]:
            dq.put(("row", r))
        app.update_frame()
        assert len(app.t_buf) == 40

        # Waktu mundur -> buffer grafik harus reset otomatis
        dq.put(("row", (20.0, 2, 120.0, 0.0, 0.0, 4.5, 191)))
        app.update_frame()
        assert len(app.t_buf) == 1 and app.t_buf[0] == 0.02

        # Tombol preset harus mengirim perintah ke cmd_queue
        app.trigger_button("GAIN 0.035 0.28 0.001; PID 120")
        assert cq.get_nowait() == "GAIN 0.035 0.28 0.001; PID 120"
        app.trigger_button("__SIM_DIST__")
        assert cq.get_nowait() == "DIST 28.0"

        # Uji render canvas & penyimpanan CSV
        app.fig.canvas.draw()
        app.save_csv()
        assert tmp_csv.exists()
        with tmp_csv.open("r", encoding="utf-8") as f:
            lines = [ln.strip() for ln in f if ln.strip()]
        assert lines[0] == ",".join(CSV_HEADER)
        assert len(lines) == 42  # header + 40 + 1
        plt.close(app.fig)

    print("SELF-TEST PASSED: Parser, BLE assembler, simulator FOPDT+PID, GUI Agg, reset, preset, dan CSV valid.")


# ==============================================================================
# 7. CLI ENTRYPOINT
# ==============================================================================
def main() -> None:
    parser = argparse.ArgumentParser(
        description="Live Plotter Real-Time untuk Video Demo PID Motor DC TT (4WD)"
    )
    src = parser.add_mutually_exclusive_group()
    src.add_argument("--port", help="Port USB Serial Arduino (mis. COM8)")
    src.add_argument("--ble", help="Nama atau alamat MAC BLE (mis. 'HC-05')")
    src.add_argument("--simulate", action="store_true", help="Gunakan simulator FOPDT+PID lokal")

    parser.add_argument("--baud", type=int, default=115200, help="Baud rate USB Serial (default: 115200)")
    parser.add_argument("--keep-bt", action="store_true", help="Jangan kirim 'BT 0' otomatis saat pakai USB")
    parser.add_argument("--ble-timeout", type=float, default=6.0, help="Timeout scan BLE [detik] (default: 6.0)")
    parser.add_argument("--cmd", help="Perintah awal (pisah ';', mis. 'GAIN 0.035 0.28 0.001; PID 120')")
    parser.add_argument("--duration", type=float, help="Auto-STOP motor setelah durasi [detik] tertentu")
    parser.add_argument("--auto-close", action="store_true", help="Tutup jendela otomatis setelah --duration selesai")
    parser.add_argument("--window", type=float, default=12.0, help="Lebar jendela sumbu X [detik] (<=0 = penuh)")
    parser.add_argument("--out", type=Path, help="Simpan seluruh data sesi ke file CSV")
    parser.add_argument("--self-test", action="store_true", help="Jalankan uji unit headless")

    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    if not args.port and not args.ble and not args.simulate:
        parser.error("Pilih salah satu sumber data: --port <COMx>, --ble <nama/MAC>, atau --simulate")

    data_q: queue.Queue = queue.Queue()
    cmd_q: queue.Queue = queue.Queue()
    stop_event = threading.Event()

    if args.port:
        title = f"Live Plotter PID — USB {args.port}"
        worker = threading.Thread(
            target=serial_worker,
            args=(args.port, args.baud, args.cmd, args.keep_bt, args.duration, data_q, cmd_q, stop_event),
            daemon=True,
        )
    elif args.ble:
        title = f"Live Plotter PID — BLE {args.ble}"
        worker = threading.Thread(
            target=ble_worker,
            args=(args.ble, args.ble_timeout, args.cmd, args.duration, data_q, cmd_q, stop_event),
            daemon=True,
        )
    else:
        title = "Live Plotter PID — SIMULASI FOPDT"
        worker = threading.Thread(
            target=simulator_worker,
            args=(args.cmd, args.duration, data_q, cmd_q, stop_event),
            daemon=True,
        )

    app = LivePlotterApp(
        data_q=data_q,
        cmd_q=cmd_q,
        stop_event=stop_event,
        window_s=args.window,
        out_csv=args.out,
        auto_close=args.auto_close,
        title=title,
        is_simulate=bool(args.simulate),
    )

    worker.start()
    try:
        app.run()
    finally:
        stop_event.set()
        worker.join(timeout=2.0)


if __name__ == "__main__":
    main()
