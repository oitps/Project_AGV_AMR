#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV Monitor Pro v3.1 - WT901C485 (RS485 Modbus RTU) + 3D AGV View
    Koordinat dunia: +Y = depan AGV, +X = kanan, +Z = atas.
==================================================================
Fitur:
  * Tema TERANG (light) + high-contrast
  * Auto-detect skala acc/gyro/mode-axis saat connect
  * Kalibrasi NON-BLOCKING
  * Health Monitor (STALE, ACC_SAT, TEMP, ACC_BIAS)
  * 2D EKF (p,v,yaw,bias) + ELLIPSE KETIDAKPASTIAN (2D & 3D)
  * Allan Deviation (IEEE 952)
  * Safety Monitor (ISO 3691-4)
  * Logging reproducible: CSV + metadata JSON
  * AGV View 2D (top/side/front) + AGV 3D (mplot3d, orbit camera)
  * Dashboard, Charts, Statistik, Konfigurasi

Dependensi:
    pip install pyserial matplotlib numpy
    sudo apt install python3-tk

Jalankan:
    python3 AGV_Monitor_Pro_v3_1_front_Y.py
"""

import csv
import json
import math
import queue
import struct
import threading
import time
import traceback
from collections import deque
from datetime import datetime

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import numpy as np
import serial
from serial.tools import list_ports

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# ============================================================================
# REGISTER MAP (WT901C485 Modbus RTU)
# ============================================================================
REG_SAVE      = 0x00
REG_CALSW     = 0x01
REG_RRATE     = 0x03
REG_BAUD      = 0x04
REG_ADDR      = 0x1A
REG_BANDWIDTH = 0x1F
REG_GYRORANGE = 0x20
REG_ACCRANGE  = 0x21
REG_ORIENT    = 0x23
REG_AXIS6     = 0x24
REG_FILTK     = 0x25
REG_DATA      = 0x34
REG_UNLOCK    = 0x69
UNLOCK_KEY    = 0xB588

CAL_NORMAL   = 0x0000
CAL_ACC      = 0x0001
CAL_MAG      = 0x0007
CAL_YAW_ZERO = 0x0004

RATE_MAP = {"0.2 Hz": 1, "0.5 Hz": 2, "1 Hz": 3, "2 Hz": 4, "5 Hz": 5,
            "10 Hz": 6, "20 Hz": 7, "50 Hz": 8, "100 Hz": 9, "200 Hz": 10}
BAUD_MAP = {4800: 1, 9600: 2, 19200: 3, 38400: 4, 57600: 5, 115200: 6, 230400: 7}
BW_MAP = {"256 Hz": 0, "184 Hz": 1, "94 Hz": 2, "44 Hz": 3,
          "21 Hz": 4, "10 Hz": 5, "5 Hz": 6}
ACC_RANGE_MAP  = {"±2 g": 0, "±4 g": 1, "±8 g": 2, "±16 g": 3}
GYRO_RANGE_MAP = {"±250 °/s": 0, "±500 °/s": 1, "±1000 °/s": 2, "±2000 °/s": 3}
ACC_FS  = {0: 2, 1: 4, 2: 8, 3: 16}
GYRO_FS = {0: 250, 1: 500, 2: 1000, 3: 2000}

CH = ["roll", "pitch", "yaw", "ax", "ay", "az", "gx", "gy", "gz",
      "hx", "hy", "hz", "temp"]
CH_UNIT = {"roll": "°", "pitch": "°", "yaw": "°",
           "ax": "g", "ay": "g", "az": "g",
           "gx": "°/s", "gy": "°/s", "gz": "°/s",
           "hx": "raw", "hy": "raw", "hz": "raw", "temp": "°C"}

# ============================================================================
# TEMA TERANG
# ============================================================================
BG           = "#f8fafc"
PANEL        = "#ffffff"
PANEL2       = "#f1f5f9"
BORDER       = "#e2e8f0"
FG           = "#0f172a"
MUTED        = "#64748b"
ACCENT       = "#0284c7"
ACCENT_HOVER = "#0369a1"
GOOD         = "#16a34a"
BAD          = "#dc2626"
WARN         = "#d97706"
C_X, C_Y, C_Z = "#dc2626", "#16a34a", "#2563eb"

PLOT_BG    = "#ffffff"
PLOT_PANEL = "#ffffff"
PLOT_FG    = "#0f172a"
PLOT_MUTED = "#64748b"
PLOT_GRID  = "#e2e8f0"

CV_BG           = "#ffffff"
CV_GRID         = "#e2e8f0"
CV_AXIS         = "#94a3b8"
CV_BODY         = "#dbeafe"
CV_BODY_OUTLINE = "#2563eb"
CV_WHEEL        = "#0f172a"
CV_IMU          = "#dc2626"
CV_TRAIL        = "#0284c7"
CV_UNCERT       = "#fca5a5"

# ============================================================================
# KONVENSI KOORDINAT AGV
# ============================================================================
# Kerangka dunia AGV: +Y = depan, -Y = belakang, +X = kanan, -X = kiri, +Z = atas.
# Model lokal dan data akselerometer tetap memakai konvensi sensor lama:
# sumbu +X IMU diasumsikan sejajar dengan arah depan AGV dan +Z menghadap atas.
# Karena itu, yaw dunia = heading IMU relatif + 90 derajat.
# Jika papan IMU dipasang dengan +Y (bukan +X) menghadap depan, perlu
# transformasi mounting sensor tambahan; jangan sekadar menukar label sumbu.
IMU_FORWARD_SENSOR_AXIS = "+X"
AGV_FORWARD_OFFSET_DEG = 90.0

# ============================================================================

# MODBUS RTU
# ============================================================================
class ModbusError(Exception):
    pass


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class WT901:
    def __init__(self):
        self.ser = None
        self.addr = 0x50
        self.lock = threading.Lock()

    def open(self, port, baud, addr, timeout=0.15):
        self.close()
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=timeout, write_timeout=1.0)
        self.addr = addr

    def close(self):
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def _xfer(self, req: bytes) -> bytes:
        with self.lock:
            s = self.ser
            if s is None or not s.is_open:
                raise ModbusError("port tertutup")
            s.reset_input_buffer()
            s.write(req)
            s.flush()
            head = s.read(2)
            if len(head) < 2:
                raise ModbusError("timeout")
            if head[1] & 0x80:
                rest = s.read(3)
                raise ModbusError(f"exception kode {rest[0] if rest else '?'}")
            if head[1] == 0x03:
                bc = s.read(1)
                if not bc:
                    raise ModbusError("frame terpotong")
                body = s.read(bc[0] + 2)
                frame = head + bc + body
                need = 3 + bc[0] + 2
            elif head[1] == 0x06:
                frame = head + s.read(6)
                need = 8
            else:
                raise ModbusError(f"FC tak dikenal 0x{head[1]:02X}")
        if len(frame) != need:
            raise ModbusError("frame terpotong")
        if crc16(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
            raise ModbusError("CRC error")
        if frame[0] != self.addr:
            raise ModbusError(f"addr respon 0x{frame[0]:02X} != 0x{self.addr:02X}")
        return frame

    @staticmethod
    def _with_crc(payload: bytes) -> bytes:
        return payload + struct.pack("<H", crc16(payload))

    def read_regs(self, start, count):
        req = self._with_crc(bytes([self.addr, 0x03]) +
                             struct.pack(">HH", start, count))
        frame = self._xfer(req)
        return list(struct.unpack(f">{count}H", frame[3:3 + 2 * count]))

    def write_reg(self, reg, value):
        req = self._with_crc(bytes([self.addr, 0x06]) +
                             struct.pack(">HH", reg, value & 0xFFFF))
        frame = self._xfer(req)
        if frame[2:6] != req[2:6]:
            raise ModbusError("echo write tidak cocok")

    def unlock(self):
        self.write_reg(REG_UNLOCK, UNLOCK_KEY)
        time.sleep(0.05)

    def config_write(self, reg, value, save=True):
        self.unlock()
        self.write_reg(reg, value)
        time.sleep(0.05)
        if save:
            self.save()

    def save(self):
        self.unlock()
        self.write_reg(REG_SAVE, 0)
        time.sleep(0.15)


# ============================================================================
# POLLER THREAD
# ============================================================================
class Poller(threading.Thread):
    def __init__(self, dev: WT901, out_q: queue.Queue, period: float, scale: dict):
        super().__init__(daemon=True)
        self.dev, self.q, self.period, self.scale = dev, out_q, period, scale
        self.stop_evt = threading.Event()

    def run(self):
        nxt = time.perf_counter()
        while not self.stop_evt.is_set():
            try:
                r = self.dev.read_regs(REG_DATA, 13)
                t = time.time()
                v = struct.unpack(">13h", struct.pack(">13H", *r))
                a, g = self.scale["acc"], self.scale["gyro"]
                sample = (t,
                          v[9] / 32768 * 180, v[10] / 32768 * 180, v[11] / 32768 * 180,
                          v[0] / 32768 * a, v[1] / 32768 * a, v[2] / 32768 * a,
                          v[3] / 32768 * g, v[4] / 32768 * g, v[5] / 32768 * g,
                          float(v[6]), float(v[7]), float(v[8]),
                          v[12] / 100.0)
                self.q.put(("sample", sample))
            except ModbusError as e:
                self.q.put(("err", str(e)))
            except (serial.SerialException, OSError) as e:
                self.q.put(("fatal", str(e)))
                return
            nxt += self.period
            delay = nxt - time.perf_counter()
            if delay > 0:
                self.stop_evt.wait(delay)
            else:
                nxt = time.perf_counter()


# ============================================================================
# HEALTH MONITOR
# ============================================================================
class HealthMonitor:
    def __init__(self):
        self.last_t = 0.0
        self.flags = []

    def check(self, s):
        t, roll, pitch, yaw, ax, ay, az, gx, gy, gz, hx, hy, hz, temp = s
        f = []
        if self.last_t > 0 and (t - self.last_t) > 1.0:
            f.append("STALE")
        self.last_t = t
        for v in (ax, ay, az):
            if abs(v) > 15.5:
                f.append("ACC_SAT")
                break
        if temp < -40 or temp > 85:
            f.append("TEMP")
        amag = math.sqrt(ax * ax + ay * ay + az * az)
        if 0.5 < amag < 1.5 and abs(amag - 1.0) > 0.15:
            f.append("ACC_BIAS")
        self.flags = f
        return f


# ============================================================================
# SAFETY MONITOR (ISO 3691-4 alignment)
# ============================================================================
class SafetyMonitor:
    def __init__(self):
        self.tilt_limit = 8.0
        self.shock_limit = 0.30
        self.vib_limit = 0.05
        self.events = deque(maxlen=200)

    def check(self, s, vib_rms):
        t, roll, pitch, yaw, ax, ay, az, *_ = s
        amag = math.sqrt(ax * ax + ay * ay + az * az)
        tilt = (math.degrees(math.acos(max(-1, min(1, az / amag))))
                if amag > 1e-6 else 0)
        evs = []
        if tilt > self.tilt_limit:
            evs.append(("TILT", f"{tilt:.1f}°>{self.tilt_limit}°"))
        if abs(amag - 1.0) > self.shock_limit:
            evs.append(("SHOCK", f"|a|={amag:.2f}g"))
        if vib_rms > self.vib_limit:
            evs.append(("VIB", f"{vib_rms:.3f}g RMS"))
        for k, m in evs:
            self.events.append((t, k, m))
        return evs


# ============================================================================
# 2D EKF
# ============================================================================
class EKF2D:
    """State [px, py, vx, vy, yaw, bgz] in world XY; yaw is from world +X."""
    def __init__(self):
        self.x = np.zeros(6)
        self.P = np.eye(6) * 0.01
        self.Q = np.diag([1e-4, 1e-4, 1e-3, 1e-3, 5e-4, 1e-7])
        self.R_zupt = np.eye(2) * (0.02 ** 2)
        self.R_yaw = np.array([[math.radians(1.0) ** 2]])
        self.t_last = None

    def predict(self, acc_body, gz, yaw_meas, dt):
        if dt <= 0:
            return
        px, py, vx, vy, yaw, bgz = self.x
        ax_b, ay_b = acc_body
        c, s = math.cos(yaw), math.sin(yaw)
        ax_w = c * ax_b - s * ay_b
        ay_w = s * ax_b + c * ay_b
        vx += ax_w * dt
        vy += ay_w * dt
        px += vx * dt
        py += vy * dt
        yaw += (gz - bgz) * dt
        yaw = ((yaw + math.pi) % (2 * math.pi)) - math.pi
        self.x = np.array([px, py, vx, vy, yaw, bgz])
        F = np.eye(6)
        F[0, 2] = dt
        F[1, 3] = dt
        F[0, 4] = -s * ax_b * dt * dt * 0.5
        F[1, 4] = c * ax_b * dt * dt * 0.5
        F[2, 4] = -s * ax_b * dt
        F[3, 4] = c * ax_b * dt
        F[4, 5] = -dt
        self.P = F @ self.P @ F.T + self.Q * dt

    def update_zupt(self):
        H = np.zeros((2, 6))
        H[0, 2] = 1.0
        H[1, 3] = 1.0
        y = np.array([0.0, 0.0]) - np.array([self.x[2], self.x[3]])
        S = H @ self.P @ H.T + self.R_zupt
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P

    def update_yaw(self, yaw_meas_rad):
        H = np.zeros((1, 6))
        H[0, 4] = 1.0
        diff = ((yaw_meas_rad - self.x[4] + math.pi) % (2 * math.pi)) - math.pi
        y = np.array([diff])
        S = H @ self.P @ H.T + self.R_yaw
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y).flatten()
        self.x[4] = ((self.x[4] + math.pi) % (2 * math.pi)) - math.pi
        self.P = (np.eye(6) - K @ H) @ self.P

    @property
    def pos(self):
        return float(self.x[0]), float(self.x[1])

    @property
    def vel(self):
        return float(self.x[2]), float(self.x[3])

    @property
    def yaw_deg(self):
        return math.degrees(self.x[4])

    @property
    def pos_cov(self):
        return self.P[0:2, 0:2].copy()


# ============================================================================
# HELPERS
# ============================================================================
def allan_deviation(data, fs, tau_list=None):
    data = np.asarray(data, dtype=float)
    n = len(data)
    if n < 100:
        return np.array([]), np.array([])
    if tau_list is None:
        m_max = max(1, n // 4)
        tau_list = np.unique(
            np.floor(np.logspace(0, np.log10(m_max), 40)).astype(int))
    adev = []
    for m in tau_list:
        if m < 1 or m >= n:
            adev.append(np.nan)
            continue
        k = n // m
        if k < 2:
            adev.append(np.nan)
            continue
        clusters = data[:k * m].reshape(k, m).mean(axis=1)
        diffs = np.diff(clusters)
        adev.append(math.sqrt(0.5 * np.mean(diffs ** 2)))
    return np.array(tau_list) / fs, np.array(adev)


def rot_zyx(roll, pitch, yaw):
    """Rotasi ZYX intrinsic (yaw-pitch-roll), konvensi aerospace."""
    r, p, y = map(math.radians, (roll, pitch, yaw))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def box_faces(L, W, H, cx=0.0, cy=0.0, cz=0.0):
    """6 face polygon (local frame) untuk kotak berpusat di (cx,cy,cz)."""
    x, y, z = L / 2, W / 2, H / 2
    c = np.array([
        [ x,  y,  z], [ x, -y,  z], [-x, -y,  z], [-x,  y,  z],
        [ x,  y, -z], [ x, -y, -z], [-x, -y, -z], [-x,  y, -z],
    ]) + np.array([cx, cy, cz])
    return [
        [c[0], c[1], c[2], c[3]],   # top
        [c[4], c[5], c[6], c[7]],   # bottom
        [c[0], c[1], c[5], c[4]],   # front (+X lokal; +Y dunia saat yaw=0)
        [c[2], c[3], c[7], c[6]],   # back (-x)
        [c[1], c[2], c[6], c[5]],   # right (-y)
        [c[3], c[0], c[4], c[7]],   # left (+y)
    ]


# ============================================================================
# APLIKASI
# ============================================================================
class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title("AGV Monitor Pro v3.1 - WT901C485 (RS485) + 3D | Front +Y")
        root.geometry("1400x900")
        root.configure(bg=BG)
        self.dev = WT901()
        self.poller = None
        self.q = queue.Queue()
        self.buf = deque(maxlen=12000)
        self.ts = deque(maxlen=40)
        self.ok = 0
        self.err = 0
        self.scale = {"acc": 16.0, "gyro": 2000.0}
        self.axis6_mode = False
        self.rec_file = None
        self.rec_writer = None
        self.rec_count = 0
        self.scanning = False
        self.health = HealthMonitor()
        self.safety = SafetyMonitor()
        self.ekf = EKF2D()
        self._agv_init()

        self._style()
        self._build()
        self.refresh_ports()
        self.root.after(40, self._pump)
        self.root.after(150, self._update_plots)
        self.root.after(1000, self._update_stats)
        self.root.after(60, self._agv_tick)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------------ style
    def _style(self):
        s = ttk.Style()
        s.theme_use("clam")
        s.configure(".", background=BG, foreground=FG, fieldbackground=PANEL,
                    bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER,
                    font=("Segoe UI", 10))
        s.configure("TFrame", background=BG)
        s.configure("Card.TFrame", background=PANEL)
        s.configure("TLabel", background=BG, foreground=FG)
        s.configure("Card.TLabel", background=PANEL, foreground=FG)
        s.configure("Muted.TLabel", background=PANEL, foreground=MUTED,
                    font=("Segoe UI", 9))
        s.configure("Big.TLabel", background=PANEL, foreground=ACCENT,
                    font=("Consolas", 24, "bold"))
        s.configure("Val.TLabel", background=PANEL, foreground=FG,
                    font=("Consolas", 11))
        s.configure("TLabelframe", background=PANEL, bordercolor=BORDER)
        s.configure("TLabelframe.Label", background=PANEL, foreground=ACCENT,
                    font=("Segoe UI", 10, "bold"))
        s.configure("TButton", background=PANEL2, foreground=FG, padding=6,
                    borderwidth=1)
        s.map("TButton", background=[("active", "#e2e8f0")])
        s.configure("Accent.TButton", background=ACCENT, foreground="white")
        s.map("Accent.TButton", background=[("active", ACCENT_HOVER)])
        s.configure("Danger.TButton", background=BAD, foreground="white")
        s.map("Danger.TButton", background=[("active", "#b91c1c")])
        s.configure("TNotebook", background=BG, borderwidth=0)
        s.configure("TNotebook.Tab", background=PANEL2, foreground=MUTED,
                    padding=(14, 6))
        s.map("TNotebook.Tab", background=[("selected", PANEL)],
              foreground=[("selected", ACCENT)])
        s.configure("TCheckbutton", background=PANEL, foreground=FG)
        s.configure("Treeview", background=PANEL, fieldbackground=PANEL,
                    foreground=FG, rowheight=24, borderwidth=1)
        s.configure("Treeview.Heading", background=PANEL2, foreground=ACCENT)
        s.map("Treeview", background=[("selected", "#dbeafe")])
        s.configure("TCombobox", fieldbackground=PANEL, background=PANEL2,
                    foreground=FG)
        s.configure("TEntry", fieldbackground=PANEL, foreground=FG)
        s.configure("TSpinbox", fieldbackground=PANEL, foreground=FG)
        s.configure("TScale", background=PANEL, troughcolor=PANEL2)
        s.configure("Horizontal.TSeparator", background=BORDER)
        self.root.option_add("*TCombobox*Listbox.background", PANEL)
        self.root.option_add("*TCombobox*Listbox.foreground", FG)

    # ------------------------------------------------------------------ build
    def _build(self):
        top = ttk.Frame(self.root, style="Card.TFrame", padding=8)
        top.pack(fill="x", padx=8, pady=(8, 4))
        ttk.Label(top, text="Port", style="Card.TLabel").grid(row=0, column=0, padx=4)
        self.cb_port = ttk.Combobox(top, width=36, state="readonly")
        self.cb_port.grid(row=0, column=1, padx=4)
        ttk.Button(top, text="Refresh", width=8,
                   command=self.refresh_ports).grid(row=0, column=2)
        ttk.Label(top, text="Baud", style="Card.TLabel").grid(row=0, column=3,
                                                              padx=(12, 4))
        self.cb_baud = ttk.Combobox(top, width=8, values=list(BAUD_MAP.keys()))
        self.cb_baud.set("9600")
        self.cb_baud.grid(row=0, column=4)
        ttk.Label(top, text="Addr(hex)", style="Card.TLabel").grid(row=0, column=5,
                                                                   padx=(12, 4))
        self.e_addr = ttk.Entry(top, width=5)
        self.e_addr.insert(0, "50")
        self.e_addr.grid(row=0, column=6)
        ttk.Label(top, text="Poll(ms)", style="Card.TLabel").grid(row=0, column=7,
                                                                  padx=(12, 4))
        self.sp_poll = ttk.Spinbox(top, from_=5, to=1000, width=5, increment=5)
        self.sp_poll.set("20")
        self.sp_poll.grid(row=0, column=8)
        self.btn_conn = ttk.Button(top, text="Connect", style="Accent.TButton",
                                   command=self.toggle_connect)
        self.btn_conn.grid(row=0, column=9, padx=(14, 4))
        ttk.Button(top, text="Scan baud",
                   command=self.scan_bauds).grid(row=0, column=10, padx=2)
        ttk.Button(top, text="Scan alamat",
                   command=self.scan_addrs).grid(row=0, column=11, padx=2)

        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill="both", expand=True, padx=8, pady=4)
        self.tab_dash = ttk.Frame(self.nb)
        self.tab_agv = ttk.Frame(self.nb)
        self.tab_agv3d = ttk.Frame(self.nb)
        self.tab_plot = ttk.Frame(self.nb)
        self.tab_stat = ttk.Frame(self.nb)
        self.tab_cfg = ttk.Frame(self.nb)
        self.nb.add(self.tab_dash, text="Dashboard")
        self.nb.add(self.tab_agv, text="AGV View")
        self.nb.add(self.tab_agv3d, text="AGV 3D")
        self.nb.add(self.tab_plot, text="Grafik")
        self.nb.add(self.tab_stat, text="Statistik & Allan")
        self.nb.add(self.tab_cfg, text="Konfigurasi")
        self._build_dash()
        self._build_agv()
        self._build_agv3d()
        self._build_plot()
        self._build_stat()
        self._build_cfg()

        bar = ttk.Frame(self.root, style="Card.TFrame", padding=(10, 5))
        bar.pack(fill="x", padx=8, pady=(4, 8))
        self.lb_status = ttk.Label(bar, text="Terputus", style="Card.TLabel",
                                   foreground=BAD)
        self.lb_status.pack(side="left")
        self.lb_rate = ttk.Label(bar, text="0.0 Hz", style="Card.TLabel")
        self.lb_rate.pack(side="left", padx=20)
        self.lb_cnt = ttk.Label(bar, text="OK 0 | ERR 0", style="Card.TLabel")
        self.lb_cnt.pack(side="left", padx=10)
        self.lb_health = ttk.Label(bar, text="", style="Card.TLabel",
                                   foreground=WARN)
        self.lb_health.pack(side="left", padx=10)
        self.lb_msg = ttk.Label(bar, text="", style="Muted.TLabel")
        self.lb_msg.pack(side="left", padx=10)
        self.btn_rec = ttk.Button(bar, text="Rec CSV",
                                  command=self.toggle_record)
        self.btn_rec.pack(side="right")
        self.lb_rec = ttk.Label(bar, text="", style="Muted.TLabel")
        self.lb_rec.pack(side="right", padx=10)

    def _build_dash(self):
        f = self.tab_dash
        f.columnconfigure(1, weight=1)
        left = ttk.Frame(f, style="Card.TFrame", padding=10)
        left.grid(row=0, column=0, sticky="ns", padx=(0, 6), pady=6)
        self.hz = tk.Canvas(left, width=260, height=260, bg=CV_BG,
                            highlightthickness=0)
        self.hz.pack()
        self.big = {}
        for name in ("roll", "pitch", "yaw"):
            row = ttk.Frame(left, style="Card.TFrame")
            row.pack(fill="x", pady=2)
            ttk.Label(row, text=name.capitalize(), style="Muted.TLabel",
                      width=7).pack(side="left")
            lb = ttk.Label(row, text="---.--°", style="Big.TLabel")
            lb.pack(side="right")
            self.big[name] = lb
        self.draw_horizon(0, 0)

        right = ttk.Frame(f, style="Card.TFrame", padding=10)
        right.grid(row=0, column=1, sticky="nsew", pady=6)
        self.vals = {}
        groups = [("Akselerasi (g)", ["ax", "ay", "az"]),
                  ("Gyroscope (°/s)", ["gx", "gy", "gz"]),
                  ("Magnetometer (raw)", ["hx", "hy", "hz"])]
        for gi, (title, keys) in enumerate(groups):
            lf = ttk.LabelFrame(right, text=title, padding=8)
            lf.grid(row=gi, column=0, sticky="ew", pady=4)
            right.columnconfigure(0, weight=1)
            for i, k in enumerate(keys):
                ttk.Label(lf, text=k[1].upper(), style="Muted.TLabel"
                          ).grid(row=0, column=i * 2, padx=(10, 2))
                lb = ttk.Label(lf, text="0.0000", style="Val.TLabel", width=11)
                lb.grid(row=0, column=i * 2 + 1)
                self.vals[k] = lb
        lf = ttk.LabelFrame(right, text="Turunan", padding=8)
        lf.grid(row=3, column=0, sticky="ew", pady=4)
        self.der = {}
        for i, (k, t) in enumerate([("temp", "Suhu °C"), ("amag", "|a| (g)"),
                                    ("tilt", "Tilt total °"),
                                    ("head", "Heading mag °")]):
            ttk.Label(lf, text=t, style="Muted.TLabel"
                      ).grid(row=0, column=i * 2, padx=(10, 2))
            lb = ttk.Label(lf, text="-", style="Val.TLabel", width=9)
            lb.grid(row=0, column=i * 2 + 1)
            self.der[k] = lb
        ttk.Label(right, style="Muted.TLabel", wraplength=640, justify="left",
                  text="|a| ≈ 1.000 g saat diam. Heading mag hanya perkiraan "
                       "dari X/Y raw; gunakan Yaw sensor untuk heading "
                       "sesungguhnya."
                  ).grid(row=4, column=0, sticky="w", pady=(10, 0))

    def _build_plot(self):
        f = self.tab_plot
        ctl = ttk.Frame(f, style="Card.TFrame", padding=6)
        ctl.pack(fill="x", pady=(6, 2))
        ttk.Label(ctl, text="Window (detik)", style="Card.TLabel"
                  ).pack(side="left", padx=4)
        self.sp_win = ttk.Spinbox(ctl, from_=2, to=120, width=5)
        self.sp_win.set("20")
        self.sp_win.pack(side="left")
        self.var_pause = tk.BooleanVar(value=False)
        ttk.Checkbutton(ctl, text="Pause grafik", variable=self.var_pause
                        ).pack(side="left", padx=16)
        ttk.Button(ctl, text="Clear buffer",
                   command=self.clear_buffer).pack(side="left")

        self.fig = Figure(figsize=(9, 6), facecolor=PLOT_BG)
        self.axes = {}
        self.lines = {}
        spec = [("angle", "Sudut (°)", ["roll", "pitch", "yaw"]),
                ("acc", "Akselerasi (g)", ["ax", "ay", "az"]),
                ("gyro", "Gyro (°/s)", ["gx", "gy", "gz"]),
                ("mag", "Magnetometer (raw)", ["hx", "hy", "hz"])]
        for i, (key, title, chans) in enumerate(spec):
            ax = self.fig.add_subplot(2, 2, i + 1, facecolor=PLOT_PANEL)
            ax.set_title(title, color=PLOT_FG, fontsize=10)
            ax.tick_params(colors=PLOT_MUTED, labelsize=8)
            for sp in ax.spines.values():
                sp.set_color(PLOT_GRID)
            ax.grid(True, color=PLOT_GRID, linewidth=0.6)
            for ch, col in zip(chans, (C_X, C_Y, C_Z)):
                (ln,) = ax.plot([], [], color=col, lw=1.2, label=ch)
                self.lines[ch] = ln
            leg = ax.legend(loc="upper left", fontsize=7, facecolor=PLOT_PANEL,
                            edgecolor=PLOT_GRID, ncol=3)
            for t in leg.get_texts():
                t.set_color(PLOT_FG)
            self.axes[key] = ax
        self.axes["angle"].set_ylim(-190, 190)
        self.fig.tight_layout(pad=1.6)
        self.canvas = FigureCanvasTkAgg(self.fig, master=f)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def _build_stat(self):
        f = self.tab_stat
        ctl = ttk.Frame(f, style="Card.TFrame", padding=6)
        ctl.pack(fill="x", pady=(6, 2))
        ttk.Label(ctl, text="Hitung dari N detik terakhir", style="Card.TLabel"
                  ).pack(side="left", padx=4)
        self.sp_sw = ttk.Spinbox(ctl, from_=1, to=120, width=5)
        self.sp_sw.set("10")
        self.sp_sw.pack(side="left")
        ttk.Button(ctl, text="Hitung Allan Deviation (gyro)",
                   command=self.run_allan).pack(side="left", padx=16)
        ttk.Button(ctl, text="Export statistik CSV",
                   command=self.export_stats).pack(side="left")

        cols = ("ch", "now", "mean", "std", "min", "max", "pp")
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=13)
        for c, t, w in zip(cols,
                           ("Kanal", "Sekarang", "Rata-rata", "Std (noise)",
                            "Min", "Max", "Peak-peak"),
                           (120, 110, 110, 110, 110, 110, 110)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor="e" if c != "ch" else "w")
        self.tree.pack(fill="x", pady=6)
        for k in CH:
            self.tree.insert("", "end", iid=k,
                             values=(f"{k} ({CH_UNIT[k]})", "", "", "",
                                     "", "", ""))

        ttk.Label(f, style="Muted.TLabel", wraplength=1000, justify="left",
                  text="Allan deviation: slope -1/2 menunjukkan white noise (ARW); "
                       "plateau menunjukkan bias instability; slope +1/2 menunjukkan random walk. "
                       "Semakin rendah plateau, semakin baik kualitas gyro "
                       "(IEEE 952)."
                  ).pack(anchor="w", padx=6, pady=2)

    def _build_cfg(self):
        f = self.tab_cfg
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        p = ttk.LabelFrame(f, text="Parameter sensor", padding=10)
        p.grid(row=0, column=0, sticky="nsew", padx=(0, 6), pady=6)
        self.cfg = {}

        def row(r, label, values, default, cmd):
            ttk.Label(p, text=label, style="Card.TLabel"
                      ).grid(row=r, column=0, sticky="w", pady=4)
            cb = ttk.Combobox(p, values=values, width=18, state="readonly")
            cb.set(default)
            cb.grid(row=r, column=1, padx=8)
            ttk.Button(p, text="Set", command=cmd).grid(row=r, column=2)
            return cb

        self.cfg["rate"] = row(0, "Update rate sensor", list(RATE_MAP), "10 Hz",
                               lambda: self.cfg_set(REG_RRATE,
                                                    RATE_MAP[self.cfg["rate"].get()],
                                                    "Rate"))
        self.cfg["bw"] = row(1, "Bandwidth filter", list(BW_MAP), "44 Hz",
                             lambda: self.cfg_set(REG_BANDWIDTH,
                                                  BW_MAP[self.cfg["bw"].get()],
                                                  "Bandwidth"))
        self.cfg["axis6"] = row(2, "Algoritma",
                                ["9-axis (pakai magnetometer)",
                                 "6-axis (tanpa magnetometer)"],
                                "9-axis (pakai magnetometer)",
                                lambda: self.cfg_set(
                                    REG_AXIS6,
                                    0 if self.cfg["axis6"].current() == 0 else 1,
                                    "Algoritma"))
        self.cfg["orient"] = row(3, "Orientasi pasang",
                                 ["Horizontal (flat)", "Vertikal"],
                                 "Horizontal (flat)",
                                 lambda: self.cfg_set(
                                     REG_ORIENT,
                                     self.cfg["orient"].current(),
                                     "Orientasi"))
        self.cfg["accr"] = row(4, "Range akselerometer", list(ACC_RANGE_MAP),
                               "±16 g", self.set_acc_range)
        self.cfg["gyror"] = row(5, "Range gyro", list(GYRO_RANGE_MAP),
                                "±2000 °/s", self.set_gyro_range)

        ttk.Separator(p).grid(row=6, column=0, columnspan=3, sticky="ew", pady=8)
        ttk.Label(p, text="Alamat baru (hex)", style="Card.TLabel"
                  ).grid(row=7, column=0, sticky="w")
        self.e_newaddr = ttk.Entry(p, width=8)
        self.e_newaddr.insert(0, "50")
        self.e_newaddr.grid(row=7, column=1, padx=8, sticky="w")
        ttk.Button(p, text="Set",
                   command=self.set_address).grid(row=7, column=2)
        ttk.Label(p, text="Baud baru", style="Card.TLabel"
                  ).grid(row=8, column=0, sticky="w", pady=4)
        self.cb_newbaud = ttk.Combobox(p, values=list(BAUD_MAP), width=18,
                                       state="readonly")
        self.cb_newbaud.set(9600)
        self.cb_newbaud.grid(row=8, column=1, padx=8)
        ttk.Button(p, text="Set", command=self.set_baud).grid(row=8, column=2)

        c = ttk.LabelFrame(f, text="Kalibrasi & sistem", padding=10)
        c.grid(row=0, column=1, sticky="nsew", pady=6)
        ttk.Button(c, text="1. Kalibrasi akselerometer",
                   command=self.cal_acc).pack(fill="x", pady=3)
        ttk.Label(c, style="Muted.TLabel", wraplength=380, justify="left",
                  text="Letakkan sensor rata & diam total, Z ke atas. "
                       "UI tetap responsif."
                  ).pack(anchor="w", pady=(0, 8))
        f2 = ttk.Frame(c, style="Card.TFrame")
        f2.pack(fill="x", pady=3)
        ttk.Button(f2, text="2a. Mulai kal mag",
                   command=self.cal_mag_start).pack(side="left", expand=True,
                                                    fill="x", padx=(0, 3))
        ttk.Button(f2, text="2b. Selesai & simpan",
                   command=self.cal_mag_end).pack(side="left", expand=True,
                                                  fill="x", padx=(3, 0))
        ttk.Label(c, style="Muted.TLabel", wraplength=380, justify="left",
                  text="Klik 2a, putar 360° di semua sumbu selama 20–40 detik, lalu klik 2b."
                  ).pack(anchor="w", pady=(0, 8))
        ttk.Button(c, text="3. Zero-kan Yaw",
                   command=self.cal_yaw).pack(fill="x", pady=3)
        ttk.Separator(c).pack(fill="x", pady=10)
        ttk.Button(c, text="Simpan konfigurasi ke flash",
                   command=self.cfg_save).pack(fill="x", pady=3)
        ttk.Button(c, text="Factory reset", style="Danger.TButton",
                   command=self.cfg_factory).pack(fill="x", pady=3)
        ttk.Button(c, text="Baca konfigurasi dari sensor", style="Accent.TButton",
                   command=self.read_config).pack(fill="x", pady=(12, 3))
        self.txt = tk.Text(c, height=9, bg=PANEL2, fg=FG, insertbackground=FG,
                           relief="flat", font=("Consolas", 10))
        self.txt.pack(fill="both", expand=True, pady=4)

    # ---------------------------------------------------------------- ports
    def refresh_ports(self):
        items = []
        for p in sorted(list_ports.comports(), key=lambda x: x.device):
            items.append(f"{p.device}  -  {p.description}")
        self.cb_port["values"] = items
        if items and not self.cb_port.get():
            self.cb_port.current(0)

    def _port(self):
        txt = self.cb_port.get().strip()
        if not txt:
            raise ValueError("Pilih port serial dulu")
        return txt.split("  -  ")[0].strip()

    def _addr(self):
        try:
            a = int(self.e_addr.get(), 16)
            assert 0 < a < 0xF8
            return a
        except Exception:
            raise ValueError("Alamat harus hex 01-F7")

    def _baud(self):
        try:
            return int(self.cb_baud.get())
        except ValueError:
            raise ValueError("Baud tidak valid")

    def msg(self, text, color=MUTED):
        self.lb_msg.configure(text=text, foreground=color)

    # -------------------------------------------------------------- connect
    def toggle_connect(self):
        if self.dev.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if self.sim_on:
            self.toggle_sim()
        try:
            port, baud, addr = self._port(), self._baud(), self._addr()
            period = max(0.005, int(self.sp_poll.get()) / 1000.0)
        except Exception as e:
            messagebox.showerror("Koneksi", str(e))
            return
        try:
            self.dev.open(port, baud, addr)
            self.dev.read_regs(REG_DATA, 1)
            self._sync_scale_from_sensor()
        except Exception as e:
            self.dev.close()
            messagebox.showerror(
                "Koneksi gagal",
                f"{e}\n\nCek wiring A/B, baud, alamat, power sensor.\n"
                f"Coba 'Scan baud' / 'Scan alamat'.")
            return
        self.ok = self.err = 0
        self.poller = Poller(self.dev, self.q, period, self.scale)
        self.poller.start()
        self.btn_conn.configure(text="Disconnect", style="Danger.TButton")
        self.lb_status.configure(
            text=f"Terhubung {port} @ {baud}, addr 0x{addr:02X}",
            foreground=GOOD)

    def _sync_scale_from_sensor(self):
        try:
            accr = self.dev.read_regs(REG_ACCRANGE, 1)[0] & 0x03
            gyro = self.dev.read_regs(REG_GYRORANGE, 1)[0] & 0x03
            axis6 = self.dev.read_regs(REG_AXIS6, 1)[0] & 0x01
            self.scale["acc"] = float(ACC_FS.get(accr, 16))
            self.scale["gyro"] = float(GYRO_FS.get(gyro, 2000))
            self.axis6_mode = bool(axis6)
            self.msg(f"Skala: acc ±{self.scale['acc']:.0f}g, "
                     f"gyro ±{self.scale['gyro']:.0f}°/s, "
                     f"mode {'6-axis' if axis6 else '9-axis'}", GOOD)
        except Exception as e:
            self.msg(f"Gagal baca skala sensor (pakai default): {e}", WARN)

    def disconnect(self, reason=None):
        if self.poller:
            self.poller.stop_evt.set()
            self.poller.join(timeout=1.0)
            self.poller = None
        self.dev.close()
        self.btn_conn.configure(text="Connect", style="Accent.TButton")
        self.lb_status.configure(
            text="Terputus" + (f" ({reason})" if reason else ""),
            foreground=BAD)

    # ----------------------------------------------------------------- scan
    def _scan_guard(self):
        if self.dev.is_open:
            messagebox.showinfo("Scan", "Disconnect dulu.")
            return None
        if self.scanning:
            return None
        try:
            return self._port()
        except Exception as e:
            messagebox.showerror("Scan", str(e))
            return None

    def scan_bauds(self):
        port = self._scan_guard()
        if not port:
            return
        addr = self._addr()
        self.scanning = True
        self.msg("Scan baud...", WARN)

        def work():
            found = None
            for baud in (9600, 115200, 19200, 38400, 57600, 4800, 230400):
                d = WT901()
                try:
                    d.open(port, baud, addr, timeout=0.12)
                    d.read_regs(REG_DATA, 1)
                    found = (baud, addr)
                    break
                except Exception:
                    pass
                finally:
                    d.close()
            self.q.put(("scan_done", found))
        threading.Thread(target=work, daemon=True).start()

    def scan_addrs(self):
        port = self._scan_guard()
        if not port:
            return
        baud = self._baud()
        self.scanning = True
        self.msg("Scan alamat 0x01-0x7F...", WARN)

        def work():
            found = None
            d = WT901()
            try:
                d.open(port, baud, 1, timeout=0.04)
                for a in list(range(0x50, 0x80)) + list(range(1, 0x50)):
                    d.addr = a
                    try:
                        d.read_regs(REG_DATA, 1)
                        found = (baud, a)
                        break
                    except ModbusError:
                        pass
            except Exception:
                pass
            finally:
                d.close()
            self.q.put(("scan_done", found))
        threading.Thread(target=work, daemon=True).start()

    # --------------------------------------------------------- queue / data
    def _pump(self):
        try:
            for _ in range(500):
                kind, data = self.q.get_nowait()
                if kind == "sample":
                    self._on_sample(data)
                elif kind == "err":
                    self.err += 1
                    self.msg(f"Error: {data}", WARN)
                elif kind == "fatal":
                    self.disconnect(reason=data)
                    messagebox.showerror("Port terputus", data)
                elif kind == "info":
                    self.msg(data, GOOD)
                elif kind == "scan_done":
                    self.scanning = False
                    if data:
                        self.cb_baud.set(str(data[0]))
                        self.e_addr.delete(0, "end")
                        self.e_addr.insert(0, f"{data[1]:02X}")
                        self.msg(f"Ditemukan: baud {data[0]}, "
                                 f"addr 0x{data[1]:02X}", GOOD)
                    else:
                        self.msg("Sensor tidak ditemukan", BAD)
        except queue.Empty:
            pass
        self.lb_cnt.configure(text=f"OK {self.ok} | ERR {self.err}")
        if len(self.ts) > 5 and (self.dev.is_open or self.sim_on):
            dt = self.ts[-1] - self.ts[0]
            self.lb_rate.configure(
                text=f"{(len(self.ts) - 1) / dt:.1f} Hz" if dt > 0 else "-")
        self.root.after(40, self._pump)

    def _on_sample(self, s):
        self.ok += 1
        self.ts.append(s[0])
        self.buf.append(s)
        flags = self.health.check(s)
        self.lb_health.configure(text=("PERINGATAN: " + ",".join(flags)) if flags else "")

        d = dict(zip(CH, s[1:]))
        for k in ("roll", "pitch", "yaw"):
            self.big[k].configure(text=f"{d[k]:+8.2f}°")
        for k in ("ax", "ay", "az"):
            self.vals[k].configure(text=f"{d[k]:+.4f}")
        for k in ("gx", "gy", "gz"):
            self.vals[k].configure(text=f"{d[k]:+.3f}")
        for k in ("hx", "hy", "hz"):
            self.vals[k].configure(text=f"{d[k]:+.0f}")
        amag = math.sqrt(d["ax"] ** 2 + d["ay"] ** 2 + d["az"] ** 2)
        tilt = (math.degrees(math.acos(max(-1, min(1, d["az"] / amag))))
                if amag > 1e-6 else 0)
        head = (math.degrees(math.atan2(d["hy"], d["hx"])) + 360) % 360
        self.der["temp"].configure(text=f"{d['temp']:.2f}")
        self.der["amag"].configure(text=f"{amag:.4f}")
        self.der["tilt"].configure(text=f"{tilt:.2f}")
        self.der["head"].configure(text=f"{head:.1f}")
        self.draw_horizon(d["roll"], d["pitch"])
        self._agv_on_sample(s)
        if self.rec_writer:
            self.rec_writer.writerow(
                [datetime.fromtimestamp(s[0]).isoformat(timespec="milliseconds")]
                + [f"{x:.5f}" for x in s[1:]])
            self.rec_count += 1
            if self.rec_count % 50 == 0:
                self.lb_rec.configure(text=f"{self.rec_count} baris")

    def clear_buffer(self):
        self.buf.clear()

    # ----------------------------------------------------------- horizon
    def draw_horizon(self, roll, pitch):
        c = self.hz
        c.delete("all")
        S, R, k = 260, 115, 2.2
        cx = cy = S / 2
        th = math.radians(-roll)
        off = pitch * k

        def rot(x, y):
            return (cx + x * math.cos(th) - y * math.sin(th),
                    cy + x * math.sin(th) + y * math.cos(th))
        L = 500
        c.create_polygon([rot(-L, -L + off), rot(L, -L + off),
                          rot(L, off), rot(-L, off)],
                         fill="#bae6fd", outline="")
        c.create_polygon([rot(-L, off), rot(L, off),
                          rot(L, L + off), rot(-L, L + off)],
                         fill="#fde68a", outline="")
        c.create_line(*rot(-L, off), *rot(L, off), fill="#0f172a", width=2)
        for p in (-30, -20, -10, 10, 20, 30):
            w = 34 if p % 20 == 0 else 20
            y = off - p * k
            c.create_line(*rot(-w, y), *rot(w, y), fill="#0f172a")
        for rect in ((0, 0, S, cy - R), (0, cy + R, S, S),
                     (0, 0, cx - R, S), (cx + R, 0, S, S)):
            c.create_rectangle(*rect, fill=CV_BG, outline=CV_BG)
        c.create_rectangle(cx - R, cy - R, cx + R, cy + R,
                           outline=CV_AXIS, width=2)
        c.create_line(cx - 50, cy, cx - 16, cy, fill=WARN, width=3)
        c.create_line(cx + 16, cy, cx + 50, cy, fill=WARN, width=3)
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, outline=WARN, width=2)

    # -------------------------------------------------------------- plots
    def _update_plots(self):
        try:
            if (not self.var_pause.get() and len(self.buf) > 2 and
                    self.nb.select() == str(self.tab_plot)):
                data = np.array(self.buf)
                win = float(self.sp_win.get())
                t = data[:, 0] - data[-1, 0]
                m = t >= -win
                t = t[m]
                for i, ch in enumerate(CH[:12]):
                    self.lines[ch].set_data(t, data[m, i + 1])
                for key in self.axes:
                    ax = self.axes[key]
                    ax.set_xlim(-win, 0)
                    if key != "angle":
                        ax.relim()
                        ax.autoscale_view(scalex=False)
                self.canvas.draw_idle()
        except Exception:
            pass
        self.root.after(150, self._update_plots)

    # -------------------------------------------------------------- stats
    def _update_stats(self):
        try:
            if len(self.buf) > 5 and self.nb.select() == str(self.tab_stat):
                data = np.array(self.buf)
                win = float(self.sp_sw.get())
                m = (data[:, 0] - data[-1, 0]) >= -win
                seg = data[m]
                for i, k in enumerate(CH):
                    col = seg[:, i + 1]
                    prec = 4 if k in ("ax", "ay", "az") else 3
                    vals = (f"{k} ({CH_UNIT[k]})",
                            f"{col[-1]:.{prec}f}", f"{col.mean():.{prec}f}",
                            f"{col.std():.{prec}f}", f"{col.min():.{prec}f}",
                            f"{col.max():.{prec}f}", f"{np.ptp(col):.{prec}f}")
                    self.tree.item(k, values=vals)
        except Exception:
            pass
        self.root.after(1000, self._update_stats)

    def run_allan(self):
        if len(self.buf) < 2000:
            messagebox.showinfo("Allan", "Minimal 2000 sampel.")
            return
        data = np.array(self.buf)
        fs = len(data) / max(data[-1, 0] - data[0, 0], 1e-6)
        win = tk.Toplevel(self.root)
        win.title("Allan Deviation")
        win.configure(bg=BG)
        win.geometry("900x520")
        fig = Figure(figsize=(9, 4.5), facecolor=PLOT_BG)
        ax_g = fig.add_subplot(1, 2, 1, facecolor=PLOT_PANEL)
        ax_a = fig.add_subplot(1, 2, 2, facecolor=PLOT_PANEL)
        for i, ch, col in [(7, "gx", C_X), (8, "gy", C_Y), (9, "gz", C_Z)]:
            tau, adev = allan_deviation(data[:, i], fs)
            if len(tau):
                ax_g.loglog(tau, adev, label=ch, color=col)
        ax_g.set_title("Gyro Allan", color=PLOT_FG)
        ax_g.set_xlabel("t (s)", color=PLOT_FG)
        ax_g.set_ylabel("°/s", color=PLOT_FG)
        for i, ch, col in [(4, "ax", C_X), (5, "ay", C_Y), (6, "az", C_Z)]:
            tau, adev = allan_deviation(data[:, i], fs)
            if len(tau):
                ax_a.loglog(tau, adev, label=ch, color=col)
        ax_a.set_title("Accel Allan", color=PLOT_FG)
        ax_a.set_xlabel("t (s)", color=PLOT_FG)
        ax_a.set_ylabel("g", color=PLOT_FG)
        for ax in (ax_g, ax_a):
            ax.tick_params(colors=PLOT_MUTED, labelsize=8)
            for sp in ax.spines.values():
                sp.set_color(PLOT_GRID)
            ax.grid(True, which="both", color=PLOT_GRID, linewidth=0.5)
            leg = ax.legend(fontsize=8, facecolor=PLOT_PANEL,
                            edgecolor=PLOT_GRID)
            for t in leg.get_texts():
                t.set_color(PLOT_FG)
        fig.tight_layout()
        FigureCanvasTkAgg(fig, master=win).get_tk_widget().pack(
            fill="both", expand=True)

    def export_stats(self):
        if len(self.buf) < 50:
            messagebox.showinfo("Export", "Data belum cukup.")
            return
        name = filedialog.asksaveasfilename(
            defaultextension=".csv",
            initialfile=f"stats_{datetime.now():%Y%m%d_%H%M%S}.csv",
            filetypes=[("CSV", "*.csv")])
        if not name:
            return
        data = np.array(self.buf)
        with open(name, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["channel", "n", "mean", "std", "min", "max", "p2p"])
            for i, k in enumerate(CH):
                col = data[:, i + 1]
                w.writerow([k, len(col), float(col.mean()), float(col.std()),
                            float(col.min()), float(col.max()),
                            float(np.ptp(col))])
        self.msg(f"Statistik diexport: {name}", GOOD)

    # ---------------------------------------------------------- konfigurasi
    def _need_conn(self):
        if not self.dev.is_open:
            messagebox.showinfo("Konfigurasi", "Connect dulu.")
            return False
        return True

    def cfg_set(self, reg, val, name, save=True, quiet=False):
        if not self._need_conn():
            return False
        try:
            self.dev.config_write(reg, val, save=save)
            if not quiet:
                self.msg(f"{name} berhasil diset", GOOD)
            return True
        except Exception as e:
            messagebox.showerror("Gagal tulis", f"{name}: {e}")
            return False

    def set_acc_range(self):
        v = ACC_RANGE_MAP[self.cfg["accr"].get()]
        if self.cfg_set(REG_ACCRANGE, v, "Range acc"):
            self.scale["acc"] = float(ACC_FS[v])

    def set_gyro_range(self):
        v = GYRO_RANGE_MAP[self.cfg["gyror"].get()]
        if self.cfg_set(REG_GYRORANGE, v, "Range gyro"):
            self.scale["gyro"] = float(GYRO_FS[v])

    def set_address(self):
        try:
            a = int(self.e_newaddr.get(), 16)
            assert 0 < a < 0x7F
        except Exception:
            messagebox.showerror("Alamat", "Hex 01-7E")
            return
        if self.cfg_set(REG_ADDR, a, "Alamat", quiet=True):
            self.disconnect()
            self.e_addr.delete(0, "end")
            self.e_addr.insert(0, f"{a:02X}")
            messagebox.showinfo("Alamat", f"Diubah ke 0x{a:02X}. Sambung ulang.")

    def set_baud(self):
        b = int(self.cb_newbaud.get())
        if not messagebox.askyesno("Baud", f"Ubah ke {b}? Koneksi diputus."):
            return
        if self.cfg_set(REG_BAUD, BAUD_MAP[b], "Baud", quiet=True):
            self.disconnect()
            self.cb_baud.set(str(b))
            messagebox.showinfo("Baud",
                                f"Baud={b}. Sambung ulang (power-cycle bila perlu).")

    def cal_acc(self):
        if not self._need_conn():
            return
        if not messagebox.askyesno(
                "Kalibrasi accel",
                "Rata, diam total, Z ke atas. Proses 5 detik non-blocking. Lanjut?"):
            return
        self.msg("Kalibrasi accel berjalan... jangan gerakkan sensor", WARN)

        def work():
            try:
                self.dev.unlock()
                self.dev.write_reg(REG_CALSW, CAL_ACC)
                time.sleep(5.0)
                self.dev.unlock()
                self.dev.write_reg(REG_CALSW, CAL_NORMAL)
                self.dev.save()
                self.q.put(("info", "Kalibrasi accel selesai & tersimpan"))
            except Exception as e:
                self.q.put(("err", f"Kalibrasi accel: {e}"))
        threading.Thread(target=work, daemon=True).start()

    def cal_mag_start(self):
        if not self._need_conn():
            return
        try:
            self.dev.unlock()
            self.dev.write_reg(REG_CALSW, CAL_MAG)
            self.msg("Kalibrasi mag MULAI - putar 360° semua sumbu", WARN)
        except Exception as e:
            messagebox.showerror("Kalibrasi", str(e))

    def cal_mag_end(self):
        if not self._need_conn():
            return
        try:
            self.dev.unlock()
            self.dev.write_reg(REG_CALSW, CAL_NORMAL)
            self.dev.save()
            self.msg("Kalibrasi mag selesai & tersimpan", GOOD)
        except Exception as e:
            messagebox.showerror("Kalibrasi", str(e))

    def cal_yaw(self):
        if self._need_conn():
            self.cfg_set(REG_CALSW, CAL_YAW_ZERO, "Zero yaw", save=False)

    def cfg_save(self):
        if not self._need_conn():
            return
        try:
            self.dev.save()
            self.msg("Konfigurasi disimpan", GOOD)
        except Exception as e:
            messagebox.showerror("Simpan", str(e))

    def cfg_factory(self):
        if not self._need_conn():
            return
        if not messagebox.askyesno("Factory reset",
                                   "Kembalikan semua ke default?"):
            return
        try:
            self.dev.unlock()
            self.dev.write_reg(REG_SAVE, 1)
            self.msg("Factory reset dikirim. Power-cycle sensor.", WARN)
        except Exception as e:
            messagebox.showerror("Factory reset", str(e))

    def read_config(self):
        if not self._need_conn():
            return
        inv = lambda m: {v: k for k, v in m.items()}
        items = [("RRATE", REG_RRATE, lambda v: inv(RATE_MAP).get(v, v)),
                 ("BAUD", REG_BAUD, lambda v: inv(BAUD_MAP).get(v, v)),
                 ("ADDR", REG_ADDR, lambda v: f"0x{v:02X}"),
                 ("BANDWIDTH", REG_BANDWIDTH, lambda v: inv(BW_MAP).get(v, v)),
                 ("GYRORANGE", REG_GYRORANGE,
                  lambda v: inv(GYRO_RANGE_MAP).get(v, v)),
                 ("ACCRANGE", REG_ACCRANGE,
                  lambda v: inv(ACC_RANGE_MAP).get(v, v)),
                 ("ORIENT", REG_ORIENT,
                  lambda v: ["horizontal", "vertical"][v] if v < 2 else v),
                 ("AXIS6", REG_AXIS6,
                  lambda v: ["9-axis", "6-axis"][v] if v < 2 else v),
                 ("FILTK", REG_FILTK, lambda v: v)]
        self.txt.delete("1.0", "end")
        for name, reg, fmt in items:
            try:
                v = self.dev.read_regs(reg, 1)[0]
                self.txt.insert(
                    "end", f"0x{reg:02X} {name:<10} = {v:<6} -> {fmt(v)}\n")
            except Exception as e:
                self.txt.insert("end", f"0x{reg:02X} {name:<10} = n/a ({e})\n")
        self.txt.insert("end",
                        f"\nSkala aktif: acc ±{self.scale['acc']:.0f}g, "
                        f"gyro ±{self.scale['gyro']:.0f}°/s\n")

    # ================================================================ AGV VIEW
    def _agv_init(self):
        self.agv = dict(x=0.0, y=0.0, vx=0.0, vy=0.0, yaw=0.0, raw_yaw=0.0,
                        roll=0.0, pitch=0.0, gz=0.0, speed=0.0, dist=0.0,
                        t_last=None, still_t=0.0, tilt=0.0, vib=0.0,
                        shock_peak=0.0, unc_a=0.0, unc_b=0.0, unc_phi=0.0)
        self.trail = deque(maxlen=3000)
        self.trail.append((0.0, 0.0))
        self.yaw_offset = 0.0
        self.ekf_initialized = False
        self.agv_last_t = 0.0
        self.shock_count = 0
        self.last_shock_t = -10.0
        self.shock_hist = deque(maxlen=400)
        self.agv_state = "DIAM"
        self.sim_on = False
        self.sim = {}

    @staticmethod
    def _wrap(deg):
        return ((deg + 180.0) % 360.0) - 180.0

    @staticmethod
    def _f(widget, default):
        try:
            return float(widget.get())
        except Exception:
            return default

    def _build_agv(self):
        f = self.tab_agv
        f.columnconfigure(0, weight=1)
        f.rowconfigure(0, weight=1)
        left = ttk.Frame(f, style="Card.TFrame", padding=6)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6), pady=6)
        self.cv_top = tk.Canvas(left, bg=CV_BG, highlightthickness=0,
                                width=640, height=470)
        self.cv_top.pack(fill="both", expand=True)

        ctl = ttk.Frame(left, style="Card.TFrame")
        ctl.pack(fill="x", pady=(8, 0))
        ctl.columnconfigure(1, weight=1)
        ttk.Label(ctl, text="Kecepatan virtual", style="Card.TLabel"
                  ).grid(row=0, column=0, sticky="w")
        self.v_speed = tk.DoubleVar(value=0.0)
        self.lb_spd = ttk.Label(ctl, text="+0.00 m/s", style="Val.TLabel",
                                width=10)
        ttk.Scale(ctl, from_=-1.5, to=1.5, variable=self.v_speed,
                  command=lambda v: self.lb_spd.configure(
                      text=f"{float(v):+.2f} m/s")
                  ).grid(row=0, column=1, sticky="ew", padx=8)
        self.lb_spd.grid(row=0, column=2)
        ttk.Button(ctl, text="Stop",
                   command=self._speed_zero).grid(row=0, column=3, padx=4)

        ttk.Label(ctl, text="Zoom", style="Card.TLabel"
                  ).grid(row=1, column=0, sticky="w", pady=4)
        self.v_zoom = tk.DoubleVar(value=45.0)
        ttk.Scale(ctl, from_=8, to=140, variable=self.v_zoom
                  ).grid(row=1, column=1, sticky="ew", padx=8)
        self.v_follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Kamera ikut AGV", variable=self.v_follow
                        ).grid(row=1, column=2, columnspan=2, sticky="w")

        ttk.Label(ctl, text="Sumber posisi", style="Card.TLabel"
                  ).grid(row=2, column=0, sticky="w")
        self.cb_mode = ttk.Combobox(ctl, state="readonly", width=48, values=[
            "Heading IMU + kecepatan virtual (slider)",
            "EKF 2D (IMU + ZUPT) - eksperimental, tetap dapat mengalami drift"])
        self.cb_mode.current(0)
        self.cb_mode.grid(row=2, column=1, columnspan=3, sticky="w",
                          padx=8, pady=2)
        self.cb_mode.bind("<<ComboboxSelected>>", self._on_mode_change)

        ttk.Label(
            ctl, text=(
                "Koordinat AGV: depan +Y | kanan +X | atas +Z  "
                f"(asumsi IMU {IMU_FORWARD_SENSOR_AXIS} = depan)"
            ),
            style="Muted.TLabel"
        ).grid(row=3, column=0, columnspan=4, sticky="w", pady=(3, 0))

        bt = ttk.Frame(ctl, style="Card.TFrame")
        bt.grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))
        ttk.Button(bt, text="Reset posisi & jejak",
                   command=self.reset_agv).pack(side="left", padx=(0, 6))
        ttk.Button(bt, text="Zero heading",
                   command=self.zero_heading).pack(side="left", padx=6)
        self.btn_sim = ttk.Button(bt, text="Demo simulasi",
                                  style="Accent.TButton",
                                  command=self.toggle_sim)
        self.btn_sim.pack(side="left", padx=6)

        right = ttk.Frame(f, style="Card.TFrame", padding=8)
        right.grid(row=0, column=1, sticky="ns", pady=6)

        self.lb_state = tk.Label(right, text="DIAM", bg=GOOD, fg="#ffffff",
                                 font=("Segoe UI", 16, "bold"),
                                 width=22, pady=6)
        self.lb_state.pack(fill="x")
        self.lb_tilt_alarm = ttk.Label(right, text="", style="Card.TLabel",
                                       foreground=BAD)
        self.lb_tilt_alarm.pack(anchor="w", pady=(2, 0))

        ttk.Label(right, text="Samping (pitch)", style="Muted.TLabel"
                  ).pack(anchor="w", pady=(6, 0))
        self.cv_side = tk.Canvas(right, width=300, height=140, bg=CV_BG,
                                 highlightthickness=0)
        self.cv_side.pack()
        ttk.Label(right, text="Depan (roll)", style="Muted.TLabel"
                  ).pack(anchor="w", pady=(6, 0))
        self.cv_front = tk.Canvas(right, width=300, height=140, bg=CV_BG,
                                  highlightthickness=0)
        self.cv_front.pack()

        g = ttk.Frame(right, style="Card.TFrame")
        g.pack(fill="x", pady=(8, 0))
        self.agv_lb = {}
        items = [("yaw", "Heading"), ("gz", "Yaw rate"),
                 ("speed", "Kecepatan"), ("radius", "Radius belok"),
                 ("x", "Posisi X"), ("y", "Posisi Y"),
                 ("dist", "Jarak tempuh"), ("tilt", "Tilt total"),
                 ("vib", "Getar RMS"), ("peak", "Puncak benturan"),
                 ("cnt", "Jumlah benturan"), ("unc", "Uncertainty 1s")]
        for i, (k, t) in enumerate(items):
            r, c = divmod(i, 2)
            ttk.Label(g, text=t, style="Muted.TLabel"
                      ).grid(row=r, column=c * 2, sticky="w",
                             padx=(0, 4), pady=1)
            lb = ttk.Label(g, text="-", style="Val.TLabel", width=14)
            lb.grid(row=r, column=c * 2 + 1, sticky="w", padx=(0, 10))
            self.agv_lb[k] = lb

        th = ttk.LabelFrame(right, text="Ambang peringatan & orientasi",
                            padding=6)
        th.pack(fill="x", pady=(8, 0))
        ttk.Label(th, text="Miring (°)", style="Card.TLabel"
                  ).grid(row=0, column=0, sticky="w")
        self.sp_tilt = ttk.Spinbox(th, from_=1, to=45, width=6, increment=1)
        self.sp_tilt.set("8")
        self.sp_tilt.grid(row=0, column=1, padx=4)
        ttk.Label(th, text="Benturan (g)", style="Card.TLabel"
                  ).grid(row=0, column=2, sticky="w", padx=(8, 0))
        self.sp_shock = ttk.Spinbox(th, from_=0.05, to=4, width=6,
                                     increment=0.05)
        self.sp_shock.set("0.30")
        self.sp_shock.grid(row=0, column=3, padx=4)
        ttk.Label(th, text="Getar RMS (g)", style="Card.TLabel"
                  ).grid(row=1, column=0, sticky="w", pady=3)
        self.sp_vib = ttk.Spinbox(th, from_=0.005, to=1, width=6,
                                   increment=0.005)
        self.sp_vib.set("0.05")
        self.sp_vib.grid(row=1, column=1, padx=4)
        self.v_invyaw = tk.BooleanVar(value=False)
        self.v_invpitch = tk.BooleanVar(value=False)
        self.v_invroll = tk.BooleanVar(value=False)
        ck = ttk.Frame(th, style="Card.TFrame")
        ck.grid(row=2, column=0, columnspan=4, sticky="w")
        ttk.Checkbutton(ck, text="Balik yaw", variable=self.v_invyaw
                        ).pack(side="left", padx=2)
        ttk.Checkbutton(ck, text="Balik pitch", variable=self.v_invpitch
                        ).pack(side="left", padx=2)
        ttk.Checkbutton(ck, text="Balik roll", variable=self.v_invroll
                        ).pack(side="left", padx=2)

        self.txt_ev = tk.Text(right, height=6, width=40, bg=PANEL2, fg=FG,
                              relief="flat", font=("Consolas", 9))
        self.txt_ev.pack(fill="x", pady=(8, 0))
        self.txt_ev.insert("end", "Log kejadian:\n")

    # ================================================================ AGV 3D
    def _build_agv3d(self):
        f = self.tab_agv3d
        f.columnconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)

        ctl = ttk.Frame(f, style="Card.TFrame", padding=6)
        ctl.grid(row=0, column=0, sticky="ew", pady=(6, 2))

        ttk.Label(ctl, text="Elevasi (°)", style="Card.TLabel"
                  ).pack(side="left", padx=4)
        self.v_3d_elev = tk.DoubleVar(value=25.0)
        ttk.Scale(ctl, from_=-80, to=80, variable=self.v_3d_elev,
                  length=120).pack(side="left")

        ttk.Label(ctl, text="Azimuth (°)", style="Card.TLabel"
                  ).pack(side="left", padx=(14, 4))
        self.v_3d_azim = tk.DoubleVar(value=-55.0)
        ttk.Scale(ctl, from_=-180, to=180, variable=self.v_3d_azim,
                  length=120).pack(side="left")

        ttk.Label(ctl, text="Zoom", style="Card.TLabel"
                  ).pack(side="left", padx=(14, 4))
        self.v_3d_zoom = tk.DoubleVar(value=1.0)
        ttk.Scale(ctl, from_=0.4, to=3.0, variable=self.v_3d_zoom,
                  length=100).pack(side="left")

        self.v_3d_follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Kamera ikut",
                        variable=self.v_3d_follow).pack(side="left", padx=10)
        self.v_3d_trail = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Trail",
                        variable=self.v_3d_trail).pack(side="left", padx=10)
        self.v_3d_uncert = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Ellipse 1s",
                        variable=self.v_3d_uncert).pack(side="left", padx=10)
        self.v_3d_axes = tk.BooleanVar(value=True)
        ttk.Checkbutton(ctl, text="Sumbu IMU",
                        variable=self.v_3d_axes).pack(side="left", padx=10)

        self.fig3d = Figure(figsize=(11, 7), facecolor=PLOT_BG)
        self.ax3d = self.fig3d.add_subplot(111, projection="3d",
                                            facecolor=PLOT_PANEL)
        self.canvas3d = FigureCanvasTkAgg(self.fig3d, master=f)
        self.canvas3d.get_tk_widget().grid(row=1, column=0, sticky="nsew")

        self.lb_3d_info = ttk.Label(
            f, style="Muted.TLabel",
            text="3D view — drag mouse untuk rotasi, scroll untuk zoom")
        self.lb_3d_info.grid(row=2, column=0, sticky="w", padx=6, pady=4)

        self._3d_last_draw = 0.0

    def _speed_zero(self):
        self.v_speed.set(0.0)
        self.lb_spd.configure(text="+0.00 m/s")

    def reset_agv(self):
        self.agv.update(x=0.0, y=0.0, vx=0.0, vy=0.0, dist=0.0, speed=0.0,
                        t_last=None, still_t=0.0,
                        unc_a=0.0, unc_b=0.0, unc_phi=0.0)
        self.trail.clear()
        self.trail.append((0.0, 0.0))
        self.shock_count = 0
        self.shock_hist.clear()
        self.ekf = EKF2D()
        self.ekf_initialized = False

    def zero_heading(self):
        sy = -1.0 if self.v_invyaw.get() else 1.0
        self.yaw_offset = -sy * self.agv["raw_yaw"]
        # Saat heading AGV = 0°, arah dunia yang benar adalah +Y (90° dari +X).
        self.ekf.x[4] = math.radians(AGV_FORWARD_OFFSET_DEG)
        self.ekf_initialized = True
        self.msg(
            f"Heading 0° disetel ke depan AGV (+Y). IMU {IMU_FORWARD_SENSOR_AXIS} "
            "diasumsikan searah depan; +Z ke atas.",
            GOOD
        )

    def _on_mode_change(self, _event=None):
        """Pindah ke EKF dengan posisi dan heading awal yang konsisten."""
        if self.cb_mode.current() == 1:
            a = self.agv
            world_yaw = self._wrap(a["yaw"] + AGV_FORWARD_OFFSET_DEG)
            self.ekf = EKF2D()
            self.ekf.x[:5] = [
                a["x"], a["y"], a["vx"], a["vy"], math.radians(world_yaw)
            ]
            self.ekf_initialized = True

    def _ev(self, text):
        self.txt_ev.insert("end", f"{datetime.now():%H:%M:%S}  {text}\n")
        n = int(self.txt_ev.index("end-1c").split(".")[0])
        if n > 200:
            self.txt_ev.delete("1.0", f"{n - 200}.0")
        self.txt_ev.see("end")

    def _agv_on_sample(self, s):
        t = s[0]
        d = dict(zip(CH, s[1:]))

        # Heading yang ditampilkan tetap relatif terhadap arah depan AGV.
        sy = -1.0 if self.v_invyaw.get() else 1.0
        yaw = self._wrap(sy * d["yaw"] + self.yaw_offset)
        world_yaw = self._wrap(yaw + AGV_FORWARD_OFFSET_DEG)

        roll = (-1.0 if self.v_invroll.get() else 1.0) * d["roll"]
        pitch = (-1.0 if self.v_invpitch.get() else 1.0) * d["pitch"]

        a = self.agv
        a.update(
            yaw=yaw,
            raw_yaw=d["yaw"],
            gz=sy * d["gz"],
            roll=roll,
            pitch=pitch
        )

        # Inisialisasi sudut EKF agar sejak sampel pertama menghadap +Y.
        if not self.ekf_initialized:
            self.ekf.x[4] = math.radians(world_yaw)
            self.ekf_initialized = True

        dt = (0.0 if a["t_last"] is None
              else min(max(t - a["t_last"], 0.0), 0.5))
        a["t_last"] = t
        if dt <= 0:
            return

        # Sudut dunia: 0° heading AGV = +Y; +90° heading = -X.
        psi = math.radians(world_yaw)

        if self.cb_mode.current() == 0:
            v = self.v_speed.get()
            a["vx"], a["vy"] = v * math.cos(psi), v * math.sin(psi)
            a["speed"] = v
            a["x"] += a["vx"] * dt
            a["y"] += a["vy"] * dt
            a["unc_a"] = a["unc_b"] = 0.0
        else:
            # Akselerasi body: +X IMU longitudinal (maju), +Y IMU lateral.
            # Rumus kompensasi gravitasi ini mengasumsikan IMU +Z ke atas.
            r, p = math.radians(roll), math.radians(pitch)
            cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
            ax_b = (cp * d["ax"] + sp * sr * d["ay"]
                    + sp * cr * d["az"]) * 9.81
            ay_b = (cr * d["ay"] - sr * d["az"]) * 9.81

            if abs(ax_b) < 0.08:
                ax_b = 0.0
            if abs(ay_b) < 0.08:
                ay_b = 0.0

            # Gunakan yaw dunia (+90° offset) dan gyro yang sudah dikoreksi tanda.
            self.ekf.predict(
                (ax_b, ay_b),
                math.radians(a["gz"]),
                math.radians(world_yaw),
                dt
            )

            amag = math.sqrt(d["ax"] ** 2 + d["ay"] ** 2 + d["az"] ** 2)
            gmag = math.sqrt(d["gx"] ** 2 + d["gy"] ** 2 + d["gz"] ** 2)
            if gmag < 2.0 and abs(amag - 1.0) < 0.03:
                a["still_t"] += dt
            else:
                a["still_t"] = 0.0

            if a["still_t"] > 0.3:
                self.ekf.update_zupt()
            if int(t * 2) % 2 == 0:
                self.ekf.update_yaw(math.radians(world_yaw))

            x, y = self.ekf.pos
            vx, vy = self.ekf.vel
            a["x"], a["y"] = x, y
            a["vx"], a["vy"] = vx, vy
            a["speed"] = vx * math.cos(psi) + vy * math.sin(psi)

            cov = self.ekf.pos_cov
            eigvals, eigvecs = np.linalg.eigh(cov)
            a["unc_a"] = math.sqrt(max(eigvals[0], 0.0))
            a["unc_b"] = math.sqrt(max(eigvals[1], 0.0))
            a["unc_phi"] = math.degrees(
                math.atan2(eigvecs[1, 1], eigvecs[0, 1])
            )

        a["dist"] += math.hypot(a["vx"], a["vy"]) * dt
        lx_, ly_ = self.trail[-1]
        if math.hypot(a["x"] - lx_, a["y"] - ly_) > 0.01:
            self.trail.append((a["x"], a["y"]))

    def _agv_analyze(self):
        tail = list(self.buf)[-400:]
        if not tail:
            return
        a = self.agv
        thr_shock = self._f(self.sp_shock, 0.30)
        for s in tail:
            if s[0] <= self.agv_last_t:
                continue
            dev = math.sqrt(s[4] ** 2 + s[5] ** 2 + s[6] ** 2) - 1.0
            self.shock_hist.append((s[0], abs(dev)))
            if abs(dev) > thr_shock and s[0] - self.last_shock_t > 0.5:
                self.last_shock_t = s[0]
                self.shock_count += 1
                self._ev(f"BENTURAN {abs(dev):.2f} g | "
                         f"roll {s[1]:+.1f}° pitch {s[2]:+.1f}°")
        self.agv_last_t = tail[-1][0]
        tN = tail[-1][0]
        win = np.array([s for s in tail if s[0] >= tN - 1.0])
        amag = np.sqrt(win[:, 4] ** 2 + win[:, 5] ** 2 + win[:, 6] ** 2)
        a["vib"] = float(np.std(amag)) if len(amag) > 3 else 0.0
        gmean = float(np.mean(
            np.sqrt(win[:, 7] ** 2 + win[:, 8] ** 2 + win[:, 9] ** 2)))
        a["shock_peak"] = max(
            [h[1] for h in self.shock_hist if h[0] >= tN - 3.0] or [0.0])
        last = tail[-1]
        am = math.sqrt(last[4] ** 2 + last[5] ** 2 + last[6] ** 2)
        a["tilt"] = (math.degrees(math.acos(
            max(-1.0, min(1.0, last[6] / am)))) if am > 1e-6 else 0.0)
        if tN - self.last_shock_t < 1.5:
            self.agv_state = "BENTURAN"
        elif a["vib"] > self._f(self.sp_vib, 0.05):
            self.agv_state = "GETAR"
        elif gmean > 3.0 or abs(a["speed"]) > 0.02:
            self.agv_state = "BERGERAK"
        else:
            self.agv_state = "DIAM"

    def _agv_tick(self):
        try:
            self._agv_analyze()
            sel = self.nb.select()
            if sel == str(self.tab_agv):
                self._draw_top()
                self._draw_side()
                self._draw_front()
                self._agv_readouts()
            elif sel == str(self.tab_agv3d):
                self._draw_3d()
        except Exception:
            traceback.print_exc()
        self.root.after(50, self._agv_tick)

    def _agv_readouts(self):
        a, L = self.agv, self.agv_lb
        L["yaw"].configure(text=f"{a['yaw']:+.1f}°")
        L["gz"].configure(text=f"{a['gz']:+.1f} °/s")
        L["speed"].configure(text=f"{a['speed']:+.2f} m/s")
        if abs(a["gz"]) > 1.5 and abs(a["speed"]) > 0.02:
            L["radius"].configure(
                text=f"{abs(a['speed'] / math.radians(a['gz'])):.2f} m")
        elif abs(a["gz"]) > 1.5:
            L["radius"].configure(text="putar di tempat")
        else:
            L["radius"].configure(text="lurus")
        L["x"].configure(text=f"{a['x']:+.2f} m")
        L["y"].configure(text=f"{a['y']:+.2f} m")
        L["dist"].configure(text=f"{a['dist']:.2f} m")
        L["tilt"].configure(text=f"{a['tilt']:.1f}°")
        L["vib"].configure(text=f"{a['vib']:.3f} g")
        L["peak"].configure(text=f"{a['shock_peak']:.2f} g")
        L["cnt"].configure(text=str(self.shock_count))
        L["unc"].configure(
            text=f"±{a['unc_b']:.3f} m" if a["unc_b"] > 0 else "—")
        colors = {"DIAM": (GOOD, "#ffffff"), "BERGERAK": (ACCENT, "#ffffff"),
                  "GETAR": (WARN, "#ffffff"), "BENTURAN": (BAD, "#ffffff")}
        bg, fg = colors[self.agv_state]
        self.lb_state.configure(text=self.agv_state, bg=bg, fg=fg)
        lim = self._f(self.sp_tilt, 8.0)
        if a["tilt"] > lim:
            self.lb_tilt_alarm.configure(
                text=f"MIRING {a['tilt']:.1f}° (batas {lim:.0f}°)")
        else:
            self.lb_tilt_alarm.configure(text="")

    # -------------------------------------------------------------- gambar 2D
    def _draw_top(self):
        c = self.cv_top
        W, H = max(c.winfo_width(), 300), max(c.winfo_height(), 240)
        a = self.agv
        sc = float(self.v_zoom.get())
        camx, camy = (a["x"], a["y"]) if self.v_follow.get() else (0.0, 0.0)
        c.delete("all")

        def P(x, y):
            return (W / 2 + (x - camx) * sc, H / 2 - (y - camy) * sc)

        step = 1.0 if sc >= 20 else 5.0
        gx = math.floor((camx - W / 2 / sc) / step) * step
        while gx <= camx + W / 2 / sc:
            px = P(gx, 0)[0]
            c.create_line(px, 0, px, H,
                          fill=CV_AXIS if abs(gx) < 1e-6 else CV_GRID)
            gx += step
        gy = math.floor((camy - H / 2 / sc) / step) * step
        while gy <= camy + H / 2 / sc:
            py = P(0, gy)[1]
            c.create_line(0, py, W, py,
                          fill=CV_AXIS if abs(gy) < 1e-6 else CV_GRID)
            gy += step

        pts = list(self.trail)
        if len(pts) > 1500:
            pts = pts[::len(pts) // 1500 + 1] + [pts[-1]]
        if len(pts) > 1:
            flat = [v for p in pts for v in P(*p)]
            c.create_line(*flat, fill=CV_TRAIL, width=2)

        sx0, sy0 = P(0, 0)
        c.create_oval(sx0 - 4, sy0 - 4, sx0 + 4, sy0 + 4, outline=MUTED)
        c.create_text(sx0 + 8, sy0 - 8, text="start", fill=MUTED,
                      anchor="w", font=("Segoe UI", 8))

        # Model lokal +X adalah depan; pada koordinat dunia depan AGV = +Y.
        psi = math.radians(a["yaw"] + AGV_FORWARD_OFFSET_DEG)
        cs, sn = math.cos(psi), math.sin(psi)

        def Wp(px, py):
            return P(a["x"] + px * cs - py * sn, a["y"] + px * sn + py * cs)

        Lh, Wh = 0.40, 0.275
        c.create_polygon([Wp(Lh, Wh), Wp(Lh, -Wh), Wp(-Lh, -Wh), Wp(-Lh, Wh)],
                         fill=CV_BODY, outline=CV_BODY_OUTLINE, width=2)
        for sgn, lab in ((1, "L"), (-1, "R")):
            yc = sgn * (Wh - 0.01)
            c.create_polygon([Wp(0.10, yc + 0.035), Wp(0.10, yc - 0.035),
                              Wp(-0.10, yc - 0.035), Wp(-0.10, yc + 0.035)],
                             fill=CV_WHEEL, outline=FG)
            tx, ty = Wp(0, sgn * (Wh + 0.09))
            c.create_text(tx, ty, text=lab, fill=MUTED,
                          font=("Segoe UI", 8, "bold"))
        for cx_, cy_ in ((0.30, 0.20), (0.30, -0.20),
                         (-0.30, 0.20), (-0.30, -0.20)):
            px, py = Wp(cx_, cy_)
            r = max(2.0, 0.035 * sc)
            c.create_oval(px - r, py - r, px + r, py + r,
                          fill=CV_AXIS, outline="")
        c.create_line(*Wp(Lh, Wh), *Wp(Lh, -Wh), fill=WARN, width=4)
        ix, iy = Wp(0.10, 0.0)
        c.create_rectangle(ix - 4, iy - 4, ix + 4, iy + 4,
                           fill=CV_IMU, outline="")
        c.create_text(ix + 8, iy + 10, text="IMU", fill=CV_IMU,
                      anchor="w", font=("Segoe UI", 8))
        c.create_line(*Wp(0, 0), *Wp(Lh + 0.45, 0), fill=GOOD, width=3,
                      arrow=tk.LAST)
        if abs(a["speed"]) > 0.03:
            vlen = max(-1.5, min(1.5, a["speed"])) * 0.8
            c.create_line(*Wp(0, 0), *Wp(vlen, 0), fill=WARN, width=2,
                          dash=(4, 3))

        if a["unc_b"] > 0.01:
            pts_ell = []
            for k in range(36):
                th = 2 * math.pi * k / 36
                ex = (a["unc_b"] * math.cos(th) * math.cos(psi)
                      - a["unc_a"] * math.sin(th) * math.sin(psi))
                ey = (a["unc_b"] * math.cos(th) * math.sin(psi)
                      + a["unc_a"] * math.sin(th) * math.cos(psi))
                pts_ell.extend(P(a["x"] + ex, a["y"] + ey))
            if len(pts_ell) >= 4:
                c.create_polygon(pts_ell, outline=CV_UNCERT, fill="",
                                 width=2, dash=(4, 3))

        # Kompas koordinat dunia: +X ke kanan, +Y ke atas (depan AGV).
        ox, oy = 66, 76
        c.create_line(ox, oy, ox + 34, oy, fill=C_X, width=2, arrow=tk.LAST)
        c.create_text(ox + 39, oy, text="+X", fill=C_X, anchor="w",
                      font=("Segoe UI", 8, "bold"))
        c.create_line(ox, oy, ox, oy - 34, fill=C_Y, width=2, arrow=tk.LAST)
        c.create_text(ox, oy - 40, text="+Y DEPAN", fill=C_Y, anchor="s",
                      font=("Segoe UI", 8, "bold"))

        bx, by = 20, H - 24
        c.create_line(bx, by, bx + sc, by, fill=FG, width=2)
        c.create_text(bx + sc / 2, by - 10, text="1 m", fill=FG,
                      font=("Segoe UI", 8))
        c.create_text(W - 10, 12, anchor="e", fill=MUTED,
                      font=("Segoe UI", 9),
                      text=f"Heading {a['yaw']:+.1f}°   "
                           f"X {a['x']:+.2f}  Y {a['y']:+.2f} m")
        c.create_text(10, 12, anchor="w", fill=MUTED,
                      font=("Segoe UI", 9),
                      text="Tampak atas: depan=+Y | 0°=+Y | +yaw=belok kiri")

    def _draw_side(self):
        c = self.cv_side
        W, H, sc = 300, 140, 175
        c.delete("all")
        gy = H - 24
        c.create_line(8, gy, W - 8, gy, fill=CV_AXIS, width=2)
        al = math.radians(self.agv["pitch"])
        ca, sa = math.cos(al), math.sin(al)

        def T(x, z):
            zr = z - 0.10
            X, Z = x * ca - zr * sa, x * sa + zr * ca
            return (W / 2 + X * sc, gy - (Z + 0.10) * sc)

        c.create_polygon([*T(0.40, 0.30), *T(0.40, 0.12),
                          *T(-0.40, 0.12), *T(-0.40, 0.30)],
                         fill=CV_BODY, outline=CV_BODY_OUTLINE, width=2)
        c.create_line(*T(0.40, 0.30), *T(0.40, 0.12), fill=WARN, width=4)
        for x in (0.30, -0.30):
            px, py = T(x, 0.04)
            c.create_oval(px - 4, py - 4, px + 4, py + 4,
                          fill=CV_AXIS, outline="")
        wx, wy = W / 2, gy - 0.10 * sc
        r = 0.10 * sc
        c.create_oval(wx - r, wy - r, wx + r, wy + r,
                      fill=CV_WHEEL, outline=FG, width=2)
        ix, iy = T(0.10, 0.30)
        c.create_rectangle(ix - 4, iy - 8, ix + 4, iy,
                           fill=CV_IMU, outline="")
        c.create_line(8, wy, W - 8, wy, fill=CV_GRID, dash=(3, 4))
        c.create_text(10, 10, anchor="w", fill=FG, font=("Consolas", 10),
                      text=f"Pitch {self.agv['pitch']:+.1f}°")
        c.create_text(W - 10, 10, anchor="e", fill=MUTED,
                      font=("Segoe UI", 8), text="DEPAN (+Y saat heading 0°)")

    def _draw_front(self):
        c = self.cv_front
        W, H, sc = 300, 140, 175
        c.delete("all")
        gy = H - 24
        c.create_line(8, gy, W - 8, gy, fill=CV_AXIS, width=2)
        ph = math.radians(self.agv["roll"])
        cp, sp = math.cos(ph), math.sin(ph)

        def T(y, z):
            zr = z - 0.10
            X, Z = y * cp + zr * sp, -y * sp + zr * cp
            return (W / 2 + X * sc, gy - (Z + 0.10) * sc)

        c.create_polygon([*T(-0.275, 0.30), *T(0.275, 0.30),
                          *T(0.275, 0.12), *T(-0.275, 0.12)],
                         fill=CV_BODY, outline=CV_BODY_OUTLINE, width=2)
        for y0 in (-0.31, 0.25):
            c.create_polygon([*T(y0, 0.20), *T(y0 + 0.06, 0.20),
                              *T(y0 + 0.06, 0.0), *T(y0, 0.0)],
                             fill=CV_WHEEL, outline=FG, width=2)
        ix, iy = T(0.0, 0.30)
        c.create_rectangle(ix - 4, iy - 8, ix + 4, iy,
                           fill=CV_IMU, outline="")
        c.create_text(10, 10, anchor="w", fill=FG, font=("Consolas", 10),
                      text=f"Roll {self.agv['roll']:+.1f}°")
        c.create_text(10, H - 10, anchor="w", fill=MUTED,
                      font=("Segoe UI", 8), text="L")
        c.create_text(W - 10, H - 10, anchor="e", fill=MUTED,
                      font=("Segoe UI", 8), text="R")

    # -------------------------------------------------------------- gambar 3D
    def _draw_3d(self):
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection

        now = time.time()
        if now - self._3d_last_draw < 0.08:
            return
        self._3d_last_draw = now

        ax = self.ax3d
        a = self.agv

        ax.clear()
        ax.set_xlabel("X (m)", color=PLOT_FG, fontsize=9)
        ax.set_ylabel("Y (m)", color=PLOT_FG, fontsize=9)
        ax.set_zlabel("Z (m)", color=PLOT_FG, fontsize=9)
        ax.tick_params(colors=PLOT_MUTED, labelsize=7)
        for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
            pane.set_facecolor(PLOT_PANEL)
            pane.set_edgecolor(PLOT_GRID)
            pane.fill = False
        ax.grid(True, color=PLOT_GRID)

        ax.view_init(elev=self.v_3d_elev.get(), azim=self.v_3d_azim.get())

        # ground plane
        span_plane = 6.0
        gx = np.linspace(-span_plane, span_plane, 13)
        gy = np.linspace(-span_plane, span_plane, 13)
        X, Y = np.meshgrid(gx, gy)
        Z = np.zeros_like(X)
        ax.plot_wireframe(X, Y, Z, color=PLOT_GRID, linewidth=0.5, alpha=0.6)

        # trail
        if self.v_3d_trail.get() and len(self.trail) > 1:
            pts = np.array(list(self.trail))
            if len(pts) > 800:
                step = len(pts) // 800 + 1
                pts = np.vstack([pts[::step], pts[-1:]])
            ax.plot(pts[:, 0], pts[:, 1], np.zeros(len(pts)),
                    color=CV_TRAIL, linewidth=2, alpha=0.75)

        # body transform
        # Rotasi tetap memakai model lokal +X=depan, tetapi dunia +Y=depan.
        R = rot_zyx(
            a["roll"], a["pitch"],
            a["yaw"] + AGV_FORWARD_OFFSET_DEG
        )
        pos = np.array([a["x"], a["y"], 0.0])

        # body
        L, W, H = 0.80, 0.55, 0.28
        body_local = box_faces(L, W, H, cx=0.0, cy=0.0, cz=0.10 + H / 2)
        body_world = [np.array(f) @ R.T + pos for f in body_local]
        body = Poly3DCollection(body_world, facecolors=CV_BODY,
                                edgecolors=CV_BODY_OUTLINE,
                                linewidths=1.2, alpha=0.88)
        ax.add_collection3d(body)

        # wheels
        wheel_specs = [
            ( 0.28,  0.30, 0.06, 0.20, 0.05, 0.18),
            ( 0.28, -0.30, 0.06, 0.20, 0.05, 0.18),
            (-0.28,  0.30, 0.06, 0.20, 0.05, 0.18),
            (-0.28, -0.30, 0.06, 0.20, 0.05, 0.18),
            ( 0.38,  0.20, 0.05, 0.08, 0.08, 0.08),
            ( 0.38, -0.20, 0.05, 0.08, 0.08, 0.08),
        ]
        for wx, wy, wz, wl, ww, wh in wheel_specs:
            wf_local = box_faces(wl, ww, wh, cx=wx, cy=wy, cz=wz + wh / 2)
            wf_world = [np.array(f) @ R.T + pos for f in wf_local]
            wheel = Poly3DCollection(wf_world, facecolors=CV_WHEEL,
                                      edgecolors=FG, linewidths=0.5,
                                      alpha=0.95)
            ax.add_collection3d(wheel)

        # IMU marker
        imu_local = np.array([0.10, 0.0, 0.10 + H + 0.05])
        imu_world = R @ imu_local + pos
        ax.scatter([imu_world[0]], [imu_world[1]], [imu_world[2]],
                   color=CV_IMU, s=70, marker="o", depthshade=False,
                   edgecolors="white", linewidths=1)
        ax.text(imu_world[0], imu_world[1], imu_world[2] + 0.10,
                "IMU", color=CV_IMU, fontsize=9, fontweight="bold")

        # heading arrow
        ax.quiver(pos[0], pos[1], 0.10 + H / 2,
                  R[0, 0] * 0.9, R[1, 0] * 0.9, R[2, 0] * 0.9,
                  color=GOOD, arrow_length_ratio=0.18, linewidth=2.2)

        # IMU axes
        if self.v_3d_axes.get():
            L_axis = 0.35
            for idx, col in enumerate([C_X, C_Y, C_Z]):
                vec = R[:, idx] * L_axis
                ax.quiver(imu_world[0], imu_world[1], imu_world[2],
                          vec[0], vec[1], vec[2],
                          color=col, arrow_length_ratio=0.15, linewidth=1.8)

        # uncertainty ellipse
        if self.v_3d_uncert.get() and a["unc_b"] > 0.01:
            th = np.linspace(0, 2 * np.pi, 48)
            phi = math.radians(a.get("unc_phi", 0.0))
            ex = (a["unc_b"] * np.cos(th) * math.cos(phi)
                  - a["unc_a"] * np.sin(th) * math.sin(phi))
            ey = (a["unc_b"] * np.cos(th) * math.sin(phi)
                  + a["unc_a"] * np.sin(th) * math.cos(phi))
            ax.plot(a["x"] + ex, a["y"] + ey, np.zeros_like(ex),
                    color=CV_UNCERT, linestyle="--", linewidth=1.8,
                    alpha=0.85)

        # limits
        if self.v_3d_follow.get():
            span = 3.0 / max(self.v_3d_zoom.get(), 0.1)
            ax.set_xlim(a["x"] - span, a["x"] + span)
            ax.set_ylim(a["y"] - span, a["y"] + span)
        else:
            ax.set_xlim(-6, 6)
            ax.set_ylim(-6, 6)
        ax.set_zlim(0, 1.8)
        try:
            ax.set_box_aspect([1, 1, 0.35])
        except Exception:
            pass

        self.lb_3d_info.configure(
            text=f"Heading {a['yaw']:+.1f}° (0°=+Y)   Roll {a['roll']:+.1f}°   "
                 f"Pitch {a['pitch']:+.1f}°   "
                 f"X {a['x']:+.2f}  Y {a['y']:+.2f} m   "
                 f"Tilt {a['tilt']:.1f}°   "
                 f"unc ±{a['unc_b']:.3f} m")

        self.canvas3d.draw_idle()

    # ----------------------------------------------------------- simulasi
    def toggle_sim(self):
        if self.sim_on:
            self.sim_on = False
            self.btn_sim.configure(text="Demo simulasi")
            self.lb_status.configure(text="Terputus", foreground=BAD)
            return
        if self.dev.is_open:
            messagebox.showinfo("Simulasi", "Disconnect dulu.")
            return
        now = time.time()
        self.sim = dict(t0=now, last=now, yaw=0.0, bump_t=now + 3.0,
                        bump_amp=0.0, bump_start=-10.0)
        self.sim_on = True
        self.cb_mode.current(0)
        if abs(self.v_speed.get()) < 0.05:
            self.v_speed.set(0.6)
            self.lb_spd.configure(text="+0.60 m/s")
        self.reset_agv()
        self.btn_sim.configure(text="Stop simulasi")
        self.lb_status.configure(text="MODE SIMULASI", foreground=WARN)
        self._sim_step()

    def _sim_step(self):
        if not self.sim_on:
            return
        sm = self.sim
        now = time.time()
        dt = now - sm["last"]
        sm["last"] = now
        t = now - sm["t0"]
        n = np.random.normal
        wz = 28 * math.sin(0.35 * t) + 6 * math.sin(1.7 * t)
        sm["yaw"] = self._wrap(sm["yaw"] + wz * dt)
        roll = 2.0 * math.sin(0.9 * t)
        pitch = 1.5 * math.sin(0.6 * t)
        if now >= sm["bump_t"]:
            sm["bump_amp"] = 0.7 * (1 if np.random.rand() > 0.5 else -1)
            sm["bump_start"] = now
            sm["bump_t"] = now + np.random.uniform(5, 9)
        k = now - sm["bump_start"]
        bump = (sm["bump_amp"] * math.exp(-k / 0.06)
                * math.cos(2 * math.pi * 18 * k) if k < 0.6 else 0.0)
        roll += 6 * bump
        pitch += 3 * bump
        r, p = math.radians(roll), math.radians(pitch)
        yr = math.radians(sm["yaw"])
        sample = (now, roll, pitch, sm["yaw"],
                  -math.sin(p) + n(0, 0.01),
                  math.sin(r) * math.cos(p) + n(0, 0.01),
                  math.cos(r) * math.cos(p) + bump + n(0, 0.01),
                  n(0, 0.4) + 30 * bump, n(0, 0.4), wz + n(0, 0.3),
                  300 * math.cos(yr), -300 * math.sin(yr), -400.0, 31.0)
        self._on_sample(sample)
        self.root.after(20, self._sim_step)

    # -------------------------------------------------------------- record
    def toggle_record(self):
        if self.rec_writer:
            self.rec_file.close()
            self.rec_file = self.rec_writer = None
            self.btn_rec.configure(text="Rec CSV")
            self.lb_rec.configure(text=f"Tersimpan {self.rec_count} baris")
            return
        name = filedialog.asksaveasfilename(
            defaultextension=".csv",
            initialfile=f"wt901_{datetime.now():%Y%m%d_%H%M%S}.csv",
            filetypes=[("CSV", "*.csv")])
        if not name:
            return
        self.rec_file = open(name, "w", newline="", encoding="utf-8")
        self.rec_writer = csv.writer(self.rec_file)
        self.rec_writer.writerow(["timestamp"]
                                 + [f"{k}_{CH_UNIT[k]}" for k in CH])
        meta = {
            "device": "WT901C485",
            "port": self._port() if self.dev.is_open else "sim",
            "baud": self._baud() if self.dev.is_open else 0,
            "addr": hex(self._addr()) if self.dev.is_open else "0x00",
            "scale": self.scale,
            "rate_sensor_hz": int(RATE_MAP.get(self.cfg["rate"].get(), 10)),
            "bandwidth": self.cfg["bw"].get(),
            "axis_mode": "6-axis" if self.axis6_mode else "9-axis",
            "software": "AGV Monitor Pro v3.1 - Front +Y",
            "coordinate_frame": {
                "world_forward": "+Y",
                "world_right": "+X",
                "world_up": "+Z",
                "imu_forward_sensor_axis": IMU_FORWARD_SENSOR_AXIS,
                "world_yaw_offset_deg": AGV_FORWARD_OFFSET_DEG,
            },
            "start_iso": datetime.now().isoformat(),
        }
        try:
            with open(name.replace(".csv", ".meta.json"), "w",
                      encoding="utf-8") as fh:
                json.dump(meta, fh, indent=2)
        except Exception:
            pass
        self.rec_count = 0
        self.btn_rec.configure(text="Stop Rec")
        self.lb_rec.configure(text=name)

    # --------------------------------------------------------------- close
    def on_close(self):
        try:
            if self.rec_file:
                self.rec_file.close()
            self.disconnect()
        finally:
            self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
