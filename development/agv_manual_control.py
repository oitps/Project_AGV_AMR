


#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AGV MANUAL CONTROL - differential drive, 2 x Kinco iWMC05710 (RS485)

Pemakaian:
    pip install pyserial
    python agv_manual_control.py --check        # cek komunikasi saja (roda TIDAK bergerak)
    python agv_manual_control.py --wheel-test   # tes arah putar tiap roda (ANGKAT AGV dulu!)
    python agv_manual_control.py                # kontrol manual keyboard
    python agv_manual_control.py --hold         # mode "tahan tombol": berhenti saat tombol dilepas

Protokol dideteksi otomatis: Kinco serial (paket 10 byte) dicoba dulu, lalu Modbus RTU.
Mode operasi yang dipakai: 3 (Speed mode dengan akselerasi/deselerasi).
"""
from __future__ import annotations

import argparse
import functools
import json
import os
import struct
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial belum terpasang. Jalankan:  pip install pyserial")

# =============================================================================
#  KONFIGURASI  (bisa diubah di sini atau lewat argumen CLI)
# =============================================================================
BAUDRATE = 115200  # 8N1

# forward_dir = arah putar roda saat AGV MAJU (sesuai pemasangan: roda saling berseberangan)
# Port dipilih berdasarkan USB serial number, bukan nomor COM atau ttyUSB yang bisa berubah.
# Nilai serial number di bawah diambil dari konfigurasi file asli Anda.
LEFT_CFG = dict(name="KIRI", port=None, usb_serial="BG01PPB5A", slave_id=1, forward_dir="CCW")
RIGHT_CFG = dict(name="KANAN", port=None, usb_serial="BG018OWHA", slave_id=1, forward_dir="CW")
SWAP_LEFT_RIGHT = True     # posisi roda kiri/kanan ditukar agar A = KIRI, D = KANAN
RECORD_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "agv_rekaman.json")
LOOP_PAUSE_S = 1.0         # jeda antar pengulangan saat play berulang

WHEEL_DIAMETER_M = 0.150
RATED_RPM = 300.0
DEFAULT_ENCODER_RES = 65536  # 6410:03 Feedback_Resolution (inc/rev)

START_SPEED_RPM = 30.0     # kecepatan awal (pelan dulu!)
SPEED_STEP_RPM = 10.0
SPIN_SCALE = 0.6           # faktor kecepatan putar di tempat terhadap kecepatan dasar
ARC_RATIO = 0.4            # roda dalam = 0.4 x roda luar saat belok lengkung

RAMP_ACCEL_RPM_S = 100.0   # percepatan halus (dihitung di PC), rpm per detik
RAMP_DECEL_RPM_S = 150.0
DRIVE_ACCEL_RPM_S = 600.0  # profile acc/dec di dalam drive (batas keras, dipakai saat e-stop)
LOOP_HZ = 20
STATUS_HZ = 4
SLOW_TELEMETRY_S = 2.0
HOLD_TIMEOUT_S = 0.7       # mode --hold: berhenti jika tak ada tombol selama ini

# =============================================================================
#  REGISTER KINCO (alamat Modbus; untuk Kinco serial dipetakan ke KINCO_OBJECTS)
# =============================================================================
REG_CONTROLWORD = 0x3100   # 6040:00 u16
REG_STATUSWORD = 0x3200    # 6041:00 u16
REG_OP_MODE = 0x3500       # 6060:00 i8
REG_TARGET_SPD = 0x6F00    # 60FF:00 i32 (dec)
REG_PROFILE_ACC = 0x4B00   # 6083:00 u32
REG_PROFILE_DEC = 0x4C00   # 6084:00 u32
REG_MAX_SPEED = 0x4800     # 607F:00 u32 (dec)
REG_MAX_SPD_RPM = 0x4900   # 6080:00 u16 (rpm)
REG_INVERT_DIR = 0x4700    # 607E:00 u8  (0: CCW positif, 1: CW positif)
REG_REAL_RPM = 0x6480      # 60F9:18 i16 rpm
REG_DCBUS = 0x6120         # 60F7:12 i16 V
REG_TEMP_DRV = 0x60B0      # 60F7:0B i16 derajat C
REG_ERR_STATE = 0x1F00     # 2601:00
REG_ERR_STATE2 = 0x2000    # 2602:00
REG_ERR_MORE = 0x2270      # 2603:07

KINCO_OBJECTS = {  # alamat register -> (index, subindex, ukuran byte)
    REG_CONTROLWORD: (0x6040, 0x00, 2), REG_STATUSWORD: (0x6041, 0x00, 2),
    REG_OP_MODE: (0x6060, 0x00, 1), REG_TARGET_SPD: (0x60FF, 0x00, 4),
    REG_PROFILE_ACC: (0x6083, 0x00, 4), REG_PROFILE_DEC: (0x6084, 0x00, 4),
    REG_MAX_SPEED: (0x607F, 0x00, 4), REG_MAX_SPD_RPM: (0x6080, 0x00, 2),
    REG_INVERT_DIR: (0x607E, 0x00, 1), REG_REAL_RPM: (0x60F9, 0x18, 2),
    REG_DCBUS: (0x60F7, 0x12, 2), REG_TEMP_DRV: (0x60F7, 0x0B, 2),
    REG_ERR_STATE: (0x2601, 0x00, 2), REG_ERR_STATE2: (0x2602, 0x00, 2),
    REG_ERR_MORE: (0x2603, 0x07, 2),
}

STATUS_FAULT = 0x0008
STATUS_EN_MASK = 0x006F
STATUS_ENABLED = 0x0027

ERR_STATE_BITS = {
    0: "Error lanjutan (lihat Error_More)", 1: "Encoder ABZ / tidak terhubung",
    2: "Encoder UVW / encoder internal", 3: "Encoder count / CRC encoder", 4: "Suhu drive",
    5: "Over voltage", 6: "Under voltage", 7: "Over current", 8: "Braking resistor",
    9: "Following error posisi", 10: "Logic under voltage", 11: "Overload I2t motor/drive",
    12: "Frekuensi pulsa terlalu tinggi", 13: "Suhu motor",
    14: "Eksitasi motor / komunikasi encoder", 15: "EEPROM"}
ERR_STATE2_BITS = {
    0: "Sensor arus", 1: "Watchdog", 2: "Interrupt abnormal", 3: "MCU ID", 4: "Konfigurasi motor",
    5: "Logic output", 6: "STO1", 7: "STO2", 8: "Enable eksternal", 9: "Limit positif",
    10: "Limit negatif", 11: "SPI internal", 12: "CAN bus terputus"}
ERR_MORE_BITS = {
    1: "Daya braking resistor internal terlalu tinggi", 2: "Short unit braking internal",
    3: "Motor phase loss (kabel motor lepas/putus)", 4: "ADC arus saturasi",
    5: "Encoder read/write error", 6: "Battery error", 7: "STO1", 8: "STO2",
    9: "STO function", 12: "Service timeout", 15: "Loss-of-control"}


class CommError(Exception):
    pass


class ModbusException(CommError):
    """Drive membalas tetapi menolak perintah (tidak perlu diulang)."""


class DriveError(Exception):
    pass


class PortDiscoveryError(Exception):
    """Port USB-serial yang diminta tidak ditemukan atau ambigu."""


# =============================================================================
#  MODBUS RTU (minimal, hanya butuh pyserial)
# =============================================================================
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class ModbusRTU:
    def __init__(self, port: str, baud: int, timeout: float = 0.2):
        self.port = port
        self.lock = threading.Lock()
        self.ser = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                 parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                 timeout=timeout, write_timeout=timeout)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def _read(self, n: int) -> bytes:
        data = self.ser.read(n)
        if len(data) < n:
            raise CommError("timeout (terima %d/%d byte)" % (len(data), n))
        return data

    @staticmethod
    def _check_crc(resp: bytes):
        if struct.unpack("<H", resp[-2:])[0] != crc16(resp[:-2]):
            raise CommError("CRC respons salah")

    def _once(self, slave: int, fc: int, payload: bytes) -> bytes:
        frame = bytes([slave, fc]) + payload
        frame += struct.pack("<H", crc16(frame))
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write(frame)
                self.ser.flush()
                head = self._read(2)
                if head[1] == (fc | 0x80):
                    resp = head + self._read(3)
                    self._check_crc(resp)
                    raise ModbusException("Modbus exception code %d" % resp[2])
                if fc == 0x03:
                    bc = self._read(1)
                    resp = head + bc + self._read(bc[0] + 2)
                else:
                    resp = head + self._read(6)
            except serial.SerialException as e:
                raise CommError("serial error: %s" % e)
        self._check_crc(resp)
        if resp[0] != slave or resp[1] != fc:
            raise CommError("respons tidak cocok dengan request")
        return resp

    def _call(self, slave, fc, payload, retries=2) -> bytes:
        last = None
        for _ in range(retries + 1):
            try:
                return self._once(slave, fc, payload)
            except ModbusException:
                raise
            except CommError as e:
                last = e
                time.sleep(0.01)
        raise last

    def read_regs(self, slave: int, addr: int, count: int):
        resp = self._call(slave, 0x03, struct.pack(">HH", addr, count))
        if resp[2] != count * 2:
            raise CommError("panjang data respons salah")
        return list(struct.unpack(">%dH" % count, resp[3:3 + count * 2]))

    def write_reg(self, slave: int, addr: int, value: int):
        self._call(slave, 0x06, struct.pack(">HH", addr, value & 0xFFFF))

    def write_regs(self, slave: int, addr: int, values):
        n = len(values)
        self._call(slave, 0x10, struct.pack(">HHB", addr, n, 2 * n) + struct.pack(">%dH" % n, *values))


# =============================================================================
#  PROTOKOL SERIAL KINCO 10-byte (sama dengan cara connect di program GUI)
# =============================================================================
class KincoSerial(ModbusRTU):
    """Port serial sama, format paket Kinco. Antarmukanya meniru ModbusRTU."""

    def _object(self, slave, cmd, addr, data=0, retries=2):
        index, sub, _ = KINCO_OBJECTS[addr]
        pkt = struct.pack("<BBHBI", slave, cmd, index, sub, data)
        pkt += bytes([(-sum(pkt)) & 0xFF])
        last = None
        for _ in range(retries + 1):
            try:
                with self.lock:
                    self.ser.reset_input_buffer()
                    self.ser.write(pkt)
                    self.ser.flush()
                    resp = self._read(10)
                if sum(resp) & 0xFF:
                    raise CommError("checksum respons salah")
                if resp[0] != slave or resp[2:5] != pkt[2:5]:
                    raise CommError("respons tidak cocok dengan request")
                if resp[1] == 0x80:
                    raise ModbusException("drive menolak objek %04X:%02X" % (index, sub))
                return resp
            except ModbusException:
                raise
            except serial.SerialException as e:
                last = CommError("serial error: %s" % e)
            except CommError as e:
                last = e
            time.sleep(0.01)
        raise last

    def read_regs(self, slave, addr, count):
        resp = self._object(slave, 0x40, addr)
        size = {0x4F: 1, 0x4B: 2, 0x43: 4}.get(resp[1])
        if size is None:
            raise CommError("kode respons baca 0x%02X tidak dikenal" % resp[1])
        value = int.from_bytes(resp[5:5 + size], "little")
        return [value >> 16, value & 0xFFFF] if count == 2 else [value & 0xFFFF]

    def _write(self, slave, addr, value):
        size = KINCO_OBJECTS[addr][2]
        cmd = {1: 0x2F, 2: 0x2B, 4: 0x23}[size]
        resp = self._object(slave, cmd, addr, value & ((1 << (8 * size)) - 1))
        if resp[1] != 0x60:
            raise CommError("write ditolak (kode 0x%02X)" % resp[1])

    def write_reg(self, slave, addr, value):
        self._write(slave, addr, value)

    def write_regs(self, slave, addr, values):  # urutan [hi, lo]
        self._write(slave, addr, (values[0] << 16) | values[1])


def open_link(port, baud, slave):
    """Coba protokol Kinco dulu, lalu Modbus RTU. Roda tidak bergerak (hanya baca)."""
    for label, cls in (("Kinco serial", KincoSerial), ("Modbus RTU", ModbusRTU)):
        link = cls(port, baud)
        try:
            link.read_regs(slave, REG_STATUSWORD, 1)
            print("   %s: terhubung dengan protokol %s" % (port, label))
            return link
        except CommError as e:
            print("   %s: %s gagal (%s)" % (port, label, e))
            link.close()
    return KincoSerial(port, baud)  # biar error dilaporkan oleh probe()


# =============================================================================
#  DRIVE KINCO
# =============================================================================
class KincoDrive:
    def __init__(self, cfg: dict, port: str, baud: int, word_order: str = "auto"):
        self.name = cfg["name"]
        self.slave = cfg["slave_id"]
        self.forward_dir = cfg["forward_dir"]
        self.port = port
        self.mb = open_link(port, baud, self.slave)
        if isinstance(self.mb, KincoSerial):
            word_order = "hi"  # urutan word hanya relevan untuk Modbus
        self.word_order = "hi" if word_order == "auto" else word_order
        self.auto_order = (word_order == "auto")
        self.res = DEFAULT_ENCODER_RES
        self.dec_per_rpm = 512.0 * self.res / 1875.0
        self.sign = 1
        self.positive_is_ccw = True
        self._last_dec = None

    def close(self):
        self.mb.close()

    # ---- akses register ------------------------------------------------
    def rd16(self, addr, signed=False):
        v = self.mb.read_regs(self.slave, addr, 1)[0]
        return v - 0x10000 if signed and v & 0x8000 else v

    def wr16(self, addr, value):
        self.mb.write_reg(self.slave, addr, value)

    def wr32(self, addr, value):
        v = value & 0xFFFFFFFF
        hi, lo = v >> 16, v & 0xFFFF
        self.mb.write_regs(self.slave, addr, [hi, lo] if self.word_order == "hi" else [lo, hi])

    # ---- konversi satuan -----------------------------------------------
    def rpm_to_dec(self, rpm):          # rpm = N*1875/512/res
        return int(round(rpm * self.dec_per_rpm))

    def accel_to_dec(self, rpm_s):      # rps/s = N*4e6/65536/res
        return max(1, int(round(rpm_s / 60.0 * 65536.0 * self.res / 4_000_000.0)))

    # ---- inisialisasi / enable -----------------------------------------
    def probe(self) -> dict:
        """Tes komunikasi, deteksi urutan word 32-bit, resolusi & arah positif."""
        sw = self.rd16(REG_STATUSWORD)
        info = {"sw": sw, "order_note": ""}
        regs = self.mb.read_regs(self.slave, REG_MAX_SPEED, 2)
        rpm = self.rd16(REG_MAX_SPD_RPM)
        if rpm > 0:
            expect = rpm * 512.0 * DEFAULT_ENCODER_RES / 1875.0
            cand = {"hi": (regs[0] << 16) | regs[1], "lo": (regs[1] << 16) | regs[0]}
            best = min(cand, key=lambda k: abs(cand[k] - expect))
            if abs(cand[best] - expect) <= 0.03 * expect:
                if self.auto_order:
                    self.word_order = best
                self.dec_per_rpm = cand[self.word_order] / rpm
                self.res = int(round(self.dec_per_rpm * 1875.0 / 512.0))
                info["order_note"] = "terdeteksi" if self.auto_order else "manual"
            else:
                info["order_note"] = "TIDAK COCOK dgn encoder %d - pakai default, verifikasi dgn --wheel-test" % DEFAULT_ENCODER_RES
        self.positive_is_ccw = (self.rd16(REG_INVERT_DIR) == 0)
        self.sign = 1 if ((self.forward_dir == "CCW") == self.positive_is_ccw) else -1
        info["mode"] = self.rd16(REG_OP_MODE) & 0xFF
        info["vbus"] = self.rd16(REG_DCBUS, signed=True)
        info["temp"] = self.rd16(REG_TEMP_DRV, signed=True)
        info["errors"] = self.read_errors()
        return info

    def initialize(self, acc_rpm_s: float, dec_rpm_s: float):
        if self.rd16(REG_STATUSWORD) & STATUS_FAULT:
            self.fault_reset()
        self.wr16(REG_CONTROLWORD, 0x06)       # shutdown (disable) sebelum ganti mode
        time.sleep(0.05)
        self.wr16(REG_OP_MODE, 3)               # speed mode dgn acc/dec
        self.wr32(REG_TARGET_SPD, 0)
        self.wr32(REG_PROFILE_ACC, self.accel_to_dec(acc_rpm_s))
        self.wr32(REG_PROFILE_DEC, self.accel_to_dec(dec_rpm_s))
        if (self.rd16(REG_OP_MODE) & 0xFF) != 3:
            raise DriveError("%s: gagal set mode kecepatan (6060=3)" % self.name)
        self._last_dec = None

    def fault_reset(self):
        self.wr16(REG_CONTROLWORD, 0x06)
        time.sleep(0.05)
        self.wr16(REG_CONTROLWORD, 0x86)        # bit7 naik 0->1 = reset fault
        time.sleep(0.10)
        self.wr16(REG_CONTROLWORD, 0x06)
        time.sleep(0.05)

    def enable(self, timeout=2.0):
        if self.rd16(REG_STATUSWORD) & STATUS_FAULT:
            self.fault_reset()
        self.wr32(REG_TARGET_SPD, 0)
        for cw in (0x06, 0x07, 0x0F):
            self.wr16(REG_CONTROLWORD, cw)
            time.sleep(0.03)
        t0, sw = time.monotonic(), 0
        while time.monotonic() - t0 < timeout:
            sw = self.rd16(REG_STATUSWORD)
            if (sw & STATUS_EN_MASK) == STATUS_ENABLED:
                self._last_dec = 0
                return
            if sw & STATUS_FAULT:
                break
            time.sleep(0.05)
        raise DriveError("%s: gagal enable (statusword=0x%04X) %s" % (self.name, sw, self.safe_errors()))

    def disable(self):
        self.wr16(REG_CONTROLWORD, 0x06)        # release (rem/brake otomatis aktif)
        self._last_dec = None

    # ---- gerak -----------------------------------------------------------
    def set_forward_rpm(self, rpm: float, force: bool = False):
        """rpm > 0 = roda berputar ke arah MAJU kendaraan."""
        dec = self.rpm_to_dec(rpm * self.sign)
        if dec == self._last_dec and not force:
            return
        self.wr32(REG_TARGET_SPD, dec)
        self._last_dec = dec

    def forward_rpm_actual(self):
        return self.rd16(REG_REAL_RPM, signed=True) * self.sign

    # ---- telemetri -------------------------------------------------------
    def telemetry(self, slow=False) -> dict:
        t = {"sw": self.rd16(REG_STATUSWORD), "rpm": self.forward_rpm_actual()}
        if slow:
            t["vbus"] = self.rd16(REG_DCBUS, signed=True)
            t["temp"] = self.rd16(REG_TEMP_DRV, signed=True)
        return t

    def read_errors(self):
        out = []
        e1, e2 = self.rd16(REG_ERR_STATE), self.rd16(REG_ERR_STATE2)
        out += [n for b, n in ERR_STATE_BITS.items() if b and e1 >> b & 1]
        out += [n for b, n in ERR_STATE2_BITS.items() if e2 >> b & 1]
        if e1 & 1:
            e3 = self.rd16(REG_ERR_MORE)
            out += [n for b, n in ERR_MORE_BITS.items() if e3 >> b & 1]
        return out

    def safe_errors(self):
        try:
            return "; ".join(self.read_errors())
        except Exception:
            return ""


# =============================================================================
#  AGV (2 drive, dijalankan paralel supaya latensi USB tidak menumpuk)
# =============================================================================
class AGV:
    def __init__(self, left: KincoDrive, right: KincoDrive):
        self.left, self.right = left, right
        self.drives = (left, right)
        self.pool = ThreadPoolExecutor(max_workers=2)

    def _par(self, fns):
        futs = [self.pool.submit(f) for f in fns]
        out = []
        for f in futs:
            try:
                out.append(f.result())
            except Exception as e:  # noqa
                out.append(e)
        return out

    def _par_raise(self, fns):
        out = self._par(fns)
        for o in out:
            if isinstance(o, Exception):
                raise o
        return out

    def call_all(self, method, *a, **kw):
        return self._par_raise([functools.partial(getattr(d, method), *a, **kw) for d in self.drives])

    def probe_all(self):
        return self._par_raise([d.probe for d in self.drives])

    def initialize_all(self, acc, dec):
        self.call_all("initialize", acc, dec)

    def enable_all(self):
        self.call_all("enable")

    def disable_all(self):
        return self._par([d.disable for d in self.drives])

    def set_wheels(self, l_rpm, r_rpm, force=False):
        self._par_raise([functools.partial(self.left.set_forward_rpm, l_rpm, force),
                         functools.partial(self.right.set_forward_rpm, r_rpm, force)])

    def stop_direct(self):
        """Tulis target 0 ke kedua drive (best effort). Drive berhenti sesuai profile decel-nya."""
        return self._par([functools.partial(d.set_forward_rpm, 0.0, True) for d in self.drives])

    def wait_stopped(self, timeout=2.0, thr=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            res = self._par([d.forward_rpm_actual for d in self.drives])
            if all((not isinstance(r, Exception)) and abs(r) <= thr for r in res):
                return True
            time.sleep(0.05)
        return False

    def emergency_stop(self):
        self.stop_direct()
        self.wait_stopped(1.5)
        self.disable_all()

    def read_telemetry(self, slow=False):
        return self._par([functools.partial(d.telemetry, slow) for d in self.drives])

    def shutdown(self, disable=True):
        if disable:
            try:
                self.stop_direct()
                self.wait_stopped(3.0)
                self.disable_all()
            except Exception as e:  # noqa
                print("Peringatan saat shutdown:", e)
        for d in self.drives:
            d.close()
        self.pool.shutdown(wait=False)


# =============================================================================
#  KEYBOARD (Windows: msvcrt, Linux/Jetson: termios)
# =============================================================================
class KeyReader:
    ARROWS_WIN = {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}
    ARROWS_NIX = {b"[A": "UP", b"[B": "DOWN", b"[D": "LEFT", b"[C": "RIGHT"}

    def __enter__(self):
        if os.name != "nt":
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        if os.name != "nt":
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def poll(self):
        keys = []
        if os.name == "nt":
            import msvcrt
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
                    keys.append(self.ARROWS_WIN.get(msvcrt.getwch(), ""))
                elif ch == "\x1b":
                    keys.append("ESC")
                elif ch == "\x03":
                    keys.append("CTRL_C")
                else:
                    keys.append(ch)
        else:
            import select
            while select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(self.fd, 16)
                i = 0
                while i < len(data):
                    if data[i] == 0x1B:
                        if i + 2 < len(data) and data[i + 1] == 0x5B:
                            keys.append(self.ARROWS_NIX.get(data[i + 1:i + 3], ""))
                            i += 3
                            continue
                        keys.append("ESC")
                    else:
                        keys.append(chr(data[i]))
                    i += 1
        return [k for k in keys if k]


# =============================================================================
#  MANUVER  (faktor roda kiri, kanan; positif = roda berputar ke arah MAJU)
#  b = kecepatan dasar (rpm), s = faktor putar di tempat, a = rasio roda dalam
# =============================================================================
MANEUVERS = {
    "stop":       ("STOP",                                  lambda b, s, a: (0.0, 0.0)),
    "forward":    ("Maju",                                  lambda b, s, a: (b, b)),
    "backward":   ("Mundur",                                lambda b, s, a: (-b, -b)),
    "spin_left":  ("Putar di tempat ke KIRI",               lambda b, s, a: (-b * s, b * s)),
    "spin_right": ("Putar di tempat ke KANAN",              lambda b, s, a: (b * s, -b * s)),
    "arc_fl":     ("Maju lengkung KIRI",                    lambda b, s, a: (b * a, b)),
    "arc_fr":     ("Maju lengkung KANAN",                   lambda b, s, a: (b, b * a)),
    "arc_bl":     ("Mundur lengkung KIRI (ekor ke kiri)",   lambda b, s, a: (-b * a, -b)),
    "arc_br":     ("Mundur lengkung KANAN (ekor ke kanan)", lambda b, s, a: (-b, -b * a)),
    "pivot_fl":   ("Pivot maju KIRI (poros roda kiri)",     lambda b, s, a: (0.0, b)),
    "pivot_fr":   ("Pivot maju KANAN (poros roda kanan)",   lambda b, s, a: (b, 0.0)),
    "pivot_bl":   ("Pivot mundur KIRI (ekor ke kiri)",      lambda b, s, a: (0.0, -b)),
    "pivot_br":   ("Pivot mundur KANAN (ekor ke kanan)",    lambda b, s, a: (-b, 0.0)),
}
KEYMAP = {
    "w": "forward", "UP": "forward", "s": "backward", "DOWN": "backward",
    "a": "spin_left", "LEFT": "spin_left", "d": "spin_right", "RIGHT": "spin_right",
    "q": "arc_fl", "e": "arc_fr", "z": "arc_bl", "c": "arc_br",
    "u": "pivot_fl", "o": "pivot_fr", "j": "pivot_bl", "l": "pivot_br", " ": "stop",
}

HELP = """
==================== KONTROL MANUAL AGV (differential 2 roda) ====================
  Maju / Mundur ........................ W (panah atas)  / S (panah bawah)
  Putar di tempat kiri / kanan ......... A (panah kiri)  / D (panah kanan)
  Maju lengkung kiri / kanan ........... Q / E
  Mundur lengkung kiri / kanan ......... Z / C      (kiri/kanan = arah ekor AGV)
  Pivot maju  (poros roda kiri/kanan) .. U / O
  Pivot mundur(poros roda kiri/kanan) .. J / L
  STOP halus (servo tetap menahan) ..... SPASI
  EMERGENCY STOP (stop cepat + disable)  X
  Kecepatan -/+ (step 10 rpm) .......... -  /  +   (atau =)
  Kecepatan putar di tempat -/+ ........ [  /  ]
  Lengkung lebih tajam / landai ........ ,  /  .
  Reset fault + enable ulang ........... R
  ---------- REKAM & PLAY ----------
  1 = REKAM (tekan lagi untuk SELESAI)
  2 = PLAY 1x
  3 = PLAY BERULANG
  SPASI = hentikan play
  Bantuan .............................. H atau ?
  Keluar (stop, disable, tutup port) ... ESC atau Ctrl+C
===================================================================================
"""


class Teleop:
    def __init__(self, agv: AGV, args):
        self.agv, self.args = agv, args
        self.base = min(float(args.speed), float(args.max_rpm))
        self.max_rpm = float(args.max_rpm)
        self.spin, self.arc = SPIN_SCALE, ARC_RATIO
        self.accel, self.decel = float(args.accel), float(args.decel)
        self.hold = args.hold
        self.man = "stop"
        self.target = self.current = (0.0, 0.0)
        self.armed = False
        self.comm_err = 0
        self.last_key_t = time.monotonic()
        self.tel = [None, None]
        self.slow = [{}, {}]
        self.msg = ""
        self.rec = None          # list [detik, kiri, kanan] selama merekam
        self.rec_t0 = 0.0
        self.play = None         # data rekaman yang sedang diputar
        self.play_t0 = 0.0
        self.play_i = 0
        self.play_loop = False
        self.play_n = 0

    # ---- rekam & play ----------------------------------------------------
    def toggle_record(self):
        if self.rec is not None:
            self.finish_record()
        elif not self.armed or self.current != (0.0, 0.0) or self.target != (0.0, 0.0):
            self.msg = "Rekam hanya bisa dimulai saat drive aktif dan AGV diam"
        else:
            self.rec, self.rec_t0 = [], time.monotonic()
            self.msg = "REKAM dimulai - gerakkan AGV, tekan 1 untuk selesai"

    def finish_record(self):
        events, self.rec = self.rec, None
        self.man = "stop"
        self.target = (0.0, 0.0)
        if not events:
            self.msg = "Rekaman kosong, rekaman lama tidak diubah"
            return
        if events[-1][1] != 0.0 or events[-1][2] != 0.0:   # selesai saat masih bergerak
            events.append([time.monotonic() - self.rec_t0, 0.0, 0.0])
        start = events[0][0]                # buang waktu diam di awal & akhir
        events = [[t - start, l, r] for t, l, r in events]
        dur = events[-1][0]
        try:
            with open(RECORD_FILE, "w") as fh:
                json.dump(events, fh)
            self.msg = "Rekaman tersimpan (%.1f dtk). 2 = play, 3 = berulang" % dur
        except OSError as e:
            self.msg = "Gagal menyimpan rekaman: %s" % e

    def start_play(self, loop):
        if self.play is not None:
            return
        if self.rec is not None:
            self.msg = "Masih merekam - tekan 1 untuk selesai dulu"
            return
        if not self.armed or self.current != (0.0, 0.0) or self.target != (0.0, 0.0):
            self.msg = "Play hanya bisa dimulai saat drive aktif dan AGV diam"
            return
        try:
            with open(RECORD_FILE) as fh:
                data = [(float(t), float(l), float(r)) for t, l, r in json.load(fh)]
            if not data:
                raise ValueError("kosong")
        except (OSError, ValueError, TypeError) as e:
            self.msg = "Tidak ada rekaman yang bisa diputar (%s)" % e
            return
        self.play, self.play_loop, self.play_n = data, loop, 1
        self.play_t0, self.play_i = time.monotonic(), 0
        self.msg = "PLAY %s - SPASI untuk berhenti" % ("BERULANG" if loop else "1x")

    def stop_play(self, msg):
        self.play = None
        self.man = "stop"
        self.target = (0.0, 0.0)
        self.msg = msg

    def _update_record_play(self, now):
        if self.play is not None:
            t = now - self.play_t0
            while self.play_i < len(self.play) and self.play[self.play_i][0] <= t:
                _, l, r = self.play[self.play_i]
                c = lambda v: max(-self.max_rpm, min(self.max_rpm, v))  # noqa
                self.target = (c(l), c(r))
                self.play_i += 1
            if self.play_i >= len(self.play) and self.current == (0.0, 0.0):
                if not self.play_loop:
                    self.stop_play("PLAY selesai")
                else:
                    self.play_n += 1
                    self.play_t0, self.play_i = now + LOOP_PAUSE_S, 0
                    self.msg = "Pengulangan ke-%d" % self.play_n
        elif self.rec is not None:
            last = tuple(self.rec[-1][1:]) if self.rec else (0.0, 0.0)
            if self.target != last:
                self.rec.append([now - self.rec_t0, self.target[0], self.target[1]])

    # ---- logika manuver --------------------------------------------------
    def _retarget(self):
        l, r = MANEUVERS[self.man][1](self.base, self.spin, self.arc)
        c = lambda v: max(-self.max_rpm, min(self.max_rpm, v))  # noqa
        self.target = (c(l), c(r))

    def _ramp(self, dt):
        (tl, tr), (cl, cr) = self.target, self.current
        dl, dr = tl - cl, tr - cr
        mag = max(abs(dl), abs(dr))
        if mag < 1e-6:
            return False
        rate = self.decel if (tl == 0 and tr == 0) else self.accel
        step = rate * dt
        f = 1.0 if mag <= step else step / mag     # kedua roda sampai target bersamaan
        self.current = (cl + dl * f, cr + dr * f)
        return True

    def handle_key(self, k: str):
        """Return 'QUIT' / 'ESTOP' / None."""
        if len(k) == 1:
            k = k.lower()
        if k in ("ESC", "CTRL_C"):
            return "QUIT"
        if k == "x":
            return "ESTOP"
        if self.play is not None:        # saat play: tombol apa pun yang menggerakkan = stop
            if k in KEYMAP or k in ("1", "2", "3"):
                self.stop_play("PLAY dihentikan")
            elif k == "r":
                self.reset()
            elif k in ("h", "?"):
                print(HELP)
            return None
        if k == "1":
            self.toggle_record()
        elif k in ("2", "3"):
            self.start_play(loop=(k == "3"))
        elif k in KEYMAP:
            if not self.armed:
                self.msg = "Drive nonaktif - tekan R untuk enable"
                return None
            self.man = KEYMAP[k]
            self.last_key_t = time.monotonic()
            self._retarget()
        elif k in ("+", "="):
            self.base = min(self.base + SPEED_STEP_RPM, self.max_rpm)
            self._retarget()
        elif k in ("-", "_"):
            self.base = max(self.base - SPEED_STEP_RPM, 5.0)
            self._retarget()
        elif k == "[":
            self.spin = max(0.1, round(self.spin - 0.1, 2))
            self._retarget()
        elif k == "]":
            self.spin = min(1.0, round(self.spin + 0.1, 2))
            self._retarget()
        elif k == ",":
            self.arc = max(0.0, round(self.arc - 0.1, 2))
            self._retarget()
        elif k == ".":
            self.arc = min(0.9, round(self.arc + 0.1, 2))
            self._retarget()
        elif k == "r":
            self.reset()
        elif k in ("h", "?"):
            print(HELP)
        return None

    # ---- kondisi aman ----------------------------------------------------
    def disarm(self, msg, disable=False):
        self.armed = False
        self.rec = self.play = None
        self.man = "stop"
        self.target = self.current = (0.0, 0.0)
        self.agv.stop_direct()
        if disable:
            self.agv.disable_all()
        self.msg = msg

    def emergency(self):
        self.armed = False
        self.rec = self.play = None
        self.man = "stop"
        self.target = self.current = (0.0, 0.0)
        self.agv.emergency_stop()
        self.msg = "EMERGENCY STOP - drive dinonaktifkan (rem aktif). Tekan R untuk enable ulang"

    def reset(self):
        self.rec = self.play = None
        self.man = "stop"
        self.target = self.current = (0.0, 0.0)
        try:
            self.agv.stop_direct()
            self.agv.initialize_all(DRIVE_ACCEL_RPM_S, DRIVE_ACCEL_RPM_S)
            self.agv.enable_all()
            self.armed, self.comm_err, self.msg = True, 0, "Drive aktif kembali"
        except (CommError, DriveError) as e:
            self.armed, self.msg = False, "Reset gagal: %s" % e

    def soft_stop_blocking(self):
        if self.rec is not None:
            self.finish_record()
        self.play = None
        self.man = "stop"
        self._retarget()
        last = time.monotonic()
        while self.armed and self.current != (0.0, 0.0):
            time.sleep(0.05)
            now = time.monotonic()
            self._ramp(now - last)
            last = now
            self.agv.set_wheels(*self.current)

    # ---- telemetri -------------------------------------------------------
    def poll_telemetry(self, slow):
        res = self.agv.read_telemetry(slow)
        errs = [r for r in res if isinstance(r, Exception)]
        if errs:
            self.comm_err += 1
            if self.comm_err >= 3 and self.armed:
                self.disarm("KOMUNIKASI TERPUTUS (%s) - AGV dihentikan, periksa kabel RS485" % errs[0], disable=True)
            return
        self.comm_err = 0
        self.tel = res
        if slow:
            self.slow = [{"vbus": r.get("vbus"), "temp": r.get("temp")} for r in res]
        if not self.armed:
            return
        for d, t in zip(self.agv.drives, res):
            if t["sw"] & STATUS_FAULT:
                self.disarm("FAULT %s: %s - tekan R untuk reset" % (d.name, d.safe_errors() or "kode tidak diketahui"))
                return
            if (t["sw"] & STATUS_EN_MASK) != STATUS_ENABLED:
                self.disarm("Drive %s tidak dalam kondisi enable (sw=0x%04X) - tekan R" % (d.name, t["sw"]))
                return

    def status_line(self):
        def f(t, k):
            return "%+4d" % t[k] if t else " ---"
        l, r = self.tel
        v = [s.get("vbus") for s in self.slow]
        en = ["EN" if t and (t["sw"] & STATUS_EN_MASK) == STATUS_ENABLED else
              ("FAULT" if t and t["sw"] & STATUS_FAULT else "DIS") for t in self.tel]
        mps = self.base / 60.0 * 3.14159265 * WHEEL_DIAMETER_M
        tag = ("PLAY#%d " % self.play_n) if self.play is not None else ("REKAM(1=selesai) " if self.rec is not None else "")
        return tag + "[%s] %3.0frpm(%.2fm/s) cmd L%+6.1f R%+6.1f | real L%s R%s | Vbus %s/%sV | %s/%s" % (
            MANEUVERS[self.man][0][:18], self.base, mps, self.current[0], self.current[1],
            f(l, "rpm"), f(r, "rpm"), v[0] if v[0] is not None else "-", v[1] if v[1] is not None else "-",
            en[0], en[1])

    # ---- main loop -------------------------------------------------------
    def run(self):
        print(HELP)
        print("Pastikan area sekitar AGV aman. Servo akan di-ENABLE (rem terbuka).")
        input("Tekan ENTER untuk lanjut (Ctrl+C untuk batal)... ")
        self.agv.initialize_all(DRIVE_ACCEL_RPM_S, DRIVE_ACCEL_RPM_S)
        self.agv.enable_all()
        self.armed = True
        self.poll_telemetry(True)
        period, last_t = 1.0 / LOOP_HZ, time.monotonic()
        next_tick, next_status, next_slow = last_t, last_t, last_t + SLOW_TELEMETRY_S
        quit_now = False
        try:
            with KeyReader() as kr:
                while not quit_now:
                    now = time.monotonic()
                    dt, last_t = min(now - last_t, 0.25), now
                    try:
                        for k in kr.poll():
                            act = self.handle_key(k)
                            if act == "QUIT":
                                quit_now = True
                                break
                            if act == "ESTOP":
                                self.emergency()
                        if quit_now:
                            break
                        if self.hold and self.man != "stop" and now - self.last_key_t > HOLD_TIMEOUT_S:
                            self.man = "stop"
                            self._retarget()
                        self._update_record_play(now)
                        if self.armed and self._ramp(dt):
                            self.agv.set_wheels(*self.current)
                        if now >= next_status:
                            slow = now >= next_slow
                            self.poll_telemetry(slow)
                            if slow:
                                next_slow = now + SLOW_TELEMETRY_S
                            next_status = now + 1.0 / STATUS_HZ
                            if self.msg:
                                sys.stdout.write("\r" + " " * 118 + "\r>> " + self.msg + "\n")
                                self.msg = ""
                            sys.stdout.write("\r" + self.status_line().ljust(118)[:118])
                            sys.stdout.flush()
                    except (CommError, DriveError) as e:
                        self.disarm("ERROR KOMUNIKASI/DRIVE: %s - AGV dihentikan. Tekan R untuk coba lagi" % e)
                    next_tick += period
                    delay = next_tick - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    else:
                        next_tick = time.monotonic()
        except KeyboardInterrupt:
            pass
        print("\n\nMenghentikan AGV (ramp turun)...")
        try:
            self.soft_stop_blocking()
        except Exception:
            pass


# =============================================================================
#  UTILITAS CLI
# =============================================================================
def _same_serial(a, b):
    """Cocokkan serial FTDI; beberapa driver Windows menambahkan suffix 'A'."""
    if not a or not b:
        return False
    a = str(a).strip().upper()
    b = str(b).strip().upper()
    return a == b or (abs(len(a) - len(b)) == 1 and (a.startswith(b) or b.startswith(a)))


def _port_inventory():
    """Daftar port serial yang benar-benar dibuat oleh kernel/driver saat ini."""
    return list(list_ports.comports())


def _format_port_inventory(ports):
    if not ports:
        return "  (tidak ada port serial yang terdeteksi oleh pyserial)"
    rows = []
    for p in ports:
        rows.append(
            "  {dev} | serial={serial} | VID:PID={vid}:{pid} | {desc}".format(
                dev=p.device,
                serial=p.serial_number or "-",
                vid=("%04X" % p.vid) if p.vid is not None else "----",
                pid=("%04X" % p.pid) if p.pid is not None else "----",
                desc=p.description or "-",
            )
        )
    return "\n".join(rows)


def resolve_port(cfg, override=None, ports=None):
    """Pilih port berdasarkan USB serial number; jangan fallback ke COM/ttyUSB usang."""
    if override:
        return override

    if ports is None:
        ports = _port_inventory()

    expected = cfg.get("usb_serial")
    if expected:
        matches = [p for p in ports if _same_serial(p.serial_number, expected)]
        if len(matches) == 1:
            return matches[0].device
        if len(matches) > 1:
            raise PortDiscoveryError(
                "Serial USB %s untuk roda %s terdeteksi lebih dari satu kali: %s" %
                (expected, cfg.get("name", "?"), ", ".join(p.device for p in matches))
            )
        raise PortDiscoveryError(
            "USB serial %s untuk roda %s belum muncul sebagai port serial.\n"
            "Port serial yang saat ini dikenali:\n%s\n"
            "Periksa kabel/USB hub/driver FTDI. `lsusb` saja belum menjamin port /dev/ttyUSB* sudah dibuat." %
            (expected, cfg.get("name", "?"), _format_port_inventory(ports))
        )

    fallback = cfg.get("port")
    if fallback:
        return fallback
    raise PortDiscoveryError(
        "Port roda %s belum ditentukan. Isi usb_serial atau gunakan --%s-port." %
        (cfg.get("name", "?"), cfg.get("name", "roda").lower())
    )


def print_detected_ports():
    ports = _port_inventory()
    print("=== PORT SERIAL YANG DIKENALI PYSerial ===")
    print(_format_port_inventory(ports))
    print("\n=== IDENTITAS USB YANG DIHARAPKAN PROGRAM ===")
    print("  Kinco serial BG01PPB5A")
    print("  Kinco serial BG018OWHA")
    print("Catatan: jika FTDI terlihat di `lsusb` tetapi tidak tampil di daftar ini, driver belum membuat device serial.")


def wheel_test(agv: AGV, rpm=20.0, secs=3.0):
    print("\n=== TES ARAH RODA ===")
    print("ANGKAT AGV supaya roda bebas berputar. Tiap roda diputar ke arah MAJU %.0f rpm selama %.0f dtk." % (rpm, secs))
    input("Tekan ENTER untuk mulai (Ctrl+C untuk batal)... ")
    agv.initialize_all(DRIVE_ACCEL_RPM_S, DRIVE_ACCEL_RPM_S)
    agv.enable_all()
    for i, d in enumerate(agv.drives):
        print("\n>> Roda %s (%s, slave %d): harus berputar %s = arah MAJU AGV" % (d.name, d.port, d.slave, d.forward_dir))
        cmd = [0.0, 0.0]
        cmd[i] = rpm
        agv.set_wheels(*cmd)
        time.sleep(secs - 0.5)
        real = d.forward_rpm_actual()
        time.sleep(0.5)
        agv.stop_direct()
        agv.wait_stopped(3.0)
        ok = abs(real - rpm) <= max(4.0, 0.25 * rpm)
        print("   rpm terukur (arah maju positif): %+d  (perintah %+.0f) -> %s" % (
            real, rpm, "OK" if ok else "TIDAK SESUAI: cek arah (--invert) atau skala encoder"))
    print("\nJika ada roda yang berputar MUNDUR saat tes, jalankan dengan --invert atau tukar forward_dir di konfigurasi.")


def parse_args():
    p = argparse.ArgumentParser(description="Kontrol manual AGV differential - 2x Kinco via RS485")
    p.add_argument("--left-port", help="override port roda kiri secara manual, misalnya /dev/ttyUSB0")
    p.add_argument("--right-port", help="override port roda kanan secara manual, misalnya /dev/ttyUSB1")
    p.add_argument("--list-ports", action="store_true", help="tampilkan semua port serial dan identitas USB, lalu keluar")
    p.add_argument("--baud", type=int, default=BAUDRATE)
    p.add_argument("--left-id", type=int, default=LEFT_CFG["slave_id"], help="node/slave ID drive kiri")
    p.add_argument("--right-id", type=int, default=RIGHT_CFG["slave_id"], help="node/slave ID drive kanan")
    p.add_argument("--speed", type=float, default=START_SPEED_RPM, help="kecepatan awal (rpm)")
    p.add_argument("--max-rpm", type=float, default=RATED_RPM, help="batas kecepatan (rpm)")
    p.add_argument("--accel", type=float, default=RAMP_ACCEL_RPM_S, help="ramp percepatan (rpm/s)")
    p.add_argument("--decel", type=float, default=RAMP_DECEL_RPM_S, help="ramp perlambatan (rpm/s)")
    p.add_argument("--word-order", choices=["auto", "hi", "lo"], default="auto", help="urutan word 32-bit (khusus Modbus)")
    p.add_argument("--invert", action="store_true", help="balik arah maju kedua roda")
    p.add_argument("--hold", action="store_true", help="mode tahan-tombol (berhenti otomatis jika tombol dilepas)")
    p.add_argument("--check", action="store_true", help="hanya cek komunikasi lalu keluar")
    p.add_argument("--wheel-test", action="store_true", help="tes arah putar tiap roda (AGV harus diangkat)")
    return p.parse_args()


def main():
    args = parse_args()
    if args.list_ports:
        print_detected_ports()
        return 0

    cfgL, cfgR = dict(LEFT_CFG), dict(RIGHT_CFG)
    if SWAP_LEFT_RIGHT:  # port & arah putar ikut motornya, hanya posisinya ditukar
        cfgL, cfgR = dict(RIGHT_CFG, name="KIRI"), dict(LEFT_CFG, name="KANAN")
    cfgL["slave_id"], cfgR["slave_id"] = args.left_id, args.right_id

    try:
        detected = _port_inventory()
        portL = resolve_port(cfgL, override=args.left_port, ports=detected)
        portR = resolve_port(cfgR, override=args.right_port, ports=detected)
        if os.path.normpath(portL) == os.path.normpath(portR):
            raise PortDiscoveryError(
                "Roda kiri dan kanan mengarah ke port yang sama (%s). "
                "Dua drive tidak boleh menggunakan satu port serial yang sama." % portL
            )
    except PortDiscoveryError as e:
        print("\nGAGAL MENENTUKAN PORT KINCO:", e, sep="\n")
        print("\nDaftar port serial saat ini:")
        print(_format_port_inventory(_port_inventory()))
        print("\nJalankan `python agv_manual_control.py --list-ports` untuk melihat identitas port.")
        print("Jika hanya satu /dev/ttyUSB yang muncul, perbaiki deteksi USB/driver terlebih dahulu; program kontrol tidak dapat membuat port yang belum dikenali kernel.")
        return 2

    print("Roda KIRI  (Kinco 1) -> %s  slave %d  maju=%s" % (portL, cfgL["slave_id"], cfgL["forward_dir"]))
    print("Roda KANAN (Kinco 2) -> %s  slave %d  maju=%s" % (portR, cfgR["slave_id"], cfgR["forward_dir"]))

    drives = []
    try:
        for cfg, port in ((cfgL, portL), (cfgR, portR)):
            drives.append(KincoDrive(cfg, port, args.baud, args.word_order))
    except (serial.SerialException, OSError) as e:
        print("\nGagal membuka port: %s\nCek: nama port benar? port sedang dipakai program lain "
              "(GUI / KincoServo+)? di Linux sudah masuk grup dialout?" % e)
        for d in drives:
            d.close()
        return 1

    agv = AGV(*drives)
    enabled_any = False
    try:
        infos = agv.probe_all()
        for d, inf in zip(drives, infos):
            if args.invert:
                d.sign = -d.sign
            print("\n[%s] sw=0x%04X mode=%d Vbus=%dV suhu=%dC  word32=%s(%s)  res=%d  rpm->dec=%.1f  arah positif=%s  sign=%+d" % (
                d.name, inf["sw"], inf["mode"], inf["vbus"], inf["temp"], d.word_order, inf["order_note"] or "default",
                d.res, d.dec_per_rpm, "CCW" if d.positive_is_ccw else "CW", d.sign))
            if inf["errors"]:
                print("   ERROR tercatat di drive: " + "; ".join(inf["errors"]))
            if inf["vbus"] < 20:
                print("   PERINGATAN: tegangan bus %d V rendah (batas under-voltage 18 V)" % inf["vbus"])
        if args.check:
            print("\nKomunikasi OK.")
            return 0
        enabled_any = True
        if args.wheel_test:
            wheel_test(agv)
        else:
            Teleop(agv, args).run()
    except KeyboardInterrupt:
        print("\nDibatalkan.")
    except (CommError, DriveError) as e:
        print("\nERROR: %s" % e)
        print("Cek: power 48V, kabel A/B RS485 (coba tukar A/B), baudrate, node ID, dan nama port.")
        return 1
    finally:
        agv.shutdown(disable=enabled_any)
        print("Port ditutup.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
