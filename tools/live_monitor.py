import asyncio
import csv
import math
import queue
import signal
import statistics
import struct
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from bleak import BleakClient, BleakScanner
from PySide6 import QtCore, QtWidgets

pg.setConfigOptions(antialias=True, background="#0f172a", foreground="#e2e8f0")

TARGET_DEVICE_NAME = "BikePowermeter-Test"
TARGET_ADDRESS = None  # e.g. "A4:DE:12:27:A7:C2"

USE_DEBUG_MODE = True  # False => Cycling Power Service / 2A63

LOG_ENABLED = True              # Enable/disable CSV logging
LOG_DIR = Path(__file__).resolve().parent / "logs"  # Directory for log files

DEBUG_SERVICE_UUID = "6E400001-b0ec-4884-8fea-f66f43393e3f"
DEBUG_CHARACTERISTIC_UUID = "6E400002-b0ec-4884-8fea-f66f43393e3f"

CYCLING_POWER_SERVICE_UUID = "1818"
CYCLING_POWER_MEASUREMENT_UUID = "2A63"

BATTERY_SERVICE_UUID = "180F"
BATTERY_LEVEL_UUID = "2A19"

SERVICE_UUID = DEBUG_SERVICE_UUID if USE_DEBUG_MODE else CYCLING_POWER_SERVICE_UUID
CHARACTERISTIC_UUID = DEBUG_CHARACTERISTIC_UUID if USE_DEBUG_MODE else CYCLING_POWER_MEASUREMENT_UUID

SAMPLE_RATE_HZ = 100
WINDOW_SECONDS = 5
MAX_POINTS = SAMPLE_RATE_HZ * WINDOW_SECONDS

DEBUG_SAMPLE_SIZE = 48

UI_POLL_MS = 10               # Qt queue/HUD/plot poll (100 Hz max)

CALIBRATION_DURATION_S = 30.0
CALIBRATION_DEFAULT_MASS_KG = 10.0
GRAVITY_MS2 = 9.80665

# Current values from src/core/load_cell.cpp (for directly copying new _offset/_scale values)
FIRMWARE_OFFSET_LEFT = -390694
FIRMWARE_SCALE_LEFT = -0.001024
FIRMWARE_OFFSET_RIGHT = -390694
FIRMWARE_SCALE_RIGHT = -0.001024

sample_queue = queue.Queue()
log_queue: "queue.Queue | None" = queue.Queue() if LOG_ENABLED else None
battery_level: "int | None" = None


# ---------------------------------------------------------------------------
# Data Logger
# ---------------------------------------------------------------------------

DEBUG_CSV_FIELDS = [
    "timestamp", "omega", "accAngle", "crankAngle",
    "fLeft", "fRight", "fLeftPrev", "fLeftNext",
    "torque", "powerInstant", "powerFiltered",
    "crankRevolutions", "lastCrankTimestamp",
]

CYCLING_CSV_FIELDS = [
    "timestamp", "flags", "instantaneousPower",
    "pedalPowerBalance", "crankRevolutions", "lastCrankTimestamp",
]


class DataLogger:
    """Writes BLE packets asynchronously to a CSV file."""

    def __init__(self):
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        mode = "debug" if USE_DEBUG_MODE else "cycling"
        self.path = LOG_DIR / f"{ts}_{mode}.csv"
        self.fields = DEBUG_CSV_FIELDS if USE_DEBUG_MODE else CYCLING_CSV_FIELDS

        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=self.fields, extrasaction="ignore")
        self._writer.writeheader()
        self._file.flush()

        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()
        print(f"[Logger] Schreibe Daten nach: {self.path}")

    def _worker(self):
        rows_since_flush = 0
        last_flush_mono = time.monotonic()
        while True:
            try:
                item = log_queue.get(timeout=0.5)
            except queue.Empty:
                if rows_since_flush > 0 and (time.monotonic() - last_flush_mono) >= 1.0:
                    try:
                        self._file.flush()
                    except Exception as exc:
                        print(f"[Logger] Fehler beim Schreiben: {exc}")
                    rows_since_flush = 0
                    last_flush_mono = time.monotonic()
                continue
            if item is None:  # Shutdown signal
                break
            try:
                self._writer.writerow(item)
                rows_since_flush += 1
                now_mono = time.monotonic()
                if rows_since_flush >= 100 or (log_queue.empty() and (now_mono - last_flush_mono) >= 1.0):
                    self._file.flush()
                    rows_since_flush = 0
                    last_flush_mono = now_mono
            except Exception as exc:
                print(f"[Logger] Fehler beim Schreiben: {exc}")
        try:
            self._file.flush()
        except Exception:
            pass

    def stop(self):
        log_queue.put(None)  # Stop worker
        self._thread.join(timeout=2)
        self._file.close()
        print(f"[Logger] Datei gespeichert: {self.path}")


# ---------------------------------------------------------------------------

class McuClockSync:
    """Maps monotonic uint32 MCU timestamps [ms] onto Unix wall time [s] without burst jitter."""

    def __init__(self, resync_gap_ms: int = 10_000):
        self.resync_gap_ms = resync_gap_ms
        self.anchor_wall_s: "float | None" = None
        self.anchor_mcu_ms: "int | None" = None
        self.last_mcu_ms: "int | None" = None

    def reset(self):
        self.anchor_wall_s = None
        self.anchor_mcu_ms = None
        self.last_mcu_ms = None

    def map_batch(self, mcu_ms_list: list[int], wall_now_s: float) -> list[float]:
        if not mcu_ms_list:
            return []

        first_ms = mcu_ms_list[0]
        last_ms = mcu_ms_list[-1]
        need_anchor = self.anchor_wall_s is None or self.anchor_mcu_ms is None or self.last_mcu_ms is None
        if not need_anchor:
            d_mcu_ms = (first_ms - self.last_mcu_ms) & 0xFFFFFFFF
            if d_mcu_ms > 0x80000000 or d_mcu_ms > self.resync_gap_ms:
                need_anchor = True

        if need_anchor:
            self.anchor_mcu_ms = last_ms
            self.anchor_wall_s = wall_now_s

        self.last_mcu_ms = last_ms
        out = []
        for ms in mcu_ms_list:
            delta_ms = ((ms - self.anchor_mcu_ms + 0x80000000) & 0xFFFFFFFF) - 0x80000000
            out.append(self.anchor_wall_s + delta_ms / 1000.0)
        return out


mcu_clock_sync = McuClockSync()
_warned_packet_size: "int | None" = None


def decode_debug_packet(
    data: bytearray,
    clock_sync: "McuClockSync | None" = None,
    now: "float | None" = None,
) -> list[dict]:
    """Unpacks 1..N consecutive 48-byte samples from a BLE notification."""
    global _warned_packet_size
    n_bytes = len(data)
    if n_bytes < DEBUG_SAMPLE_SIZE or (n_bytes % DEBUG_SAMPLE_SIZE) != 0:
        if _warned_packet_size != n_bytes:
            _warned_packet_size = n_bytes
            print(
                f"[BLE Debug] WARNUNG: Unerwartete Paketgröße ({n_bytes} B, "
                f"erwartet Vielfaches von {DEBUG_SAMPLE_SIZE} B — Firmware aktuell?)"
            )
        return []

    count = n_bytes // DEBUG_SAMPLE_SIZE
    wall_now = time.time() if now is None else now
    sync = mcu_clock_sync if clock_sync is None else clock_sync

    # 48-byte structure per sample:
    # [0..11]   3 floats: Angles & Angular Velocity (omega, accAngle, crankAngle)
    # [12..27]  4 floats: Forces (fLeft, fRight, fLeftPrev, fLeftNext)
    # [28..39]  3 floats: Torque, Instant Power, Filtered Power
    # [40..43]  2 uint16: Revolutions, Timestamp
    # [44..47]  1 uint32: MCU timestamp [ms]
    mcu_ms_list = [struct.unpack_from("<I", data, i * DEBUG_SAMPLE_SIZE + 44)[0] for i in range(count)]
    timestamps = sync.map_batch(mcu_ms_list, wall_now)

    packets = []
    for i in range(count):
        base = i * DEBUG_SAMPLE_SIZE
        packets.append({
            "omega": struct.unpack_from("<f", data, base + 0)[0],
            "accAngle": struct.unpack_from("<f", data, base + 4)[0],
            "crankAngle": struct.unpack_from("<f", data, base + 8)[0],
            "fLeft": struct.unpack_from("<f", data, base + 12)[0],
            "fRight": struct.unpack_from("<f", data, base + 16)[0],
            "fLeftPrev": struct.unpack_from("<f", data, base + 20)[0],
            "fLeftNext": struct.unpack_from("<f", data, base + 24)[0],
            "torque": struct.unpack_from("<f", data, base + 28)[0],
            "powerInstant": struct.unpack_from("<f", data, base + 32)[0],
            "powerFiltered": struct.unpack_from("<f", data, base + 36)[0],
            "crankRevolutions": struct.unpack_from("<H", data, base + 40)[0],
            "lastCrankTimestamp": struct.unpack_from("<H", data, base + 42)[0],
            "timestampMs": mcu_ms_list[i],
            "timestamp": timestamps[i],
        })
    return packets


def decode_cycling_power_measurement(data: bytearray):
    if len(data) < 8:
        return None

    # Bluetooth SIG Cycling Power Measurement (0x2A63):
    flags = struct.unpack_from("<H", data, 0)[0]
    instantaneous_power = struct.unpack_from("<h", data, 2)[0]  # sint16

    offset = 4
    balance = None
    # Bit 0: Pedal Power Balance Present
    if bool(flags & (1 << 0)) and len(data) >= 9:
        raw_bal = struct.unpack_from("<B", data, offset)[0]
        balance = raw_bal * 0.5  # 0.5% resolution (Left pedal %)
        offset += 1

    # Bit 5: Crank Revolution Data Present
    crank_revs = None
    last_crank_time = None
    if bool(flags & (1 << 5)) and len(data) >= offset + 4:
        crank_revs = struct.unpack_from("<H", data, offset)[0]
        last_crank_time = struct.unpack_from("<H", data, offset + 2)[0]

    packet = {
        "flags": flags,
        "instantaneousPower": instantaneous_power,
        "pedalPowerBalance": balance,
        "crankRevolutions": crank_revs,
        "lastCrankTimestamp": last_crank_time,
        "timestamp": time.time(),
    }
    return packet


async def find_device_by_name(name: str):
    print("Suche nach BLE-Geräten...")
    devices = await BleakScanner.discover()
    for device in devices:
        if device.name and device.name.lower() == name.lower():
            return device.address
    raise RuntimeError(f"Gerät '{name}' wurde nicht gefunden.")


async def ble_worker(address: str, service_uuid: str, char_uuid: str, stop_event: threading.Event):
    global battery_level, _warned_packet_size
    mcu_clock_sync.reset()
    _warned_packet_size = None
    async with BleakClient(address) as client:
        print(f"Verbunden: {client.is_connected}")

        services = client.services
        service = services.get_service(service_uuid)
        if service is None:
            raise RuntimeError(f"Service {service_uuid} nicht gefunden.")

        char = service.get_characteristic(char_uuid)
        if char is None:
            print(f"Characteristic {char_uuid} nicht gefunden. Verfügbare Characteristiken:")
            for c in service.characteristics:
                print(f" - {c.uuid}: {c.properties}")
            return

        print(f"Gefundene Characteristic: {char.uuid} | properties={char.properties}")

        bat_char = None
        bat_notify_started = False
        try:
            bat_service = services.get_service(BATTERY_SERVICE_UUID)
            if bat_service is not None:
                bat_char = bat_service.get_characteristic(BATTERY_LEVEL_UUID)
                if bat_char is not None:
                    val = await client.read_gatt_char(bat_char.uuid)
                    if len(val) >= 1:
                        battery_level = int(val[0])

                    def battery_handler(sender, data: bytearray):
                        global battery_level
                        if len(data) >= 1:
                            battery_level = int(data[0])

                    await client.start_notify(bat_char.uuid, battery_handler)
                    bat_notify_started = True
        except Exception as exc:
            print(f"[BLE] Batterie-Service nicht verfügbar: {exc}")

        def notification_handler(sender, data: bytearray):
            if USE_DEBUG_MODE:
                for decoded in decode_debug_packet(data):
                    sample_queue.put(decoded)
                    if log_queue is not None:
                        log_queue.put(decoded)
            else:
                decoded = decode_cycling_power_measurement(data)
                if decoded is None:
                    return
                sample_queue.put(decoded)
                if log_queue is not None:
                    log_queue.put(decoded)

        await client.start_notify(char_uuid, notification_handler)
        print("Warte auf BLE-Notifications... Fenster schließen oder Ctrl+C zum Beenden.")
        try:
            while not stop_event.is_set():
                await asyncio.sleep(0.1)
        except KeyboardInterrupt:
            print("Beendet.")
        finally:
            if bat_notify_started and bat_char is not None:
                try:
                    await client.stop_notify(bat_char.uuid)
                except Exception:
                    pass
            try:
                await client.stop_notify(char_uuid)
            except Exception:
                pass


def break_angle_wraps(xs, ys, threshold_deg: float = 180.0):
    """Inserts NaN at 360° <-> 0° wraps to avoid vertical connecting lines."""
    if not xs:
        return [], []
    out_x = [xs[0]]
    out_y = [ys[0]]
    for i in range(1, len(xs)):
        if abs(ys[i] - ys[i - 1]) > threshold_deg:
            out_x.append(xs[i])
            out_y.append(float("nan"))
        out_x.append(xs[i])
        out_y.append(ys[i])
    return out_x, out_y


class CrankCadenceTracker:
    """Computes cadence [RPM] from BLE Crank Revolution Events (1/1024 s)."""

    def __init__(self, timeout_s: float = 3.0):
        self.timeout_s = timeout_s
        self.prev_revs: "int | None" = None
        self.prev_crank_ts: "int | None" = None
        self.last_event_wall_time: "float | None" = None
        self.rpm: float = 0.0

    def update(self, revs: "int | None", crank_ts: "int | None", wall_time: float) -> float:
        if revs is None or crank_ts is None:
            return self.rpm

        if self.prev_revs is None or self.prev_crank_ts is None:
            self.prev_revs = revs
            self.prev_crank_ts = crank_ts
            self.last_event_wall_time = wall_time
            return self.rpm

        d_revs = (revs - self.prev_revs) & 0xFFFF
        d_ticks = (crank_ts - self.prev_crank_ts) & 0xFFFF
        if d_revs > 0 and d_ticks > 0:
            self.rpm = (d_revs / (d_ticks / 1024.0)) * 60.0
            self.prev_revs = revs
            self.prev_crank_ts = crank_ts
            self.last_event_wall_time = wall_time
        elif self.last_event_wall_time is not None and (wall_time - self.last_event_wall_time) > self.timeout_s:
            self.rpm = 0.0

        return self.rpm


def parse_mass_kg(raw_text: str) -> "float | None":
    """Parses a positive mass in kg (accepts dot and comma)."""
    try:
        val = float(raw_text.strip().replace(",", "."))
    except ValueError:
        return None
    if not math.isfinite(val) or val <= 0.0:
        return None
    return val


class CalibrationManager:
    """Runs 30 s zero-point and load measurements and computes offset & scale."""

    def __init__(self, duration_s: float = CALIBRATION_DURATION_S):
        self.duration_s = duration_s
        self.active_mode: "str | None" = None
        self.start_mono: float = 0.0
        self.target_mass_kg: float = CALIBRATION_DEFAULT_MASS_KG
        self.samples_left: list[float] = []
        self.samples_right: list[float] = []
        self.zero_stats: "dict | None" = None
        self.load_stats: "dict | None" = None
        self.last_result: "dict | None" = None

    def start(self, mode: str, mass_kg: "float | None" = None, now_mono: "float | None" = None) -> tuple[bool, str]:
        if self.active_mode == mode:
            self.active_mode = None
            self.samples_left.clear()
            self.samples_right.clear()
            return False, "Kalibrierung abgebrochen."

        if self.active_mode is not None:
            return False, "Messung läuft bereits — zuerst abbrechen oder warten."

        if mode == "load":
            if mass_kg is None or not math.isfinite(mass_kg) or mass_kg <= 0.0:
                return False, "Ungültige Masse (> 0 kg)!"
            self.target_mass_kg = mass_kg

        self.active_mode = mode
        self.start_mono = time.monotonic() if now_mono is None else now_mono
        self.samples_left.clear()
        self.samples_right.clear()

        if mode == "zero":
            return True, f"Nullpunkt-Messung gestartet ({self.duration_s:.0f} s)..."
        return True, f"Last-Messung gestartet ({self.target_mass_kg:g} kg, {self.duration_s:.0f} s)..."

    def remaining_s(self, now_mono: "float | None" = None) -> float:
        if self.active_mode is None:
            return 0.0
        now = time.monotonic() if now_mono is None else now_mono
        return max(0.0, self.duration_s - (now - self.start_mono))

    def add_sample(self, f_left: float, f_right: float, now_mono: "float | None" = None) -> "dict | None":
        if self.active_mode is None:
            return None
        self.samples_left.append(f_left)
        self.samples_right.append(f_right)
        return self.check_finished(now_mono)

    def check_finished(self, now_mono: "float | None" = None) -> "dict | None":
        if self.active_mode is None:
            return None
        now = time.monotonic() if now_mono is None else now_mono
        if (now - self.start_mono) < self.duration_s:
            return None

        mode = self.active_mode
        self.active_mode = None

        if not self.samples_left:
            return {"event": "empty", "mode": mode}

        left_mean = statistics.mean(self.samples_left)
        left_std = statistics.stdev(self.samples_left) if len(self.samples_left) >= 2 else 0.0
        right_mean = statistics.mean(self.samples_right)
        right_std = statistics.stdev(self.samples_right) if len(self.samples_right) >= 2 else 0.0
        right_active = any(v != 0.0 for v in self.samples_right)

        stats = {
            "n": len(self.samples_left),
            "left_mean": left_mean,
            "left_std": left_std,
            "right_mean": right_mean,
            "right_std": right_std,
            "right_active": right_active,
        }

        if mode == "zero":
            self.zero_stats = stats
        else:
            stats["mass_kg"] = self.target_mass_kg
            self.load_stats = stats

        if self.zero_stats is not None and self.load_stats is not None:
            self.last_result = self.compute_calibration()

        return {
            "event": "done",
            "mode": mode,
            "stats": stats,
            "calibration": self.last_result,
        }

    @staticmethod
    def _calc_channel(z_mean: float, l_mean: float, target_force_n: float, fw_offset: int, fw_scale: float) -> dict:
        delta = l_mean - z_mean
        delta_offset = z_mean / fw_scale
        new_offset = round(fw_offset + delta_offset)
        new_scale = None if abs(delta) < 1e-6 else fw_scale * (target_force_n / delta)
        return {
            "zero_mean": z_mean,
            "load_mean": l_mean,
            "delta": delta,
            "delta_offset": delta_offset,
            "new_offset": new_offset,
            "new_scale": new_scale,
        }

    def compute_calibration(self) -> dict:
        mass_kg = self.load_stats["mass_kg"]
        target_force_n = mass_kg * GRAVITY_MS2
        result = {
            "mass_kg": mass_kg,
            "target_force_n": target_force_n,
            "left": self._calc_channel(
                self.zero_stats["left_mean"],
                self.load_stats["left_mean"],
                target_force_n,
                FIRMWARE_OFFSET_LEFT,
                FIRMWARE_SCALE_LEFT,
            ),
            "right": None,
        }
        if self.zero_stats["right_active"] or self.load_stats["right_active"]:
            result["right"] = self._calc_channel(
                self.zero_stats["right_mean"],
                self.load_stats["right_mean"],
                target_force_n,
                FIRMWARE_OFFSET_RIGHT,
                FIRMWARE_SCALE_RIGHT,
            )
        return result

    def format_terminal_report(self, event_info: dict) -> str:
        lines = []
        mode = event_info["mode"]
        label = "Nullpunkt" if mode == "zero" else "Last"

        if event_info["event"] == "empty":
            return f"[Kalibrierung] {label}: Keine Messwerte empfangen."

        stats = event_info["stats"]
        lines.append("")
        lines.append("=" * 68)
        if mode == "zero":
            lines.append(f"[Kalibrierung] Nullpunkt fertig ({stats['n']} Pakete)")
        else:
            lines.append(f"[Kalibrierung] Last fertig ({stats['mass_kg']:g} kg, {stats['n']} Pakete)")
        lines.append(f"  Links : mean = {stats['left_mean']:12.3f}  |  std = {stats['left_std']:9.3f}")
        if stats["right_active"]:
            lines.append(f"  Rechts: mean = {stats['right_mean']:12.3f}  |  std = {stats['right_std']:9.3f}")

        cal = event_info.get("calibration")
        if cal is not None:
            lines.append("-" * 68)
            lines.append(
                f"  Referenzkraft: {cal['mass_kg']:g} kg * {GRAVITY_MS2} m/s² = {cal['target_force_n']:.3f} N"
            )
            for name, key, fw_off, fw_scl in (
                ("Left ", "left", FIRMWARE_OFFSET_LEFT, FIRMWARE_SCALE_LEFT),
                ("Right", "right", FIRMWARE_OFFSET_RIGHT, FIRMWARE_SCALE_RIGHT),
            ):
                ch = cal[key]
                if ch is None:
                    continue
                lines.append(f"  [{name}] Delta = {ch['delta']:.3f} (Basis: offset={fw_off}, scale={fw_scl})")
                if ch["new_scale"] is None:
                    lines.append(f"  [{name}] WARNUNG: Delta ~ 0, Scale konnte nicht berechnet werden.")
                else:
                    lines.append(f"  [{name}] Für load_cell.cpp -> _offset({ch['new_offset']}), _scale({ch['new_scale']:.6f}f)")
            lines.append("  Hinweis: Bei geänderten Basiswerten in load_cell.cpp auch FIRMWARE_OFFSET_*/FIRMWARE_SCALE_* in live_monitor.py aktualisieren.")
        lines.append("=" * 68)
        lines.append("")
        return "\n".join(lines)


class _PlotWindow(QtWidgets.QWidget):
    def __init__(self, on_close):
        super().__init__()
        self._on_close_cb = on_close

    def closeEvent(self, event):
        self._on_close_cb()
        event.accept()


class LivePlotter:
    def __init__(self, stop_event: threading.Event):
        self.stop_event = stop_event
        self.closed = False
        self.has_new_data = False
        self.plot_frame_times = deque()

        self.cadence = CrankCadenceTracker()
        self.cal = CalibrationManager()
        self.last_packet = None
        self.plots: list[pg.PlotItem] = []
        self.autoscale_vbs: list[pg.ViewBox] = []
        self._right_vbs: list[pg.ViewBox] = []
        self._resize_callbacks = []
        self.lines: dict[str, pg.PlotDataItem] = {}
        self.angle_fields: set[str] = set()
        self.btn_zero = None
        self.btn_load = None
        self.entry_mass = None
        self.cal_status_label = None
        self.cb_auto_y = None
        self.btn_reset_x = None

        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

        title = "Live BLE Debug Data" if USE_DEBUG_MODE else "Live Cycling Power Measurement (2A63)"
        self.win = _PlotWindow(self._on_close)
        self.win.setWindowTitle(title)
        self.win.resize(1280, 880 if USE_DEBUG_MODE else 700)
        self.win.setStyleSheet("""
            QWidget {
                background-color: #0f172a;
                color: #e2e8f0;
            }
            QPushButton {
                background-color: #1e293b;
                color: #f8fafc;
                border: 1px solid #334155;
                border-radius: 4px;
                padding: 5px 12px;
            }
            QPushButton:hover {
                background-color: #334155;
            }
            QLineEdit {
                background-color: #1e293b;
                color: #f8fafc;
                border: 1px solid #334155;
                border-radius: 4px;
                padding: 4px 6px;
            }
            QCheckBox {
                color: #e2e8f0;
                spacing: 6px;
            }
        """)

        main_layout = QtWidgets.QVBoxLayout(self.win)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(6)

        # Top HUD bar
        self.hud_label = QtWidgets.QLabel("Warte auf Daten...")
        self.hud_label.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 10pt; "
            "background-color: #1e293b; color: #f8fafc; "
            "border: 1px solid #334155; border-radius: 4px; padding: 6px 10px;"
        )
        main_layout.addWidget(self.hud_label)

        # Real-time pyqtgraph canvas
        self.graphics = pg.GraphicsLayoutWidget()
        main_layout.addWidget(self.graphics, stretch=1)

        if USE_DEBUG_MODE:
            self.data = {
                "time": deque(maxlen=MAX_POINTS),
                "accAngle": deque(maxlen=MAX_POINTS),
                "crankAngle": deque(maxlen=MAX_POINTS),
                "omegaRpm": deque(maxlen=MAX_POINTS),
                "cadenceRpm": deque(maxlen=MAX_POINTS),
                "fLeft": deque(maxlen=MAX_POINTS),
                "fRight": deque(maxlen=MAX_POINTS),
                "powerInstant": deque(maxlen=MAX_POINTS),
                "powerFiltered": deque(maxlen=MAX_POINTS),
            }
            self.angle_fields = {"accAngle", "crankAngle"}

            # Subplot 1: Angles [°] (left) + Cadence [RPM] (right)
            p0 = self.graphics.addPlot(row=0, col=0, title="Angles & Cadence")
            p0.setLabel("left", "Angle [°]")
            p0.setYRange(-5, 365, padding=0)
            p0.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
            p0.getAxis("left").setTicks([[(v, str(v)) for v in (0, 90, 180, 270, 360)]])
            legend0 = p0.addLegend(offset=(10, 10), colCount=4)

            l_acc = p0.plot(pen=pg.mkPen((96, 165, 250, 180), width=1), name="accAngle [°]", connect="finite")
            l_crank = p0.plot(pen=pg.mkPen("#fb923c", width=1), name="crankAngle [°]", connect="finite")

            p0_r = self._create_right_axis(p0, "Cadence [RPM]", "#4ade80")
            self._add_zero_line(p0_r)
            l_omega_rpm = pg.PlotDataItem(
                pen=pg.mkPen("#4ade80", width=1),
                name="omega [RPM]",
            )
            l_crank_rpm = pg.PlotDataItem(
                pen=pg.mkPen("#c084fc", width=1),
                name="Crank [RPM]",
            )
            p0_r.addItem(l_omega_rpm)
            p0_r.addItem(l_crank_rpm)
            legend0.addItem(l_omega_rpm, "omega [RPM]")
            legend0.addItem(l_crank_rpm, "Crank [RPM]")
            p0_r.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

            self.lines["accAngle"] = l_acc
            self.lines["crankAngle"] = l_crank
            self.lines["omegaRpm"] = l_omega_rpm
            self.lines["cadenceRpm"] = l_crank_rpm
            self.plots.append(p0)
            self.autoscale_vbs.append(p0_r)

            # Subplot 2: Forces [N]
            p1 = self.graphics.addPlot(row=1, col=0, title="Forces")
            p1.setXLink(p0)
            p1.setLabel("left", "Force [N]")
            self._add_zero_line(p1)
            p1.addLegend(offset=(10, 10), colCount=2)

            l_fl = p1.plot(pen=pg.mkPen("#60a5fa", width=1), name="fLeft [N]")
            l_fr = p1.plot(pen=pg.mkPen("#fb923c", width=1), name="fRight [N]")
            p1.vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

            self.lines["fLeft"] = l_fl
            self.lines["fRight"] = l_fr
            self.plots.append(p1)
            self.autoscale_vbs.append(p1.vb)

            # Subplot 3: Power [W]
            p2 = self.graphics.addPlot(row=2, col=0, title="Power")
            p2.setXLink(p0)
            p2.setLabel("left", "Power [W]")
            self._add_zero_line(p2)
            p2.addLegend(offset=(10, 10), colCount=2)

            l_pinst = p2.plot(pen=pg.mkPen((96, 165, 250, 130), width=1), name="powerInstant [W]")
            l_pfilt = p2.plot(pen=pg.mkPen("#ef4444", width=1), name="powerFiltered [W]")
            p2.vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

            self.lines["powerInstant"] = l_pinst
            self.lines["powerFiltered"] = l_pfilt
            self.plots.append(p2)
            self.autoscale_vbs.append(p2.vb)
        else:
            self.data = {
                "time": deque(maxlen=MAX_POINTS),
                "instantaneousPower": deque(maxlen=MAX_POINTS),
                "cadenceRpm": deque(maxlen=MAX_POINTS),
                "pedalPowerBalance": deque(maxlen=MAX_POINTS),
            }

            # Subplot 1: Power [W]
            p0 = self.graphics.addPlot(row=0, col=0, title="Power")
            p0.setLabel("left", "Power [W]")
            self._add_zero_line(p0)
            p0.addLegend(offset=(10, 10))

            l_pow = p0.plot(pen=pg.mkPen("#60a5fa", width=1), name="Power [W]")
            p0.vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

            self.lines["instantaneousPower"] = l_pow
            self.plots.append(p0)
            self.autoscale_vbs.append(p0.vb)

            # Subplot 2: Cadence [RPM] (left) + Balance [% L] (right)
            p1 = self.graphics.addPlot(row=1, col=0, title="Cadence & Pedal Power Balance")
            p1.setXLink(p0)
            p1.setLabel("left", "Cadence [RPM]", color="#4ade80")
            p1.getAxis("left").setPen("#4ade80")
            p1.getAxis("left").setTextPen("#4ade80")
            legend1 = p1.addLegend(offset=(10, 10), colCount=2)

            l_cad = p1.plot(pen=pg.mkPen("#4ade80", width=1), name="Cadence [RPM]")
            p1.vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

            p1_r = self._create_right_axis(p1, "Balance [% L]", "#c084fc")
            p1_r.setYRange(0, 100, padding=0)
            p1_r.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
            l_bal = pg.PlotDataItem(
                pen=pg.mkPen("#c084fc", width=1),
                name="Balance [% L]",
                connect="finite",
            )
            p1_r.addItem(l_bal)
            legend1.addItem(l_bal, "Balance [% L]")

            self.lines["cadenceRpm"] = l_cad
            self.lines["pedalPowerBalance"] = l_bal
            self.plots.append(p1)
            self.autoscale_vbs.append(p1.vb)

        for p in self.plots:
            p.showGrid(x=True, y=True, alpha=0.25)
            p.setXRange(-WINDOW_SECONDS, 0, padding=0.01)
            p.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
        for p in self.plots[:-1]:
            p.getAxis("bottom").setStyle(showValues=False)
        self.plots[-1].setLabel("bottom", "Zeit [s] (relativ zu jetzt)")

        # Bottom calibration & view control bar
        bottom_layout = QtWidgets.QHBoxLayout()
        bottom_layout.setSpacing(8)

        if USE_DEBUG_MODE:
            self.btn_zero = QtWidgets.QPushButton("1. Nullpunkt (30s)")
            self.btn_zero.setMinimumWidth(165)
            self.btn_zero.clicked.connect(self._on_zero_clicked)
            bottom_layout.addWidget(self.btn_zero)

            bottom_layout.addWidget(QtWidgets.QLabel("Last [kg]:"))
            self.entry_mass = QtWidgets.QLineEdit(f"{CALIBRATION_DEFAULT_MASS_KG:g}")
            self.entry_mass.setFixedWidth(70)
            bottom_layout.addWidget(self.entry_mass)

            self.btn_load = QtWidgets.QPushButton("2. Last messen (30s)")
            self.btn_load.setMinimumWidth(165)
            self.btn_load.clicked.connect(self._on_load_clicked)
            bottom_layout.addWidget(self.btn_load)

            self.cal_status_label = QtWidgets.QLabel("Kalibrierung: bereit")
            self.cal_status_label.setStyleSheet("font-family: Consolas, monospace; font-size: 9pt;")
            bottom_layout.addWidget(self.cal_status_label, stretch=1)
        else:
            bottom_layout.addStretch(1)

        self.cb_auto_y = QtWidgets.QCheckBox("Auto-Y")
        self.cb_auto_y.setChecked(True)
        self.cb_auto_y.toggled.connect(self._on_auto_y_toggled)
        bottom_layout.addWidget(self.cb_auto_y)

        self.btn_reset_x = QtWidgets.QPushButton("Reset View")
        self.btn_reset_x.clicked.connect(self._on_reset_view)
        bottom_layout.addWidget(self.btn_reset_x)

        main_layout.addLayout(bottom_layout)

        self.timer = QtCore.QTimer(self.win)
        self.timer.timeout.connect(self._tick)

    def _create_right_axis(self, plot_item: pg.PlotItem, label: str, color: str) -> pg.ViewBox:
        plot_item.showAxis("right")
        right_vb = pg.ViewBox()
        plot_item.scene().addItem(right_vb)
        right_axis = plot_item.getAxis("right")
        right_axis.linkToView(right_vb)
        right_vb.setXLink(plot_item)
        right_axis.setLabel(label, color=color)
        right_axis.setPen(color)
        right_axis.setTextPen(color)

        def update_views():
            right_vb.setGeometry(plot_item.vb.sceneBoundingRect())
            right_vb.linkedViewChanged(plot_item.vb, right_vb.XAxis)

        plot_item.vb.sigResized.connect(update_views)
        update_views()
        self._right_vbs.append(right_vb)
        self._resize_callbacks.append(update_views)
        return right_vb

    def _add_zero_line(self, target):
        line = pg.InfiniteLine(
            pos=0,
            angle=0,
            pen=pg.mkPen("#64748b", width=1, style=QtCore.Qt.PenStyle.DashLine),
        )
        target.addItem(line, ignoreBounds=True)

    def _on_auto_y_toggled(self, checked: bool):
        for vb in self.autoscale_vbs:
            vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=checked)

    def _on_reset_view(self):
        for p in self.plots:
            p.setXRange(-WINDOW_SECONDS, 0, padding=0.01)
            p.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
        if self.cb_auto_y is not None and self.cb_auto_y.isChecked():
            for vb in self.autoscale_vbs:
                vb.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
                vb.autoRange(padding=0.05)

    def _reset_calibration_buttons(self):
        if self.btn_zero is not None:
            self.btn_zero.setText("1. Nullpunkt (30s)")
        if self.btn_load is not None:
            self.btn_load.setText("2. Last messen (30s)")

    def _on_zero_clicked(self):
        started, msg = self.cal.start("zero")
        print(f"[Kalibrierung] {msg}")
        self._reset_calibration_buttons()
        if started and self.btn_zero is not None:
            self.btn_zero.setText(f"Abbrechen ({self.cal.duration_s:4.1f}s)")
        if self.cal_status_label is not None:
            self.cal_status_label.setText(msg)

    def _on_load_clicked(self):
        if self.cal.active_mode == "load":
            _, msg = self.cal.start("load")
            print(f"[Kalibrierung] {msg}")
            self._reset_calibration_buttons()
            if self.cal_status_label is not None:
                self.cal_status_label.setText(msg)
            return

        mass_kg = parse_mass_kg(self.entry_mass.text()) if self.entry_mass is not None else None
        started, msg = self.cal.start("load", mass_kg=mass_kg)
        print(f"[Kalibrierung] {msg}")
        self._reset_calibration_buttons()
        if started and self.btn_load is not None:
            self.btn_load.setText(f"Abbrechen ({self.cal.duration_s:4.1f}s)")
        if self.cal_status_label is not None:
            self.cal_status_label.setText(msg)

    def _handle_calibration_event(self, event_info: dict):
        self._reset_calibration_buttons()
        print(self.cal.format_terminal_report(event_info))
        if self.cal_status_label is None:
            return

        if event_info["event"] == "empty":
            label = "Nullpunkt" if event_info["mode"] == "zero" else "Last"
            self.cal_status_label.setText(f"{label}: keine Pakete empfangen!")
            return

        cal = event_info.get("calibration")
        if cal is not None:
            ch = cal["left"]
            if ch["new_scale"] is None:
                self.cal_status_label.setText(f"Delta ~ 0 | Off={ch['new_offset']}")
            else:
                self.cal_status_label.setText(f"OK! Off={ch['new_offset']} | Scale={ch['new_scale']:.6f}")
        elif event_info["mode"] == "zero":
            self.cal_status_label.setText(f"Nullpunkt OK (L={event_info['stats']['left_mean']:.1f})")
        else:
            self.cal_status_label.setText(f"Last OK (L={event_info['stats']['left_mean']:.1f})")

    def append_sample(self, packet):
        if not packet:
            return

        self.last_packet = packet
        crank_rpm = self.cadence.update(
            packet.get("crankRevolutions"),
            packet.get("lastCrankTimestamp"),
            packet["timestamp"],
        )

        self.data["time"].append(packet["timestamp"])
        if USE_DEBUG_MODE:
            self.data["accAngle"].append(math.degrees(packet["accAngle"]) % 360.0)
            self.data["crankAngle"].append(math.degrees(packet["crankAngle"]) % 360.0)
            self.data["omegaRpm"].append(packet["omega"] * 60.0 / (2.0 * math.pi))
            self.data["cadenceRpm"].append(crank_rpm)
            self.data["fLeft"].append(packet["fLeft"])
            self.data["fRight"].append(packet["fRight"])
            self.data["powerInstant"].append(packet["powerInstant"])
            self.data["powerFiltered"].append(packet["powerFiltered"])
            ev = self.cal.add_sample(packet["fLeft"], packet["fRight"])
            if ev is not None:
                self._handle_calibration_event(ev)
        else:
            bal = packet["pedalPowerBalance"]
            self.data["instantaneousPower"].append(packet["instantaneousPower"])
            self.data["cadenceRpm"].append(crank_rpm)
            self.data["pedalPowerBalance"].append(bal if bal is not None else float("nan"))

        self.has_new_data = True

    def update_hud_and_cal(self):
        if USE_DEBUG_MODE and self.cal.active_mode is not None:
            ev = self.cal.check_finished()
            if ev is not None:
                self._handle_calibration_event(ev)
            else:
                rem = self.cal.remaining_s()
                mode_label = "Nullpunkt" if self.cal.active_mode == "zero" else f"Last {self.cal.target_mass_kg:g} kg"
                active_btn = self.btn_zero if self.cal.active_mode == "zero" else self.btn_load
                if active_btn is not None:
                    active_btn.setText(f"Abbrechen ({rem:4.1f}s)")
                if self.cal_status_label is not None:
                    self.cal_status_label.setText(f"{mode_label}: {rem:4.1f}s ({len(self.cal.samples_left)} Pkt)")

        bat_str = f"{battery_level:3d}%" if battery_level is not None else " --%"
        if self.last_packet is not None and self.data["time"]:
            dt = self.data["time"][-1] - self.data["time"][0]
            rate_hz = (len(self.data["time"]) - 1) / dt if len(self.data["time"]) >= 2 and dt > 0 else 0.0
            plot_fps = 0.0
            if len(self.plot_frame_times) >= 2:
                fps_dt = self.plot_frame_times[-1] - self.plot_frame_times[0]
                if fps_dt > 0:
                    plot_fps = (len(self.plot_frame_times) - 1) / fps_dt
            if USE_DEBUG_MODE:
                omega_rpm = self.last_packet["omega"] * 60.0 / (2.0 * math.pi)
                crank_rpm = self.cadence.rpm
                angle_deg = math.degrees(self.last_packet["crankAngle"]) % 360.0
                revs = self.last_packet["crankRevolutions"]
                power = self.last_packet["powerFiltered"]
                hud = (
                    f"Power: {power:6.1f} W  |  "
                    f"Cadence: {omega_rpm:5.1f} RPM (Crank: {crank_rpm:5.1f})  |  "
                    f"Revs: {revs:5d}  |  Angle: {angle_deg:5.1f}°  |  Rate: {rate_hz:4.1f} Hz  |  "
                    f"Plot: {plot_fps:4.1f} FPS  |  Akku: {bat_str}"
                )
            else:
                power = self.last_packet["instantaneousPower"]
                bal = self.last_packet["pedalPowerBalance"]
                bal_str = f"{bal:.1f}% L" if bal is not None else "--"
                revs = self.last_packet["crankRevolutions"]
                revs_str = f"{revs:5d}" if revs is not None else "   --"
                hud = (
                    f"Power: {power:5d} W  |  "
                    f"Cadence: {self.cadence.rpm:5.1f} RPM  |  "
                    f"Balance: {bal_str}  |  Revs: {revs_str}  |  Rate: {rate_hz:4.1f} Hz  |  "
                    f"Plot: {plot_fps:4.1f} FPS  |  Akku: {bat_str}"
                )
            self.hud_label.setText(hud)
        elif battery_level is not None:
            self.hud_label.setText(f"Warte auf Daten...  |  Akku: {bat_str}")

    def render_plot(self):
        if not self.has_new_data or not self.data["time"]:
            return

        self.has_new_data = False
        t_arr = np.fromiter(self.data["time"], dtype=np.float64)
        x = t_arr - t_arr[-1]

        for field, curve in self.lines.items():
            if field in self.angle_fields:
                px, py = break_angle_wraps(x.tolist(), list(self.data[field]))
                curve.setData(np.asarray(px, dtype=np.float64), np.asarray(py, dtype=np.float64))
            else:
                curve.setData(x, np.fromiter(self.data[field], dtype=np.float64))

        now_done = time.monotonic()
        self.plot_frame_times.append(now_done)
        while len(self.plot_frame_times) > 1 and (now_done - self.plot_frame_times[0]) > 2.0:
            self.plot_frame_times.popleft()

    def _tick(self):
        if self.closed or self.stop_event.is_set():
            self.close()
            return

        while not sample_queue.empty():
            packet = sample_queue.get_nowait()
            self.append_sample(packet)

        self.update_hud_and_cal()
        self.render_plot()

    def run(self):
        prev_sigint = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, lambda *_: self.stop_event.set())
        try:
            self.win.show()
            self.timer.start(UI_POLL_MS)
            self.app.exec()
        finally:
            self.timer.stop()
            signal.signal(signal.SIGINT, prev_sigint)

    def _on_close(self):
        self.closed = True
        self.stop_event.set()
        self.timer.stop()

    def close(self):
        self.closed = True
        self.timer.stop()
        if self.win is not None and self.win.isVisible():
            self.win.close()


def main_plot_loop(logger: "DataLogger | None", stop_event: threading.Event):
    plotter = LivePlotter(stop_event)
    try:
        plotter.run()
    except KeyboardInterrupt:
        print("Abbruch durch Benutzer.")
    finally:
        stop_event.set()
        plotter.close()
        if logger is not None:
            logger.stop()


async def main():
    address = TARGET_ADDRESS
    if not address:
        address = await find_device_by_name(TARGET_DEVICE_NAME)

    print(f"Verbinde mit {address} ...")

    logger = DataLogger() if LOG_ENABLED else None
    stop_event = threading.Event()

    ble_thread = threading.Thread(
        target=lambda: asyncio.run(ble_worker(address, SERVICE_UUID, CHARACTERISTIC_UUID, stop_event)),
        daemon=True,
    )
    ble_thread.start()

    main_plot_loop(logger, stop_event)
    ble_thread.join(timeout=3.0)


def cli_main():
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Abbruch durch Benutzer.")
    except Exception as exc:
        print(f"Fehler: {exc}")


if __name__ == "__main__":
    cli_main()

