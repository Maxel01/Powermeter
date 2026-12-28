import asyncio
import csv
import math
import queue
import statistics
import struct
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from bleak import BleakClient, BleakScanner

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, TextBox

TARGET_DEVICE_NAME = "BikePowermeter-Test"
TARGET_ADDRESS = None  # z. B. "A4:DE:12:27:A7:C2"

USE_DEBUG_MODE = True  # False => Cycling Power Service / 2A63

LOG_ENABLED = True              # CSV-Logging ein-/ausschalten
LOG_DIR = Path(__file__).resolve().parent / "logs"  # Verzeichnis für Log-Dateien

DEBUG_SERVICE_UUID = "6E400001-b0ec-4884-8fea-f66f43393e3f"
DEBUG_CHARACTERISTIC_UUID = "6E400002-b0ec-4884-8fea-f66f43393e3f"

CYCLING_POWER_SERVICE_UUID = "1818"
CYCLING_POWER_MEASUREMENT_UUID = "2A63"

SERVICE_UUID = DEBUG_SERVICE_UUID if USE_DEBUG_MODE else CYCLING_POWER_SERVICE_UUID
CHARACTERISTIC_UUID = DEBUG_CHARACTERISTIC_UUID if USE_DEBUG_MODE else CYCLING_POWER_MEASUREMENT_UUID

SAMPLE_RATE_HZ = 100
WINDOW_SECONDS = 5
MAX_POINTS = SAMPLE_RATE_HZ * WINDOW_SECONDS

DEBUG_SAMPLE_SIZE = 44
DEBUG_SAMPLE_DT_S = 0.01

CALIBRATION_DURATION_S = 30.0
CALIBRATION_DEFAULT_MASS_KG = 10.0
GRAVITY_MS2 = 9.80665

# Aktuelle Werte aus src/core/load_cell.cpp (für direkt übernehmbare neue _offset/_scale-Werte)
FIRMWARE_OFFSET_LEFT = -390694
FIRMWARE_SCALE_LEFT = -0.001024
FIRMWARE_OFFSET_RIGHT = -390694
FIRMWARE_SCALE_RIGHT = -0.001024

sample_queue = queue.Queue()
log_queue: "queue.Queue | None" = queue.Queue() if LOG_ENABLED else None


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
    """Schreibt BLE-Pakete asynchron in eine CSV-Datei."""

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
        while True:
            item = log_queue.get()
            if item is None:  # Shutdown-Signal
                break
            try:
                self._writer.writerow(item)
                self._file.flush()
            except Exception as exc:
                print(f"[Logger] Fehler beim Schreiben: {exc}")

    def stop(self):
        log_queue.put(None)  # Worker beenden
        self._thread.join(timeout=2)
        self._file.close()
        print(f"[Logger] Datei gespeichert: {self.path}")


# ---------------------------------------------------------------------------

def decode_debug_packet(data: bytearray) -> list[dict]:
    """Entpackt 1..N aufeinanderfolgende 44-Byte-Samples aus einer BLE-Notification."""
    count = len(data) // DEBUG_SAMPLE_SIZE
    if count == 0:
        return []

    now = time.time()
    packets = []
    # 44-byte structure per sample:
    # [0..11]   3 floats: Angles & Angular Velocity (omega, accAngle, crankAngle)
    # [12..27]  4 floats: Forces (fLeft, fRight, fLeftPrev, fLeftNext)
    # [28..39]  3 floats: Torque, Instant Power, Filtered Power
    # [40..43]  2 uint16: Revolutions, Timestamp
    for i in range(count):
        base = i * DEBUG_SAMPLE_SIZE
        sample_ts = now - (count - 1 - i) * DEBUG_SAMPLE_DT_S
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
            "timestamp": sample_ts,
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
            try:
                await client.stop_notify(char_uuid)
            except Exception:
                pass


def break_angle_wraps(xs, ys, threshold_deg: float = 180.0):
    """Fügt NaN bei 360° <-> 0° Sprüngen ein, damit keine vertikalen Striche entstehen."""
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
    """Berechnet die Kadenz [RPM] aus BLE Crank Revolution Events (1/1024 s)."""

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
    """Parst eine positive Masse in kg (akzeptiert Punkt und Komma)."""
    try:
        val = float(raw_text.strip().replace(",", "."))
    except ValueError:
        return None
    if not math.isfinite(val) or val <= 0.0:
        return None
    return val


class CalibrationManager:
    """Führt 30-s-Nullpunkt- und Lastmessungen durch und berechnet Offset & Scale."""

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
            lines.append("  Hinweis: Bei geänderten Basiswerten in load_cell.cpp auch FIRMWARE_OFFSET_*/FIRMWARE_SCALE_* in ble.py aktualisieren.")
        lines.append("=" * 68)
        lines.append("")
        return "\n".join(lines)


class LivePlotter:
    def __init__(self):
        self.cadence = CrankCadenceTracker()
        self.cal = CalibrationManager()
        self.last_packet = None
        self.autoscale_axes = []
        self.lines = {}
        self.angle_fields = set()
        self.btn_zero = None
        self.btn_load = None
        self.tb_mass = None
        self.cal_status_text = None

        if USE_DEBUG_MODE:
            title = "Live BLE Debug Data"
            self.fig, axes = plt.subplots(3, 1, figsize=(12, 9.5), sharex=True)
            ax0, ax1, ax2 = axes
            self.axes = [ax0, ax1, ax2]

            # Subplot 1: Angles [°] (left) + omega [rad/s] (right)
            self.data = {
                "time": deque(maxlen=MAX_POINTS),
                "accAngle": deque(maxlen=MAX_POINTS),
                "crankAngle": deque(maxlen=MAX_POINTS),
                "omega": deque(maxlen=MAX_POINTS),
                "fLeft": deque(maxlen=MAX_POINTS),
                "fRight": deque(maxlen=MAX_POINTS),
                "torque": deque(maxlen=MAX_POINTS),
                "powerInstant": deque(maxlen=MAX_POINTS),
                "powerFiltered": deque(maxlen=MAX_POINTS),
            }
            self.angle_fields = {"accAngle", "crankAngle"}

            l_acc, = ax0.plot([], [], color="tab:blue", alpha=0.7, linewidth=1.5, label="accAngle [°]")
            l_crank, = ax0.plot([], [], color="tab:orange", linewidth=2.0, label="crankAngle [°]")
            ax0.set_title("Angles & Angular Velocity")
            ax0.set_ylabel("Angle [°]")
            ax0.set_ylim(-5, 365)
            ax0.set_yticks([0, 90, 180, 270, 360])
            ax0.grid(True, alpha=0.4)

            ax0_r = ax0.twinx()
            l_omega, = ax0_r.plot([], [], color="tab:green", linewidth=1.8, linestyle="--", label="omega [rad/s]")
            ax0_r.axhline(0, color="gray", linewidth=0.8, alpha=0.5)
            ax0_r.set_ylabel("omega [rad/s]", color="tab:green")
            ax0_r.tick_params(axis="y", labelcolor="tab:green")
            ax0.legend([l_acc, l_crank, l_omega], [l.get_label() for l in (l_acc, l_crank, l_omega)], loc="upper left", ncol=3, fontsize=9)
            self.lines["accAngle"] = l_acc
            self.lines["crankAngle"] = l_crank
            self.lines["omega"] = l_omega
            self.autoscale_axes.append(ax0_r)

            # Subplot 2: Forces [N] (left) + Torque [Nm] (right)
            l_fl, = ax1.plot([], [], color="tab:blue", linewidth=1.8, label="fLeft [N]")
            l_fr, = ax1.plot([], [], color="tab:orange", linewidth=1.8, label="fRight [N]")
            ax1.axhline(0, color="gray", linewidth=0.8, alpha=0.5)
            ax1.set_title("Forces & Torque")
            ax1.set_ylabel("Force [N]")
            ax1.grid(True, alpha=0.4)

            ax1_r = ax1.twinx()
            l_torque, = ax1_r.plot([], [], color="tab:red", linewidth=1.8, linestyle="--", label="torque [Nm]")
            ax1_r.set_ylabel("Torque [Nm]", color="tab:red")
            ax1_r.tick_params(axis="y", labelcolor="tab:red")
            ax1.legend([l_fl, l_fr, l_torque], [l.get_label() for l in (l_fl, l_fr, l_torque)], loc="upper left", ncol=3, fontsize=9)
            self.lines["fLeft"] = l_fl
            self.lines["fRight"] = l_fr
            self.lines["torque"] = l_torque
            self.autoscale_axes.extend([ax1, ax1_r])

            # Subplot 3: Power [W]
            l_pinst, = ax2.plot([], [], color="tab:blue", alpha=0.45, linewidth=1.2, label="powerInstant [W]")
            l_pfilt, = ax2.plot([], [], color="tab:red", linewidth=2.2, label="powerFiltered [W]")
            ax2.axhline(0, color="gray", linewidth=0.8, alpha=0.5)
            ax2.set_title("Power")
            ax2.set_ylabel("Power [W]")
            ax2.grid(True, alpha=0.4)
            ax2.legend(loc="upper left", ncol=2, fontsize=9)
            self.lines["powerInstant"] = l_pinst
            self.lines["powerFiltered"] = l_pfilt
            self.autoscale_axes.append(ax2)
        else:
            title = "Live Cycling Power Measurement (2A63)"
            self.fig, axes = plt.subplots(2, 1, figsize=(12, 7.5), sharex=True)
            ax0, ax1 = axes
            self.axes = [ax0, ax1]

            self.data = {
                "time": deque(maxlen=MAX_POINTS),
                "instantaneousPower": deque(maxlen=MAX_POINTS),
                "cadenceRpm": deque(maxlen=MAX_POINTS),
                "pedalPowerBalance": deque(maxlen=MAX_POINTS),
            }

            l_pow, = ax0.plot([], [], color="tab:blue", linewidth=2.0, label="Power [W]")
            ax0.axhline(0, color="gray", linewidth=0.8, alpha=0.5)
            ax0.set_title("Power")
            ax0.set_ylabel("Power [W]")
            ax0.grid(True, alpha=0.4)
            ax0.legend(loc="upper left", fontsize=9)
            self.lines["instantaneousPower"] = l_pow
            self.autoscale_axes.append(ax0)

            l_cad, = ax1.plot([], [], color="tab:green", linewidth=2.0, label="Cadence [RPM]")
            ax1.set_title("Cadence & Pedal Power Balance")
            ax1.set_ylabel("Cadence [RPM]", color="tab:green")
            ax1.tick_params(axis="y", labelcolor="tab:green")
            ax1.grid(True, alpha=0.4)

            ax1_r = ax1.twinx()
            l_bal, = ax1_r.plot([], [], color="tab:purple", linewidth=1.8, linestyle="--", label="Balance [% L]")
            ax1_r.set_ylabel("Balance [% L]", color="tab:purple")
            ax1_r.tick_params(axis="y", labelcolor="tab:purple")
            ax1_r.set_ylim(0, 100)
            ax1.legend([l_cad, l_bal], [l.get_label() for l in (l_cad, l_bal)], loc="upper left", ncol=2, fontsize=9)
            self.lines["cadenceRpm"] = l_cad
            self.lines["pedalPowerBalance"] = l_bal
            self.autoscale_axes.append(ax1)

        self.axes[-1].set_xlabel("Zeit [s]")
        self.fig.suptitle(title, y=0.98)
        self.hud_text = self.fig.text(
            0.5, 0.935, "Warte auf Daten...",
            ha="center", va="center", fontsize=10, family="monospace",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#f0f2f5", edgecolor="#cccccc"),
        )
        if USE_DEBUG_MODE:
            self.fig.tight_layout(rect=[0, 0.085, 1, 0.91])
            ax_btn_zero = self.fig.add_axes([0.06, 0.015, 0.20, 0.045])
            ax_tb_mass = self.fig.add_axes([0.35, 0.015, 0.09, 0.045])
            ax_btn_load = self.fig.add_axes([0.46, 0.015, 0.20, 0.045])

            self.btn_zero = Button(ax_btn_zero, "1. Nullpunkt (30s)")
            self.tb_mass = TextBox(ax_tb_mass, "Last [kg]: ", initial=f"{CALIBRATION_DEFAULT_MASS_KG:g}")
            self.btn_load = Button(ax_btn_load, "2. Last messen (30s)")
            self.cal_status_text = self.fig.text(
                0.68, 0.037, "Kalibrierung: bereit",
                ha="left", va="center", fontsize=9, family="monospace",
            )
            self.btn_zero.on_clicked(self._on_zero_clicked)
            self.btn_load.on_clicked(self._on_load_clicked)
        else:
            self.fig.tight_layout(rect=[0, 0, 1, 0.91])
        plt.show(block=False)

    def _reset_calibration_buttons(self):
        if self.btn_zero is not None:
            self.btn_zero.label.set_text("1. Nullpunkt (30s)")
        if self.btn_load is not None:
            self.btn_load.label.set_text("2. Last messen (30s)")

    def _on_zero_clicked(self, _event):
        started, msg = self.cal.start("zero")
        print(f"[Kalibrierung] {msg}")
        self._reset_calibration_buttons()
        if started and self.btn_zero is not None:
            self.btn_zero.label.set_text(f"Abbrechen ({self.cal.duration_s:4.1f}s)")
        if self.cal_status_text is not None:
            self.cal_status_text.set_text(msg)

    def _on_load_clicked(self, _event):
        if self.cal.active_mode == "load":
            _, msg = self.cal.start("load")
            print(f"[Kalibrierung] {msg}")
            self._reset_calibration_buttons()
            if self.cal_status_text is not None:
                self.cal_status_text.set_text(msg)
            return

        mass_kg = parse_mass_kg(self.tb_mass.text) if self.tb_mass is not None else None
        started, msg = self.cal.start("load", mass_kg=mass_kg)
        print(f"[Kalibrierung] {msg}")
        self._reset_calibration_buttons()
        if started and self.btn_load is not None:
            self.btn_load.label.set_text(f"Abbrechen ({self.cal.duration_s:4.1f}s)")
        if self.cal_status_text is not None:
            self.cal_status_text.set_text(msg)

    def _handle_calibration_event(self, event_info: dict):
        self._reset_calibration_buttons()
        print(self.cal.format_terminal_report(event_info))
        if self.cal_status_text is None:
            return

        if event_info["event"] == "empty":
            label = "Nullpunkt" if event_info["mode"] == "zero" else "Last"
            self.cal_status_text.set_text(f"{label}: keine Pakete empfangen!")
            return

        cal = event_info.get("calibration")
        if cal is not None:
            ch = cal["left"]
            if ch["new_scale"] is None:
                self.cal_status_text.set_text(f"Delta ~ 0 | Off={ch['new_offset']}")
            else:
                self.cal_status_text.set_text(f"OK! Off={ch['new_offset']} | Scale={ch['new_scale']:.6f}")
        elif event_info["mode"] == "zero":
            self.cal_status_text.set_text(f"Nullpunkt OK (L={event_info['stats']['left_mean']:.1f})")
        else:
            self.cal_status_text.set_text(f"Last OK (L={event_info['stats']['left_mean']:.1f})")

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
            self.data["omega"].append(packet["omega"])
            self.data["fLeft"].append(packet["fLeft"])
            self.data["fRight"].append(packet["fRight"])
            self.data["torque"].append(packet["torque"])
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

    def render(self):
        if USE_DEBUG_MODE and self.cal.active_mode is not None:
            ev = self.cal.check_finished()
            if ev is not None:
                self._handle_calibration_event(ev)
            else:
                rem = self.cal.remaining_s()
                mode_label = "Nullpunkt" if self.cal.active_mode == "zero" else f"Last {self.cal.target_mass_kg:g} kg"
                active_btn = self.btn_zero if self.cal.active_mode == "zero" else self.btn_load
                if active_btn is not None:
                    active_btn.label.set_text(f"Abbrechen ({rem:4.1f}s)")
                if self.cal_status_text is not None:
                    self.cal_status_text.set_text(f"{mode_label}: {rem:4.1f}s ({len(self.cal.samples_left)} Pkt)")

        if not self.data["time"]:
            plt.pause(0.04)
            return

        t0 = self.data["time"][0]
        x = [t - t0 for t in self.data["time"]]
        rate_hz = (len(x) - 1) / (x[-1] - x[0]) if len(x) >= 2 and x[-1] > x[0] else 0.0

        for field, line in self.lines.items():
            ys = list(self.data[field])
            if field in self.angle_fields:
                px, py = break_angle_wraps(x, ys)
                line.set_xdata(px)
                line.set_ydata(py)
            else:
                line.set_xdata(x)
                line.set_ydata(ys)

        x_max = max(1.0, x[-1])
        for ax in self.axes:
            ax.set_xlim(0, x_max)
        for ax in self.autoscale_axes:
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)

        if self.last_packet is not None:
            if USE_DEBUG_MODE:
                omega_rpm = self.last_packet["omega"] * 60.0 / (2.0 * math.pi)
                crank_rpm = self.cadence.rpm
                angle_deg = math.degrees(self.last_packet["crankAngle"]) % 360.0
                revs = self.last_packet["crankRevolutions"]
                power = self.last_packet["powerFiltered"]
                hud = (
                    f"Power: {power:6.1f} W  |  "
                    f"Cadence: {omega_rpm:5.1f} RPM (Crank: {crank_rpm:5.1f})  |  "
                    f"Revs: {revs:5d}  |  Angle: {angle_deg:5.1f}°  |  Rate: {rate_hz:4.1f} Hz"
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
                    f"Balance: {bal_str}  |  Revs: {revs_str}  |  Rate: {rate_hz:4.1f} Hz"
                )
            self.hud_text.set_text(hud)

        self.fig.canvas.draw_idle()
        plt.pause(0.04)

    def close(self):
        plt.close(self.fig)


def main_plot_loop(logger: "DataLogger | None", stop_event: threading.Event):
    plotter = LivePlotter()
    try:
        while plt.fignum_exists(plotter.fig.number) and not stop_event.is_set():
            while not sample_queue.empty():
                packet = sample_queue.get_nowait()
                plotter.append_sample(packet)

            plotter.render()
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


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Abbruch durch Benutzer.")
    except Exception as exc:
        print(f"Fehler: {exc}")

