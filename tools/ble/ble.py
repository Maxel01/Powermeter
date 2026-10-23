import asyncio
import csv
import queue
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

SAMPLE_RATE_HZ = 25
WINDOW_SECONDS = 5
MAX_POINTS = SAMPLE_RATE_HZ * WINDOW_SECONDS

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

def decode_debug_packet(data: bytearray):
    if len(data) < 44:
        return None

    # New 44-byte structure:
    # [0..11]   3 floats: Angles & Angular Velocity (omega, accAngle, crankAngle)
    # [12..27]  4 floats: Forces (fLeft, fRight, fLeftPrev, fLeftNext)
    # [28..39]  3 floats: Torque, Instant Power, Filtered Power
    # [40..43]  2 uint16: Revolutions, Timestamp
    packet = {
        "omega": struct.unpack_from("<f", data, 0)[0],
        "accAngle": struct.unpack_from("<f", data, 4)[0],
        "crankAngle": struct.unpack_from("<f", data, 8)[0],
        "fLeft": struct.unpack_from("<f", data, 12)[0],
        "fRight": struct.unpack_from("<f", data, 16)[0],
        "fLeftPrev": struct.unpack_from("<f", data, 20)[0],
        "fLeftNext": struct.unpack_from("<f", data, 24)[0],
        "torque": struct.unpack_from("<f", data, 28)[0],
        "powerInstant": struct.unpack_from("<f", data, 32)[0],
        "powerFiltered": struct.unpack_from("<f", data, 36)[0],
        "crankRevolutions": struct.unpack_from("<H", data, 40)[0],
        "lastCrankTimestamp": struct.unpack_from("<H", data, 42)[0],
        "timestamp": time.time(),
    }
    return packet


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


async def ble_worker(address: str, service_uuid: str, char_uuid: str):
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
                decoded = decode_debug_packet(data)
            else:
                decoded = decode_cycling_power_measurement(data)
            if decoded is None:
                return
            sample_queue.put(decoded)
            if log_queue is not None:
                log_queue.put(decoded)

        await client.start_notify(char_uuid, notification_handler)
        print("Warte auf BLE-Notifications... Drücke Ctrl+C zum Beenden.")
        try:
            while True:
                await asyncio.sleep(0.1)
        except KeyboardInterrupt:
            print("Beendet.")
        finally:
            await client.stop_notify(char_uuid)


class LivePlotter:
    def __init__(self):
        if USE_DEBUG_MODE:
            self.groups = {
                "Angles": ["omega", "accAngle", "crankAngle"],
                "Forces [N] & Torque [Nm]": ["fLeft", "fRight", "torque"],
                "Power [W]": ["powerInstant", "powerFiltered"],
            }
            title = "Live BLE debug data (100 Hz)"
        else:
            self.groups = {
                "Power [W]": ["instantaneousPower"],
                "Flags": ["flags"],
            }
            title = "Live Cycling Power Measurement (2A63)"

        self.fig, self.axes = plt.subplots(len(self.groups), 1, figsize=(12, 10), sharex=True)
        if len(self.groups) == 1:
            self.axes = [self.axes]

        self.data = {
            "time": deque(maxlen=MAX_POINTS),
        }
        for fields in self.groups.values():
            for field in fields:
                self.data[field] = deque(maxlen=MAX_POINTS)

        self.lines = {}
        for ax_index, (group_name, fields) in enumerate(self.groups.items()):
            ax = self.axes[ax_index]
            for field in fields:
                line, = ax.plot([], [], linewidth=2, label=field)
                self.lines[(group_name, field)] = line
            ax.set_title(group_name)
            ax.set_ylabel("Value")
            ax.grid(True)
            ax.legend(loc="best")

        self.axes[-1].set_xlabel("Zeit [s]")
        self.fig.suptitle(title)
        self.fig.tight_layout(rect=[0, 0, 1, 0.97])
        plt.show(block=False)

    def append_sample(self, packet):
        if not packet:
            return

        self.data["time"].append(packet["timestamp"])
        for group_name, fields in self.groups.items():
            for field in fields:
                self.data[field].append(packet[field])

    def render(self):
        if not self.data["time"]:
            return

        t0 = self.data["time"][0]
        x = [t - t0 for t in self.data["time"]]

        for (group_name, field), line in self.lines.items():
            line.set_xdata(x)
            line.set_ydata(self.data[field])

        for ax in self.axes:
            ax.set_xlim(0, max(1.0, x[-1]))
            ax.relim()
            ax.autoscale_view()

        self.fig.canvas.draw_idle()
        plt.pause(0.001)

    def close(self):
        plt.close(self.fig)


def main_plot_loop(logger: "DataLogger | None" = None):
    plotter = LivePlotter()
    try:
        while True:
            while not sample_queue.empty():
                packet = sample_queue.get_nowait()
                plotter.append_sample(packet)

            plotter.render()
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("Abbruch durch Benutzer.")
    finally:
        plotter.close()
        if logger is not None:
            logger.stop()


async def main():
    address = TARGET_ADDRESS
    if not address:
        address = await find_device_by_name(TARGET_DEVICE_NAME)

    print(f"Verbinde mit {address} ...")

    logger = DataLogger() if LOG_ENABLED else None

    ble_thread = threading.Thread(
        target=lambda: asyncio.run(ble_worker(address, SERVICE_UUID, CHARACTERISTIC_UUID)),
        daemon=True,
    )
    ble_thread.start()

    main_plot_loop(logger)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Abbruch durch Benutzer.")
    except Exception as exc:
        print(f"Fehler: {exc}")

