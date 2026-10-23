"""
analyze.py – Auswerteskript für BLE-Powermeter-Logs
=====================================================
Verwendung:
    python analyze.py                      # neueste CSV im logs/-Ordner
    python analyze.py logs/20240928_debug.csv
    python analyze.py --dir logs/          # alle CSVs im Verzeichnis
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np
import pandas as pd

# ---------------------------------------------------------------------------
# Konfiguration
# ---------------------------------------------------------------------------

LOG_DIR = Path(__file__).resolve().parent / "logs"

# Felder, die im Debug-Modus geplottet werden (Gruppen)
DEBUG_PLOT_GROUPS: dict[str, list[str]] = {
    "Winkelgeschwindigkeit / Winkel [°, rad/s]": ["omega", "accAngle", "crankAngle"],
    "Kräfte & Drehmoment [N, Nm]": ["fLeft", "fRight", "fLeftPrev", "fLeftNext", "torque"],
    "Leistung [W]": ["powerInstant", "powerFiltered"],
}

CYCLING_PLOT_GROUPS: dict[str, list[str]] = {
    "Leistung & Balance [W, %]": ["instantaneousPower", "pedalPowerBalance"],
}

# ---------------------------------------------------------------------------
# Hilfsfunktionen
# ---------------------------------------------------------------------------


def load_csv(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    if "timestamp" not in df.columns:
        raise ValueError(f"Keine 'timestamp'-Spalte in {path}")
    df["timestamp"] = pd.to_numeric(df["timestamp"])
    df["time_s"] = df["timestamp"] - df["timestamp"].iloc[0]
    return df


def detect_mode(path: Path) -> str:
    """Erkennt 'debug' oder 'cycling' anhand des Dateinamens."""
    return "debug" if "debug" in path.name.lower() else "cycling"


def print_statistics(df: pd.DataFrame, path: Path) -> None:
    numeric = df.select_dtypes(include=np.number).drop(columns=["timestamp", "time_s"], errors="ignore")
    duration = df["time_s"].iloc[-1]
    rate = len(df) / duration if duration > 0 else float("nan")

    print(f"\n{'='*60}")
    print(f"  Datei   : {path.name}")
    print(f"  Dauer   : {duration:.2f} s  ({len(df)} Pakete, ~{rate:.1f} Hz)")
    print(f"{'='*60}")
    print(numeric.describe().T[["mean", "std", "min", "max"]].to_string(float_format="{:.4f}".format))
    print()


def plot_debug(df: pd.DataFrame, path: Path) -> None:
    groups = {k: [c for c in v if c in df.columns] for k, v in DEBUG_PLOT_GROUPS.items()}
    groups = {k: v for k, v in groups.items() if v}  # leere entfernen

    fig = plt.figure(figsize=(14, 10))
    fig.suptitle(f"Debug-Auswertung: {path.name}", fontsize=13)
    gs = gridspec.GridSpec(len(groups), 1, figure=fig, hspace=0.45)

    t = df["time_s"].to_numpy()

    for i, (title, fields) in enumerate(groups.items()):
        ax = fig.add_subplot(gs[i])
        for field in fields:
            ax.plot(t, df[field].to_numpy(), linewidth=1.2, label=field)
        ax.set_title(title)
        ax.set_ylabel("Wert")
        ax.set_xlabel("Zeit [s]")
        ax.legend(loc="best", fontsize=8)
        ax.grid(True, alpha=0.4)

    plt.show()


def plot_cycling(df: pd.DataFrame, path: Path) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), gridspec_kw={"height_ratios": [3, 1]})
    fig.suptitle(f"Cycling-Power-Auswertung: {path.name}", fontsize=13)

    t = df["time_s"].to_numpy()
    power = df["instantaneousPower"].to_numpy()

    # --- Leistungskurve ---
    ax0 = axes[0]
    ax0.plot(t, power, color="#1f77b4", linewidth=1.2, label="Leistung (roh)")
    # gleitender Durchschnitt (adaptiv)
    window = max(1, len(power) // 20)
    if window > 1:
        smoothed = np.convolve(power, np.ones(window) / window, mode="same")
        ax0.plot(t, smoothed, color="#ff7f0e", linewidth=2, label=f"Glättung ({window} Pkt.)")
    ax0.axhline(power.mean(), color="gray", linestyle="--", linewidth=1, label=f"Ø {power.mean():.1f} W")
    ax0.set_ylabel("Leistung [W]")
    ax0.set_xlabel("Zeit [s]")
    ax0.legend(fontsize=8)
    ax0.grid(True, alpha=0.4)

    # --- Histogramm ---
    ax1 = axes[1]
    ax1.hist(power[power > 0], bins=40, color="#2ca02c", edgecolor="none", alpha=0.8)
    ax1.set_xlabel("Leistung [W]")
    ax1.set_ylabel("Häufigkeit")
    ax1.set_title("Leistungsverteilung")
    ax1.grid(True, alpha=0.4)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.show()


def plot_power_zones(df: pd.DataFrame, ftp: float = 250.0) -> None:
    """Zeitanteile in den klassischen 7 Power-Zonen (FTP-basiert)."""
    if "powerInstant" in df.columns:
        power = df["powerInstant"].to_numpy()
    elif "instantaneousPower" in df.columns:
        power = df["instantaneousPower"].to_numpy()
    else:
        return

    zones = [
        ("Z1 – Aktive Erholung",  0.00, 0.55,  "#aec6cf"),
        ("Z2 – Ausdauer",          0.55, 0.75,  "#77dd77"),
        ("Z3 – Tempo",             0.75, 0.90,  "#fdfd96"),
        ("Z4 – Schwelle",          0.90, 1.05,  "#ffb347"),
        ("Z5 – VO2max",            1.05, 1.20,  "#ff6961"),
        ("Z6 – Anaerob",           1.20, 1.50,  "#b39eb5"),
        ("Z7 – Neurom. Spitze",    1.50, 9.99,  "#836953"),
    ]

    counts = []
    labels = []
    colors = []
    for name, lo, hi, color in zones:
        lo_w, hi_w = lo * ftp, hi * ftp
        count = int(np.sum((power >= lo_w) & (power < hi_w)))
        counts.append(count)
        labels.append(name)
        colors.append(color)

    total = sum(counts) or 1
    pcts = [c / total * 100 for c in counts]

    fig, ax = plt.subplots(figsize=(9, 5))
    bars = ax.barh(labels, pcts, color=colors, edgecolor="white")
    for bar, pct in zip(bars, pcts):
        if pct > 1:
            ax.text(bar.get_width() + 0.3, bar.get_y() + bar.get_height() / 2,
                    f"{pct:.1f}%", va="center", fontsize=9)
    ax.set_xlabel("Zeitanteil [%]")
    ax.set_title(f"Power-Zonen (FTP = {ftp:.0f} W)")
    ax.grid(True, axis="x", alpha=0.4)
    fig.tight_layout()
    plt.show()


# ---------------------------------------------------------------------------
# Hauptfunktion
# ---------------------------------------------------------------------------


def analyze_file(path: Path, ftp: float) -> None:
    df = load_csv(path)
    mode = detect_mode(path)
    print_statistics(df, path)

    if mode == "debug":
        plot_debug(df, path)
        plot_power_zones(df, ftp)
    else:
        plot_cycling(df, path)
        plot_power_zones(df, ftp)


def find_latest(log_dir: Path) -> Path:
    csvs = sorted(log_dir.glob("*.csv"))
    if not csvs:
        raise FileNotFoundError(f"Keine CSV-Dateien in {log_dir} gefunden.")
    return csvs[-1]


def main() -> None:
    parser = argparse.ArgumentParser(description="BLE-Powermeter Log-Auswertung")
    parser.add_argument("file", nargs="?", help="Pfad zur CSV-Datei (optional)")
    parser.add_argument("--dir", metavar="DIR", help="Alle CSVs in diesem Verzeichnis auswerten")
    parser.add_argument("--ftp", type=float, default=250.0,
                        help="FTP in Watt für Power-Zonen (Standard: 250)")
    args = parser.parse_args()

    if args.dir:
        dir_path = Path(args.dir)
        csvs = sorted(dir_path.glob("*.csv"))
        if not csvs:
            print(f"Keine CSV-Dateien in {dir_path} gefunden.", file=sys.stderr)
            sys.exit(1)
        for csv_path in csvs:
            analyze_file(csv_path, args.ftp)
    elif args.file:
        analyze_file(Path(args.file), args.ftp)
    else:
        try:
            latest = find_latest(LOG_DIR)
            print(f"Lade neueste Datei: {latest}")
            analyze_file(latest, args.ftp)
        except FileNotFoundError as exc:
            print(exc, file=sys.stderr)
            sys.exit(1)


if __name__ == "__main__":
    main()
