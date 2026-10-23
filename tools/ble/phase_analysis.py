"""
phase_analysis.py – Phasenverschiebung & Amplitudenänderung der Power
======================================================================
Analysiert powerInstant vs. powerFiltered aus einem Debug-CSV:

  1. FFT-Spektrum beider Signale
  2. Kreuzkorrelation → Zeitversatz (Phasenverschiebung)
  3. Phasenspektrum (winkelaufgelöst) via Hilbert-Transformation
  4. Amplituden-Envelope über die Zeit (Hilbert)
  5. Periodische Amplitudenanalyse per Kurbelzyklus

Verwendung:
    python phase_analysis.py
    python phase_analysis.py logs/meine_datei.csv
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np
import pandas as pd
from scipy.signal import hilbert, correlate, correlation_lags

LOG_DIR = Path(__file__).resolve().parent / "logs"


# ---------------------------------------------------------------------------
# Laden & Vorverarbeiten
# ---------------------------------------------------------------------------

def load(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    df["time_s"] = df["timestamp"] - df["timestamp"].iloc[0]
    return df


def resample_uniform(t: np.ndarray, y: np.ndarray, fs: float | None = None) -> tuple[np.ndarray, np.ndarray, float]:
    """Interpoliert auf ein gleichmäßiges Zeitraster (notwendig für FFT)."""
    if fs is None:
        dt_median = float(np.median(np.diff(t)))
        fs = 1.0 / dt_median
    t_uniform = np.arange(t[0], t[-1], 1.0 / fs)
    y_uniform = np.interp(t_uniform, t, y)
    return t_uniform, y_uniform, fs


# ---------------------------------------------------------------------------
# Analyse-Funktionen
# ---------------------------------------------------------------------------

def crosscorrelation_lag(sig_a: np.ndarray, sig_b: np.ndarray, fs: float) -> float:
    """Liefert den Zeitversatz in Sekunden (positiv → b läuft nach a)."""
    corr = correlate(sig_a - sig_a.mean(), sig_b - sig_b.mean(), mode="full")
    lags = correlation_lags(len(sig_a), len(sig_b), mode="full")
    lag_samples = lags[np.argmax(corr)]
    return lag_samples / fs


def phase_spectrum(sig_a: np.ndarray, sig_b: np.ndarray, fs: float, n_freqs: int = 512
                   ) -> tuple[np.ndarray, np.ndarray]:
    """Phasendifferenz-Spektrum: φ_b(f) - φ_a(f) in Grad."""
    n = min(len(sig_a), len(sig_b), n_freqs * 2)
    fa = np.fft.rfft(sig_a[:n] * np.hanning(n))
    fb = np.fft.rfft(sig_b[:n] * np.hanning(n))
    freqs = np.fft.rfftfreq(n, 1.0 / fs)
    phase_diff = np.angle(fb) - np.angle(fa)
    phase_diff_deg = np.degrees(np.unwrap(phase_diff))
    return freqs, phase_diff_deg


def amplitude_envelope(sig: np.ndarray) -> np.ndarray:
    """Amplituden-Envelope via Hilbert-Transformation."""
    return np.abs(hilbert(sig - sig.mean()))


def per_cycle_analysis(t: np.ndarray, power: np.ndarray,
                       crank_revs: np.ndarray) -> pd.DataFrame:
    """Amplitude & Mittelwert der Power pro Kurbelumdrehung."""
    results = []
    unique_revs = np.unique(crank_revs)
    unique_revs = unique_revs[unique_revs > 0]  # Rev 0 überspringen (Stillstand)
    for rev in unique_revs:
        mask = crank_revs == rev
        if mask.sum() < 3:
            continue
        p = power[mask]
        results.append({
            "revolution": int(rev),
            "t_start": float(t[mask][0]),
            "mean_W": float(p.mean()),
            "amplitude_W": float(p.max() - p.min()),
            "std_W": float(p.std()),
        })
    return pd.DataFrame(results)


# ---------------------------------------------------------------------------
# Plot-Funktionen
# ---------------------------------------------------------------------------

def plot_overview(t: np.ndarray, instant: np.ndarray, filtered: np.ndarray,
                  env_i: np.ndarray, env_f: np.ndarray) -> None:
    fig = plt.figure(figsize=(14, 8))
    fig.suptitle("Power: Rohdaten & Amplituden-Envelope", fontsize=13)
    gs = gridspec.GridSpec(2, 1, figure=fig, hspace=0.4)

    ax0 = fig.add_subplot(gs[0])
    ax0.plot(t, instant, color="#1f77b4", alpha=0.7, linewidth=1.0, label="powerInstant")
    ax0.plot(t, env_i,   color="#1f77b4", linewidth=2.0, linestyle="--", label="Envelope Instant")
    ax0.plot(t, filtered, color="#ff7f0e", alpha=0.7, linewidth=1.0, label="powerFiltered")
    ax0.plot(t, env_f,   color="#ff7f0e", linewidth=2.0, linestyle="--", label="Envelope Filtered")
    ax0.set_ylabel("Leistung [W]")
    ax0.set_xlabel("Zeit [s]")
    ax0.legend(fontsize=8, ncol=2)
    ax0.grid(True, alpha=0.4)

    ax1 = fig.add_subplot(gs[1])
    ax1.plot(t, env_i - env_f, color="#d62728", linewidth=1.4, label="Envelope-Differenz (I – F)")
    ax1.axhline(0, color="gray", linewidth=0.8, linestyle=":")
    ax1.set_ylabel("ΔEnvelope [W]")
    ax1.set_xlabel("Zeit [s]")
    ax1.legend(fontsize=8)
    ax1.grid(True, alpha=0.4)

    plt.show()


def plot_fft(freqs: np.ndarray, instant: np.ndarray, filtered: np.ndarray, fs: float) -> None:
    n = len(instant)
    fi = np.abs(np.fft.rfft(instant * np.hanning(n))) / n
    ff = np.abs(np.fft.rfft(filtered * np.hanning(n))) / n
    f_axis = np.fft.rfftfreq(n, 1.0 / fs)

    # Nur bis 5 Hz plotten (relevante Kurbelfrequenzen)
    mask = f_axis <= 5.0

    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(f_axis[mask], fi[mask], color="#1f77b4", linewidth=1.4, label="powerInstant")
    ax.plot(f_axis[mask], ff[mask], color="#ff7f0e", linewidth=1.4, label="powerFiltered")
    ax.set_xlabel("Frequenz [Hz]")
    ax.set_ylabel("Amplitude [W]")
    ax.set_title("FFT-Spektrum (0–5 Hz)")
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.4)
    plt.tight_layout()
    plt.show()
    _ = freqs  # unused but kept for symmetry with caller


def plot_phase_spectrum(freqs: np.ndarray, phase_diff: np.ndarray) -> None:
    mask = (freqs > 0.05) & (freqs <= 5.0)
    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(freqs[mask], phase_diff[mask], color="#2ca02c", linewidth=1.4)
    ax.axhline(0, color="gray", linewidth=0.8, linestyle=":")
    ax.set_xlabel("Frequenz [Hz]")
    ax.set_ylabel("Phasendifferenz φ(Filtered) − φ(Instant) [°]")
    ax.set_title("Phasenspektrum (powerFiltered vs. powerInstant)")
    ax.grid(True, alpha=0.4)
    plt.tight_layout()
    plt.show()


def plot_per_cycle(cycle_df: pd.DataFrame) -> None:
    if cycle_df.empty:
        print("[Info] Keine Kurbelumdrehungen mit gültigen Daten gefunden.")
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.suptitle("Analyse pro Kurbelumdrehung", fontsize=13)

    axes[0].bar(cycle_df["revolution"], cycle_df["mean_W"], color="#1f77b4", width=0.8)
    axes[0].set_ylabel("Ø Leistung [W]")
    axes[0].grid(True, alpha=0.4)

    axes[1].bar(cycle_df["revolution"], cycle_df["amplitude_W"], color="#ff7f0e", width=0.8)
    axes[1].set_ylabel("Amplitude [W] (max−min)")
    axes[1].grid(True, alpha=0.4)

    axes[2].bar(cycle_df["revolution"], cycle_df["std_W"], color="#2ca02c", width=0.8)
    axes[2].set_ylabel("Std.-Abw. [W]")
    axes[2].set_xlabel("Kurbelumdrehung #")
    axes[2].grid(True, alpha=0.4)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.show()


# ---------------------------------------------------------------------------
# Hauptprogramm
# ---------------------------------------------------------------------------

def analyze(path: Path) -> None:
    print(f"\nLade: {path.name}")
    df = load(path)

    t_raw = df["time_s"].to_numpy()
    instant_raw = df["powerInstant"].to_numpy()
    filtered_raw = df["powerFiltered"].to_numpy()

    # Auf gleichmäßiges Raster interpolieren
    t, instant, fs = resample_uniform(t_raw, instant_raw)
    _, filtered, _  = resample_uniform(t_raw, filtered_raw, fs)

    print(f"  Abtastrate (geschätzt): {fs:.2f} Hz")
    print(f"  Dauer: {t[-1]:.2f} s  |  Datenpunkte: {len(t)}")

    # Kreuzkorrelation
    lag_s = crosscorrelation_lag(instant, filtered, fs)
    lag_deg_1hz = lag_s * 360.0  # bei 1 Hz Grundfrequenz
    print(f"\n[Kreuzkorrelation]")
    print(f"  Zeitversatz:          {lag_s*1000:.2f} ms")
    print(f"  Phasenverschiebung:   {lag_deg_1hz:.2f}° (bei 1 Hz Referenz)")

    # Phasenspektrum
    freqs, phase_diff = phase_spectrum(instant, filtered, fs)

    # Amplituden-Envelope
    env_i = amplitude_envelope(instant)
    env_f = amplitude_envelope(filtered)

    mean_amp_i = env_i.mean()
    mean_amp_f = env_f.mean()
    print(f"\n[Amplituden-Envelope]")
    print(f"  powerInstant  Ø Envelope: {mean_amp_i:.3f} W")
    print(f"  powerFiltered Ø Envelope: {mean_amp_f:.3f} W")
    print(f"  Dämpfungsfaktor Filter:   {mean_amp_f/mean_amp_i:.4f}  ({(1-mean_amp_f/mean_amp_i)*100:.1f}% Reduktion)")

    # Pro-Kurbelzyklus
    crank_revs = df["crankRevolutions"].to_numpy()
    cycle_df = per_cycle_analysis(t_raw, instant_raw, crank_revs)
    if not cycle_df.empty:
        print(f"\n[Pro Kurbelumdrehung – powerInstant]")
        print(cycle_df.to_string(index=False, float_format="{:.2f}".format))

    # Plots
    plot_overview(t, instant, filtered, env_i, env_f)
    plot_fft(freqs, instant, filtered, fs)
    plot_phase_spectrum(freqs, phase_diff)
    plot_per_cycle(cycle_df)


def find_latest(log_dir: Path) -> Path:
    csvs = sorted(log_dir.glob("*.csv"))
    if not csvs:
        raise FileNotFoundError(f"Keine CSV-Dateien in {log_dir}")
    return csvs[-1]


if __name__ == "__main__":
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else find_latest(LOG_DIR)
    analyze(path)
