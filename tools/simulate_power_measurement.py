#!/usr/bin/env python3
"""
Simulation und Vergleich zweier Abtast- & Auswertekonzepte für ein Fahrrad-Powermeter:
1. Ansatz 1: 100 Hz Polling (Zero-Order-Hold / Treppe auf 80 Hz HX711 Samples)
2. Ansatz 2: Interrupt-basiert (Fallende Flanke an DOUT mit Zeitstempel t_k,
              lineare Rekonstruktion & Intervall-Mittelwert über den 10ms-Zeittakt)

Profile & Switch:
- 'switch' (Standard): Dynamischer Last- & Tretstilwechsel (Antritt / Wiegetritt ab t = 1.5s)
- 'choppy': Unrunder, stoßartiger Tritt ("Stampfen" / Pounding pedaling, steile Stöße)
- 'sprint': Wiegetritt mit hohen Kräften (>650 N) und Kurbelbeschleunigung
- 'smooth': Gleichmäßiges, rundes Grundlagentraining
"""

import sys
import os
import argparse
import shutil
import numpy as np
import matplotlib.pyplot as plt

# Standard-Parameter (können hier direkt oder per CLI geändert werden)
DEFAULT_PROFILE = "switch"
DEFAULT_RPM = 80.0
DEFAULT_WINDOW_S = 0.5      # Mittelungsfenster in Sekunden (z. B. 0.5s oder 1.0s)

# ==============================================================================
# CLI-Argumente & Profil-Auswahl ("Switch")
# ==============================================================================
parser = argparse.ArgumentParser(description="Powermeter Abtast- & Auswerte-Simulation")
parser.add_argument("--profile", choices=["switch", "choppy", "sprint", "smooth"],
                    default=DEFAULT_PROFILE,
                    help="Tretprofil: 'switch' (dynamischer Lastsprung), 'choppy' (unrund), 'sprint' (Wiegetritt), 'smooth' (rund)")
parser.add_argument("--rpm", type=float, default=DEFAULT_RPM, help="Durchschnittliche Trittfrequenz in RPM (Standard: 80.0)")
parser.add_argument("--window", type=float, default=DEFAULT_WINDOW_S, help="Gleitendes Filter-Fenster in Sekunden (Standard: 1.0s)")
parser.add_argument("--show", action="store_true", help="Interaktives Plot-Fenster öffnen")
args = parser.parse_args()

PROFILE = args.profile
BASE_RPM = args.rpm
FILTER_WINDOW_S = args.window
FILTER_WINDOW_MS = FILTER_WINDOW_S * 1000.0
CRANK_LENGTH_M = 0.1725     # 172.5 mm

# Hardware-Timings
F_HX = 80.0                 # 80 Hz HX711 ODR
DT_HX = 1.0 / F_HX          # 12.5 ms
F_LOOP = 100.0              # 100 Hz Arduino Loop
DT_LOOP = 1.0 / F_LOOP      # 10.0 ms

# Simulationsdauer: 3.5 Sekunden (quasi-kontinuierliche Ground Truth mit 100 µs Auflösung)
SIM_TIME = 3.5
DT_SIM = 0.0001
t_cont = np.arange(0, SIM_TIME, DT_SIM)

# ==============================================================================
# Modellierung der Tret-Dynamik (Winkelgeschwindigkeit omega(t) & Kraft F(t))
# ==============================================================================
def get_dynamics(t_arr, profile):
    """
    Berechnet die winkelabhängige Dynamik:
    - theta(t): Kurbelwinkel [0, 2pi)
    - omega(t): Momentane Winkelgeschwindigkeit [rad/s]
    - F(t): Tangentialkraft am Pedal [N]
    """
    omega_base = BASE_RPM * (2.0 * np.pi / 60.0)

    if profile == "smooth":
        # Gleichmäßiger, runder Tritt
        theta = np.mod(omega_base * t_arr, 2.0 * np.pi)
        omega = np.full_like(t_arr, omega_base)

        push_mask = (theta < np.pi)
        f_push = 350.0 * (np.sin(theta[push_mask]) ** 1.6)
        up_mask = (theta >= np.pi)
        f_drag = -15.0 * np.sin(theta[up_mask] - np.pi)

        F = np.zeros_like(t_arr)
        F[push_mask] = f_push
        F[up_mask] = f_drag
        return theta, omega, F

    elif profile == "choppy":
        # Unrunder, stoßartiger Tritt ("Quadratischer Tritt" / Stampfen):
        # - Kurzer, steiler Kraftstoß nur zwischen 45° und 120° (sin^4)
        # - Schwankende Kurbelgeschwindigkeit (Kurbel beschleunigt beim Stampfen um ~25%)
        # - Totpunkte (0° und 180°) bringen praktisch 0 Drehmoment
        intra_var = 0.20
        # Phase der Beschleunigung eilt dem Kraftpeak etwas hinterher
        omega = omega_base * (1.0 + intra_var * np.sin(omega_base * t_arr - np.pi * 0.3))
        theta = np.mod(np.cumsum(omega) * DT_SIM, 2.0 * np.pi)

        push_window = (theta >= 0.15 * np.pi) & (theta <= 0.85 * np.pi)
        th_norm = (theta[push_window] - 0.15 * np.pi) / (0.70 * np.pi) * np.pi
        f_push = 420.0 * (np.sin(th_norm) ** 3.5)

        up_window = (theta >= 1.15 * np.pi) & (theta <= 1.85 * np.pi)
        th_up = (theta[up_window] - 1.15 * np.pi) / (0.70 * np.pi) * np.pi
        f_drag = -30.0 * np.sin(th_up)  # Passives Bein drückt gegen das Pedal

        F = np.zeros_like(t_arr)
        F[push_window] = f_push
        F[up_window] = f_drag
        return theta, omega, F

    elif profile == "sprint":
        # Harter Wiegetritt (Standing Sprint):
        # - Hohe Kraftpeaks (650 N)
        # - Starke Kurbelbeschleunigung (30% Drehzahlschwankung über die Umdrehung)
        intra_var = 0.30
        omega = omega_base * (1.0 + intra_var * np.sin(omega_base * t_arr - np.pi * 0.25))
        theta = np.mod(np.cumsum(omega) * DT_SIM, 2.0 * np.pi)

        push_mask = (theta < np.pi)
        f_push = 650.0 * (np.sin(theta[push_mask]) ** 2.2)
        up_mask = (theta >= np.pi)
        f_drag = -25.0 * np.sin(theta[up_mask] - np.pi)

        F = np.zeros_like(t_arr)
        F[push_mask] = f_push
        F[up_mask] = f_drag
        return theta, omega, F

    elif profile == "switch":
        # Dynamischer "Switch":
        # t < 1.4s: Gemütliches, relativ gleichmäßiges Treten (Sitzen, ~160W, 230 N Peak)
        # 1.4s <= t <= 1.7s: Lastsprung / Übergang
        # t > 1.7s: Unrunder, kraftvoller Antritt im Wiegetritt (550+ W, 680 N Peak, stark ungleichmäßig!)
        t_switch = 1.5
        sigmoid = 1.0 / (1.0 + np.exp(-15.0 * (t_arr - t_switch)))

        # Kurbelbeschleunigung nimmt nach dem Switch stark zu
        intra_var = 0.05 * (1.0 - sigmoid) + 0.28 * sigmoid
        omega = omega_base * (1.0 + intra_var * np.sin(omega_base * t_arr - np.pi * 0.3))
        theta = np.mod(np.cumsum(omega) * DT_SIM, 2.0 * np.pi)

        # Kraft vor und nach dem Switch
        # Phase 1: Modarat, rund
        f_peak_1 = 230.0
        # Phase 2: Extrem steil und unrund
        f_peak_2 = 680.0

        F = np.zeros_like(t_arr)
        for i, (th, sig) in enumerate(zip(theta, sigmoid)):
            if th < np.pi:
                # Vor Switch: weicher Exponent 1.5, nach Switch steiler Exponent 3.2
                p_exp = 1.5 * (1.0 - sig) + 3.2 * sig
                peak = f_peak_1 * (1.0 - sig) + f_peak_2 * sig
                F[i] = peak * (np.sin(th) ** p_exp)
            else:
                f_drag = -12.0 * (1.0 - sig) + -28.0 * sig
                F[i] = f_drag * np.sin(th - np.pi)

        return theta, omega, F

# Ground Truth berechnen
theta_true, omega_true, F_true = get_dynamics(t_cont, PROFILE)
Torque_true = F_true * CRANK_LENGTH_M
P_true = Torque_true * omega_true

# ==============================================================================
# Simulation der HX711-Messungen (@ 80 Hz)
# ==============================================================================
HX_PHASE = 0.0042  # 4.2 ms Phasenverschiebung gegenüber Loop
t_hx_samples = np.arange(HX_PHASE, SIM_TIME, DT_HX)
F_hx_samples = np.interp(t_hx_samples, t_cont, F_true)

# ==============================================================================
# Simulation der 100 Hz Arduino-Loop & beider Auswertemethoden
# ==============================================================================
t_loop = np.arange(0, SIM_TIME, DT_LOOP)
N_loop = len(t_loop)

# Omega an den 10ms Loop-Zeitpunkten (aus IMU abgelesen)
omega_loop = np.interp(t_loop, t_cont, omega_true)

# --- Ansatz 1: 100 Hz Polling (Zero-Order Hold / Stufen) ---
F_app1 = np.zeros(N_loop)
P_app1 = np.zeros(N_loop)
curr_sample_idx = 0
current_f_hold = 0.0

for n, t_now in enumerate(t_loop):
    while curr_sample_idx < len(t_hx_samples) and t_hx_samples[curr_sample_idx] <= t_now:
        current_f_hold = F_hx_samples[curr_sample_idx]
        curr_sample_idx += 1

    F_app1[n] = current_f_hold
    torque_step = current_f_hold * CRANK_LENGTH_M
    P_app1[n] = torque_step * omega_loop[n]

# --- Ansatz 2: Interrupt-basiert (Intervall-Mittelwert-Interpolation) ---
F_app2 = np.zeros(N_loop)
P_app2 = np.zeros(N_loop)

for n, t_now in enumerate(t_loop):
    t_start = max(0.0, t_now - DT_LOOP)
    t_end = t_now

    if len(t_hx_samples) < 2:
        f_mean = 0.0
    else:
        # Rekonstruktion über die gemessenen Zeitstempel t_k
        f_start = np.interp(t_start, t_hx_samples, F_hx_samples)
        f_end = np.interp(t_end, t_hx_samples, F_hx_samples)
        # Exakter Mittelwert der linearen Steigung im 10ms-Intervall [t_now - 10ms, t_now]
        f_mean = 0.5 * (f_start + f_end)

    F_app2[n] = f_mean
    torque_step = f_mean * CRANK_LENGTH_M
    P_app2[n] = torque_step * omega_loop[n]

# ==============================================================================
# Gleitender Mittelwert (Powermeter BLE-Filter)
# ==============================================================================
WINDOW_SIZE = max(1, int(round(FILTER_WINDOW_S / DT_LOOP)))

def causal_moving_average(data, window):
    window = max(1, int(round(window)))
    c = np.cumsum(data, dtype=float)
    res = np.empty_like(data, dtype=float)
    ramp_len = min(window, len(data))
    res[:ramp_len] = c[:ramp_len] / np.arange(1, ramp_len + 1)
    if len(data) > window:
        res[window:] = (c[window:] - c[:-window]) / window
    return res

P_app1_filtered = causal_moving_average(P_app1, WINDOW_SIZE)
P_app2_filtered = causal_moving_average(P_app2, WINDOW_SIZE)

window_sim = max(1, int(round(FILTER_WINDOW_S / DT_SIM)))
P_true_filtered = causal_moving_average(P_true, window_sim)

# ==============================================================================
# Fehleranalyse & Kennzahlen
# ==============================================================================
eval_mask_loop = (t_loop >= FILTER_WINDOW_S) & (t_loop <= SIM_TIME - 0.1)
P_true_at_loop = np.interp(t_loop, t_cont, P_true)

err_inst_1 = P_app1[eval_mask_loop] - P_true_at_loop[eval_mask_loop]
err_inst_2 = P_app2[eval_mask_loop] - P_true_at_loop[eval_mask_loop]

rmse_inst_1 = np.sqrt(np.mean(err_inst_1**2))
rmse_inst_2 = np.sqrt(np.mean(err_inst_2**2))
max_err_inst_1 = np.max(np.abs(err_inst_1))
max_err_inst_2 = np.max(np.abs(err_inst_2))

mean_p_true = np.mean(P_true_at_loop[eval_mask_loop])
mean_p_1 = np.mean(P_app1[eval_mask_loop])
mean_p_2 = np.mean(P_app2[eval_mask_loop])

pct_err_1 = ((mean_p_1 - mean_p_true) / mean_p_true) * 100.0
pct_err_2 = ((mean_p_2 - mean_p_true) / mean_p_true) * 100.0

profile_titles = {
    "switch": "Dynamischer Lastsprung / Antritt (Switch bei t = 1.5s)",
    "choppy": "Ungleichmäßiger, stoßartiger Tritt ('Stampfen' / Pounding)",
    "sprint": "Harter Wiegetritt (Standing Sprint)",
    "smooth": "Gleichmäßiges, rundes Grundlagentraining"
}

summary = f"""======================================================================
POWERMETER-SIMULATION: PROFIL '{PROFILE.upper()}'
{profile_titles[PROFILE]}
Mittlere Trittfrequenz: {BASE_RPM:.0f} RPM | Loop: 100 Hz | HX711: 80 Hz
======================================================================
Echte mittlere Leistung (Ground Truth):  {mean_p_true:.2f} W
----------------------------------------------------------------------
1. ANSATZ 1 (100Hz Polling / Zero-Order-Hold Treppe):
   - Mittlere Leistung:            {mean_p_1:.2f} W (Abweichung: {pct_err_1:+.2f} %)
   - RMSE Momentanleistung (10ms): {rmse_inst_1:.2f} W
   - Max. Fehler Momentanleistung: {max_err_inst_1:.2f} W
----------------------------------------------------------------------
2. ANSATZ 2 (Interrupt-Zeitstempel + 10ms Intervall-Mittelwert):
   - Mittlere Leistung:            {mean_p_2:.2f} W (Abweichung: {pct_err_2:+.2f} %)
   - RMSE Momentanleistung (10ms): {rmse_inst_2:.2f} W  (Reduktion: -{(1 - rmse_inst_2/rmse_inst_1)*100:.1f} %)
   - Max. Fehler Momentanleistung: {max_err_inst_2:.2f} W  (Reduktion: -{(1 - max_err_inst_2/max_err_inst_1)*100:.1f} %)
======================================================================"""

print(summary, flush=True)

# ==============================================================================
# Visualisierung
# ==============================================================================
plt.style.use('seaborn-v0_8-darkgrid' if 'seaborn-v0_8-darkgrid' in plt.style.available else 'default')
fig, axs = plt.subplots(3, 1, figsize=(14, 11), sharex=False)
fig.suptitle(f"Powermeter-Simulation: {profile_titles[PROFILE]}\n"
             f"Vergleich: 100Hz Polling vs. Interrupt-Interpolation (10ms Schritte)",
             fontsize=14, fontweight='bold')

# Plot-Fenster
t_plot_min = 0.5
t_plot_max = 3.2
mask_sim = (t_cont >= t_plot_min) & (t_cont <= t_plot_max)
mask_loop = (t_loop >= t_plot_min) & (t_loop <= t_plot_max)
mask_hx = (t_hx_samples >= t_plot_min) & (t_hx_samples <= t_plot_max)

# ------------------------------------------------------------------------------
# Subplot 1: Kraftverlauf
# ------------------------------------------------------------------------------
ax1 = axs[0]
ax1.plot(t_cont[mask_sim], F_true[mask_sim], 'k-', lw=2.2, label='Echte Kraft F(t) [Ground Truth]')
ax1.plot(t_hx_samples[mask_hx], F_hx_samples[mask_hx], 'ro', markersize=5, alpha=0.85,
         label='HX711 80Hz Samples (alle 12.5 ms)')
ax1.step(t_loop[mask_loop], F_app1[mask_loop], where='post', color='tab:orange', lw=2.0,
         linestyle='--', label='Ansatz 1: 100Hz Polling (Zero-Order-Hold Treppe)')
ax1.plot(t_loop[mask_loop], F_app2[mask_loop], 'tab:green', lw=2.0, marker='.', markersize=4,
         label='Ansatz 2: Interrupt + 10ms Intervall-Mittelwert')

if PROFILE == "switch":
    ax1.axvline(1.5, color='crimson', linestyle=':', lw=2.0, alpha=0.8, label="Switch: Lastwechsel / Antritt")

ax1.set_ylabel('Tangentialkraft F [N]', fontsize=11, fontweight='semibold')
ax1.set_title('1. Tangentialkraft am Pedal & Abtastung', fontsize=12, fontweight='bold')
ax1.legend(loc='upper left', frameon=True, fontsize=9.5)
ax1.grid(True, alpha=0.3)

# ------------------------------------------------------------------------------
# Subplot 2: Momentanleistung (10ms Zeittakt)
# ------------------------------------------------------------------------------
ax2 = axs[1]
ax2.plot(t_cont[mask_sim], P_true[mask_sim], 'k-', lw=1.8, label='Echte Momentanleistung P(t) [P = F * L * omega]')
ax2.step(t_loop[mask_loop], P_app1[mask_loop], where='post', color='tab:orange', lw=1.8,
         label=f'Ansatz 1: Polling (RMSE = {rmse_inst_1:.1f} W, Max-Fehler = {max_err_inst_1:.1f} W)')
ax2.plot(t_loop[mask_loop], P_app2[mask_loop], color='tab:green', lw=1.8,
         label=f'Ansatz 2: Interrupt-Interpolation (RMSE = {rmse_inst_2:.1f} W, Max-Fehler = {max_err_inst_2:.1f} W)')

if PROFILE == "switch":
    ax2.axvline(1.5, color='crimson', linestyle=':', lw=2.0, alpha=0.8)

ax2.set_ylabel('Momentanleistung [W]', fontsize=11, fontweight='semibold')
ax2.set_title('2. Momentanleistung in der 100Hz-Loop (10 ms Zeittakt)', fontsize=12, fontweight='bold')
ax2.legend(loc='upper left', frameon=True, fontsize=9.5)
ax2.grid(True, alpha=0.3)

# ------------------------------------------------------------------------------
# Subplot 3: Gefilterte Leistung (BLE-Broadcast)
# ------------------------------------------------------------------------------
ax3 = axs[2]
ax3.plot(t_cont[mask_sim], P_true_filtered[mask_sim], 'k-', lw=2.2,
         label=f'Ground Truth Filter ({FILTER_WINDOW_MS:.0f}ms Ø: {mean_p_true:.1f} W)')
ax3.plot(t_loop[mask_loop], P_app1_filtered[mask_loop], color='tab:orange', lw=2.0, linestyle='--',
         label=f'Ansatz 1 ({FILTER_WINDOW_MS:.0f}ms Ø: {mean_p_1:.1f} W, Δ = {pct_err_1:+.2f} %)')
ax3.plot(t_loop[mask_loop], P_app2_filtered[mask_loop], color='tab:green', lw=2.0,
         label=f'Ansatz 2 ({FILTER_WINDOW_MS:.0f}ms Ø: {mean_p_2:.1f} W, Δ = {pct_err_2:+.2f} %)')

if PROFILE == "switch":
    ax3.axvline(1.5, color='crimson', linestyle=':', lw=2.0, alpha=0.8)

ax3.set_xlabel('Zeit [Sekunden]', fontsize=11, fontweight='semibold')
ax3.set_ylabel('Gefilterte Leistung [W]', fontsize=11, fontweight='semibold')
ax3.set_title(f'3. Gefilterte Leistung ({FILTER_WINDOW_MS:.0f} ms Moving Average wie im Powermeter)', fontsize=12, fontweight='bold')
ax3.legend(loc='upper left', frameon=True, fontsize=9.5)
ax3.grid(True, alpha=0.3)

plt.tight_layout()

# Grafik speichern
output_path = "tools/simulation_comparison.png"
plt.savefig(output_path, dpi=180)
print(f"[OK] Plot erfolgreich gespeichert unter: {output_path}", flush=True)

# Auch ins Artifact-Verzeichnis kopieren
artifact_dir = r"C:\Users\maxen\.gemini\antigravity-ide\brain\6c6cd9c9-c1eb-4506-b91e-48f8f071d934"
if os.path.isdir(artifact_dir):
    try:
        shutil.copy2(output_path, os.path.join(artifact_dir, "simulation_comparison.png"))
        print(f"[OK] Plot ins Artifact-Verzeichnis kopiert: {artifact_dir}", flush=True)
    except Exception as e:
        print(f"[WARN] Kopieren ins Artifact-Verzeichnis fehlgeschlagen: {e}", flush=True)

if args.show:
    plt.show()
