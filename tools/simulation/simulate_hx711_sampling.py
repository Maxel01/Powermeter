#!/usr/bin/env python3
"""
Simulation and comparison of two sampling & evaluation approaches for a bike powermeter:
1. Approach 1: 100 Hz polling (zero-order hold / staircase on 80 Hz HX711 samples)
2. Approach 2: Interrupt-driven (falling edge on DOUT with timestamp t_k,
               linear reconstruction & interval mean over the 10 ms loop step)

Profiles & switch:
- 'switch' (default): Dynamic load & pedaling style transition (hard sprint starting at t = 1.5s)
- 'choppy': Uneven, spiky pedaling ("stamping" / pounding pedaling, steep impulses)
- 'sprint': Out-of-the-saddle sprint with high forces (>650 N) and crank acceleration
- 'smooth': Smooth, steady endurance pedaling
"""

import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

# Default parameters (can be changed here or via CLI)
DEFAULT_PROFILE = "switch"
DEFAULT_RPM = 80.0
DEFAULT_WINDOW_S = 0.5      # Averaging window in seconds (e.g. 0.5s or 1.0s)

# ==============================================================================
# CLI Arguments & Profile Selection ("Switch")
# ==============================================================================
parser = argparse.ArgumentParser(description="HX711 80 Hz vs. 100 Hz polling sampling simulation")
parser.add_argument(
    "--profile",
    choices=["switch", "choppy", "sprint", "smooth"],
    default=DEFAULT_PROFILE,
    help="Pedaling profile: 'switch' (load step), 'choppy' (pounding), 'sprint' (out-of-the-saddle), 'smooth' (steady)",
)
parser.add_argument(
    "--rpm",
    type=float,
    default=DEFAULT_RPM,
    help="Average cadence in RPM (default: 80.0)",
)
parser.add_argument(
    "--window",
    type=float,
    default=DEFAULT_WINDOW_S,
    help="Moving-average filter window in seconds (default: 0.5s)",
)
parser.add_argument(
    "--show",
    action="store_true",
    help="Open interactive plot window",
)
args = parser.parse_args()

PROFILE = args.profile
BASE_RPM = args.rpm
FILTER_WINDOW_S = args.window
FILTER_WINDOW_MS = FILTER_WINDOW_S * 1000.0
CRANK_LENGTH_M = 0.1725     # 172.5 mm

# Hardware timings
F_HX = 80.0                 # 80 Hz HX711 ODR
DT_HX = 1.0 / F_HX          # 12.5 ms
F_LOOP = 100.0              # 100 Hz Arduino Loop
DT_LOOP = 1.0 / F_LOOP      # 10.0 ms

# Simulation duration: 3.5 s (quasi-continuous ground truth at 100 us resolution)
SIM_TIME = 3.5
DT_SIM = 0.0001
t_cont = np.arange(0, SIM_TIME, DT_SIM)


# ==============================================================================
# Pedaling Dynamics Model (Angular Velocity omega(t) & Force F(t))
# ==============================================================================
def get_dynamics(t_arr, profile):
    """
    Computes angle-dependent pedaling dynamics:
    - theta(t): Crank angle [0, 2pi)
    - omega(t): Instantaneous angular velocity [rad/s]
    - F(t): Tangential force at the pedal [N]
    """
    omega_base = BASE_RPM * (2.0 * np.pi / 60.0)

    if profile == "smooth":
        # Smooth, steady pedal stroke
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
        # Uneven, spiky pedal stroke ("square" / pounding):
        # - Short, steep force pulse only between 45° and 120° (sin^4)
        # - Fluctuating crank speed (crank accelerates by ~25% during push)
        # - Dead spots (0° and 180°) deliver practically zero torque
        intra_var = 0.20
        # Acceleration phase lags slightly behind the force peak
        omega = omega_base * (1.0 + intra_var * np.sin(omega_base * t_arr - np.pi * 0.3))
        theta = np.mod(np.cumsum(omega) * DT_SIM, 2.0 * np.pi)

        push_window = (theta >= 0.15 * np.pi) & (theta <= 0.85 * np.pi)
        th_norm = (theta[push_window] - 0.15 * np.pi) / (0.70 * np.pi) * np.pi
        f_push = 420.0 * (np.sin(th_norm) ** 3.5)

        up_window = (theta >= 1.15 * np.pi) & (theta <= 1.85 * np.pi)
        th_up = (theta[up_window] - 1.15 * np.pi) / (0.70 * np.pi) * np.pi
        f_drag = -30.0 * np.sin(th_up)  # Passive leg weight pressing on pedal

        F = np.zeros_like(t_arr)
        F[push_window] = f_push
        F[up_window] = f_drag
        return theta, omega, F

    elif profile == "sprint":
        # Hard out-of-the-saddle sprint:
        # - High force peaks (650 N)
        # - Strong crank acceleration (30% speed variation over the revolution)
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
        # Dynamic "switch":
        # t < 1.4s: Easy, relatively smooth seated pedaling (~160W, 230 N peak)
        # 1.4s <= t <= 1.7s: Load step / transition
        # t > 1.7s: Uneven, forceful out-of-the-saddle sprint (550+ W, 680 N peak)
        t_switch = 1.5
        sigmoid = 1.0 / (1.0 + np.exp(-15.0 * (t_arr - t_switch)))

        # Crank acceleration increases strongly after the switch
        intra_var = 0.05 * (1.0 - sigmoid) + 0.28 * sigmoid
        omega = omega_base * (1.0 + intra_var * np.sin(omega_base * t_arr - np.pi * 0.3))
        theta = np.mod(np.cumsum(omega) * DT_SIM, 2.0 * np.pi)

        # Force before and after the switch
        # Phase 1: Moderate, smooth
        f_peak_1 = 230.0
        # Phase 2: Very steep and uneven
        f_peak_2 = 680.0

        F = np.zeros_like(t_arr)
        for i, (th, sig) in enumerate(zip(theta, sigmoid)):
            if th < np.pi:
                # Before switch: smooth exponent 1.5, after switch: steep exponent 3.2
                p_exp = 1.5 * (1.0 - sig) + 3.2 * sig
                peak = f_peak_1 * (1.0 - sig) + f_peak_2 * sig
                F[i] = peak * (np.sin(th) ** p_exp)
            else:
                f_drag = -12.0 * (1.0 - sig) + -28.0 * sig
                F[i] = f_drag * np.sin(th - np.pi)

        return theta, omega, F


# Compute ground truth
theta_true, omega_true, F_true = get_dynamics(t_cont, PROFILE)
Torque_true = F_true * CRANK_LENGTH_M
P_true = Torque_true * omega_true

# ==============================================================================
# HX711 Measurement Simulation (@ 80 Hz)
# ==============================================================================
HX_PHASE = 0.0042  # 4.2 ms phase offset relative to loop
t_hx_samples = np.arange(HX_PHASE, SIM_TIME, DT_HX)
F_hx_samples = np.interp(t_hx_samples, t_cont, F_true)

# ==============================================================================
# 100 Hz Arduino Loop & Both Evaluation Methods
# ==============================================================================
t_loop = np.arange(0, SIM_TIME, DT_LOOP)
N_loop = len(t_loop)

# Omega at the 10 ms loop timestamps (read from IMU)
omega_loop = np.interp(t_loop, t_cont, omega_true)

# --- Approach 1: 100 Hz Polling (Zero-Order Hold / Staircase) ---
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

# --- Approach 2: Interrupt-Driven (Interval Mean Interpolation) ---
F_app2 = np.zeros(N_loop)
P_app2 = np.zeros(N_loop)

for n, t_now in enumerate(t_loop):
    t_start = max(0.0, t_now - DT_LOOP)
    t_end = t_now

    if len(t_hx_samples) < 2:
        f_mean = 0.0
    else:
        # Reconstruction using measured sample timestamps t_k
        f_start = np.interp(t_start, t_hx_samples, F_hx_samples)
        f_end = np.interp(t_end, t_hx_samples, F_hx_samples)
        # Exact mean of linear slope over the 10 ms interval [t_now - 10ms, t_now]
        f_mean = 0.5 * (f_start + f_end)

    F_app2[n] = f_mean
    torque_step = f_mean * CRANK_LENGTH_M
    P_app2[n] = torque_step * omega_loop[n]

# ==============================================================================
# Moving Average (Powermeter BLE Filter)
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
# Error Analysis & Metrics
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
    "switch": "Dynamic Load Step / Sprint (Switch at t = 1.5s)",
    "choppy": "Uneven, Spiky Pedaling (Pounding)",
    "sprint": "Hard Out-of-the-Saddle Sprint",
    "smooth": "Smooth, Steady Endurance Pedaling",
}

summary = f"""======================================================================
POWERMETER SIMULATION: PROFILE '{PROFILE.upper()}'
{profile_titles[PROFILE]}
Mean cadence: {BASE_RPM:.0f} RPM | Loop: 100 Hz | HX711: 80 Hz
======================================================================
True mean power (Ground Truth):  {mean_p_true:.2f} W
----------------------------------------------------------------------
1. APPROACH 1 (100 Hz Polling / Zero-Order-Hold Staircase):
   - Mean power:                   {mean_p_1:.2f} W (Deviation: {pct_err_1:+.2f} %)
   - Instantaneous power RMSE (10 ms): {rmse_inst_1:.2f} W
   - Max instantaneous power error:    {max_err_inst_1:.2f} W
----------------------------------------------------------------------
2. APPROACH 2 (Interrupt Timestamps + 10 ms Interval Mean):
   - Mean power:                   {mean_p_2:.2f} W (Deviation: {pct_err_2:+.2f} %)
   - Instantaneous power RMSE (10 ms): {rmse_inst_2:.2f} W  (Reduction: -{(1 - rmse_inst_2/rmse_inst_1)*100:.1f} %)
   - Max instantaneous power error:    {max_err_inst_2:.2f} W  (Reduction: -{(1 - max_err_inst_2/max_err_inst_1)*100:.1f} %)
======================================================================"""

print(summary, flush=True)

# ==============================================================================
# Visualization
# ==============================================================================
plt.style.use("seaborn-v0_8-darkgrid" if "seaborn-v0_8-darkgrid" in plt.style.available else "default")
fig, axs = plt.subplots(3, 1, figsize=(14, 11), sharex=False)
fig.suptitle(
    f"HX711 Sampling Simulation: {profile_titles[PROFILE]}\n"
    f"Comparison: 100 Hz Polling vs. Interrupt Interpolation (10 ms steps)",
    fontsize=14,
    fontweight="bold",
)

# Plot window
t_plot_min = 0.5
t_plot_max = 3.2
mask_sim = (t_cont >= t_plot_min) & (t_cont <= t_plot_max)
mask_loop = (t_loop >= t_plot_min) & (t_loop <= t_plot_max)
mask_hx = (t_hx_samples >= t_plot_min) & (t_hx_samples <= t_plot_max)

# ------------------------------------------------------------------------------
# Subplot 1: Force profile
# ------------------------------------------------------------------------------
ax1 = axs[0]
ax1.plot(t_cont[mask_sim], F_true[mask_sim], "k-", lw=2.2, label="True force F(t) [Ground Truth]")
ax1.plot(
    t_hx_samples[mask_hx],
    F_hx_samples[mask_hx],
    "ro",
    markersize=5,
    alpha=0.85,
    label="HX711 80 Hz samples (every 12.5 ms)",
)
ax1.step(
    t_loop[mask_loop],
    F_app1[mask_loop],
    where="post",
    color="tab:orange",
    lw=2.0,
    linestyle="--",
    label="Approach 1: 100 Hz polling (zero-order hold)",
)
ax1.plot(
    t_loop[mask_loop],
    F_app2[mask_loop],
    "tab:green",
    lw=2.0,
    marker=".",
    markersize=4,
    label="Approach 2: Interrupt + 10 ms interval mean",
)

if PROFILE == "switch":
    ax1.axvline(1.5, color="crimson", linestyle=":", lw=2.0, alpha=0.8, label="Switch: load step / sprint")

ax1.set_ylabel("Tangential Force F [N]", fontsize=11, fontweight="semibold")
ax1.set_title("1. Pedal Tangential Force & Sampling", fontsize=12, fontweight="bold")
ax1.legend(loc="upper left", frameon=True, fontsize=9.5)
ax1.grid(True, alpha=0.3)

# ------------------------------------------------------------------------------
# Subplot 2: Instantaneous power (10 ms step)
# ------------------------------------------------------------------------------
ax2 = axs[1]
ax2.plot(t_cont[mask_sim], P_true[mask_sim], "k-", lw=1.8, label="True instantaneous power P(t) [P = F * L * omega]")
ax2.step(
    t_loop[mask_loop],
    P_app1[mask_loop],
    where="post",
    color="tab:orange",
    lw=1.8,
    label=f"Approach 1: Polling (RMSE = {rmse_inst_1:.1f} W, max error = {max_err_inst_1:.1f} W)",
)
ax2.plot(
    t_loop[mask_loop],
    P_app2[mask_loop],
    color="tab:green",
    lw=1.8,
    label=f"Approach 2: Interrupt interpolation (RMSE = {rmse_inst_2:.1f} W, max error = {max_err_inst_2:.1f} W)",
)

if PROFILE == "switch":
    ax2.axvline(1.5, color="crimson", linestyle=":", lw=2.0, alpha=0.8)

ax2.set_ylabel("Instantaneous Power [W]", fontsize=11, fontweight="semibold")
ax2.set_title("2. Instantaneous Power in 100 Hz Loop (10 ms step)", fontsize=12, fontweight="bold")
ax2.legend(loc="upper left", frameon=True, fontsize=9.5)
ax2.grid(True, alpha=0.3)

# ------------------------------------------------------------------------------
# Subplot 3: Filtered power (BLE broadcast)
# ------------------------------------------------------------------------------
ax3 = axs[2]
ax3.plot(
    t_cont[mask_sim],
    P_true_filtered[mask_sim],
    "k-",
    lw=2.2,
    label=f"Ground Truth filter ({FILTER_WINDOW_MS:.0f} ms avg: {mean_p_true:.1f} W)",
)
ax3.plot(
    t_loop[mask_loop],
    P_app1_filtered[mask_loop],
    color="tab:orange",
    lw=2.0,
    linestyle="--",
    label=f"Approach 1 ({FILTER_WINDOW_MS:.0f} ms avg: {mean_p_1:.1f} W, Δ = {pct_err_1:+.2f} %)",
)
ax3.plot(
    t_loop[mask_loop],
    P_app2_filtered[mask_loop],
    color="tab:green",
    lw=2.0,
    label=f"Approach 2 ({FILTER_WINDOW_MS:.0f} ms avg: {mean_p_2:.1f} W, Δ = {pct_err_2:+.2f} %)",
)

if PROFILE == "switch":
    ax3.axvline(1.5, color="crimson", linestyle=":", lw=2.0, alpha=0.8)

ax3.set_xlabel("Time [s]", fontsize=11, fontweight="semibold")
ax3.set_ylabel("Filtered Power [W]", fontsize=11, fontweight="semibold")
ax3.set_title(f"3. Filtered Power ({FILTER_WINDOW_MS:.0f} ms moving average)", fontsize=12, fontweight="bold")
ax3.legend(loc="upper left", frameon=True, fontsize=9.5)
ax3.grid(True, alpha=0.3)

plt.tight_layout()

# Save figure next to script regardless of CWD
output_path = Path(__file__).resolve().parent / "hx711_sampling_comparison.png"
plt.savefig(output_path, dpi=180)
print(f"[OK] Plot saved to: {output_path}", flush=True)

if args.show:
    plt.show()
