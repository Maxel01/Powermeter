"""Metrics, setup validation checks, physics model, and English report formatters."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

GRAVITY_MS2 = 9.80665
AIR_DENSITY_KG_M3 = 1.225

BIKE_PRESETS: dict[str, dict[str, float]] = {
    "mtb": {"crr": 0.009, "cda": 0.50, "eta": 0.95},
    "road": {"crr": 0.005, "cda": 0.36, "eta": 0.96},
}

POWER_ZONES = [
    ("Z1 Active Recovery", 0.00, 0.55, "#94a3b8"),
    ("Z2 Endurance", 0.55, 0.75, "#22c55e"),
    ("Z3 Tempo", 0.75, 0.90, "#eab308"),
    ("Z4 Threshold", 0.90, 1.05, "#f97316"),
    ("Z5 VO2max", 1.05, 1.20, "#ef4444"),
    ("Z6 Anaerobic", 1.20, 1.50, "#a855f7"),
    ("Z7 Neuromuscular", 1.50, 99.0, "#64748b"),
]


def _wrap_angle_diff_deg(a_rad: np.ndarray, b_rad: np.ndarray) -> np.ndarray:
    diff = np.arctan2(np.sin(a_rad - b_rad), np.cos(a_rad - b_rad))
    return np.degrees(diff)


def compute_ble_cadence(df: pd.DataFrame, timeout_s: float = 3.0) -> dict:
    """Compute BLE Crank Revolution cadence, wrap diagnostics, and sample-aligned RPM."""
    if not {"crankRevolutions", "lastCrankTimestamp"}.issubset(df.columns):
        return {
            "available": False,
            "total_revs": 0,
            "events": 0,
            "ts_min": 0,
            "ts_max": 0,
            "ts_wraps": 0,
            "ble_rpm_median": 0.0,
            "ble_rpm_max": 0.0,
            "ble_vs_gyro_bias_rpm": None,
            "ble_vs_gyro_median_rpm": None,
            "ble_vs_gyro_p95_rpm": None,
            "ble_drops_while_pedaling": 0,
            "overflow_bug_suspected": False,
            "ble_rpm_series": np.zeros(len(df), dtype=np.float64),
            "events_df": pd.DataFrame(),
            "drop_events_df": pd.DataFrame(),
        }

    revs_arr = pd.to_numeric(df["crankRevolutions"], errors="coerce").to_numpy()
    ts_arr = pd.to_numeric(df["lastCrankTimestamp"], errors="coerce").to_numpy()
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    has_omega = "omega" in df.columns
    omega_arr = df["omega"].to_numpy(dtype=np.float64) if has_omega else None

    ble_rpm_series = np.zeros(len(df), dtype=np.float64)
    event_rows: list[dict] = []

    prev_r: int | None = None
    prev_ts: int | None = None
    prev_idx: int | None = None
    last_ev_t: float | None = None
    cur_rpm = 0.0
    ts_wraps = 0

    for i in range(len(df)):
        if np.isnan(revs_arr[i]) or np.isnan(ts_arr[i]):
            ble_rpm_series[i] = cur_rpm
            continue
        r = int(revs_arr[i])
        ts = int(ts_arr[i])
        wt = t_arr[i]

        if prev_r is None or prev_ts is None:
            prev_r = r
            prev_ts = ts
            prev_idx = i
            last_ev_t = wt
            ble_rpm_series[i] = cur_rpm
            continue

        d_r = (r - prev_r) & 0xFFFF
        d_ticks = (ts - prev_ts) & 0xFFFF
        if d_r > 0 and d_ticks > 0:
            if ts < prev_ts:
                ts_wraps += 1
            cur_rpm = (d_r / (d_ticks / 1024.0)) * 60.0
            gyro_seg_rpm = (
                float(np.mean(omega_arr[prev_idx : i + 1]) * 60.0 / (2.0 * np.pi))
                if omega_arr is not None and prev_idx is not None
                else np.nan
            )
            event_rows.append(
                {
                    "idx": i,
                    "rev": r,
                    "t_s": wt,
                    "d_revs": d_r,
                    "d_ticks": d_ticks,
                    "ble_rpm": cur_rpm,
                    "gyro_rpm": gyro_seg_rpm,
                }
            )
            prev_r = r
            prev_ts = ts
            prev_idx = i
            last_ev_t = wt
        elif last_ev_t is not None and (wt - last_ev_t) > timeout_s:
            cur_rpm = 0.0

        ble_rpm_series[i] = cur_rpm

    valid_ts = ts_arr[~np.isnan(ts_arr)]
    ts_min = int(np.min(valid_ts)) if len(valid_ts) else 0
    ts_max = int(np.max(valid_ts)) if len(valid_ts) else 0
    valid_revs = revs_arr[~np.isnan(revs_arr)]
    total_revs = int((int(valid_revs[-1]) - int(valid_revs[0])) & 0xFFFF) if len(valid_revs) >= 2 else 0

    events_df = pd.DataFrame(event_rows)
    ble_vs_gyro_bias = None
    ble_vs_gyro_med = None
    ble_vs_gyro_p95 = None
    drops = 0
    drop_events_df = pd.DataFrame()
    if not events_df.empty:
        ble_rpm_median = float(events_df["ble_rpm"].median())
        ble_rpm_max = float(events_df["ble_rpm"].max())
        if has_omega:
            active_ev = events_df[events_df["gyro_rpm"] > 10.0]
            ref_ev = active_ev if not active_ev.empty else events_df
            signed_diffs = ref_ev["ble_rpm"] - ref_ev["gyro_rpm"]
            abs_diffs = np.abs(signed_diffs)
            ble_vs_gyro_bias = float(signed_diffs.median())
            ble_vs_gyro_med = float(abs_diffs.median())
            ble_vs_gyro_p95 = float(np.percentile(abs_diffs, 95))
            drop_mask = (events_df["ble_rpm"] < 5.0) & (events_df["gyro_rpm"] > 20.0)
            drop_events_df = events_df[drop_mask].copy()
            drops = int(len(drop_events_df))
    else:
        ble_rpm_median = 0.0
        ble_rpm_max = 0.0

    # Old 32-bit micros() * 1024 overflow wrapped at ~4294 ticks (4.194 s)
    overflow_bug = bool(total_revs >= 10 and (t_arr[-1] - t_arr[0]) > 15.0 and ts_max <= 4350)

    return {
        "available": True,
        "total_revs": total_revs,
        "events": len(events_df),
        "ts_min": ts_min,
        "ts_max": ts_max,
        "ts_wraps": ts_wraps,
        "ble_rpm_median": ble_rpm_median,
        "ble_rpm_max": ble_rpm_max,
        "ble_vs_gyro_bias_rpm": ble_vs_gyro_bias,
        "ble_vs_gyro_median_rpm": ble_vs_gyro_med,
        "ble_vs_gyro_p95_rpm": ble_vs_gyro_p95,
        "ble_drops_while_pedaling": drops,
        "overflow_bug_suspected": overflow_bug,
        "ble_rpm_series": ble_rpm_series,
        "events_df": events_df,
        "drop_events_df": drop_events_df,
    }


def compute_best_efforts(
    power_series: pd.Series,
    nominal_hz: float,
    windows: tuple[int, ...] = (5, 10, 30, 60),
) -> dict[int, float]:
    """Compute peak rolling mean power [W] over the requested window durations [s]."""
    efforts: dict[int, float] = {}
    if nominal_hz <= 0 or power_series.empty:
        return efforts
    for w_s in windows:
        w_n = max(1, int(round(w_s * nominal_hz)))
        if len(power_series) >= w_n:
            val = power_series.rolling(w_n).mean().max()
            if np.isfinite(val):
                efforts[w_s] = float(val)
    return efforts


def compute_gpx_physics(
    df: pd.DataFrame,
    gpx_df: pd.DataFrame,
    mass_kg: float,
    crr: float,
    cda: float,
    eta: float,
    power_col: str,
) -> dict | None:
    """Compare measured power against a longitudinal cycling physics model over GPX overlap."""
    ts_clean = df["timestamp_clean"].to_numpy(dtype=np.float64)
    g_ts = gpx_df["ts"].to_numpy(dtype=np.float64)

    t_start = max(float(ts_clean[0]), float(g_ts[0]))
    t_end = min(float(ts_clean[-1]), float(g_ts[-1]))
    overlap_s = t_end - t_start
    if overlap_s < 10.0:
        return None

    grid = np.arange(np.ceil(t_start), np.floor(t_end), 1.0)
    if len(grid) < 10:
        return None

    p_raw = df[power_col].to_numpy(dtype=np.float64)
    p_meas_1s = np.array(
        [
            float(np.nanmean(p_raw[(ts_clean >= tg - 0.5) & (ts_clean < tg + 0.5)]))
            if np.any((ts_clean >= tg - 0.5) & (ts_clean < tg + 0.5))
            else np.nan
            for tg in grid
        ],
        dtype=np.float64,
    )
    valid_mask = np.isfinite(p_meas_1s)
    if np.sum(valid_mask) < 10:
        return None

    v_1s = np.interp(grid, g_ts, gpx_df["v_s"].to_numpy(dtype=np.float64))
    ele_1s = np.interp(grid, g_ts, gpx_df["ele_s"].to_numpy(dtype=np.float64))
    dv_1s = np.interp(grid, g_ts, gpx_df["dv_dt"].to_numpy(dtype=np.float64))
    dh_1s = np.interp(grid, g_ts, gpx_df["dh_dt"].to_numpy(dtype=np.float64))
    grade_1s = np.where(v_1s > 1.0, (dh_1s / v_1s) * 100.0, 0.0)

    p_roll = mass_kg * GRAVITY_MS2 * crr * v_1s
    p_aero = 0.5 * AIR_DENSITY_KG_M3 * cda * (v_1s**3)
    p_grav = mass_kg * GRAVITY_MS2 * dh_1s
    p_kin = mass_kg * dv_1s * v_1s
    p_phys_1s = np.maximum(0.0, (p_roll + p_aero + p_grav + p_kin) / max(0.5, eta))

    # Cross-correlation across [-6, +6] s lags
    pm_filled = np.where(valid_mask, p_meas_1s, np.nanmean(p_meas_1s))
    best_lag_s = 0
    best_corr = -2.0
    corr_0 = 0.0
    for lag in range(-6, 7):
        if lag >= 0:
            a = pm_filled[lag:]
            b = p_phys_1s[: len(p_phys_1s) - lag]
        else:
            a = pm_filled[: len(pm_filled) + lag]
            b = p_phys_1s[-lag:]
        if len(a) >= 5 and np.std(a) > 1e-6 and np.std(b) > 1e-6:
            c = float(np.corrcoef(a, b)[0, 1])
        else:
            c = 0.0
        if lag == 0:
            corr_0 = c
        if c > best_corr:
            best_corr = c
            best_lag_s = lag

    g_ov = gpx_df[(g_ts >= t_start) & (g_ts <= t_end)]
    distance_m = float(g_ov["dist_m"].iloc[-1] - g_ov["dist_m"].iloc[0]) if len(g_ov) >= 2 else 0.0
    climb_m = float(np.maximum(0.0, np.diff(g_ov["ele_s"].to_numpy())).sum()) if len(g_ov) >= 2 else 0.0
    moving = g_ov["v_kmh"] > 2.0
    avg_speed_kmh = float(g_ov.loc[moving, "v_kmh"].mean()) if moving.any() else 0.0
    max_speed_kmh = float(g_ov["v_kmh"].max()) if not g_ov.empty else 0.0

    p_meas_avg = float(np.nanmean(p_meas_1s))
    p_phys_avg = float(np.mean(p_phys_1s))
    ratio = p_meas_avg / p_phys_avg if p_phys_avg > 1.0 else float("nan")

    return {
        "overlap_s": float(overlap_s),
        "mass_kg": mass_kg,
        "crr": crr,
        "cda": cda,
        "eta": eta,
        "distance_m": distance_m,
        "climb_m": climb_m,
        "avg_speed_kmh": avg_speed_kmh,
        "max_speed_kmh": max_speed_kmh,
        "p_meas_avg": p_meas_avg,
        "p_phys_avg": p_phys_avg,
        "ratio_meas_to_phys": ratio,
        "corr_r": corr_0,
        "best_lag_s": best_lag_s,
        "best_corr_r": best_corr,
        "t_rel_s": grid - float(ts_clean[0]),
        "p_meas_1s": p_meas_1s,
        "p_phys_1s": p_phys_1s,
        "v_kmh_1s": v_1s * 3.6,
        "ele_1s": ele_1s,
        "grade_pct_1s": grade_1s,
    }


def _compute_per_revolution(df: pd.DataFrame) -> pd.DataFrame:
    if not {"crankRevolutions", "powerInstant", "fLeft"}.issubset(df.columns):
        return pd.DataFrame()

    rows = []
    revs = df["crankRevolutions"].to_numpy()
    unique_revs = np.unique(revs[~np.isnan(revs)])
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    p_arr = df["powerInstant"].to_numpy(dtype=np.float64)
    f_arr = df["fLeft"].to_numpy(dtype=np.float64)
    omega_arr = df["omega"].to_numpy(dtype=np.float64) if "omega" in df.columns else None

    for rev in unique_revs:
        if rev <= 0:
            continue
        mask = revs == rev
        if int(np.sum(mask)) < 5:
            continue
        seg_t = t_arr[mask]
        dur = float(seg_t[-1] - seg_t[0])
        if dur <= 0.05 or dur > 4.0:
            continue
        rows.append(
            {
                "revolution": int(rev),
                "t_mid": float(np.mean(seg_t)),
                "duration_s": dur,
                "mean_W": float(np.mean(p_arr[mask])),
                "f_max": float(np.max(f_arr[mask])),
                "f_min": float(np.min(f_arr[mask])),
                "rpm": float(np.mean(omega_arr[mask]) * 60.0 / (2.0 * np.pi)) if omega_arr is not None else 60.0 / dur,
            }
        )
    return pd.DataFrame(rows)


def _compute_rev_power_series(
    df: pd.DataFrame,
    coast_timeout_s: float = 2.0,
    max_rev_dur_s: float = 3.0,
) -> np.ndarray:
    """Compute a causal 1-revolution-averaged power series aligned with time_s.

    Clamps output to >= 0 W, rejects revolutions longer than max_rev_dur_s
    (coasting pauses), and drops to 0 W after coast_timeout_s without a new
    revolution.
    """
    n = len(df)
    if n == 0:
        return np.array([], dtype=np.float64)

    p_inst = pd.to_numeric(df["powerInstant"], errors="coerce").fillna(0.0).to_numpy(dtype=np.float64)
    if "crankRevolutions" not in df.columns:
        return np.maximum(0.0, p_inst)

    revs = pd.to_numeric(df["crankRevolutions"], errors="coerce").to_numpy(dtype=np.float64)
    t_arr = df["time_s"].to_numpy(dtype=np.float64)

    out = np.zeros(n, dtype=np.float64)
    acc_p = 0.0
    acc_n = 0
    last_rev = revs[0]
    last_rev_t = t_arr[0]
    cur_p = 0.0

    for i in range(n):
        rev = revs[i]
        ti = t_arr[i]
        if np.isfinite(rev) and np.isfinite(last_rev) and rev != last_rev:
            rev_dur = ti - last_rev_t
            if acc_n > 0 and 0.0 < rev_dur <= max_rev_dur_s:
                cur_p = max(0.0, acc_p / acc_n)
            else:
                cur_p = 0.0
            acc_p = 0.0
            acc_n = 0
            last_rev = rev
            last_rev_t = ti
        elif not np.isfinite(last_rev) and np.isfinite(rev):
            last_rev = rev
            last_rev_t = ti
            acc_p = 0.0
            acc_n = 0

        acc_p += p_inst[i]
        acc_n += 1

        if (ti - last_rev_t) > coast_timeout_s:
            cur_p = 0.0
        out[i] = cur_p

    return out


def _time_based_moving_average(t_arr: np.ndarray, y_arr: np.ndarray, window_s: float) -> np.ndarray:
    """Compute a causal time-windowed moving average over [t[i] - window_s, t[i]]."""
    n = len(y_arr)
    if n == 0:
        return np.array([], dtype=np.float64)

    t = np.asarray(t_arr, dtype=np.float64)
    y = np.asarray(y_arr, dtype=np.float64)
    valid = np.isfinite(y)
    y_clean = np.where(valid, y, 0.0)

    csum_y = np.concatenate(([0.0], np.cumsum(y_clean)))
    csum_c = np.concatenate(([0], np.cumsum(valid.astype(np.int64))))

    left_idx = np.searchsorted(t, t - window_s, side="left")
    right_idx = np.arange(1, n + 1)

    win_sum = csum_y[right_idx] - csum_y[left_idx]
    win_cnt = csum_c[right_idx] - csum_c[left_idx]

    out = np.full(n, np.nan, dtype=np.float64)
    nonzero = win_cnt > 0
    out[nonzero] = win_sum[nonzero] / win_cnt[nonzero]
    return out


def _compute_pedal_stroke_profile(df: pd.DataFrame, bin_deg: int = 15) -> tuple[pd.DataFrame, dict]:
    active = df[df["omega"] > 2.0].copy()
    if len(active) < 50:
        return pd.DataFrame(), {}

    angles_deg = np.degrees(active["crankAngle"].to_numpy(dtype=np.float64)) % 360.0
    bins = ((angles_deg // bin_deg).astype(int) * bin_deg) % 360
    active["bin_deg"] = bins

    rows = []
    for b in range(0, 360, bin_deg):
        g = active[active["bin_deg"] == b]
        if g.empty:
            rows.append(
                {
                    "angle_deg": b + bin_deg * 0.5,
                    "f_mean": np.nan,
                    "f_std": np.nan,
                    "p_mean": np.nan,
                    "count": 0,
                }
            )
        else:
            rows.append(
                {
                    "angle_deg": b + bin_deg * 0.5,
                    "f_mean": float(g["fLeft"].mean()),
                    "f_std": float(g["fLeft"].std(ddof=0)),
                    "p_mean": float(g["powerInstant"].mean()),
                    "count": int(len(g)),
                }
            )
    prof = pd.DataFrame(rows)
    valid = prof.dropna(subset=["f_mean"])
    stats = {}
    if not valid.empty:
        peak_row = valid.loc[valid["f_mean"].idxmax()]
        trough_row = valid.loc[valid["f_mean"].idxmin()]
        stats = {
            "peak_angle_deg": float(peak_row["angle_deg"]),
            "peak_force_n": float(peak_row["f_mean"]),
            "trough_angle_deg": float(trough_row["angle_deg"]),
            "trough_force_n": float(trough_row["f_mean"]),
        }
    return prof, stats


def select_angle_window(
    df: pd.DataFrame,
    nominal_hz: float,
    window_s: float = 12.0,
    override: tuple[float, float] | None = None,
) -> tuple[float, float]:
    """Select an active pedaling zoom window [t_start, t_end] for angle inspection."""
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    duration_s = float(t_arr[-1]) if len(t_arr) > 0 else 0.0
    if override is not None:
        start = max(0.0, min(duration_s, float(override[0])))
        end = max(0.0, min(duration_s, float(override[1])))
        if end > start:
            return start, end
    if duration_s <= window_s or nominal_hz <= 0:
        return 0.0, duration_s

    win_n = max(10, min(len(df), int(round(window_s * nominal_hz))))
    omega_pos = np.maximum(0.0, df["omega"].to_numpy(dtype=np.float64))
    rolling_mean = pd.Series(omega_pos).rolling(win_n).mean().to_numpy()
    if np.all(np.isnan(rolling_mean)):
        return 0.0, min(duration_s, window_s)
    end_idx = int(np.nanargmax(rolling_mean))
    start_idx = max(0, end_idx - win_n + 1)
    return float(t_arr[start_idx]), float(t_arr[end_idx])


def select_force_window(
    df: pd.DataFrame,
    nominal_hz: float,
    window_s: float = 3.0,
    override: tuple[float, float] | None = None,
) -> tuple[float, float]:
    """Select a high-load zoom window [t_start, t_end] for HX711 interpolation inspection."""
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    duration_s = float(t_arr[-1]) if len(t_arr) > 0 else 0.0
    if override is not None:
        start = max(0.0, min(duration_s, float(override[0])))
        end = max(0.0, min(duration_s, float(override[1])))
        if end > start:
            return start, end
    if duration_s <= window_s or nominal_hz <= 0:
        return 0.0, duration_s

    win_n = max(10, min(len(df), int(round(window_s * nominal_hz))))
    abs_f = np.abs(df["fLeft"].to_numpy(dtype=np.float64))
    rolling_mean = pd.Series(abs_f).rolling(win_n).mean().to_numpy()
    if np.all(np.isnan(rolling_mean)):
        return 0.0, min(duration_s, window_s)
    end_idx = int(np.nanargmax(rolling_mean))
    start_idx = max(0, end_idx - win_n + 1)
    return float(t_arr[start_idx]), float(t_arr[end_idx])


def analyze_debug(
    df: pd.DataFrame,
    ts_info: dict,
    gpx_df: pd.DataFrame | None = None,
    mass_kg: float = 100.0,
    crr: float = 0.009,
    cda: float = 0.50,
    eta: float = 0.95,
    angle_window: tuple[float, float] | None = None,
    force_window: tuple[float, float] | None = None,
) -> dict:
    """Run full setup-validation diagnostics on a debug CSV."""
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    f_left = df["fLeft"].to_numpy(dtype=np.float64)
    df_steps_only = np.abs(np.diff(f_left)) if len(f_left) > 1 else np.array([], dtype=np.float64)
    df_left = np.abs(np.diff(f_left, prepend=f_left[0]))
    max_force_step = float(np.max(df_left)) if len(df_left) else 0.0
    glitch_mask = (df_left > 150.0) | (np.abs(f_left) > 1500.0)
    glitch_indices = np.where(glitch_mask)[0]

    force_steps = {
        "values": df_steps_only,
        "p50_n": float(np.median(df_steps_only)) if len(df_steps_only) else 0.0,
        "p95_n": float(np.percentile(df_steps_only, 95)) if len(df_steps_only) else 0.0,
        "p99_n": float(np.percentile(df_steps_only, 99)) if len(df_steps_only) else 0.0,
        "max_n": float(np.max(df_steps_only)) if len(df_steps_only) else 0.0,
    }

    extrap_overshoot_count = 0
    hx711_info: dict = {"available": False}
    if {"fLeftPrev", "fLeftNext"}.issubset(df.columns):
        f_prev = df["fLeftPrev"].to_numpy(dtype=np.float64)
        f_next = df["fLeftNext"].to_numpy(dtype=np.float64)
        lo_raw = np.minimum(f_prev, f_next)
        hi_raw = np.maximum(f_prev, f_next)
        extrap_overshoot_count = int(np.sum((f_left < lo_raw - 5.0) | (f_left > hi_raw + 5.0)))

        changed_mask = np.r_[True, f_next[1:] != f_next[:-1]] if len(f_next) > 0 else np.array([], dtype=bool)
        n_updates = int(np.sum(changed_mask))
        t_upd = t_arr[changed_mask]
        dt_upd_ms = np.diff(t_upd) * 1000.0 if len(t_upd) > 1 else np.array([], dtype=np.float64)
        upd_span_s = float(t_upd[-1] - t_upd[0]) if len(t_upd) > 1 else 0.0
        eff_odr = (n_updates - 1) / upd_span_s if upd_span_s > 0 else 0.0

        interp_diff = f_left - f_next
        at_bound = np.isclose(f_left, f_next, atol=1e-4)
        in_between = (~at_bound) & (f_left >= lo_raw - 1e-3) & (f_left <= hi_raw + 1e-3)
        hx711_info = {
            "available": True,
            "changed_mask": changed_mask,
            "n_updates": n_updates,
            "dt_upd_ms": dt_upd_ms,
            "effective_odr_hz": eff_odr,
            "max_gap_ms": float(np.max(dt_upd_ms)) if len(dt_upd_ms) else 0.0,
            "gaps_gt_50ms": int(np.sum(dt_upd_ms > 50.0)) if len(dt_upd_ms) else 0,
            "pct_held": float(100.0 * np.mean(at_bound)) if len(f_left) else 0.0,
            "pct_interpolated": float(100.0 * np.mean(in_between)) if len(f_left) else 0.0,
            "interp_bias_n": float(np.mean(interp_diff)) if len(interp_diff) else 0.0,
            "interp_std_n": float(np.std(interp_diff)) if len(interp_diff) else 0.0,
            "interp_max_abs_n": float(np.max(np.abs(interp_diff))) if len(interp_diff) else 0.0,
        }

    force_win = select_force_window(df, ts_info["nominal_hz"], window_s=3.0, override=force_window)

    # Angle fusion error (wrapped to [-180, 180] deg)
    angle_err_deg = _wrap_angle_diff_deg(
        df["accAngle"].to_numpy(dtype=np.float64),
        df["crankAngle"].to_numpy(dtype=np.float64),
    )
    active_angle_mask = np.abs(df["omega"].to_numpy(dtype=np.float64)) > 1.0
    if np.any(active_angle_mask):
        angle_stats = {
            "mean_deg": float(np.mean(angle_err_deg[active_angle_mask])),
            "std_deg": float(np.std(angle_err_deg[active_angle_mask])),
            "median_abs_deg": float(np.median(np.abs(angle_err_deg[active_angle_mask]))),
        }
    else:
        angle_stats = {"mean_deg": 0.0, "std_deg": 0.0, "median_abs_deg": 0.0}

    # BLE cadence validation
    cadence = compute_ble_cadence(df)

    # Revolution consistency: counted BLE crankRevolutions vs forward gyro integral
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    omega_arr = df["omega"].to_numpy(dtype=np.float64)
    dt_step = np.diff(t_arr, prepend=t_arr[0])
    dt_step[0] = 0.0
    dt_step = np.clip(dt_step, 0.0, 0.5)
    cum_fwd_revs = np.cumsum(np.maximum(0.0, omega_arr) * dt_step) / (2.0 * np.pi)
    if "crankRevolutions" in df.columns:
        revs_raw = pd.to_numeric(df["crankRevolutions"], errors="coerce").ffill().fillna(0).to_numpy(dtype=np.int64)
        d_revs = np.diff(revs_raw, prepend=revs_raw[0]) & 0xFFFF
        cum_counted_revs = np.cumsum(d_revs)
    else:
        cum_counted_revs = np.zeros(len(df), dtype=np.int64)
    expected_fwd_revs = float(cum_fwd_revs[-1]) if len(cum_fwd_revs) else 0.0
    counted_revs = int(cum_counted_revs[-1]) if len(cum_counted_revs) else 0
    rev_consistency = {
        "cum_fwd_revs": cum_fwd_revs,
        "cum_counted_revs": cum_counted_revs,
        "expected_fwd_revs": expected_fwd_revs,
        "counted_revs": counted_revs,
        "rev_diff": float(counted_revs - expected_fwd_revs),
    }

    # Angular velocity derivative check: d(crankAngle)/dt vs omega
    crank_arr = df["crankAngle"].to_numpy(dtype=np.float64)
    d_crank_rad = np.arctan2(
        np.sin(np.diff(crank_arr, prepend=crank_arr[0])),
        np.cos(np.diff(crank_arr, prepend=crank_arr[0])),
    )
    dt_pos = np.diff(t_arr, prepend=t_arr[0])
    valid_dt = (dt_pos > 1e-4) & (dt_pos < 0.05)
    d_crank_dt = np.where(valid_dt, d_crank_rad / np.where(valid_dt, dt_pos, 1.0), np.nan)
    d_crank_dt_s = pd.Series(d_crank_dt).rolling(5, center=True, min_periods=1).median().to_numpy()
    fwd_mask = (omega_arr > 1.0) & np.isfinite(d_crank_dt)
    if np.any(fwd_mask):
        omega_med = float(np.median(omega_arr[fwd_mask]))
        dc_med = float(np.median(d_crank_dt[fwd_mask]))
        crank_ratio = dc_med / omega_med if abs(omega_med) > 1e-6 else float("nan")
    else:
        omega_med = dc_med = 0.0
        crank_ratio = float("nan")
    ang_vel = {
        "d_crank_dt_s": d_crank_dt_s,
        "omega_active_med": omega_med,
        "d_crank_dt_med": dc_med,
        "crank_vs_omega_ratio": crank_ratio,
    }

    # Zoom window for accAngle / crankAngle plot
    angle_win = select_angle_window(df, ts_info["nominal_hz"], window_s=12.0, override=angle_window)

    # Resting zero-offset, noise & drift check
    rest_mask = (df["omega"].abs() < 0.15) & (df["fLeft"].abs() < 25.0)
    t_s = df["time_s"]
    t_end = float(t_s.iloc[-1])
    rest_start = df[rest_mask & (t_s < 15.0)]
    rest_end = df[rest_mask & (t_s > max(0.0, t_end - 15.0))]
    rest_all = df[rest_mask]

    def _rest_summary(sub: pd.DataFrame) -> dict | None:
        if len(sub) < 10:
            return None
        return {
            "n": int(len(sub)),
            "mean_n": float(sub["fLeft"].mean()),
            "std_n": float(sub["fLeft"].std(ddof=0)),
            "angle_deg": float((np.degrees(sub["crankAngle"]) % 360.0).mean()),
        }

    start_rest = _rest_summary(rest_start)
    end_rest = _rest_summary(rest_end)
    drift_n = (end_rest["mean_n"] - start_rest["mean_n"]) if (start_rest and end_rest) else None
    zero_info = {
        "overall_n": int(len(rest_all)),
        "overall_median_n": float(rest_all["fLeft"].median()) if not rest_all.empty else None,
        "overall_std_n": float(rest_all["fLeft"].std(ddof=0)) if len(rest_all) >= 2 else None,
        "start": start_rest,
        "end": end_rest,
        "drift_n": drift_n,
    }

    # Power & per-revolution comparison
    active_ped = df[df["omega"] > 2.0]
    per_rev_df = _compute_per_revolution(df)
    p_rev_series = _compute_rev_power_series(df)
    p_3s_series = _time_based_moving_average(t_arr, p_rev_series, 3.0)
    p_10s_series = _time_based_moving_average(t_arr, p_rev_series, 10.0)
    best_efforts = compute_best_efforts(df["powerInstant"], ts_info["nominal_hz"])
    power_stats = {
        "mean_all_w": float(df["powerInstant"].mean()),
        "mean_active_w": float(active_ped["powerInstant"].mean()) if not active_ped.empty else 0.0,
        "active_fraction_pct": float(100.0 * len(active_ped) / len(df)) if len(df) else 0.0,
        "filtered_mean_w": float(df["powerFiltered"].mean()),
        "filtered_min_w": float(df["powerFiltered"].min()),
        "filtered_max_w": float(df["powerFiltered"].max()),
        "per_rev_mean_w": float(per_rev_df["mean_W"].mean()) if not per_rev_df.empty else 0.0,
        "per_rev_max_w": float(per_rev_df["mean_W"].max()) if not per_rev_df.empty else 0.0,
        "rev_mean_w": float(np.nanmean(p_rev_series)) if len(p_rev_series) else 0.0,
        "p3s_max_w": float(np.nanmax(p_3s_series)) if len(p_3s_series) and np.any(np.isfinite(p_3s_series)) else 0.0,
        "p10s_max_w": float(np.nanmax(p_10s_series)) if len(p_10s_series) and np.any(np.isfinite(p_10s_series)) else 0.0,
        "best_efforts_w": best_efforts,
    }

    # Pedal stroke profile (0..360 deg)
    stroke_df, stroke_stats = _compute_pedal_stroke_profile(df)

    # Optional GPX physics cross-check
    gpx_res = None
    if gpx_df is not None:
        gpx_res = compute_gpx_physics(df, gpx_df, mass_kg, crr, cda, eta, power_col="powerInstant")

    return {
        "mode": "debug",
        "ts_info": ts_info,
        "glitch_indices": glitch_indices,
        "max_force_step_n": max_force_step,
        "extrap_overshoot_count": extrap_overshoot_count,
        "hx711": hx711_info,
        "force_steps": force_steps,
        "force_window": force_win,
        "angle_err_deg": angle_err_deg,
        "angle_stats": angle_stats,
        "angle_window": angle_win,
        "cadence": cadence,
        "rev_consistency": rev_consistency,
        "ang_vel": ang_vel,
        "rest_mask": rest_mask.to_numpy(dtype=bool),
        "zero": zero_info,
        "power": power_stats,
        "power_series": {
            "per_rev_w": p_rev_series,
            "p3s_w": p_3s_series,
            "p10s_w": p_10s_series,
        },
        "per_rev_df": per_rev_df,
        "stroke_df": stroke_df,
        "stroke_stats": stroke_stats,
        "gpx": gpx_res,
    }


def analyze_cycling(
    df: pd.DataFrame,
    ts_info: dict,
    ftp: float = 250.0,
    gpx_df: pd.DataFrame | None = None,
    mass_kg: float = 100.0,
    crr: float = 0.009,
    cda: float = 0.50,
    eta: float = 0.95,
) -> dict:
    """Compute ride summary metrics, power zones, and optional GPX cross-check."""
    power = pd.to_numeric(df["instantaneousPower"], errors="coerce").fillna(0.0)
    t_arr = df["time_s"].to_numpy(dtype=np.float64)
    p_arr = power.to_numpy(dtype=np.float64)
    p_3s_series = _time_based_moving_average(t_arr, p_arr, 3.0)
    p_10s_series = _time_based_moving_average(t_arr, p_arr, 10.0)
    active_p = power[power > 0.0]
    cadence = compute_ble_cadence(df)
    best_efforts = compute_best_efforts(power, ts_info["nominal_hz"])

    bal_stats = None
    if "pedalPowerBalance" in df.columns:
        bal = pd.to_numeric(df["pedalPowerBalance"], errors="coerce").dropna()
        if not bal.empty:
            bal_stats = {"mean_pct_l": float(bal.mean()), "std_pct_l": float(bal.std(ddof=0))}

    zones = []
    total = len(power) or 1
    for label, lo, hi, color in POWER_ZONES:
        cnt = int(np.sum((power >= lo * ftp) & (power < hi * ftp)))
        zones.append({"label": label, "pct": 100.0 * cnt / total, "color": color})

    gpx_res = None
    if gpx_df is not None:
        gpx_res = compute_gpx_physics(df, gpx_df, mass_kg, crr, cda, eta, power_col="instantaneousPower")

    return {
        "mode": "cycling",
        "ts_info": ts_info,
        "ftp": ftp,
        "power_avg_w": float(power.mean()),
        "power_active_w": float(active_p.mean()) if not active_p.empty else 0.0,
        "power_max_w": float(power.max()),
        "p3s_series": p_3s_series,
        "p10s_series": p_10s_series,
        "p3s_max_w": float(np.nanmax(p_3s_series)) if len(p_3s_series) and np.any(np.isfinite(p_3s_series)) else 0.0,
        "p10s_max_w": float(np.nanmax(p_10s_series)) if len(p_10s_series) and np.any(np.isfinite(p_10s_series)) else 0.0,
        "best_efforts_w": best_efforts,
        "cadence": cadence,
        "balance": bal_stats,
        "zones": zones,
        "gpx": gpx_res,
    }


def _tag(ok: bool) -> str:
    return "[OK]  " if ok else "[WARN]"


def format_debug_report(res: dict, csv_path: Path, gpx_path: Path | None) -> str:
    ti = res["ts_info"]
    cad = res["cadence"]
    ang = res["angle_stats"]
    zero = res["zero"]
    pw = res["power"]
    stroke = res["stroke_stats"]

    start_dt = datetime.fromtimestamp(ti["start_ts"]).strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        "",
        "=" * 74,
        f"DEBUG SETUP VALIDATION: {csv_path.name}",
        f"Start: {start_dt} | Duration: {ti['duration_s']:.2f} s | Rows: {ti['n_rows']}",
        "=" * 74,
        "",
        "1) LINK & HX711 HEALTH",
        f"  {_tag(ti['neg_dt_count'] == 0 and ti['gaps_gt_1s'] == 0)} Rate: {ti['nominal_hz']:.2f} Hz | "
        f"dt p50={ti['dt_p50_ms']:.1f} ms, p95={ti['dt_p95_ms']:.1f} ms, max={ti['max_dt_s']:.3f} s",
    ]
    if ti["neg_dt_count"] > 0:
        lines.append(
            f"  [WARN] Non-monotonic timestamps: {ti['neg_dt_count']} backwards jumps "
            f"(min={ti['min_dt_ms']:.1f} ms) -> sanitized for plots/GPX (CSV unchanged)."
        )
    else:
        lines.append("  [OK]   Timestamps strictly monotonic (0 backwards jumps).")
    if ti["gaps_gt_1s"] > 0 or ti["gaps_gt_100ms"] > 0:
        lines.append(
            f"  [WARN] Gaps: >100 ms = {ti['gaps_gt_100ms']} | >1.0 s = {ti['gaps_gt_1s']}"
        )

    n_glitches = len(res["glitch_indices"])
    lines.append(
        f"  {_tag(n_glitches == 0)} HX711 glitches (|df|>150 N/step or |F|>1500 N): {n_glitches} "
        f"(max step={res['max_force_step_n']:.1f} N)"
    )
    lines.append(
        f"  {_tag(res['extrap_overshoot_count'] == 0)} Interpolation overshoot (>5 N outside [fPrev, fNext]): "
        f"{res['extrap_overshoot_count']} rows"
    )
    hx = res["hx711"]
    if hx["available"]:
        hx_ok = hx["effective_odr_hz"] >= 65.0 and hx["gaps_gt_50ms"] == 0
        lines.append(
            f"  {_tag(hx_ok)} HX711 ODR: {hx['effective_odr_hz']:.2f} Hz ({hx['n_updates']} updates) | "
            f"max gap={hx['max_gap_ms']:.0f} ms | >50 ms={hx['gaps_gt_50ms']}"
        )
        lines.append(
            f"         Interpolation: {hx['pct_interpolated']:.1f}% inside [fPrev, fNext], "
            f"{hx['pct_held']:.1f}% held at fNext | bias={hx['interp_bias_n']:+.3f} N, max |corr|={hx['interp_max_abs_n']:.1f} N"
        )
    fs = res["force_steps"]
    fw0, fw1 = res["force_window"]
    lines.append(
        f"  [INFO] Force step |dfLeft|/10 ms: p50={fs['p50_n']:.1f} N, p95={fs['p95_n']:.1f} N, "
        f"p99={fs['p99_n']:.1f} N, max={fs['max_n']:.1f} N | zoom=[{fw0:.1f}, {fw1:.1f}] s"
    )

    lines.extend(["", "2) SENSOR & CALIBRATION CHECK"])
    lines.append(
        f"  {_tag(ang['std_deg'] < 35.0)} Angle fusion (acc - crank, active): "
        f"mean={ang['mean_deg']:+.1f} deg, std={ang['std_deg']:.1f} deg, |med|={ang['median_abs_deg']:.1f} deg"
    )
    cad_ok = cad["ble_drops_while_pedaling"] == 0 and not cad["overflow_bug_suspected"]
    lines.append(
        f"  {_tag(cad_ok)} BLE cadence: {cad['total_revs']} revs ({cad['events']} events), "
        f"ts max={cad['ts_max']} ({cad['ts_wraps']} wraps), drops while pedaling={cad['ble_drops_while_pedaling']}"
    )
    if cad["ble_vs_gyro_median_rpm"] is not None:
        lines.append(
            f"         BLE - Gyro RPM: bias={cad['ble_vs_gyro_bias_rpm']:+.2f}, "
            f"|med|={cad['ble_vs_gyro_median_rpm']:.2f}, p95={cad['ble_vs_gyro_p95_rpm']:.2f} RPM"
        )
    if cad["overflow_bug_suspected"]:
        lines.append(
            "  [WARN] lastCrankTimestamp never exceeded ~4350 ticks (legacy 32-bit micros()*1024 overflow)."
        )
    rc = res["rev_consistency"]
    rc_ok = abs(rc["rev_diff"]) <= max(2.0, 0.05 * rc["expected_fwd_revs"])
    lines.append(
        f"  {_tag(rc_ok)} Revolution consistency: counted={rc['counted_revs']} vs "
        f"integral(omega+ dt)/(2pi)={rc['expected_fwd_revs']:.1f} (diff={rc['rev_diff']:+.1f})"
    )
    av = res["ang_vel"]
    av_ok = np.isfinite(av["crank_vs_omega_ratio"]) and 0.90 <= av["crank_vs_omega_ratio"] <= 1.10
    if np.isfinite(av["crank_vs_omega_ratio"]):
        lines.append(
            f"  {_tag(av_ok)} Angular velocity check: d(crank)/dt={av['d_crank_dt_med']:.2f} rad/s "
            f"({av['crank_vs_omega_ratio']:.3f}x omega)"
        )
    aw0, aw1 = res["angle_window"]
    lines.append(f"  [INFO] Angle zoom window: [{aw0:.1f}, {aw1:.1f}] s")

    if zero["overall_n"] > 0:
        lines.append(
            f"  [INFO] Resting force ({zero['overall_n']} samples): "
            f"median={zero['overall_median_n']:+.2f} N, std={zero['overall_std_n']:.2f} N"
        )
        if zero["start"] and zero["end"]:
            lines.append(
                f"  {_tag(abs(zero['drift_n']) < 5.0)} Start vs End rest: "
                f"{zero['start']['mean_n']:+.2f} N (@{zero['start']['angle_deg']:.0f} deg) -> "
                f"{zero['end']['mean_n']:+.2f} N (@{zero['end']['angle_deg']:.0f} deg) | "
                f"delta={zero['drift_n']:+.2f} N"
            )
    else:
        lines.append("  [INFO] Resting force: insufficient stationary samples found.")

    lines.extend(["", "3) POWER & PEDAL STROKE"])
    lines.append(
        f"  Mean power: {pw['mean_all_w']:.1f} W overall | {pw['mean_active_w']:.1f} W pedaling "
        f"({pw['active_fraction_pct']:.1f}% active) | per-rev avg={pw['per_rev_mean_w']:.1f} W "
        f"(max={pw['per_rev_max_w']:.1f} W)"
    )
    lines.append(
        f"  1-rev -> time avg: mean={pw['rev_mean_w']:.1f} W | max 3s={pw['p3s_max_w']:.0f} W | "
        f"max 10s={pw['p10s_max_w']:.0f} W"
    )
    lines.append(
        f"  Firmware powerFiltered: mean={pw['filtered_mean_w']:.1f} W | "
        f"range=[{pw['filtered_min_w']:.1f}, {pw['filtered_max_w']:.1f}] W"
    )
    if pw["best_efforts_w"]:
        best_str = " | ".join(f"{k}s: {v:.0f} W" for k, v in pw["best_efforts_w"].items())
        lines.append(f"  Best efforts (instant): {best_str}")
    if stroke:
        lines.append(
            f"  Pedal stroke: peak {stroke['peak_force_n']:+.1f} N @{stroke['peak_angle_deg']:.0f} deg | "
            f"trough {stroke['trough_force_n']:+.1f} N @{stroke['trough_angle_deg']:.0f} deg"
        )

    lines.extend(["", "4) GPX PHYSICS CROSS-CHECK"])
    g = res["gpx"]
    if g is not None and gpx_path is not None:
        ratio_ok = 0.75 <= g["ratio_meas_to_phys"] <= 1.35
        lines.append(
            f"  {_tag(ratio_ok)} Track: {gpx_path.name} (overlap={g['overlap_s']:.0f} s, "
            f"dist={g['distance_m']/1000:.3f} km, climb={g['climb_m']:.1f} m, "
            f"avg={g['avg_speed_kmh']:.1f} km/h, max={g['max_speed_kmh']:.1f} km/h)"
        )
        lines.append(
            f"         Model ({g['mass_kg']:.0f} kg, Crr={g['crr']:.3f}, CdA={g['cda']:.2f}, eta={g['eta']:.2f}): "
            f"P_meas={g['p_meas_avg']:.1f} W vs P_phys={g['p_phys_avg']:.1f} W | "
            f"ratio={g['ratio_meas_to_phys']:.2f}x | r={g['corr_r']:.3f} (best lag={g['best_lag_s']:+d}s)"
        )
    else:
        lines.append("  [INFO] No matching GPX track used (use --gpx <file> or place .gpx in tools/logs/).")

    lines.append("=" * 74)
    lines.append("")
    return "\n".join(lines)


def format_cycling_report(res: dict, csv_path: Path, gpx_path: Path | None) -> str:
    ti = res["ts_info"]
    cad = res["cadence"]
    start_dt = datetime.fromtimestamp(ti["start_ts"]).strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        "",
        "=" * 74,
        f"CYCLING RIDE SUMMARY: {csv_path.name}",
        f"Start: {start_dt} | Duration: {ti['duration_s']:.1f} s | Rows: {ti['n_rows']} (~{ti['nominal_hz']:.2f} Hz)",
        "=" * 74,
        f"  Power: avg={res['power_avg_w']:.1f} W | active={res['power_active_w']:.1f} W | "
        f"max={res['power_max_w']:.0f} W | max 3s={res['p3s_max_w']:.0f} W | max 10s={res['p10s_max_w']:.0f} W",
    ]
    if res["best_efforts_w"]:
        best_str = " | ".join(f"{k}s: {v:.0f} W" for k, v in res["best_efforts_w"].items())
        lines.append(f"  Best efforts: {best_str}")
    if cad["available"]:
        lines.append(
            f"  Cadence: median={cad['ble_rpm_median']:.1f} RPM | max={cad['ble_rpm_max']:.1f} RPM | "
            f"revs={cad['total_revs']}"
        )
    if res["balance"] is not None:
        lines.append(
            f"  Pedal balance (Left): mean={res['balance']['mean_pct_l']:.1f}% | std={res['balance']['std_pct_l']:.1f}%"
        )
    g = res["gpx"]
    if g is not None and gpx_path is not None:
        lines.append(
            f"  GPX ({gpx_path.name}): dist={g['distance_m']/1000:.3f} km | climb={g['climb_m']:.1f} m | "
            f"avg={g['avg_speed_kmh']:.1f} km/h | P_meas/P_phys={g['ratio_meas_to_phys']:.2f}x"
        )
    lines.append("=" * 74)
    lines.append("")
    return "\n".join(lines)
