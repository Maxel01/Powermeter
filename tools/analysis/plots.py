"""Matplotlib dashboards for setup validation (debug) and ride analysis (cycling)."""

from __future__ import annotations

from pathlib import Path

import matplotlib.gridspec as gridspec
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def _save_fig(fig: plt.Figure, out_path: Path, saved: list[Path]) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    saved.append(out_path)
    print(f"[OK] Saved plot: {out_path}")


def _break_angle_wraps(t_arr: np.ndarray, deg_arr: np.ndarray, threshold: float = 180.0) -> tuple[np.ndarray, np.ndarray]:
    if len(t_arr) <= 1:
        return t_arr, deg_arr
    jumps = np.where(np.abs(np.diff(deg_arr)) > threshold)[0] + 1
    if len(jumps) == 0:
        return t_arr, deg_arr
    t_out = np.insert(t_arr.astype(np.float64), jumps, t_arr[jumps])
    d_out = np.insert(deg_arr.astype(np.float64), jumps, np.nan)
    return t_out, d_out


def plot_debug_dashboards(
    df: pd.DataFrame,
    res: dict,
    csv_path: Path,
    gpx_path: Path | None = None,
    save_dir: Path | None = None,
    show: bool = True,
) -> list[Path]:
    """Render four focused, non-overlapping debug setup-validation dashboards."""
    saved: list[Path] = []
    figs: list[plt.Figure] = []

    t = df["time_s"].to_numpy(dtype=np.float64)
    omega = df["omega"].to_numpy(dtype=np.float64)
    omega_rpm = omega * 60.0 / (2.0 * np.pi)
    ti = res["ts_info"]
    cad = res["cadence"]
    per_rev = res["per_rev_df"]

    # ------------------------------------------------------------------
    # Figure 1: Force, Power & Link Health
    # ------------------------------------------------------------------
    fig1 = plt.figure(figsize=(16, 13.5))
    fig1.suptitle(f"Force, Power & Link Health — {csv_path.name}", fontsize=13, fontweight="bold")
    gs1 = gridspec.GridSpec(4, 3, figure=fig1, height_ratios=[1.05, 1.15, 1.0, 0.95], hspace=0.44, wspace=0.28)

    # Row 0: Force Overview (single Y-axis)
    ax0 = fig1.add_subplot(gs1[0, :])
    f_left = df["fLeft"].to_numpy(dtype=np.float64)
    ax0.plot(t, f_left, color="#2563eb", linewidth=0.9, alpha=0.85, label="fLeft [N]")
    glitches = res["glitch_indices"]
    if len(glitches) > 0:
        ax0.scatter(t[glitches], f_left[glitches], color="#dc2626", s=26, zorder=5, label=f"Glitches ({len(glitches)})")
    ax0.axhline(0, color="gray", linewidth=0.7, linestyle=":")
    ax0.set_ylabel("Force [N]")
    ax0.set_xlabel("Time [s]")
    ax0.set_title("Force Overview (fLeft)")
    ax0.legend(loc="upper left", ncol=2, fontsize=8.5)
    ax0.grid(True, alpha=0.3)

    # Row 1: Dedicated Power Profile (1-Rev -> 3 s / 10 s moving average)
    ax_p = fig1.add_subplot(gs1[1, :])
    pw = res["power"]
    ps = res["power_series"]
    ax_p.plot(
        t,
        df["powerFiltered"].to_numpy(dtype=np.float64),
        color="#94a3b8",
        linewidth=0.7,
        alpha=0.35,
        label="powerFiltered (0.5s)",
    )
    ax_p.plot(t, ps["per_rev_w"], color="#f97316", linewidth=1.1, alpha=0.75, label="1-Rev [W]")
    ax_p.plot(t, ps["p3s_w"], color="#2563eb", linewidth=1.6, label="3 s Avg [W]")
    ax_p.plot(t, ps["p10s_w"], color="#dc2626", linewidth=2.0, label="10 s Avg [W]")
    ax_p.axhline(pw["mean_all_w"], color="#0f172a", linewidth=1.0, linestyle="--", label=f"Mean {pw['mean_all_w']:.1f} W")
    ax_p.axhline(0, color="gray", linewidth=0.7, linestyle=":")
    ax_p.set_ylabel("Power [W]")
    ax_p.set_xlabel("Time [s]")
    ax_p.set_title(
        f"Power Profile (1-Rev -> 3 s / 10 s Avg) — "
        f"Avg {pw['mean_all_w']:.1f} W | Max 3s {pw['p3s_max_w']:.0f} W | Max 10s {pw['p10s_max_w']:.0f} W"
    )
    ax_p.legend(loc="upper left", ncol=5, fontsize=8)
    ax_p.grid(True, alpha=0.3)

    # Row 2: HX711 Interpolation Zoom
    ax_hx = fig1.add_subplot(gs1[2, :])
    fw0, fw1 = res["force_window"]
    fmask = (t >= fw0) & (t <= fw1)
    hx = res["hx711"]
    if hx["available"] and np.any(fmask):
        f_next = df["fLeftNext"].to_numpy(dtype=np.float64)
        tw = t[fmask]
        ax_hx.step(tw, f_next[fmask], where="post", color="#f97316", linewidth=1.4, alpha=0.85, label="fLeftNext (raw hold)")
        upd_w = fmask & hx["changed_mask"]
        ax_hx.scatter(t[upd_w], f_next[upd_w], color="#ea580c", s=16, zorder=4, label="HX711 updates")
        ax_hx.plot(tw, f_left[fmask], color="#2563eb", linewidth=1.5, label="fLeft (100 Hz interp)")
        ax_hx.set_title(
            f"HX711 Interpolation Zoom [{fw0:.1f}, {fw1:.1f}] s — "
            f"ODR={hx['effective_odr_hz']:.1f} Hz | {hx['pct_interpolated']:.1f}% interp / {hx['pct_held']:.1f}% held | "
            f"max gap={hx['max_gap_ms']:.0f} ms"
        )
        ax_hx.legend(loc="upper left", ncol=3, fontsize=8.5)
    elif np.any(fmask):
        ax_hx.plot(t[fmask], f_left[fmask], color="#2563eb", linewidth=1.5, label="fLeft [N]")
        ax_hx.set_title(f"Force Zoom [{fw0:.1f}, {fw1:.1f}] s (no fLeftNext column)")
        ax_hx.legend(loc="upper left", fontsize=8.5)
    ax_hx.axhline(0, color="gray", linewidth=0.7, linestyle=":")
    ax_hx.set_xlabel("Time [s]")
    ax_hx.set_ylabel("Force [N]")
    ax_hx.grid(True, alpha=0.3)

    # Row 3 Col 0: Resting force histogram
    ax_rest = fig1.add_subplot(gs1[3, 0])
    rest_f = f_left[res["rest_mask"]]
    zero = res["zero"]
    if len(rest_f) >= 5:
        ax_rest.hist(rest_f, bins=40, color="#0284c7", edgecolor="none", alpha=0.8)
        if zero["overall_median_n"] is not None:
            ax_rest.axvline(
                zero["overall_median_n"],
                color="#0f172a",
                linewidth=1.3,
                linestyle="--",
                label=f"Median {zero['overall_median_n']:+.2f} N",
            )
        if zero["start"] is not None:
            ax_rest.axvline(
                zero["start"]["mean_n"],
                color="#16a34a",
                linewidth=1.3,
                linestyle="--",
                label=f"Start {zero['start']['mean_n']:+.2f} N",
            )
        if zero["end"] is not None:
            ax_rest.axvline(
                zero["end"]["mean_n"],
                color="#dc2626",
                linewidth=1.3,
                linestyle="--",
                label=f"End {zero['end']['mean_n']:+.2f} N",
            )
        ax_rest.legend(loc="best", fontsize=7.5)
        ax_rest.set_title(f"Resting Force ({len(rest_f)} pts, std={zero['overall_std_n']:.2f} N)")
        ax_rest.set_xlabel("fLeft [N]")
        ax_rest.set_ylabel("Count")
        ax_rest.grid(True, alpha=0.3)
    else:
        ax_rest.text(0.5, 0.5, "Insufficient stationary samples", ha="center", va="center", transform=ax_rest.transAxes)
        ax_rest.set_title("Resting Force Distribution")
        ax_rest.set_axis_off()

    # Row 3 Col 1: Force step |dfLeft| / 10 ms histogram
    ax_step = fig1.add_subplot(gs1[3, 1])
    fs = res["force_steps"]
    if len(fs["values"]) > 0:
        clip_hi = max(160.0, fs["p99_n"] * 1.5)
        ax_step.hist(np.clip(fs["values"], 0.0, clip_hi), bins=45, color="#0d9488", edgecolor="none", alpha=0.8)
        ax_step.axvline(fs["p95_n"], color="#f59e0b", linewidth=1.2, linestyle="--", label=f"P95 {fs['p95_n']:.1f} N")
        ax_step.axvline(fs["p99_n"], color="#ea580c", linewidth=1.2, linestyle="--", label=f"P99 {fs['p99_n']:.1f} N")
        ax_step.axvline(150.0, color="#dc2626", linewidth=1.2, linestyle="--", label="Glitch 150 N")
        ax_step.legend(loc="best", fontsize=7.5)
    ax_step.set_title(f"Force Step |ΔfLeft| / 10 ms (max={fs['max_n']:.1f} N)")
    ax_step.set_xlabel("|ΔfLeft| [N]")
    ax_step.set_ylabel("Count")
    ax_step.grid(True, alpha=0.3)

    # Row 3 Col 2: BLE raw dt + HX711 update dt histogram
    ax_dt = fig1.add_subplot(gs1[3, 2])
    raw_dt_ms = ti["raw_dt_ms"]
    if len(raw_dt_ms) > 0:
        ax_dt.hist(np.clip(raw_dt_ms, -40.0, 60.0), bins=50, color="#475569", edgecolor="none", alpha=0.75, label="BLE raw dt")
    if hx["available"] and len(hx["dt_upd_ms"]) > 0:
        ax_dt.hist(
            np.clip(hx["dt_upd_ms"], -40.0, 60.0),
            bins=50,
            histtype="step",
            color="#2563eb",
            linewidth=1.5,
            label="HX711 update dt",
        )
    ax_dt.axvline(10.0, color="#16a34a", linewidth=1.2, linestyle="--", label="10 ms")
    if ti["neg_dt_count"] > 0:
        ax_dt.axvline(0.0, color="#dc2626", linewidth=1.2, linestyle="--", label=f"dt<0 ({ti['neg_dt_count']})")
    ax_dt.set_title("Timing dt [ms] (clipped [-40, 60])")
    ax_dt.set_xlabel("dt [ms]")
    ax_dt.set_ylabel("Count")
    ax_dt.legend(loc="best", fontsize=7.5)
    ax_dt.grid(True, alpha=0.3)

    if save_dir is not None:
        _save_fig(fig1, save_dir / f"{csv_path.stem}_power_force.png", saved)
    figs.append(fig1)

    # ------------------------------------------------------------------
    # Figure 2: Cadence & Revolution Validation
    # ------------------------------------------------------------------
    fig2 = plt.figure(figsize=(15, 10.5))
    fig2.suptitle(f"Cadence & Revolution Validation — {csv_path.name}", fontsize=13, fontweight="bold")
    gs2 = gridspec.GridSpec(3, 2, figure=fig2, hspace=0.38, wspace=0.25)

    ax_rpm = fig2.add_subplot(gs2[0, :])
    ax_rpm.plot(t, omega_rpm, color="#16a34a", linewidth=1.0, alpha=0.8, label="Gyro (omega) [RPM]")
    if cad["available"]:
        ax_rpm.plot(t, cad["ble_rpm_series"], color="#9333ea", linewidth=1.6, label="BLE Crank [RPM]")
        drop_df = cad["drop_events_df"]
        if not drop_df.empty:
            ax_rpm.scatter(
                drop_df["t_s"],
                drop_df["ble_rpm"],
                color="#dc2626",
                s=36,
                zorder=5,
                label=f"BLE Drops ({len(drop_df)})",
            )
    rev_mask = omega < -0.5
    if np.any(rev_mask):
        ymin, ymax = ax_rpm.get_ylim()
        ax_rpm.fill_between(t, ymin, ymax, where=rev_mask, color="#f59e0b", alpha=0.16, label="Reverse (omega < -0.5)")
        ax_rpm.set_ylim(ymin, ymax)
    ax_rpm.axhline(0, color="gray", linewidth=0.7, linestyle=":")
    ax_rpm.set_ylabel("Cadence [RPM]")
    ax_rpm.set_xlabel("Time [s]")
    ax_rpm.set_title(
        f"Gyro vs BLE Crank Cadence ({cad['total_revs']} revs, {cad['ts_wraps']} wraps, {cad['ble_drops_while_pedaling']} drops)"
    )
    ax_rpm.legend(loc="upper left", ncol=4, fontsize=8.5)
    ax_rpm.grid(True, alpha=0.3)

    ax_cdiff = fig2.add_subplot(gs2[1, 0])
    ev_df = cad["events_df"]
    if not ev_df.empty and "gyro_rpm" in ev_df.columns:
        diff_rpm = ev_df["ble_rpm"] - ev_df["gyro_rpm"]
        ax_cdiff.plot(ev_df["t_s"], diff_rpm, ".", markersize=4.5, color="#9333ea", alpha=0.75)
        ax_cdiff.axhline(0, color="gray", linewidth=0.8, linestyle=":")
        if cad["ble_vs_gyro_bias_rpm"] is not None:
            ax_cdiff.axhline(
                cad["ble_vs_gyro_bias_rpm"],
                color="#dc2626",
                linewidth=1.1,
                linestyle="--",
                label=f"Bias {cad['ble_vs_gyro_bias_rpm']:+.2f} | P95 {cad['ble_vs_gyro_p95_rpm']:.2f} RPM",
            )
            ax_cdiff.legend(loc="best", fontsize=8)
        ax_cdiff.set_title("Per-Revolution Error: BLE RPM − Gyro RPM")
        ax_cdiff.set_xlabel("Time [s]")
        ax_cdiff.set_ylabel("ΔRPM")
        ax_cdiff.grid(True, alpha=0.3)
    else:
        ax_cdiff.text(0.5, 0.5, "No BLE revolution events", ha="center", va="center", transform=ax_cdiff.transAxes)
        ax_cdiff.set_title("Per-Revolution Error: BLE RPM − Gyro RPM")
        ax_cdiff.set_axis_off()

    ax_cum = fig2.add_subplot(gs2[1, 1])
    rc = res["rev_consistency"]
    ax_cum.plot(t, rc["cum_counted_revs"], color="#9333ea", linewidth=1.8, label=f"Counted BLE ({rc['counted_revs']})")
    ax_cum.plot(
        t,
        rc["cum_fwd_revs"],
        color="#16a34a",
        linewidth=1.6,
        linestyle="--",
        label=f"∫ω+ dt / 2π ({rc['expected_fwd_revs']:.1f})",
    )
    ax_cum.set_title(f"Revolution Consistency (diff = {rc['rev_diff']:+.1f} revs)")
    ax_cum.set_xlabel("Time [s]")
    ax_cum.set_ylabel("Cumulative Revolutions")
    ax_cum.legend(loc="upper left", fontsize=8.5)
    ax_cum.grid(True, alpha=0.3)

    ax_av = fig2.add_subplot(gs2[2, :])
    av = res["ang_vel"]
    ax_av.plot(t, omega, color="#0f172a", linewidth=1.1, alpha=0.85, label="omega (Gyro) [rad/s]")
    ax_av.plot(t, av["d_crank_dt_s"], color="#f97316", linewidth=1.0, alpha=0.8, label="d(crankAngle)/dt [rad/s]")
    o_lo = float(np.nanpercentile(omega, 1)) - 4.0
    o_hi = float(np.nanpercentile(omega, 99)) + 4.0
    ax_av.set_ylim(o_lo, o_hi)
    ratio_str = f"{av['crank_vs_omega_ratio']:.3f}x" if np.isfinite(av["crank_vs_omega_ratio"]) else "n/a"
    ax_av.set_title(f"Angular Velocity Check (d(crank)/dt median = {ratio_str} omega)")
    ax_av.set_xlabel("Time [s]")
    ax_av.set_ylabel("Angular Velocity [rad/s]")
    ax_av.legend(loc="upper left", ncol=2, fontsize=8.5)
    ax_av.grid(True, alpha=0.3)

    if save_dir is not None:
        _save_fig(fig2, save_dir / f"{csv_path.stem}_cadence.png", saved)
    figs.append(fig2)

    # ------------------------------------------------------------------
    # Figure 3: Crank & Accel Angle Validation
    # ------------------------------------------------------------------
    fig3 = plt.figure(figsize=(15, 11))
    fig3.suptitle(f"Crank & Accel Angle Validation — {csv_path.name}", fontsize=13, fontweight="bold")
    gs3 = gridspec.GridSpec(3, 2, figure=fig3, hspace=0.40, wspace=0.25)

    w0, w1 = res["angle_window"]
    win_mask = (t >= w0) & (t <= w1)
    ax_ang = fig3.add_subplot(gs3[0, :])
    acc_deg = np.degrees(df["accAngle"].to_numpy(dtype=np.float64)) % 360.0
    crank_deg = np.degrees(df["crankAngle"].to_numpy(dtype=np.float64)) % 360.0
    if np.any(win_mask):
        tw = t[win_mask]
        ta, da = _break_angle_wraps(tw, acc_deg[win_mask])
        tc, dc = _break_angle_wraps(tw, crank_deg[win_mask])
        ax_ang.plot(ta, da, color="#0284c7", linewidth=1.4, alpha=0.8, label="accAngle [deg]")
        ax_ang.plot(tc, dc, color="#f97316", linewidth=1.8, label="crankAngle [deg]")
    ax_ang.set_ylim(-5, 365)
    ax_ang.set_yticks([0, 90, 180, 270, 360])
    ax_ang.set_xlabel("Time [s]")
    ax_ang.set_ylabel("Angle [deg]")
    ax_ang.set_title(f"accAngle vs crankAngle (zoom [{w0:.1f}, {w1:.1f}] s)")
    ax_ang.legend(loc="upper left", ncol=2, fontsize=8.5)
    ax_ang.grid(True, alpha=0.3)

    active_ang = np.abs(omega) > 1.0
    ang_err = res["angle_err_deg"]
    ang_s = res["angle_stats"]

    ax_et = fig3.add_subplot(gs3[1, 0])
    if np.any(active_ang):
        ax_et.plot(t[active_ang], ang_err[active_ang], ".", markersize=2, color="#0284c7", alpha=0.45)
    ax_et.axhline(ang_s["mean_deg"], color="#dc2626", linewidth=1.2, linestyle="--", label=f"Mean {ang_s['mean_deg']:+.1f}°")
    ax_et.set_title(f"Angle Fusion Error Over Time (std={ang_s['std_deg']:.1f}°)")
    ax_et.set_xlabel("Time [s]")
    ax_et.set_ylabel("acc − crank [deg]")
    ax_et.legend(loc="best", fontsize=8)
    ax_et.grid(True, alpha=0.3)

    ax_er = fig3.add_subplot(gs3[1, 1])
    fwd = omega > 1.0
    if np.any(fwd):
        rpms_f = omega_rpm[fwd]
        errs_f = ang_err[fwd]
        ax_er.scatter(rpms_f, errs_f, s=3, color="#64748b", alpha=0.2, edgecolors="none")
        bins = np.arange(10.0, max(30.0, float(np.percentile(rpms_f, 99)) + 10.0), 10.0)
        bx, bm, bs = [], [], []
        for lo, hi in zip(bins[:-1], bins[1:]):
            m = (rpms_f >= lo) & (rpms_f < hi)
            if np.sum(m) >= 20:
                bx.append(0.5 * (lo + hi))
                bm.append(float(np.mean(errs_f[m])))
                bs.append(float(np.std(errs_f[m])))
        if bx:
            bx_a, bm_a, bs_a = np.array(bx), np.array(bm), np.array(bs)
            ax_er.plot(bx_a, bm_a, color="#dc2626", linewidth=2.0, marker="o", markersize=4, label="Binned mean ±1 std")
            ax_er.fill_between(bx_a, bm_a - bs_a, bm_a + bs_a, color="#dc2626", alpha=0.18)
            ax_er.legend(loc="best", fontsize=8)
    ax_er.axhline(0, color="gray", linewidth=0.8, linestyle=":")
    ax_er.set_title("Angle Fusion Error vs Cadence (centripetal effect)")
    ax_er.set_xlabel("Cadence (omega) [RPM]")
    ax_er.set_ylabel("acc − crank [deg]")
    ax_er.grid(True, alpha=0.3)

    ax_sc = fig3.add_subplot(gs3[2, 0])
    if np.any(fwd):
        idx = np.where(fwd)[0]
        if len(idx) > 4000:
            idx = idx[np.linspace(0, len(idx) - 1, 4000, dtype=int)]
        sc = ax_sc.scatter(crank_deg[idx], acc_deg[idx], c=omega_rpm[idx], cmap="viridis", s=4, alpha=0.55)
        cbar = fig3.colorbar(sc, ax=ax_sc, pad=0.02)
        cbar.set_label("RPM", fontsize=8)
    ax_sc.plot([0, 360], [0, 360], color="#dc2626", linewidth=1.1, linestyle="--", label="Ideal y = x")
    ax_sc.set_xlim(0, 360)
    ax_sc.set_ylim(0, 360)
    ax_sc.set_xticks([0, 90, 180, 270, 360])
    ax_sc.set_yticks([0, 90, 180, 270, 360])
    ax_sc.set_xlabel("crankAngle [deg]")
    ax_sc.set_ylabel("accAngle [deg]")
    ax_sc.set_title("accAngle vs crankAngle Scatter (active forward)")
    ax_sc.legend(loc="upper left", fontsize=8)
    ax_sc.grid(True, alpha=0.3)

    ax_eh = fig3.add_subplot(gs3[2, 1])
    if np.any(active_ang):
        ax_eh.hist(np.clip(ang_err[active_ang], -120.0, 120.0), bins=60, color="#0284c7", edgecolor="none", alpha=0.8)
    ax_eh.axvline(0.0, color="gray", linewidth=1.0, linestyle=":", label="0°")
    ax_eh.axvline(ang_s["mean_deg"], color="#dc2626", linewidth=1.2, linestyle="--", label=f"Mean {ang_s['mean_deg']:+.1f}°")
    ax_eh.set_title(f"Angle Fusion Error Histogram (|med|={ang_s['median_abs_deg']:.1f}°)")
    ax_eh.set_xlabel("acc − crank [deg] (clipped [-120, 120])")
    ax_eh.set_ylabel("Count")
    ax_eh.legend(loc="best", fontsize=8)
    ax_eh.grid(True, alpha=0.3)

    if save_dir is not None:
        _save_fig(fig3, save_dir / f"{csv_path.stem}_angles.png", saved)
    figs.append(fig3)

    # ------------------------------------------------------------------
    # Figure 4: Pedal Stroke Profile & GPX Physics Check
    # ------------------------------------------------------------------
    fig4 = plt.figure(figsize=(15, 9.5))
    fig4.suptitle(f"Pedal Stroke & GPX Cross-Check — {csv_path.name}", fontsize=13, fontweight="bold")
    gs4 = gridspec.GridSpec(2, 2, figure=fig4, hspace=0.36, wspace=0.28)

    stroke_df = res["stroke_df"]
    stroke_stats = res["stroke_stats"]

    ax_pol = fig4.add_subplot(gs4[0, 0], projection="polar")
    if not stroke_df.empty:
        valid = stroke_df.dropna(subset=["f_mean"])
        theta = np.radians(valid["angle_deg"].to_numpy(dtype=np.float64))
        f_mean = valid["f_mean"].to_numpy(dtype=np.float64)
        theta_c = np.append(theta, theta[0])
        f_c = np.append(f_mean, f_mean[0])
        f_pos = np.maximum(0.0, f_c)
        f_neg = np.maximum(0.0, -f_c)
        ax_pol.plot(theta_c, f_pos, color="#2563eb", linewidth=2.0, label="Push (+F) [N]")
        ax_pol.fill(theta_c, f_pos, color="#2563eb", alpha=0.18)
        ax_pol.plot(theta_c, f_neg, color="#dc2626", linewidth=1.8, linestyle="--", label="Drag (-F) [N]")
        ax_pol.fill(theta_c, f_neg, color="#dc2626", alpha=0.12)
        ax_pol.set_theta_zero_location("N")
        ax_pol.set_theta_direction(-1)
        ax_pol.legend(loc="upper right", bbox_to_anchor=(1.28, 1.1), fontsize=8)
    ax_pol.set_title("Polar Pedal Stroke Magnitude [N]", pad=16)

    ax_lin = fig4.add_subplot(gs4[0, 1])
    if not stroke_df.empty:
        valid = stroke_df.dropna(subset=["f_mean"])
        ang = valid["angle_deg"].to_numpy(dtype=np.float64)
        fm = valid["f_mean"].to_numpy(dtype=np.float64)
        fs = valid["f_std"].to_numpy(dtype=np.float64)
        ax_lin.plot(ang, fm, color="#2563eb", linewidth=2.0, label="Mean fLeft [N]")
        ax_lin.fill_between(ang, fm - fs, fm + fs, color="#2563eb", alpha=0.18, label="±1 std")
        if stroke_stats:
            ax_lin.scatter(
                [stroke_stats["peak_angle_deg"]],
                [stroke_stats["peak_force_n"]],
                color="#16a34a",
                zorder=5,
                label=f"Peak {stroke_stats['peak_force_n']:+.0f} N @{stroke_stats['peak_angle_deg']:.0f}°",
            )
            ax_lin.scatter(
                [stroke_stats["trough_angle_deg"]],
                [stroke_stats["trough_force_n"]],
                color="#dc2626",
                zorder=5,
                label=f"Min {stroke_stats['trough_force_n']:+.0f} N @{stroke_stats['trough_angle_deg']:.0f}°",
            )
        ax_lin.legend(loc="best", fontsize=8)
    ax_lin.axhline(0, color="gray", linewidth=0.8, linestyle=":")
    ax_lin.set_xlim(0, 360)
    ax_lin.set_xticks([0, 60, 120, 180, 240, 300, 360])
    ax_lin.set_xlabel("Crank Angle [deg]")
    ax_lin.set_ylabel("Force [N]")
    ax_lin.set_title("Linear Pedal Stroke Profile (active: omega > 2 rad/s)")
    ax_lin.grid(True, alpha=0.3)

    ax_bot = fig4.add_subplot(gs4[1, :])
    g = res["gpx"]
    if g is not None and gpx_path is not None:
        tg = g["t_rel_s"]
        p_m_3s = pd.Series(g["p_meas_1s"]).rolling(3, center=True, min_periods=1).mean().to_numpy()
        p_p_3s = pd.Series(g["p_phys_1s"]).rolling(3, center=True, min_periods=1).mean().to_numpy()
        lm, = ax_bot.plot(tg, p_m_3s, color="#dc2626", linewidth=1.8, label=f"Measured 3s avg ({g['p_meas_avg']:.1f} W)")
        lp, = ax_bot.plot(tg, p_p_3s, color="#2563eb", linewidth=1.8, linestyle="--", label=f"Physics 3s avg ({g['p_phys_avg']:.1f} W)")
        ax_bot.set_ylabel("Power [W]")
        ax_bot.set_xlabel("Time [s]")
        ax_bot.grid(True, alpha=0.3)

        ax_bot_r = ax_bot.twinx()
        lv, = ax_bot_r.plot(tg, g["v_kmh_1s"], color="#16a34a", linewidth=1.2, alpha=0.7, label="Speed [km/h]")
        ax_bot_r.set_ylabel("Speed [km/h]", color="#16a34a")
        ax_bot_r.tick_params(axis="y", labelcolor="#16a34a")
        ax_bot.legend([lm, lp, lv], [h.get_label() for h in (lm, lp, lv)], loc="upper left", ncol=3, fontsize=8.5)
        ax_bot.set_title(
            f"GPX Physics Check ({gpx_path.name} | {g['mass_kg']:.0f} kg, Crr={g['crr']:.3f}, CdA={g['cda']:.2f}) "
            f"— ratio={g['ratio_meas_to_phys']:.2f}x, r={g['corr_r']:.3f}"
        )
    elif not per_rev.empty:
        ax_bot.bar(per_rev["revolution"], per_rev["mean_W"], color="#2563eb", width=0.8)
        ax_bot.axhline(per_rev["mean_W"].mean(), color="#dc2626", linewidth=1.2, linestyle="--", label="Mean")
        ax_bot.set_xlabel("Crank Revolution #")
        ax_bot.set_ylabel("Mean Power [W]")
        ax_bot.set_title("Per-Revolution Power (no GPX track matched)")
        ax_bot.legend(loc="best", fontsize=8.5)
        ax_bot.grid(True, axis="y", alpha=0.3)
    else:
        ax_bot.text(0.5, 0.5, "No GPX track or revolution data available.", ha="center", va="center", transform=ax_bot.transAxes)
        ax_bot.set_axis_off()

    if save_dir is not None:
        _save_fig(fig4, save_dir / f"{csv_path.stem}_stroke_gpx.png", saved)
    figs.append(fig4)

    if show:
        plt.show()
    else:
        for fig in figs:
            plt.close(fig)
    return saved


def plot_cycling_dashboard(
    df: pd.DataFrame,
    res: dict,
    csv_path: Path,
    gpx_path: Path | None = None,
    save_dir: Path | None = None,
    show: bool = True,
) -> list[Path]:
    """Render a ride-analysis dashboard for cycling (0x2A63) CSV logs."""
    saved: list[Path] = []
    t = df["time_s"].to_numpy(dtype=np.float64)
    power = pd.to_numeric(df["instantaneousPower"], errors="coerce").fillna(0.0).to_numpy(dtype=np.float64)
    cad = res["cadence"]

    fig = plt.figure(figsize=(14, 8.5))
    fig.suptitle(f"Cycling Ride Analysis — {csv_path.name}", fontsize=13, fontweight="bold")
    gs = gridspec.GridSpec(2, 2, figure=fig, hspace=0.35, wspace=0.28)

    ax0 = fig.add_subplot(gs[0, :])
    lr, = ax0.plot(t, power, color="#94a3b8", linewidth=0.9, alpha=0.45, label="Raw Power [W]")
    l3, = ax0.plot(t, res["p3s_series"], color="#2563eb", linewidth=1.5, label="3 s Avg [W]")
    l10, = ax0.plot(t, res["p10s_series"], color="#dc2626", linewidth=2.0, label="10 s Avg [W]")
    lavg = ax0.axhline(res["power_avg_w"], color="#0f172a", linestyle="--", linewidth=1.0, label=f"Avg {res['power_avg_w']:.1f} W")
    handles = [lr, l3, l10, lavg]
    ax0.set_ylabel("Power [W]")
    ax0.set_xlabel("Time [s]")
    ax0.grid(True, alpha=0.3)

    g = res["gpx"]
    if g is not None and gpx_path is not None:
        ax0_r = ax0.twinx()
        lv, = ax0_r.plot(g["t_rel_s"], g["v_kmh_1s"], color="#16a34a", linewidth=1.3, alpha=0.75, label="Speed [km/h]")
        ax0_r.set_ylabel("Speed [km/h]", color="#16a34a")
        ax0_r.tick_params(axis="y", labelcolor="#16a34a")
        handles.append(lv)
    ax0.legend(handles, [h.get_label() for h in handles], loc="upper left", ncol=len(handles), fontsize=8)
    ax0.set_title(
        f"Power Profile (3 s / 10 s Avg) — Avg {res['power_avg_w']:.1f} W | "
        f"Max 3s {res['p3s_max_w']:.0f} W | Max 10s {res['p10s_max_w']:.0f} W"
    )

    ax1 = fig.add_subplot(gs[1, 0])
    if cad["available"]:
        ax1.plot(t, cad["ble_rpm_series"], color="#16a34a", linewidth=1.6, label="Cadence [RPM]")
    ax1.set_ylabel("Cadence [RPM]", color="#16a34a")
    ax1.set_xlabel("Time [s]")
    ax1.tick_params(axis="y", labelcolor="#16a34a")
    ax1.grid(True, alpha=0.3)

    if res["balance"] is not None:
        ax1_r = ax1.twinx()
        bal = pd.to_numeric(df["pedalPowerBalance"], errors="coerce").to_numpy(dtype=np.float64)
        ax1_r.plot(t, bal, color="#9333ea", linewidth=1.2, linestyle="--", label="Balance [% L]")
        ax1_r.set_ylim(0, 100)
        ax1_r.set_ylabel("Balance [% L]", color="#9333ea")
        ax1_r.tick_params(axis="y", labelcolor="#9333ea")
    ax1.set_title("Cadence & Pedal Power Balance")

    ax2 = fig.add_subplot(gs[1, 1])
    zones = res["zones"]
    labels = [z["label"] for z in zones]
    pcts = [z["pct"] for z in zones]
    colors = [z["color"] for z in zones]
    bars = ax2.barh(labels, pcts, color=colors, edgecolor="white")
    for bar, pct in zip(bars, pcts):
        if pct >= 1.0:
            ax2.text(bar.get_width() + 0.4, bar.get_y() + bar.get_height() / 2, f"{pct:.1f}%", va="center", fontsize=8)
    ax2.set_xlabel("Time Share [%]")
    ax2.set_title(f"Power Zones (FTP = {res['ftp']:.0f} W)")
    ax2.grid(True, axis="x", alpha=0.3)

    if save_dir is not None:
        _save_fig(fig, save_dir / f"{csv_path.stem}_cycling.png", saved)

    if show:
        plt.show()
    else:
        plt.close(fig)
    return saved
