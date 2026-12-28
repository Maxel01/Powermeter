"""CLI entry point for BikePowermeter setup validation and ride analysis."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

from .io import DEFAULT_LOG_DIR, detect_mode, find_latest_csv, find_matching_gpx, load_csv, load_gpx
from .metrics import (
    BIKE_PRESETS,
    analyze_cycling,
    analyze_debug,
    format_cycling_report,
    format_debug_report,
)


def _resolve_gpx(args: argparse.Namespace, ts_info: dict, csv_path: Path) -> tuple[Path | None, object | None]:
    if args.no_gpx:
        return None, None
    if args.gpx is not None:
        gpx_path = Path(args.gpx)
        return gpx_path, load_gpx(gpx_path)

    search_dirs = [csv_path.parent]
    if DEFAULT_LOG_DIR != csv_path.parent:
        search_dirs.append(DEFAULT_LOG_DIR)

    for sdir in search_dirs:
        match = find_matching_gpx(ts_info["start_ts"], ts_info["end_ts"], sdir)
        if match is not None:
            return match, load_gpx(match)
    return None, None


def _parse_window(raw: str | None, flag_name: str) -> tuple[float, float] | None:
    if raw is None:
        return None
    parts = raw.split(":")
    if len(parts) != 2:
        raise ValueError(f"Invalid {flag_name} '{raw}', expected START:END (e.g. 60:72)")
    start, end = float(parts[0]), float(parts[1])
    if end <= start:
        raise ValueError(f"Invalid {flag_name} '{raw}', END must be greater than START")
    return start, end


def _analyze_one(csv_path: Path, args: argparse.Namespace, plots_mod) -> None:
    df, ts_info = load_csv(csv_path)
    mode = detect_mode(df, csv_path)
    gpx_path, gpx_df = _resolve_gpx(args, ts_info, csv_path)
    angle_window = _parse_window(args.angle_window, "--angle-window")
    force_window = _parse_window(args.force_window, "--force-window")

    preset = BIKE_PRESETS[args.bike]
    crr = preset["crr"] if args.crr is None else args.crr
    cda = preset["cda"] if args.cda is None else args.cda
    eta = preset["eta"] if args.eta is None else args.eta

    save_dir = None
    if args.save:
        save_dir = Path(args.save_dir) if args.save_dir else csv_path.parent

    show = not args.no_show

    if mode == "debug":
        res = analyze_debug(
            df,
            ts_info,
            gpx_df=gpx_df,
            mass_kg=args.mass,
            crr=crr,
            cda=cda,
            eta=eta,
            angle_window=angle_window,
            force_window=force_window,
        )
        print(format_debug_report(res, csv_path, gpx_path))
        plots_mod.plot_debug_dashboards(df, res, csv_path, gpx_path=gpx_path, save_dir=save_dir, show=show)
    else:
        res = analyze_cycling(df, ts_info, ftp=args.ftp, gpx_df=gpx_df, mass_kg=args.mass, crr=crr, cda=cda, eta=eta)
        print(format_cycling_report(res, csv_path, gpx_path))
        plots_mod.plot_cycling_dashboard(df, res, csv_path, gpx_path=gpx_path, save_dir=save_dir, show=show)


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="pm-analyze",
        description="Setup validation (debug CSV) and ride analysis (cycling CSV) for BikePowermeter.",
    )
    parser.add_argument("file", nargs="?", help="Path to CSV log file (defaults to latest in tools/logs/)")
    parser.add_argument("--dir", metavar="DIR", help="Analyze all CSV files in directory")
    parser.add_argument("--gpx", metavar="GPX", help="Explicit GPX track file for physics cross-check")
    parser.add_argument("--no-gpx", action="store_true", help="Disable automatic GPX matching")
    parser.add_argument("--bike", choices=sorted(BIKE_PRESETS.keys()), default="mtb", help="Physics model preset (default: mtb)")
    parser.add_argument("--mass", type=float, default=100.0, help="Total rider + bike mass in kg (default: 100.0)")
    parser.add_argument("--crr", type=float, default=None, help="Override rolling resistance coefficient")
    parser.add_argument("--cda", type=float, default=None, help="Override aerodynamic drag area [m^2]")
    parser.add_argument("--eta", type=float, default=None, help="Override drivetrain efficiency (0..1)")
    parser.add_argument(
        "--angle-window",
        metavar="START:END",
        default=None,
        help="Zoom window [s] for accAngle/crankAngle plot, e.g. 60:72 (default: auto 12 s)",
    )
    parser.add_argument(
        "--force-window",
        metavar="START:END",
        default=None,
        help="Zoom window [s] for HX711 force interpolation plot, e.g. 62:65 (default: auto 3 s)",
    )
    parser.add_argument("--ftp", type=float, default=250.0, help="FTP in watts for cycling power zones (default: 250)")
    parser.add_argument("--save", action="store_true", help="Save generated dashboards as PNG files")
    parser.add_argument("--save-dir", metavar="DIR", default=None, help="Output directory for --save PNGs")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive matplotlib windows")
    args = parser.parse_args()

    if args.no_show:
        matplotlib.use("Agg")
    from . import plots as plots_mod

    if args.dir:
        dir_path = Path(args.dir)
        csvs = sorted(dir_path.glob("*.csv"))
        if not csvs:
            print(f"No CSV files found in {dir_path}", file=sys.stderr)
            sys.exit(1)
        for csv_path in csvs:
            _analyze_one(csv_path, args, plots_mod)
    elif args.file:
        _analyze_one(Path(args.file), args, plots_mod)
    else:
        try:
            latest = find_latest_csv(DEFAULT_LOG_DIR)
        except FileNotFoundError as exc:
            print(exc, file=sys.stderr)
            sys.exit(1)
        print(f"Loading latest CSV: {latest}")
        _analyze_one(latest, args, plots_mod)


if __name__ == "__main__":
    main()
