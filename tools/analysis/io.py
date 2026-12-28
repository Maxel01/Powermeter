"""CSV and GPX loading, timestamp sanitization, and automatic track matching."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

DEFAULT_LOG_DIR = Path(__file__).resolve().parents[1] / "logs"
EARTH_RADIUS_M = 6371000.0
MIN_GPX_OVERLAP_S = 15.0


def detect_mode(df: pd.DataFrame, path: Path) -> str:
    """Detect 'debug' or 'cycling' mode from CSV columns or filename."""
    if {"powerInstant", "crankAngle"}.issubset(df.columns):
        return "debug"
    return "debug" if "debug" in path.name.lower() else "cycling"


def _sanitize_timestamps(ts_raw: np.ndarray) -> np.ndarray:
    """Rebuild a monotonic timeline per continuous segment (split at dt > 1.0 s)."""
    n = len(ts_raw)
    if n <= 1:
        return ts_raw.copy()

    dt_raw = np.diff(ts_raw)
    split_indices = np.where(dt_raw > 1.0)[0] + 1
    boundaries = np.concatenate(([0], split_indices, [n]))

    out = np.empty(n, dtype=np.float64)
    for start, end in zip(boundaries[:-1], boundaries[1:]):
        count = end - start
        if count == 1:
            out[start] = ts_raw[start]
        else:
            t_start = float(ts_raw[start])
            t_end = float(ts_raw[end - 1])
            if t_end <= t_start:
                t_end = t_start + (count - 1) * 0.01
            out[start:end] = np.linspace(t_start, t_end, count)
    return out


def load_csv(path: Path) -> tuple[pd.DataFrame, dict]:
    """Load a powermeter CSV, inspect raw timestamp health, and sanitize if needed."""
    df = pd.read_csv(path)
    if "timestamp" not in df.columns:
        raise ValueError(f"Missing 'timestamp' column in {path}")
    if df.empty:
        raise ValueError(f"CSV file is empty: {path}")

    ts_raw = pd.to_numeric(df["timestamp"]).to_numpy(dtype=np.float64)
    df["timestamp_raw"] = ts_raw

    dt_raw = np.diff(ts_raw) if len(ts_raw) > 1 else np.array([], dtype=np.float64)
    n_rows = len(df)
    raw_duration_s = float(ts_raw[-1] - ts_raw[0]) if n_rows > 1 else 0.0
    raw_rate_hz = (n_rows - 1) / raw_duration_s if raw_duration_s > 0 else 0.0

    neg_dt_count = int(np.sum(dt_raw < 0.0))
    zero_dt_count = int(np.sum(dt_raw == 0.0))
    gaps_gt_100ms = int(np.sum(dt_raw > 0.1))
    gaps_gt_1s = int(np.sum(dt_raw > 1.0))

    if neg_dt_count > 0:
        ts_clean = _sanitize_timestamps(ts_raw)
        sanitized = True
    else:
        ts_clean = ts_raw.copy()
        sanitized = False

    df["timestamp_clean"] = ts_clean
    df["time_s"] = ts_clean - ts_clean[0]

    clean_duration_s = float(ts_clean[-1] - ts_clean[0]) if n_rows > 1 else 0.0
    nominal_hz = (n_rows - 1) / clean_duration_s if clean_duration_s > 0 else 0.0

    ts_info = {
        "n_rows": n_rows,
        "start_ts": float(ts_clean[0]),
        "end_ts": float(ts_clean[-1]),
        "raw_duration_s": raw_duration_s,
        "duration_s": clean_duration_s,
        "raw_rate_hz": raw_rate_hz,
        "nominal_hz": nominal_hz,
        "neg_dt_count": neg_dt_count,
        "zero_dt_count": zero_dt_count,
        "min_dt_ms": float(np.min(dt_raw) * 1000.0) if len(dt_raw) > 0 else 0.0,
        "max_dt_s": float(np.max(dt_raw)) if len(dt_raw) > 0 else 0.0,
        "dt_p50_ms": float(np.median(dt_raw) * 1000.0) if len(dt_raw) > 0 else 0.0,
        "dt_p95_ms": float(np.percentile(dt_raw, 95) * 1000.0) if len(dt_raw) > 0 else 0.0,
        "gaps_gt_100ms": gaps_gt_100ms,
        "gaps_gt_1s": gaps_gt_1s,
        "timestamps_sanitized": sanitized,
        "raw_dt_ms": dt_raw * 1000.0,
    }
    return df, ts_info


def _parse_gpx_time(text: str) -> float:
    return datetime.fromisoformat(text.strip().replace("Z", "+00:00")).timestamp()


def load_gpx(path: Path) -> pd.DataFrame:
    """Load a GPX 1.1 track and compute distance, speed, and smoothed gradients."""
    tree = ET.parse(path)
    root = tree.getroot()

    trkpts = root.findall(".//{http://www.topografix.com/GPX/1/1}trkpt")
    ns_prefix = "{http://www.topografix.com/GPX/1/1}"
    if not trkpts:
        trkpts = root.findall(".//trkpt")
        ns_prefix = ""

    rows = []
    for pt in trkpts:
        time_el = pt.find(f"{ns_prefix}time")
        if time_el is None or not time_el.text:
            continue
        ele_el = pt.find(f"{ns_prefix}ele")
        ele = float(ele_el.text) if ele_el is not None and ele_el.text else np.nan
        rows.append(
            (
                _parse_gpx_time(time_el.text),
                float(pt.attrib["lat"]),
                float(pt.attrib["lon"]),
                ele,
            )
        )

    if len(rows) < 2:
        raise ValueError(f"GPX file contains fewer than 2 timestamped trackpoints: {path}")

    gpx = pd.DataFrame(rows, columns=["ts", "lat", "lon", "ele"]).sort_values("ts").reset_index(drop=True)

    lat_r = np.radians(gpx["lat"].to_numpy(dtype=np.float64))
    lon_r = np.radians(gpx["lon"].to_numpy(dtype=np.float64))
    dlat = np.diff(lat_r, prepend=lat_r[0])
    dlon = np.diff(lon_r, prepend=lon_r[0])
    lat_prev = np.roll(lat_r, 1)
    lat_prev[0] = lat_r[0]
    a = np.sin(dlat * 0.5) ** 2 + np.cos(lat_r) * np.cos(lat_prev) * np.sin(dlon * 0.5) ** 2
    a[0] = 0.0
    dist_step = 2.0 * EARTH_RADIUS_M * np.arcsin(np.sqrt(np.clip(a, 0.0, 1.0)))

    ts = gpx["ts"].to_numpy(dtype=np.float64)
    dt = np.diff(ts, prepend=ts[0])
    dt[0] = np.nan
    v_ms = np.where(dt > 0.0, dist_step / dt, 0.0)
    v_ms[0] = 0.0

    gpx["dist_step"] = dist_step
    gpx["dist_m"] = np.cumsum(dist_step)
    gpx["v_ms"] = v_ms
    gpx["v_kmh"] = v_ms * 3.6
    gpx["ele_s"] = gpx["ele"].interpolate(limit_direction="both").rolling(5, center=True, min_periods=1).mean()
    gpx["v_s"] = gpx["v_ms"].rolling(3, center=True, min_periods=1).mean()
    gpx["dv_dt"] = np.gradient(gpx["v_s"].to_numpy(), ts)
    gpx["dh_dt"] = np.gradient(gpx["ele_s"].to_numpy(), ts)
    gpx["grade_pct"] = np.where(gpx["v_s"] > 1.0, (gpx["dh_dt"] / gpx["v_s"]) * 100.0, 0.0)
    return gpx


def _gpx_time_bounds(path: Path) -> tuple[float, float] | None:
    try:
        tree = ET.parse(path)
        root = tree.getroot()
        ns_prefix = "{http://www.topografix.com/GPX/1/1}"
        times = root.findall(f".//{ns_prefix}trkpt/{ns_prefix}time")
        if not times:
            times = root.findall(".//trkpt/time")
        vals = [_parse_gpx_time(el.text) for el in times if el.text]
        if len(vals) < 2:
            return None
        return min(vals), max(vals)
    except Exception:
        return None


def find_matching_gpx(
    csv_start_ts: float,
    csv_end_ts: float,
    search_dir: Path = DEFAULT_LOG_DIR,
    min_overlap_s: float = MIN_GPX_OVERLAP_S,
) -> Path | None:
    """Return the GPX track in search_dir with the largest temporal overlap >= min_overlap_s."""
    if not search_dir.is_dir():
        return None

    best_path: Path | None = None
    best_overlap = 0.0
    for gpx_path in sorted(search_dir.glob("*.gpx")):
        bounds = _gpx_time_bounds(gpx_path)
        if bounds is None:
            continue
        g_start, g_end = bounds
        overlap = min(csv_end_ts, g_end) - max(csv_start_ts, g_start)
        if overlap >= min_overlap_s and overlap > best_overlap:
            best_overlap = overlap
            best_path = gpx_path
    return best_path


def find_latest_csv(log_dir: Path = DEFAULT_LOG_DIR) -> Path:
    """Return the latest CSV file (sorted by filename) inside log_dir."""
    if not log_dir.is_dir():
        raise FileNotFoundError(f"Log directory not found: {log_dir}")
    csvs = sorted(log_dir.glob("*.csv"))
    if not csvs:
        raise FileNotFoundError(f"No CSV files found in {log_dir}")
    return csvs[-1]
