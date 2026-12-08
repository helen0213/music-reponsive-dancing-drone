#!/usr/bin/env python3
"""Evaluate how well the dance hit the beats.

    python -m music_tools.sync_eval --log logs/show_X.csv --telemetry telemetry.csv [--value-col z] [-o report.json]

Inputs
------
player log   CSV written by player_node (wall_time_s, song_time_s, event, primitive, beat_s, detail).
             The ``cmd_sent`` rows give the beat each move was aimed at (``beat_s``, song clock)
             and, with song_time_s, the song clock's origin in wall time.
telemetry    CSV with a ``wall_time_s`` column and one signal column (``--value-col``) recorded on the
             same clock as the player log. The signal needs one peak per accent, e.g. altitude for
             bounces or speed magnitude. Motion events are the peaks of |value - median|.

Metrics (ms): per-move offset = motion event time - beat time (positive = late), their mean,
mean absolute error (MAE), standard deviation (jitter; population std), and hit rate = share of
beats whose offset is within +-100 ms. A beat with no motion event within MATCH_WINDOW_S counts
as a miss.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from typing import Dict, List, Sequence, Tuple

import numpy as np

HIT_TOL_S = 0.100
MATCH_WINDOW_S = 0.300


def compute_sync_metrics(
    beat_times: Sequence[float],
    motion_times: Sequence[float],
    hit_tol_s: float = HIT_TOL_S,
    match_window_s: float = MATCH_WINDOW_S,
) -> Dict:
    """Match each beat to its nearest unused motion event within ``match_window_s``."""
    beats = np.sort(np.asarray(beat_times, dtype=float))
    events = list(np.sort(np.asarray(motion_times, dtype=float)))
    offsets_ms: List[float] = []
    per_move: List[dict] = []
    for b in beats:
        if events:
            j = int(np.argmin(np.abs(np.asarray(events) - b)))
            if abs(events[j] - b) <= match_window_s:
                off = (events.pop(j) - b) * 1000.0
                offsets_ms.append(off)
                per_move.append({"beat_s": float(b), "offset_ms": off})
                continue
        per_move.append({"beat_s": float(b), "offset_ms": None})
    off = np.asarray(offsets_ms, dtype=float)
    n_hit = int(np.sum(np.abs(off) <= hit_tol_s * 1000.0 + 1e-9)) if len(off) else 0
    return {
        "n_beats": int(len(beats)),
        "n_matched": int(len(off)),
        "mean_offset_ms": float(off.mean()) if len(off) else None,
        "mean_abs_error_ms": float(np.abs(off).mean()) if len(off) else None,
        "std_ms": float(off.std()) if len(off) else None,
        "hit_rate": (n_hit / len(beats)) if len(beats) else None,
        "per_move": per_move,
    }


def detect_motion_events(
    times: Sequence[float], values: Sequence[float], min_prominence: float = 0.03, min_separation_s: float = 0.3
) -> np.ndarray:
    """Times of peaks of |value - median| (e.g. altitude excursions)."""
    from scipy.signal import find_peaks

    t = np.asarray(times, dtype=float)
    if len(t) < 3:
        return np.array([])
    v = np.abs(np.asarray(values, dtype=float) - np.median(values))
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        raise ValueError("telemetry timestamps must advance")
    idx, _ = find_peaks(v, prominence=min_prominence, distance=max(1, int(min_separation_s / dt)))
    return t[idx]


def load_player_log(path) -> Tuple[float, List[float]]:
    """(song clock origin in wall time, beat targets of the non-hover commands)."""
    beats: List[float] = []
    planned = []
    t0_wall = None
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if row["event"] == "start":
                t0_wall = float(row["wall_time_s"]) - float(row["song_time_s"])
            if row["event"] == "beat_target":
                planned.append(float(row["beat_s"]))
            if row["event"] == "cmd_sent":
                if t0_wall is None and row["song_time_s"]:
                    t0_wall = float(row["wall_time_s"]) - float(row["song_time_s"])
                if row["primitive"] != "hover" and row["beat_s"]:
                    beats.append(float(row["beat_s"]))
    if t0_wall is None:
        raise ValueError("no cmd_sent rows in the player log")
    return t0_wall, planned or beats


def load_telemetry(path, value_col: str, t0_wall=None) -> Tuple[np.ndarray, np.ndarray]:
    wall, val = [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if not row.get(value_col) or not np.isfinite(float(row[value_col])):
                continue
            if t0_wall is not None and "song_time_s" in row:
                if not row["song_time_s"]:
                    continue
                wall.append(float(row["song_time_s"]))
            else:
                stamp = float(row["wall_time_s"])
                wall.append(stamp if t0_wall is None else stamp - t0_wall)
            val.append(float(row[value_col]))
    return np.asarray(wall), np.asarray(val)


def score_vertical_moves(rows, targets, telemetry, origin, prominence):
    """Attribute physical accents to executed moves, including peaks outside the match window."""
    from scipy.signal import find_peaks

    signals = {p: load_telemetry(telemetry, col, origin)
               for p, col in (("bounce", "z"), ("spin", "yaw_rad")) if any(m["primitive"] == p for m in targets)}
    sends = {(r["primitive"], round(float(r["beat_s"]), 4)): r for r in rows
             if r["event"] == "cmd_sent" and r["beat_s"]}
    # Jobs execute FIFO. If an event is missing, identical primitives cannot be
    # reliably paired by ordinal; report that axis as ambiguous.
    starts = {}
    for prim in signals:
        commands = [r for r in sends.values() if r["primitive"] == prim]
        events = [r for r in rows if r["event"] == "motion:motion_start" and r["primitive"] == prim]
        if len(commands) == len(events):
            for cmd, event in zip(commands, events):
                starts[(prim, round(float(cmd["beat_s"]), 4))] = event

    details = []
    offsets = []
    hits = 0
    for target in targets:
        prim, beat = target["primitive"], target["t_peak"]
        key = prim, round(beat, 4)
        entry = dict(primitive=prim, beat_s=beat, offset_ms=None)
        details.append(entry)
        if key not in sends:
            entry["status"] = "command_not_sent"
            continue
        sent = float(sends[key]["song_time_s"])
        entry["sent_s"] = sent
        if key not in starts:
            entry["status"] = "missing_or_ambiguous_motion_start"
            continue
        event = json.loads(starts[key]["detail"])
        start = event["wall_time_s"] - origin
        entry.update(start_s=start, send_to_start_ms=1000 * (start - sent))
        t, value = signals[prim]
        mask = (t >= start) & (t <= start + event["duration_s"])
        ts, v = t[mask], value[mask]
        if len(ts) < 3:
            entry["status"] = "missing_telemetry"
            continue
        if prim == "bounce":
            directed = np.sign(target["params"]["dz"]) * v
            peaks, props = find_peaks(directed, prominence=prominence)
            if not len(peaks):
                entry["status"] = "no_directional_peak"
                continue
            accent = ts[peaks[np.argmax(props["prominences"])]]
        else:
            angle = np.deg2rad(target["params"]["angle_deg"])
            # Interpolate the measured heading at the start and unwrap across ±pi.
            before = np.flatnonzero(t <= start)
            if not len(before) or start - t[before[-1]] > 0.3 or np.any(np.diff(ts) > 0.3):
                entry["status"] = "missing_yaw_coverage"
                continue
            headings = np.unwrap(np.r_[value[before[-1]], v])
            baseline = np.interp(start, [t[before[-1]], ts[0]], headings[:2])
            progress = (headings[1:] - baseline) * np.sign(angle)
            threshold = abs(angle) / 2
            tt, progress = np.r_[start, ts], np.r_[0., progress]
            crossing = np.flatnonzero((progress[:-1] < threshold) & (progress[1:] >= threshold))
            if not len(crossing):
                entry["status"] = "half_turn_not_reached"
                continue
            j = crossing[0]
            accent = np.interp(threshold, progress[j:j+2], tt[j:j+2])
        offset = float(accent - beat)
        entry.update(accent_s=float(accent), observed_offset_ms=1000 * offset)
        if abs(offset) > MATCH_WINDOW_S:
            entry["status"] = "outside_match_window"
            continue
        offsets.append(1000 * offset)
        entry["offset_ms"] = 1000 * offset
        hit = abs(offset) <= HIT_TOL_S + 1e-12
        hits += int(hit)
        entry["status"] = "hit" if hit else "matched_outside_hit_window"
    return dict(n_beats=len(details), n_matched=len(offsets),
                mean_offset_ms=float(np.mean(offsets)) if offsets else None,
                mean_abs_error_ms=float(np.mean(np.abs(offsets))) if offsets else None,
                std_ms=float(np.std(offsets)) if offsets else None,
                hit_rate=hits / len(details) if details else None, per_move=details)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Beat/motion synchronisation metrics")
    ap.add_argument("--log", required=True, help="player log CSV")
    ap.add_argument("--telemetry", required=True, help="telemetry CSV (wall_time_s + signal column)")
    ap.add_argument("--schedule", help="Executed vertical schedule for older player logs without beat metadata")
    ap.add_argument("--value-col", default="z")
    ap.add_argument("--min-prominence", type=float, default=0.03)
    ap.add_argument("-o", "--out", default=None, help="write the full report (with per-move offsets) as JSON")
    args = ap.parse_args(argv)

    t0_wall, beats = load_player_log(args.log)
    with open(args.log, newline="") as f:
        rows = list(csv.DictReader(f))
    targets = [dict(primitive=r["primitive"], t_peak=float(r["beat_s"]), **json.loads(r["detail"]))
               for r in rows if r["event"] == "beat_target" and r["detail"]]
    if args.schedule:
        with open(args.schedule) as f:
            targets = [m for m in json.load(f) if m["primitive"] != "hover"]
        if [round(m["t_peak"], 4) for m in targets] != [round(b, 4) for b in beats]:
            ap.error("schedule accents do not agree with the player log")
    if targets and args.value_col == "z":
        if any(m["primitive"] not in ("spin", "bounce") for m in targets):
            ap.error("per-move scoring requires a bounce/spin schedule; horizontal accents need XY telemetry")
        report = score_vertical_moves(rows, targets, args.telemetry, t0_wall, args.min_prominence)
    else:
        times, val = load_telemetry(args.telemetry, args.value_col, t0_wall)
        if len(times) < 3:
            ap.error("fewer than three telemetry samples available for this show")
        if beats:
            # Exclude takeoff, landing and idle logging from the baseline estimate.
            window = (times >= min(beats) - 1.0) & (times <= max(beats) + 1.0)
            times, val = times[window], val[window]
            if len(times) < 3:
                ap.error("no usable telemetry around the scheduled accents")
        events = detect_motion_events(times, val, args.min_prominence)
        report = compute_sync_metrics(beats, events)
    summary = {k: v for k, v in report.items() if k != "per_move"}
    print(json.dumps(summary, indent=2))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(report, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
