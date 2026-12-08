"""Regression tests for scoring a directed accent on the correct measured axis."""
import csv
import json

import numpy as np
import pytest

from music_tools.sync_eval import score_vertical_moves


@pytest.mark.parametrize("angle", [90, -90])
def test_spin_crosses_half_angle_across_wrap(tmp_path, angle):
    path = tmp_path / "telemetry.csv"
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["wall_time_s", "song_time_s", "z", "yaw_rad"])
        for t in np.arange(-0.1, 2.11, 0.05):
            yaw = np.deg2rad(np.sign(angle) * 175 + angle * np.clip(t / 2, 0, 1))
            writer.writerow([100 + t, t, "", np.arctan2(np.sin(yaw), np.cos(yaw))])
    target = {"primitive": "spin", "t_peak": 1., "params": {"angle_deg": angle}}
    rows = [{"event": "cmd_sent", "primitive": "spin", "beat_s": "1", "song_time_s": "-0.05"},
            {"event": "motion:motion_start", "primitive": "spin",
             "detail": json.dumps({"duration_s": 2, "wall_time_s": 100})}]
    result = score_vertical_moves(rows, [target], path, 100, 0.03)
    assert result["hit_rate"] == 1
    assert result["per_move"][0]["send_to_start_ms"] == pytest.approx(50)
    assert result["per_move"][0]["offset_ms"] == pytest.approx(0, abs=1e-8)


def test_late_dip_is_reported_and_still_misses(tmp_path):
    path = tmp_path / "telemetry.csv"
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["wall_time_s", "song_time_s", "z"])
        for t in np.arange(0, 2.01, 0.02):
            writer.writerow([100 + t, t, 0.7 - 0.15 * np.exp(-((t - 1.6) / 0.2)**2)])
    target = {"primitive": "bounce", "t_peak": 1., "params": {"dz": -0.15}}
    rows = [{"event": "cmd_sent", "primitive": "bounce", "beat_s": "1", "song_time_s": "0"},
            {"event": "motion:motion_start", "primitive": "bounce",
             "detail": json.dumps({"duration_s": 2, "wall_time_s": 100})}]
    result = score_vertical_moves(rows, [target], path, 100, 0.03)
    assert result["n_matched"] == 0
    assert result["per_move"][0]["observed_offset_ms"] == pytest.approx(600)
    assert result["per_move"][0]["status"] == "outside_match_window"
