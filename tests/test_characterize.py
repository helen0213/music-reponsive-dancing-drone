"""Track A item 4: metrics, parameter sheet, config update, runner plan."""

import math
import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from drone_primitives.characterize import (
    PLAN,
    RunMetrics,
    Trace,
    TraceRecorder,
    apply_sheet,
    build_sheet,
    min_duration,
    model_trial,
    run_metrics,
    sheet_markdown,
)
from drone_primitives.sim_runner import run_sequence, sweep_sequence
from drone_primitives.trajectory import Limits

REPO = Path(__file__).resolve().parents[1]


def _synthetic(name, params, duration, lag=0.1, gain=1.0):
    """Measured = reference delayed by ``lag`` and scaled by ``gain``."""
    from drone_primitives.primitives import build_motion

    m = build_motion(name, params, duration)
    rec = TraceRecorder({"primitive": name, "params": params, "duration": duration, "run": 0, "source": "test"})
    for t in np.arange(-1.0, duration + 2.0, 0.05):
        off, yaw = m.sample(t)
        moff, myaw = m.sample(t - lag)
        rec.add(t, [0, 0, 0.7] + off, yaw, 0.7 + gain * moff[2], gain * myaw, (gain * moff[:2]), 0.7, 0.0, 0.0)
    return rec.trace()


def test_metrics_recover_known_lag_and_gain():
    m = run_metrics(_synthetic("bounce", {"dz": 0.15}, 2.0, lag=0.2, gain=1.1))
    assert m.accent_lag_ms == pytest.approx(200, abs=30)
    assert m.onset_ms == pytest.approx(200, abs=30)
    assert m.amp_ratio == pytest.approx(1.1, abs=0.01)
    assert m.shape_err < 0.01  # shape is right once the lag is removed


@pytest.mark.parametrize("name,params", [("yaw", {"angle_deg": 90}), ("translate", {"dx": 0.3}), ("ascend", {"dz": 0.2})])
def test_one_way_accent_is_half_way(name, params):
    m = run_metrics(_synthetic(name, params, 2.0, lag=0.15))
    assert m.accent_lag_ms == pytest.approx(150, abs=20)
    assert m.amp_ratio == pytest.approx(1.0, abs=0.02)
    assert m.passes()


def test_missing_axis_gives_none():
    tr = _synthetic("side_step", {"dy": 0.2}, 2.0)
    tr.data["x"][:] = np.nan
    tr.data["y"][:] = np.nan
    assert run_metrics(tr) is None
    sheet = build_sheet([tr])
    assert "no measurement" in sheet["primitives"]["side_step"]["status"]


def test_trace_round_trip(tmp_path):
    tr = _synthetic("bounce", {"dz": 0.1}, 1.0)
    tr.data["x"][:] = np.nan
    tr.write(tmp_path / "t.csv")
    back = Trace.read(tmp_path / "t.csv")
    assert back.meta == tr.meta
    assert np.allclose(back.data["z"], tr.data["z"], atol=1e-5)
    assert np.isnan(back.data["x"]).all()


def _rm(d, ok):
    return RunMetrics("bounce", d, 0.1, 0, 0, 1.0 if ok else 2.0, 0, 0, 0, False, "m")


def test_min_duration_needs_every_longer_duration_to_pass():
    ms = [_rm(0.5, False), _rm(0.75, True), _rm(1.0, False), _rm(1.25, True), _rm(2.0, True)]
    assert min_duration(ms) == 1.25
    assert min_duration([_rm(1.0, False)]) is None


def test_model_trials_are_sane():
    hover = run_metrics(model_trial("hover", {}, 4.0))
    assert hover.rms_err < 0.01
    b = run_metrics(model_trial("bounce", {"dz": 0.15}, 2.0))
    assert 0 < b.accent_lag_ms < 300
    assert b.passes()
    y = run_metrics(model_trial("yaw", {"angle_deg": 90}, 2.0))
    assert y.amp_ratio == pytest.approx(1.0, abs=0.05) and y.final_err < math.radians(2)


def test_repeats_group_by_commanded_duration():
    # The sim logs a 2 s move as 1.95 s or 2.0 s (one control tick of jitter)
    traces = [model_trial("bounce", {"dz": 0.15}, 2.0, run=r) for r in range(3)]
    for tr, measured in zip(traces, (1.95, 2.0, 1.95)):
        tr.meta.update(duration=measured, commanded_duration=2.0)
    b = build_sheet(traces, source="unit test")["primitives"]["bounce"]
    assert b["runs"] == 3 and b["test_duration_s"] == 2.0


def test_model_sheet_and_apply(tmp_path):
    traces = [model_trial("bounce", {"dz": 0.15}, d, run=r) for d, r in [(2.0, 0), (2.0, 1), (0.5, 0), (1.0, 0), (3.0, 0)]]
    sheet = build_sheet(traces, source="unit test")
    b = sheet["primitives"]["bounce"]
    assert b["runs"] == 2 and b["response_ms"] is not None and b["min_duration_s"] in (1.0, 2.0)
    assert "| bounce |" in sheet_markdown(sheet)
    yaml.safe_dump(sheet)  # plain types only

    cfg = tmp_path / "config"
    shutil.copytree(REPO / "assets/config", cfg)
    before = yaml.safe_load((cfg / "latency.yaml").read_text())
    changed = apply_sheet(sheet, cfg)
    assert len(changed) == 2
    lat = yaml.safe_load((cfg / "latency.yaml").read_text())
    lim = yaml.safe_load((cfg / "limits.yaml").read_text())
    assert lat["response_ms"]["bounce"] == b["response_ms"]
    assert lat["response_ms"]["spin"] == before["response_ms"]["spin"]  # not in the sheet: untouched
    assert lim["min_duration_s"]["bounce"] == b["min_duration_s"]
    assert lim["max_velocity_mps"] == 0.5  # other sections untouched
    Limits.from_yaml(cfg / "limits.yaml")  # still loads


def test_runner_plan_stays_in_envelope():
    """Replaying each step's net offset from sim_runner's default 0.8 m hover stays inside limits.yaml."""
    from drone_primitives.primitives import build_motion

    lim = Limits.from_yaml(REPO / "assets/config/limits.yaml")
    for seq in (run_sequence() * 2, sweep_sequence()):
        pos = np.array([0.0, 0.0, 0.8])
        for name, params, duration, _ in seq:
            m = build_motion(name, params, duration)
            pk = m.peaks()
            assert pos[2] + pk.offset_min[2] >= lim.altitude_min - 1e-9, (name, params)
            assert pos[2] + pk.offset_max[2] <= lim.altitude_max + 1e-9, (name, params)
            assert np.all(np.abs(pos[:2] + pk.offset_max[:2]) <= 1.0) and np.all(np.abs(pos[:2] + pk.offset_min[:2]) <= 1.0)
            pos = pos + m.final_offset[0]
        assert np.allclose(pos, [0, 0, 0.8], atol=1e-9)  # comes back where it started


def test_runner_scores_ten_runs_of_each_primitive():
    seq = run_sequence() * 10
    for name in PLAN:
        assert sum(1 for s in seq if s[0] == name and s[3]) == 10


def test_base_durations_respect_limits():
    from drone_primitives.primitives import build_motion
    from drone_primitives.trajectory import time_scale_for_limits

    lim = Limits.from_yaml(REPO / "assets/config/limits.yaml")
    for name, (params, durations) in PLAN.items():
        pk = build_motion(name, params, durations[0]).peaks()
        assert time_scale_for_limits(pk.velocity, pk.acceleration, pk.yaw_rate_dps, lim) <= 1.0 + 1e-6, name


def test_runner_cuts_the_move_out_of_the_state_stream():
    """sim_runner.Runner.trace: slice primitives/state around the move after sent_t."""
    from types import SimpleNamespace

    from drone_primitives.sim_runner import Runner

    states = []
    for k in range(200):  # 10 s at 20 Hz: hover, a 2 s bounce from t=3, hover
        t = 1000.0 + k * 0.05
        prim = "bounce" if 3.0 <= t - 1000.0 <= 5.0 else None
        z = 0.7 + (0.1 if prim else 0.0)
        states.append((t, {"t": t, "primitive": prim, "ref": [0, 0, z, 0.0], "z": z - 0.01,
                           "yaw_rel": 0.0, "xy": None, "thrust": 0.7, "roll": 0.0, "pitch": 0.0}))
    r = Runner.__new__(Runner)
    r.states, r.args = states, SimpleNamespace()
    tr = r.trace("bounce", {"dz": 0.1}, 2.0, run=3, sent_t=1002.0, source="test")
    assert tr.meta["run"] == 3 and tr.meta["duration"] == pytest.approx(2.0, abs=0.06)
    assert tr.data["t"][0] == pytest.approx(-1.0, abs=0.06) and tr.data["t"][-1] == pytest.approx(4.0, abs=0.06)
    assert np.isnan(tr.data["x"]).all() and tr.data["z"][0] == pytest.approx(0.69)
    assert r.trace("spin", {}, 2.0, 0, 1002.0, "test") is None


def test_trace_filenames_have_no_dots_but_the_extension():
    from drone_primitives.characterize import trace_filename

    assert trace_filename("bounce", {"dz": 0.15}, 2.0, 3) == "bounce_dz0p15_2000ms_run03.csv"
    assert trace_filename("yaw", {"angle_deg": -90.0}, 0.75, 0, 12) == "yaw_angle_degm90_750ms_run00_012.csv"
    assert trace_filename("hover", {}, 4.0, 0).count(".") == 1
