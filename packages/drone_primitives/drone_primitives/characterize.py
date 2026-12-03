"""Track A, item 4: measure the primitives and fill the parameter sheet.

Pure Python + numpy (no ROS). Two sources of traces, one analysis:

* ``model``   fly every primitive on the calibrated offline model
              (vehicle_model.SimDrone + flight_control.FlightController).
* ``analyze`` read traces recorded on the virtual or physical drone by
              ``drone_primitives.sim_runner`` (same CSV format).

Both write ``parameter_sheet.yaml`` + ``parameter_sheet.md`` and can copy the
results into assets/config (``--apply``): ``response_ms`` in latency.yaml and
``min_duration_s`` in limits.yaml.

Trace CSV: a first line ``# {json metadata}`` (primitive, params, duration,
run, source), then columns ``t`` (s since the command started executing),
``x_ref y_ref z_ref yaw_ref_deg`` and measured ``x y z yaw_deg`` (x, y empty
when there is no horizontal measurement), ``thrust roll_deg pitch_deg``.

Metrics, per run (the *axis* is z, yaw or horizontal, see ``AXIS``):
  amplitude      largest commanded excursion from the start value
  onset_ms       delay from the reference to the measurement crossing 10 % of
                 the amplitude (command -> visible motion)
  accent_lag_ms  delay of the move's accent: time of the largest excursion for
                 out-and-back moves (bounce apex), 50 % crossing for one-way
                 moves, best cross-correlation shift for the circle. This is
                 the number the player needs (latency.yaml response_ms).
  amp_ratio      achieved / commanded excursion (1 = exact, >1 overshoot)
  rms_err        tracking error during the move and 1 s after (same units)
  shape_err      the same after removing accent_lag (shape fidelity)
  final_err      |measured - reference| averaged over the last 0.5 s
Minimum duration: the shortest duration in the sweep from which on every
longer duration passes ``0.8 <= amp_ratio <= 1.25`` and
``shape_err <= 0.25 * amplitude`` with no thrust or tilt saturation.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence

import numpy as np
import yaml

from .flight_control import FlightController, FlightGains, Reference, wrap_angle
from .primitives import build_motion, motion_reference
from .vehicle_model import ModelParams, SimDrone

COLUMNS = ["t", "x_ref", "y_ref", "z_ref", "yaw_ref_deg", "x", "y", "z", "yaw_deg", "thrust", "roll_deg", "pitch_deg"]

# Which signal each primitive is judged on.
AXIS = {
    "hover": "z",
    "ascend": "z",
    "descend": "z",
    "bounce": "z",
    "yaw": "yaw",
    "spin": "yaw",
    "translate": "xy",
    "side_step": "xy",
    "circle": "xy",
}
OUT_AND_BACK = {"bounce", "side_step"}
ONE_WAY = {"ascend", "descend", "translate", "yaw", "spin"}

# Default test plan: (params, durations). The first duration is the one used
# for the repeated runs; it respects the placeholder limits.yaml (1 m/s^2,
# 0.5 m/s, 90 deg/s) at these amplitudes, which are mid-range for the
# choreographer. The others are a sweep down to (and past) what the drone can
# follow, for the minimum duration.
PLAN = {
    "hover": ({}, [4.0]),
    "ascend": ({"dz": 0.2}, [2.0, 0.6, 0.8, 1.0, 1.25, 1.5, 3.0]),
    "descend": ({"dz": 0.2}, [2.0, 0.6, 0.8, 1.0, 1.25, 1.5, 3.0]),
    "bounce": ({"dz": 0.15}, [2.0, 0.5, 0.75, 1.0, 1.25, 1.5, 3.0]),
    "yaw": ({"angle_deg": 90.0}, [2.0, 0.5, 0.75, 1.0, 1.5, 3.0]),
    "spin": ({"angle_deg": 180.0}, [4.0, 1.0, 1.5, 2.0, 3.0, 5.0]),
    "translate": ({"dx": 0.3}, [2.0, 0.75, 1.0, 1.25, 1.5, 3.0]),
    "side_step": ({"dy": 0.2}, [2.5, 1.0, 1.25, 1.5, 2.0, 3.0]),
    "circle": ({"radius": 0.2}, [6.0, 3.0, 4.0, 5.0, 8.0]),
}

HOLD_BEFORE = 1.0  # s of hover recorded before each move
HOLD_AFTER = 2.0  # s recorded after it
NOISE_FLOOR = {"z": 0.01, "yaw": math.radians(2.0), "xy": 0.01}


# --------------------------------------------------------------------------- #
# Traces
# --------------------------------------------------------------------------- #
@dataclass
class Trace:
    meta: dict
    data: Dict[str, np.ndarray]

    @property
    def primitive(self) -> str:
        return self.meta["primitive"]

    @property
    def duration(self) -> float:
        return float(self.meta["duration"])

    @property
    def nominal_duration(self) -> float:
        """The duration that was asked for. Repeats are grouped by it: the measured
        duration jitters by a control tick (2.0 s is logged as 1.95 s or 2.0 s)."""
        return float(self.meta.get("commanded_duration", self.meta["duration"]))

    def write(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            f.write("# " + json.dumps(self.meta) + "\n")
            w = csv.writer(f)
            w.writerow(COLUMNS)
            n = len(self.data["t"])
            for i in range(n):
                row = []
                for c in COLUMNS:
                    v = self.data.get(c)
                    row.append("" if v is None or not np.isfinite(v[i]) else f"{v[i]:.5f}")
                w.writerow(row)

    @classmethod
    def read(cls, path: Path) -> "Trace":
        with open(path) as f:
            first = f.readline()
            if not first.startswith("#"):
                raise ValueError(f"{path}: missing '# {{json}}' metadata line")
            meta = json.loads(first[1:])
            rows = list(csv.DictReader(f))
        data = {c: np.array([float(r[c]) if r.get(c) not in (None, "") else np.nan for r in rows]) for c in COLUMNS}
        return cls(meta, data)


def trace_filename(name: str, params: dict, duration: float, run: int, index: Optional[int] = None) -> str:
    """Trace CSV name without dots except the extension, e.g.
    ``bounce_dz0p15_2000ms_run00.csv`` (decimal points become 'p')."""
    tag = "_".join(f"{k}{v:g}".replace(".", "p").replace("-", "m") for k, v in (params or {}).items()) or "default"
    stem = f"{name}_{tag}_{round(duration * 1000)}ms_run{run:02d}"
    return f"{stem}_{index:03d}.csv" if index is not None else f"{stem}.csv"


class TraceRecorder:
    """Accumulates samples into a :class:`Trace` (used by the model and sim runners)."""

    def __init__(self, meta: dict):
        self.meta = meta
        self.rows: List[List[float]] = []

    def add(self, t, ref_pos, ref_yaw, z, yaw=None, xy=None, thrust=np.nan, roll=np.nan, pitch=np.nan):
        nan = float("nan")
        self.rows.append(
            [
                t,
                ref_pos[0],
                ref_pos[1],
                ref_pos[2],
                math.degrees(ref_yaw),
                xy[0] if xy is not None else nan,
                xy[1] if xy is not None else nan,
                z if z is not None else nan,
                math.degrees(yaw) if yaw is not None else nan,
                thrust,
                math.degrees(roll) if np.isfinite(roll) else nan,
                math.degrees(pitch) if np.isfinite(pitch) else nan,
            ]
        )

    def trace(self) -> Trace:
        arr = np.array(self.rows, dtype=float) if self.rows else np.zeros((0, len(COLUMNS)))
        return Trace(self.meta, {c: arr[:, i] for i, c in enumerate(COLUMNS)})


# --------------------------------------------------------------------------- #
# Metrics
# --------------------------------------------------------------------------- #
def _signals(tr: Trace):
    """(t, ref, meas) for the primitive's axis; horizontal is projected onto
    the commanded direction of largest excursion. Units: m or rad."""
    d, axis = tr.data, AXIS[tr.primitive]
    t = d["t"]
    if axis == "z":
        return t, d["z_ref"], d["z"]
    if axis == "yaw":
        ref = np.unwrap(np.radians(d["yaw_ref_deg"]))
        meas = np.radians(d["yaw_deg"])
        ok = np.isfinite(meas)
        if ok.any():
            meas[ok] = np.unwrap(meas[ok])
            # align the unwrap branch with the reference at the start
            k = np.argmax(ok)
            meas[ok] += 2 * math.pi * round((ref[k] - meas[k]) / (2 * math.pi))
        return t, ref, meas
    ref_xy = np.stack([d["x_ref"], d["y_ref"]], axis=1)
    meas_xy = np.stack([d["x"], d["y"]], axis=1)
    rel = ref_xy - ref_xy[0]
    k = int(np.argmax(np.linalg.norm(rel, axis=1)))
    u = rel[k] / (np.linalg.norm(rel[k]) or 1.0)
    return t, ref_xy @ u, meas_xy @ u


def _crossing(t, x, level) -> float:
    """First time |x| reaches ``level`` (linear interpolation), nan if never."""
    a = np.abs(x)
    idx = np.nonzero(a >= level)[0]
    if len(idx) == 0:
        return float("nan")
    i = idx[0]
    if i == 0:
        return float(t[0])
    f = (level - a[i - 1]) / (a[i] - a[i - 1]) if a[i] != a[i - 1] else 0.0
    return float(t[i - 1] + f * (t[i] - t[i - 1]))


def _xcorr_lag(t, ref, meas, max_lag=1.5) -> float:
    ok = np.isfinite(meas)
    if ok.sum() < 5:
        return float("nan")
    best, best_err = 0.0, float("inf")
    for lag in np.arange(-0.2, max_lag + 1e-9, 0.01):
        shifted = np.interp(t[ok] - lag, t, ref)
        err = float(np.mean((meas[ok] - shifted) ** 2))
        if err < best_err:
            best, best_err = float(lag), err
    return best


@dataclass
class RunMetrics:
    primitive: str
    duration: float
    amplitude: float
    onset_ms: float
    accent_lag_ms: float
    amp_ratio: float
    rms_err: float
    shape_err: float
    final_err: float
    saturated: bool
    units: str

    def passes(self) -> bool:
        if self.primitive == "hover":
            return self.rms_err <= 0.03
        vals = (self.amp_ratio, self.shape_err)
        if not all(np.isfinite(v) for v in vals):
            return False
        return 0.8 <= self.amp_ratio <= 1.25 and self.shape_err <= 0.25 * self.amplitude and not self.saturated


def run_metrics(tr: Trace, gains: Optional[FlightGains] = None) -> Optional[RunMetrics]:
    """Metrics of one trace, or None if the trace has no measurement on its axis."""
    gains = gains or FlightGains()
    name, T = tr.primitive, tr.duration
    t, ref, meas = _signals(tr)
    ok = np.isfinite(meas)
    if ok.sum() < 5:
        return None
    axis = AXIS[name]
    units = "rad" if axis == "yaw" else "m"
    t0_mask = t < 0
    ref0 = ref[0]
    meas0 = float(np.nanmedian(meas[t0_mask & ok])) if (t0_mask & ok).any() else float(meas[ok][0])
    # Excursions are measured from where the move was commanded to start (z,
    # yaw: closed loop, so a drone still settling from the previous move is
    # judged against the commanded start). Horizontal is open loop and drifts,
    # so it is measured from where the drone actually was.
    base = ref0 if axis in ("z", "yaw") else meas0
    dref, dmeas = ref - ref0, meas - base
    dmeas_on = meas - meas0  # onset: when the drone itself starts moving
    after = (t >= 0) & ok
    window = (t >= 0) & (t <= T + 1.0) & ok
    tail = (t >= t[-1] - 0.5) & ok

    thrust = tr.data["thrust"]
    tilt = np.nanmax(np.abs(np.concatenate([tr.data["roll_deg"], tr.data["pitch_deg"]]))) if len(t) else 0.0
    saturated = bool(
        (np.isfinite(thrust).any() and np.nanmax(thrust[window]) >= gains.thrust_cap - 1e-6)
        or (np.isfinite(tilt) and tilt >= gains.max_tilt_deg - 1e-3)
    )

    if name == "hover":
        err = meas[window] - ref[window]
        rms = float(np.sqrt(np.mean(err**2)))
        return RunMetrics(name, tr.nominal_duration, 0.0, float("nan"), float("nan"), float("nan"), rms, rms,
                          float(np.mean(np.abs(meas[tail] - ref[tail]))), saturated, units)

    amp = float(np.max(np.abs(dref[(t >= 0) & (t <= T)])))
    k_amp = int(np.argmax(np.abs(dref) * ((t >= 0) & (t <= T))))
    move_sign = np.sign(dref[k_amp]) or 1.0
    thr = max(0.1 * amp, NOISE_FLOOR[axis])

    def first(x, level, mask):  # first time the move-direction excursion reaches level, after t = 0
        return _crossing(t[mask], np.maximum(x[mask] * move_sign, 0.0), level)

    onset = first(dmeas_on, thr, after) - first(dref, thr, t >= 0)

    in_move = (t >= 0) & (t <= T + HOLD_AFTER)
    if name in OUT_AND_BACK:
        k_ref = int(np.argmax(np.abs(dref) * in_move))
        sign = np.sign(dref[k_ref]) or 1.0
        mm = np.where(in_move & ok, dmeas * sign, -np.inf)
        k_meas = int(np.argmax(mm))
        accent = t[k_meas] - t[k_ref]
        achieved = float(mm[k_meas])
    elif name in ONE_WAY:
        accent = first(dmeas, 0.5 * amp, after) - first(dref, 0.5 * amp, t >= 0)
        sign = np.sign(dref[(t >= 0) & (t <= T)][-1]) or 1.0
        achieved = float(np.max(np.where(in_move & ok, dmeas * sign, -np.inf)))
    else:  # circle
        accent = _xcorr_lag(t[window | t0_mask], ref[window | t0_mask], meas[window | t0_mask])
        achieved = float(np.max(np.abs(np.where(in_move & ok, dmeas, 0.0))))
    lag = _xcorr_lag(t[window | t0_mask], ref[window | t0_mask], meas[window | t0_mask])

    err = dmeas[window] - dref[window]
    rms = float(np.sqrt(np.mean(err**2)))
    shifted = np.interp(t[window] - (lag if np.isfinite(lag) else 0.0), t, ref) - ref0
    shape = float(np.sqrt(np.mean((dmeas[window] - shifted) ** 2)))
    final = float(np.mean(np.abs(meas[tail] - ref[tail]))) if tail.any() else float("nan")
    if axis == "yaw":
        final = float(np.mean(np.abs([wrap_angle(a) for a in (meas[tail] - ref[tail])])))
    return RunMetrics(name, tr.nominal_duration, amp, 1000 * onset, 1000 * accent, achieved / amp if amp else float("nan"),
                      rms, shape, final, saturated, units)


# --------------------------------------------------------------------------- #
# Offline trials on the model
# --------------------------------------------------------------------------- #
def model_trial(name: str, params: dict, duration: float, run: int = 0, altitude: float = 0.5,
                gains: Optional[FlightGains] = None, model: Optional[ModelParams] = None,
                control_rate: float = 20.0) -> Trace:
    """Hover at ``altitude``, fly one primitive, hover again; return the trace.

    Run-to-run variation comes from ToF noise (``model.tof_noise``, default
    3 mm here) and a different random seed per run."""
    gains = gains or FlightGains()
    if model is None:
        model = ModelParams(tof_noise=0.003)
    settle = 3.0  # s of hover before recording, lets the integrator settle
    sim = SimDrone(model, seed=run)
    if gains.ground_offset == 0.0:  # the model's ToF reads tof_offset on the floor
        gains = dataclasses.replace(gains, ground_offset=model.tof_offset)
    ctl = FlightController(gains)
    sim.pos[2] = altitude  # start settled at hover (the takeoff is not measured here)
    sim.thrust = sim.cmd_thrust = model.hover_thrust
    ctl.on_attitude(*sim.attitude)
    ctl.capture_heading()
    ctl.on_range(-settle - HOLD_BEFORE - 1.0, altitude + model.tof_offset)
    motion = build_motion(name, params, duration)
    anchor = np.array([0.0, 0.0, altitude])
    dt = 1.0 / control_rate
    rec = TraceRecorder({"primitive": name, "params": params, "duration": duration, "run": run, "source": "model"})
    t = -settle - HOLD_BEFORE
    x0 = sim.pos[:2].copy()
    while t <= duration + HOLD_AFTER + 1e-9:
        clock = t - sim.t  # controller clock = sim clock + offset
        for ts, rng in sim.read_ranges():
            ctl.on_range(ts + clock, rng)
        ctl.on_attitude(*sim.attitude)
        if t < 0:
            ref = Reference(anchor.copy())
        elif t <= duration:
            off, vel, acc, yaw, _ = motion_reference(motion, t)
            ref = Reference(anchor + off, vel, acc, yaw)
        else:
            off, yaw = motion.final_offset
            ref = Reference(anchor + off, yaw=yaw)
        cmd = ctl.update(t, ref)
        sim.command(cmd.thrust, cmd.quaternion)
        if t >= -HOLD_BEFORE - 1e-9:
            # horizontal ground truth is available in the model (not in the sim)
            # ground truth, rotated from ENU into the takeoff frame
            h = ctl.heading0
            dx, dy = sim.pos[:2] - x0
            xy = (math.cos(h) * dx + math.sin(h) * dy, -math.sin(h) * dx + math.cos(h) * dy)
            rec.add(t, ref.position, ref.yaw, ctl.z, wrap_angle(sim.att[2] - h), xy, cmd.thrust, cmd.roll, cmd.pitch)
        sim.advance(dt)
        t += dt
    return rec.trace()


def model_traces(runs: int = 10, primitives: Optional[Sequence[str]] = None, plan=None, **kw) -> List[Trace]:
    plan = plan or PLAN
    out = []
    for name in primitives or plan:
        params, durations = plan[name]
        for r in range(runs):
            out.append(model_trial(name, params, durations[0], run=r, **kw))
        for d in durations[1:]:
            out.append(model_trial(name, params, d, run=0, **kw))
    return out


# --------------------------------------------------------------------------- #
# Sheet
# --------------------------------------------------------------------------- #
def _stats(values: Iterable[float]):
    v = np.array([x for x in values if np.isfinite(x)], dtype=float)
    if len(v) == 0:
        return None
    return {"mean": float(np.mean(v)), "std": float(np.std(v)), "n": int(len(v))}


def min_duration(metrics: List[RunMetrics]) -> Optional[float]:
    """Shortest duration from which on every longer duration passes."""
    by_d: Dict[float, List[RunMetrics]] = {}
    for m in metrics:
        by_d.setdefault(round(m.duration, 4), []).append(m)
    ds = sorted(by_d)
    ok = [all(m.passes() for m in by_d[d]) for d in ds]
    best = None
    for d, good in zip(reversed(ds), reversed(ok)):
        if not good:
            break
        best = d
    return best


def _plain(x):
    """numpy scalars -> Python, NaN -> None (so the sheet dumps as clean YAML)."""
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        return None if not np.isfinite(x) else round(float(x), 4)
    return x


def build_sheet(traces: List[Trace], gains: Optional[FlightGains] = None, source: str = "") -> dict:
    gains = gains or FlightGains()
    grouped: Dict[str, List[Trace]] = {}
    for tr in traces:
        grouped.setdefault(tr.primitive, []).append(tr)
    prims = {}
    for name, trs in grouped.items():
        ms = [m for m in (run_metrics(tr, gains) for tr in trs) if m is not None]
        if not ms:
            prims[name] = {"status": f"no measurement on axis '{AXIS[name]}'", "traces": len(trs)}
            continue
        base_d = max(set(m.duration for m in ms), key=lambda d: sum(1 for m in ms if m.duration == d))
        reps = [m for m in ms if m.duration == base_d]
        scale, unit = (math.degrees(1), "deg") if ms[0].units == "rad" else (100.0, "cm")
        entry = {
            "test_duration_s": base_d,
            "runs": len(reps),
            "params": trs[0].meta.get("params", {}),
            "amplitude": None if name == "hover" else round(reps[0].amplitude * scale, 2),
            "units": unit,
            "onset_ms": _stats(m.onset_ms for m in reps),
            "accent_lag_ms": _stats(m.accent_lag_ms for m in reps),
            "amp_ratio": _stats(m.amp_ratio for m in reps),
            f"rms_err_{unit}": _stats(m.rms_err * scale for m in reps),
            f"shape_err_{unit}": _stats(m.shape_err * scale for m in reps),
            f"final_err_{unit}": _stats(m.final_err * scale for m in reps),
            "passed_runs": sum(m.passes() for m in reps),
            "min_duration_s": min_duration(ms) if name != "hover" else None,
            # True when even the shortest duration flown passed: the real minimum may be lower.
            "min_duration_is_upper_bound": name != "hover" and min_duration(ms) is not None
            and min_duration(ms) <= min(m.duration for m in ms),
            "sweep": [
                {"duration_s": m.duration, "amp_ratio": round(m.amp_ratio, 3) if np.isfinite(m.amp_ratio) else None,
                 "shape_err": round(m.shape_err * scale, 2), "accent_lag_ms": round(m.accent_lag_ms, 1)
                 if np.isfinite(m.accent_lag_ms) else None, "saturated": m.saturated, "pass": m.passes()}
                for m in sorted(ms, key=lambda m: m.duration) if m.duration != base_d
            ],
        }
        lag = entry["accent_lag_ms"]
        entry["response_ms"] = round(lag["mean"]) if lag else None
        prims[name] = entry
    return _plain({
        "source": source,
        "gains": {k: getattr(gains, k) for k in ("k", "kp", "ki", "kd", "thrust_cap", "max_tilt_deg")},
        "pass_rule": "0.8 <= amp_ratio <= 1.25, shape_err <= 25% of amplitude, no thrust/tilt saturation",
        "primitives": prims,
    })


def _fmt(s, nd=0):
    if not s:
        return "–"
    return f"{s['mean']:.{nd}f} ± {s['std']:.{nd}f}"


def _fmt_min(e) -> str:
    if e["min_duration_s"] is None:
        return "–"
    return f"≤ {e['min_duration_s']}" if e.get("min_duration_is_upper_bound") else str(e["min_duration_s"])


def sheet_markdown(sheet: dict) -> str:
    lines = [
        f"# Track A parameter sheet ({sheet['source']})",
        "",
        "Gains: " + ", ".join(f"{k}={v}" for k, v in sheet["gains"].items()),
        "",
        f"Pass rule for the minimum duration: {sheet['pass_rule']}.",
        "",
        "| Primitive | Test (s) | Runs | Amplitude | Onset (ms) | Accent lag (ms) | Amp ratio | RMS err | Shape err | Final err | Min duration (s) | Pass |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for name, e in sheet["primitives"].items():
        if "status" in e:
            lines.append(f"| {name} | | {e['traces']} | {e['status']} | | | | | | | | |")
            continue
        u = e["units"]
        amp = "–" if e["amplitude"] is None else f"{e['amplitude']} {u}"
        lines.append(
            f"| {name} | {e['test_duration_s']} | {e['runs']} | {amp} | {_fmt(e['onset_ms'])} | "
            f"{_fmt(e['accent_lag_ms'])} | {_fmt(e['amp_ratio'], 2)} | {_fmt(e[f'rms_err_{u}'], 1)} {u} | "
            f"{_fmt(e[f'shape_err_{u}'], 1)} {u} | {_fmt(e[f'final_err_{u}'], 1)} {u} | "
            f"{_fmt_min(e)} | {e['passed_runs']}/{e['runs']} |"
        )
    lines += ["", "Accent lag = how late the move's accent (bounce apex, 50 % of a one-way move) arrives;",
              "it is what `response_ms` in latency.yaml compensates. Min duration feeds `min_duration_s` in limits.yaml",
              "(\"≤\": even the shortest duration flown passed). \"–\" = no passing duration in the sweep.", ""]
    return "\n".join(lines)


def write_sheet(sheet: dict, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    (out / "parameter_sheet.yaml").write_text(yaml.safe_dump(sheet, sort_keys=False))
    (out / "parameter_sheet.md").write_text(sheet_markdown(sheet))


def _replace_in_section(text: str, section: str, values: Dict[str, float], note: str) -> str:
    """Replace ``  key: value`` lines inside the top-level ``section:`` block."""
    lines = text.splitlines(keepends=True)
    out, inside = [], False
    for line in lines:
        if re.match(rf"^{re.escape(section)}:\s*(#.*)?$", line):
            inside = True
        elif inside and re.match(r"^\S", line):
            inside = False
        if inside:
            m = re.match(r"^(\s+)([A-Za-z_]+):\s*[-0-9.]+(.*)$", line.rstrip("\n"))
            if m and m.group(2) in values:
                line = f"{m.group(1)}{m.group(2)}: {values[m.group(2)]}  # {note}\n"
        out.append(line)
    return "".join(out)


def apply_sheet(sheet: dict, config_dir: Path) -> List[str]:
    """Write response_ms / min_duration_s into latency.yaml / limits.yaml."""
    note = f"measured: {sheet['source']}"
    resp = {n: e["response_ms"] for n, e in sheet["primitives"].items() if e.get("response_ms") is not None}
    mind = {n: e["min_duration_s"] for n, e in sheet["primitives"].items() if e.get("min_duration_s") is not None}
    changed = []
    for fname, section, values in (("latency.yaml", "response_ms", resp), ("limits.yaml", "min_duration_s", mind)):
        p = config_dir / fname
        if values and p.is_file():
            new = _replace_in_section(p.read_text(), section, values, note)
            if new != p.read_text():
                p.write_text(new)
                changed.append(f"{p}: {section} <- {values}")
    return changed


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def _gains(args) -> FlightGains:
    if args.flight_config:
        return FlightGains.from_yaml(args.flight_config, args.profile)
    return FlightGains()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("model", "analyze"):
        p = sub.add_parser(name)
        p.add_argument("--out", type=Path, required=True, help="Folder for the sheet (and traces for 'model').")
        p.add_argument("--flight-config", type=Path, help="flight.yaml (gains); default: built-in gains")
        p.add_argument("--profile", default="sim")
        p.add_argument("--apply", type=Path, help="assets/config folder to write the results into")
    sub.choices["model"].add_argument("--runs", type=int, default=10)
    sub.choices["model"].add_argument("--primitives", nargs="*")
    sub.choices["analyze"].add_argument("traces", type=Path, help="Folder of trace CSVs from sim_runner")
    args = ap.parse_args(argv)
    gains = _gains(args)

    if args.cmd == "model":
        traces = model_traces(args.runs, args.primitives, gains=gains)
        for tr in traces:
            m = tr.meta
            tr.write(args.out / "traces" / trace_filename(m["primitive"], m["params"], m["duration"], m["run"]))
        source = "offline model calibrated to the Duckiematrix (results/duckiematrix)"
    else:
        traces = [Trace.read(p) for p in sorted(args.traces.glob("*.csv"))]
        if not traces:
            raise SystemExit(f"no trace CSVs in {args.traces}")
        source = traces[0].meta.get("source", str(args.traces))
    sheet = build_sheet(traces, gains, source)
    write_sheet(sheet, args.out)
    print(sheet_markdown(sheet))
    print(f"wrote {args.out / 'parameter_sheet.yaml'} and .md")
    if args.apply:
        for line in apply_sheet(sheet, args.apply):
            print("updated", line)


if __name__ == "__main__":
    main()
