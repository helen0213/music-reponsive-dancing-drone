"""Track A: flight controller math, conventions and the calibrated model."""

import csv
import json
import math
from pathlib import Path

import numpy as np
import pytest

from drone_primitives.flight_control import (
    G,
    AltitudePID,
    FlightController,
    FlightGains,
    Reference,
    euler_from_quaternion,
    hover_thrust_for,
    quaternion_from_euler,
)
from drone_primitives.primitives import build_motion, motion_reference
from drone_primitives.vehicle_model import ModelParams, SimDrone

REPO = Path(__file__).resolve().parents[1]


# --------------------------------------------------------------------------- #
# Conventions
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("rpy", [(0, 0, 0), (0.1, -0.2, 1.0), (-0.15, 0.05, -2.5), (0, 0, math.pi / 2)])
def test_quaternion_round_trip(rpy):
    back = euler_from_quaternion(*quaternion_from_euler(*rpy))
    assert np.allclose(back, rpy, atol=1e-9)


def test_level_boot_heading_matches_lx():
    # LX: ENU yaw +90 deg = (0, 0, sqrt(1/2), sqrt(1/2)) = PX4 "hold heading"
    ctl = FlightController(FlightGains())
    q = ctl.idle().quaternion
    assert np.allclose(q, (0, 0, math.sqrt(0.5), math.sqrt(0.5)))


def _hover_ctl(**kw):
    ctl = FlightController(FlightGains(**kw))
    ctl.on_attitude(0.0, 0.0, ctl.heading0)
    ctl.on_range(0.0, 0.5)
    return ctl


def test_forward_acceleration_pitches_nose_down():
    ctl = _hover_ctl()
    cmd = ctl.update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([1.0, 0, 0])))
    assert cmd.pitch == pytest.approx(math.atan2(1.0, G))
    assert cmd.roll == pytest.approx(0.0)


def test_left_acceleration_rolls_negative():
    # FLU body: a positive roll tips the thrust toward -y (right)
    ctl = _hover_ctl()
    cmd = ctl.update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([0, 1.0, 0])))
    assert cmd.roll == pytest.approx(-math.atan2(1.0, G))


def test_position_hold_uses_the_lead_prediction():
    # 0.1 m short of the reference but closing at 0.5 m/s: with a 0.3 s lead the
    # predicted position is 0.05 m past it, so the hold already brakes.
    hold = dict(xy_kp=1.0, xy_kd=0.0, ground_offset=0.0)
    ref = Reference(np.array([0.1, 0, 0.5]))
    for lead, want in ((0.0, 0.1), (0.3, -0.05)):
        ctl = _hover_ctl(xy_lead_s=lead, **hold)
        ctl.on_position([0.0, 0.0], [0.5, 0.0])
        assert ctl.update(0.0, ref).pitch == pytest.approx(math.atan2(want, G))


def test_feedforward_scale():
    ctl = _hover_ctl(xy_ff=0.5)
    cmd = ctl.update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([1.0, 0, 0])))
    assert cmd.pitch == pytest.approx(math.atan2(0.5, G))


def test_takeoff_frame_rotates_with_yaw():
    # After yawing +90 deg, takeoff-frame +x is the body's right: needs positive roll
    ctl = _hover_ctl()
    ctl.on_attitude(0.0, 0.0, ctl.heading0 + math.pi / 2)
    cmd = ctl.update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([1.0, 0, 0]), yaw=math.pi / 2))
    assert cmd.roll == pytest.approx(math.atan2(1.0, G))
    assert abs(cmd.pitch) < 1e-9
    assert cmd.yaw == pytest.approx(ctl.heading0 + math.pi / 2)


def test_tilt_is_clamped():
    ctl = _hover_ctl(max_tilt_deg=5.0)
    cmd = ctl.update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([5.0, -5.0, 0])))
    assert abs(cmd.pitch) == pytest.approx(math.radians(5.0))
    assert abs(cmd.roll) == pytest.approx(math.radians(5.0))


def test_tilt_compensation_raises_thrust():
    level = _hover_ctl().update(0.0, Reference(np.array([0, 0, 0.5])))
    tilted = _hover_ctl().update(0.0, Reference(np.array([0, 0, 0.5]), acceleration=np.array([1.0, 0, 0])))
    assert tilted.thrust > level.thrust


# --------------------------------------------------------------------------- #
# Altitude loop
# --------------------------------------------------------------------------- #
def test_hover_thrust_for():
    assert hover_thrust_for(0.7, 0.0, 2.0) == pytest.approx(0.7)
    assert hover_thrust_for(0.7, G, 2.0) == pytest.approx(0.7 * math.sqrt(2))
    assert hover_thrust_for(0.7, G, 1.0) == pytest.approx(1.4)
    assert hover_thrust_for(0.7, -2 * G, 2.0) == 0.0


def test_pid_terms_and_clip():
    g = FlightGains(k=0.7, kp=0.2, ki=0.1, kd=0.15, accel_feedforward=False)
    pid = AltitudePID(g)
    u = pid.step(err=0.1, err_rate=0.2, dt=0.05)
    assert u == pytest.approx(0.7 + 0.02 + 0.1 * 0.005 + 0.03)
    assert pid.step(err=10.0, err_rate=0.0, dt=0.05) == 1.0


def test_integral_anti_windup():
    pid = AltitudePID(FlightGains(integral_limit=0.2))
    for _ in range(1000):
        pid.step(1.0, 0.0, 0.05)
    assert pid.e_int == pytest.approx(0.2)
    before = pid.e_int
    pid.step(-1.0, 0.0, 0.05, saturated=True)
    assert pid.e_int == before  # frozen while saturated


def test_stale_sample_is_compared_with_its_own_reference():
    """A 12 Hz ToF sample that lags a moving reference is not tracking error."""
    ctl = FlightController(FlightGains(ki=0.0, kd=0.0, accel_feedforward=False))
    for k in range(5):  # reference climbing 1 cm per tick
        ctl.update(k * 0.05, Reference(np.array([0, 0, 0.5 + 0.01 * k])))
    ctl.on_range(0.10, 0.52)  # measured at t = 0.10, when the reference was 0.52
    cmd = ctl.update(0.25, Reference(np.array([0, 0, 0.55])))
    assert cmd.err_z == pytest.approx(0.0, abs=1e-9)


def test_motion_reference_matches_min_jerk_derivatives():
    m = build_motion("ascend", {"dz": 0.2}, 2.0)
    off, vel, acc, _, _ = motion_reference(m, 1.0)
    assert off[2] == pytest.approx(0.1)
    assert vel[2] == pytest.approx(1.875 * 0.2 / 2.0, rel=1e-3)
    assert acc[2] == pytest.approx(0.0, abs=1e-3)
    _, vel_end, acc_end, _, _ = motion_reference(m, 2.5)
    assert not vel_end.any() and not acc_end.any()


def test_gains_from_yaml_profiles():
    sim = FlightGains.from_yaml(REPO / "assets/config/flight.yaml", "sim")
    phys = FlightGains.from_yaml(REPO / "assets/config/flight.yaml", "physical")
    assert sim.k == 0.70 and sim.thrust_cap > sim.k
    assert phys.k == 0.30 and phys.thrust_cap == 0.55
    with pytest.raises(KeyError):
        FlightGains.from_yaml(REPO / "assets/config/flight.yaml", "nope")


# --------------------------------------------------------------------------- #
# Model calibration regression: replay the recorded Duckiematrix runs
# --------------------------------------------------------------------------- #
FIXTURE_DZ = [0.12, 0.10, 0.14]  # assets/schemas/part_d_bounces.json


def _load_run(run):
    folder = REPO / "results/duckiematrix" / run
    events = next(p for p in folder.glob("show_*.csv") if not p.name.endswith("telemetry.csv"))
    motions = []
    for r in csv.DictReader(open(events)):
        if r["event"] == "motion:motion_start":
            d = json.loads(r["detail"])
            motions.append((d["wall_time_s"], d["primitive"], d["duration_s"]))
    tel = list(csv.DictReader(open(next(folder.glob("*.telemetry.csv")))))
    return motions, np.array([float(r["wall_time_s"]) for r in tel]), np.array([float(r["z"]) for r in tel])


def _replay(motions, t_end, params):
    """The Part D setup: LX PID (Kp 0.1, Ki 0, Kd 0.08, K 0.70036, cap 0.85)
    tracking the bounce schedule as a setpoint_z stream at 20 Hz."""
    segs, anchor, bi = [], 0.0, 0
    for t0, name, dur in motions:
        p = {"altitude": 0.5} if name == "takeoff" else {"altitude": anchor} if name == "land" else {"dz": FIXTURE_DZ[bi]}
        bi += name == "bounce"
        m = build_motion(name, p, dur)
        segs.append((t0, m, anchor))
        anchor += m.final_offset[0][2]

    def zref(t):
        z = 0.0
        for t0, m, a in segs:
            if t >= t0:
                z = a + m.sample(t - t0)[0][2]
        return z

    sim, dt = SimDrone(params), 0.05
    q = quaternion_from_euler(0, 0, math.radians(90))
    t0 = motions[0][0] - 1.0
    alt, e_prev, out_t, out_z = params.tof_offset, None, [], []
    for k in range(int((t_end - t0) / dt)):
        t = t0 + k * dt
        for ts, r in sim.read_ranges():
            alt = r
            out_t.append(t0 + ts)
            out_z.append(r)
        e = zref(t) - alt
        der = 0.0 if e_prev is None else (e - e_prev) / dt
        e_prev = e
        sim.command(min(0.85, float(np.clip(0.1 * e + 0.08 * der + 0.70036, 0, 1))), q)
        sim.advance(dt)
    return np.array(out_t), np.array(out_z)


@pytest.mark.parametrize("run", ["baseline", "lead_470ms"])
def test_model_reproduces_duckiematrix_bounces(run):
    motions, t, z = _load_run(run)
    st, sz = _replay(motions, t[-1], ModelParams())
    bounces = [m for m in motions if m[1] == "bounce"]
    mask = (t > bounces[0][0] - 0.5) & (t < bounces[-1][0] + bounces[-1][2] + 0.8)
    rms = float(np.sqrt(np.mean((np.interp(t[mask], st, sz) - z[mask]) ** 2)))
    assert rms < 0.025, f"model drifted from the recorded sim: {rms * 100:.1f} cm RMS"


def test_model_hovers_at_hover_thrust():
    p = ModelParams()
    sim = SimDrone(p)
    sim.pos[2] = 0.5
    sim.thrust = p.hover_thrust
    sim.command(p.hover_thrust, quaternion_from_euler(0, 0, math.radians(90)))
    sim.advance(2.0)
    assert sim.pos[2] == pytest.approx(0.5, abs=1e-6)
