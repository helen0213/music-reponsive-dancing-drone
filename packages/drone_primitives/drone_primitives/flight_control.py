"""Flight controller for the dancing drone (pure Python + numpy, no ROS).

Turns the primitives' reference (position, velocity, acceleration, yaw, all in
the takeoff frame) into what PX4's OFFBOARD ``setpoint_attitude`` interface
accepts: a normalized collective thrust in [0, 1] and an attitude quaternion.
This is the same low-level interface as lx-dd-altitude-pid-control; it is the
only one the Duckiedrone tutorials document.

Axes
----
* Altitude (closed loop): the altitude PID of the LX, closed on the bottom ToF,
  plus two feedforward terms so it tracks a *moving* reference instead of
  lagging behind it: reference velocity in the D term (``kd * (v_ref - v)``)
  and reference acceleration (the thrust that would produce ``a_ref``,
  ``K (1 + a_ref / g) ** (1 / n)`` for a force ~ thrust^n curve). Thrust is
  scaled by (1 / cos(roll) cos(pitch)) ** (1 / n) so tilting for a side step
  does not lose height.
* Yaw (closed loop inside PX4): the absolute yaw is part of the attitude
  setpoint, and PX4's attitude controller tracks it.
* Horizontal: there is no position sensor on the virtual drone (5 ToF + IMU
  only), so by default horizontal motion is *open loop*: the reference
  acceleration is turned into a tilt, ``pitch = atan(a_fwd / g)``,
  ``roll = -atan(a_left / g)``. A min-jerk out-and-back has zero net
  acceleration, so in theory it returns to the start; in practice drift is
  expected. If a horizontal position measurement is available (e.g.
  ``/mavros/local_position/pose``) a PD term closes the loop.

Frames: MAVROS attitude setpoints are ENU (x east, y north, z up) with a FLU
body (x forward, y left, z up). With that convention a positive rotation about
body +y tips the nose down and accelerates forward, and a positive rotation
about body +x accelerates to the right.
"""

from __future__ import annotations

import bisect
import collections
import math
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import yaml

G = 9.81


# --------------------------------------------------------------------------- #
# Gains (assets/config/flight.yaml)
# --------------------------------------------------------------------------- #
@dataclass
class FlightGains:
    # Altitude PID (same meaning as z_pid.yaml in lx-dd-altitude-pid-control).
    # Defaults = the "sim" profile of assets/config/flight.yaml.
    k: float = 0.70  # hover thrust
    kp: float = 0.10
    ki: float = 0.05
    kd: float = 0.05
    thrust_cap: float = 0.85
    idle_thrust: float = 0.10  # armed on the ground, keeps OFFBOARD alive
    integral_limit: float = 0.5  # |e_int| bound, m*s (anti-windup)
    velocity_filter_s: float = 0.0  # low-pass time constant of the ToF velocity estimate
    # Extra delay of a ToF sample before it is received (s). Each sample is
    # compared with the reference *at the time it was measured* (receipt time
    # minus this), so a stale 12 Hz sample is not mistaken for tracking error.
    sensor_delay_s: float = 0.0
    accel_feedforward: bool = True
    # Thrust curve: force ~ thrust ** n. The Duckiematrix fits n = 2 (see
    # vehicle_model.py); used for the feedforward and tilt compensation.
    thrust_exponent: float = 2.0
    # Horizontal.
    max_tilt_deg: float = 10.0
    xy_kp: float = 1.2  # used only with a horizontal position measurement
    xy_kd: float = 1.0
    # Feed back the position predicted this far ahead (xy + lead * velocity),
    # s: offsets the delay between a tilt command and the drone accelerating
    # (about 0.3 s in the Duckiematrix), which otherwise makes the hold ring.
    xy_lead_s: float = 0.0
    # Scale of the moves' horizontal acceleration feedforward (1 = full).
    xy_ff: float = 1.0
    # Yaw of the takeoff frame's +x axis in ENU, deg, when it cannot be read
    # from the IMU. ENU +90 deg = PX4 "hold the boot heading" (see the LX).
    default_heading_deg: float = 90.0
    # Bottom ToF reading when sitting on the floor (sensor height), m.
    ground_offset: float = 0.0
    land_detect_m: float = 0.08
    # After touchdown: disarm (physical drone) or stay armed at idle thrust
    # like the LX's OFFBOARD_IDLE (Duckiematrix: PX4's land detector never
    # confirms a landing here, and the force-disarm fallback leaves its
    # compass/baro stale until the virtual drone is restarted).
    disarm_after_landing: bool = True

    @classmethod
    def from_dict(cls, d: dict) -> "FlightGains":
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in (d or {}).items() if k in names})

    @classmethod
    def from_yaml(cls, path, profile: str = "sim") -> "FlightGains":
        with open(Path(path), "r") as f:
            data = yaml.safe_load(f) or {}
        if profile not in data:
            raise KeyError(f"profile '{profile}' not in {path} (have: {sorted(data)})")
        return cls.from_dict(data[profile])


# --------------------------------------------------------------------------- #
# Small math helpers
# --------------------------------------------------------------------------- #
def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """ZYX Euler angles (rad) -> quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def euler_from_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Quaternion (x, y, z, w) -> ZYX Euler angles (roll, pitch, yaw) in rad."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def hover_thrust_for(k: float, accel: float, exponent: float = 1.0, tilt_cos: float = 1.0) -> float:
    """Thrust that gives vertical acceleration ``accel`` when ``k`` hovers and
    force ~ thrust ** exponent: k * ((1 + accel / g) / tilt_cos) ** (1 / n)."""
    return k * (max(1.0 + accel / G, 0.0) / max(tilt_cos, 0.5)) ** (1.0 / exponent)


def wrap_angle(a: float) -> float:
    """Wrap to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


# --------------------------------------------------------------------------- #
# Altitude PID (the LX's PID with anti-windup)
# --------------------------------------------------------------------------- #
class AltitudePID:
    """u = K (1 + a_ff / g)^(1/n) + Kp e + Ki int(e) + Kd e_dot, clipped to [0, 1].

    ``e_dot`` is passed in (reference velocity minus estimated velocity) so the
    D term neither kicks on reference steps nor jumps when a 20 Hz control
    cycle sees no new 30 Hz ToF sample.
    """

    def __init__(self, gains: FlightGains):
        self.g = gains
        self.e_int = 0.0
        self.last = (0.0, 0.0, 0.0)  # P, I, D terms of the last step (for logs)

    def reset(self):
        self.e_int = 0.0
        self.last = (0.0, 0.0, 0.0)

    def step(self, err: float, err_rate: float, dt: float, accel_ff: float = 0.0, saturated: bool = False) -> float:
        g = self.g
        if dt > 0 and not saturated:
            self.e_int = float(np.clip(self.e_int + err * dt, -g.integral_limit, g.integral_limit))
        p, i, d = g.kp * err, g.ki * self.e_int, g.kd * err_rate
        self.last = (p, i, d)
        hover = hover_thrust_for(g.k, accel_ff if g.accel_feedforward else 0.0, g.thrust_exponent)
        return float(np.clip(hover + p + i + d, 0.0, 1.0))


class VelocityEstimator:
    """Vertical velocity from timestamped altitude samples, low-pass filtered."""

    def __init__(self, tau: float):
        self.tau = tau
        self.z: Optional[float] = None
        self.t: Optional[float] = None
        self.v = 0.0

    def reset(self):
        self.z = self.t = None
        self.v = 0.0

    def update(self, t: float, z: float) -> float:
        if self.t is not None and t > self.t:
            dt = t - self.t
            raw = (z - self.z) / dt
            a = dt / (self.tau + dt) if self.tau > 0 else 1.0
            self.v += a * (raw - self.v)
        if self.t is None or t > self.t:
            self.t, self.z = t, z
        return self.v


# --------------------------------------------------------------------------- #
# Controller
# --------------------------------------------------------------------------- #
@dataclass
class Reference:
    position: np.ndarray  # m, takeoff frame (z = height above the takeoff floor)
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.0  # rad, relative to the takeoff heading


@dataclass
class Command:
    thrust: float
    roll: float  # rad
    pitch: float  # rad
    yaw: float  # rad, absolute ENU (what goes in the quaternion)
    quaternion: Tuple[float, float, float, float]
    err_z: float = 0.0
    terms: Tuple[float, float, float] = (0.0, 0.0, 0.0)


class FlightController:
    """Reference + measurements -> thrust and attitude (see module docstring)."""

    def __init__(self, gains: FlightGains):
        self.g = gains
        self.pid = AltitudePID(gains)
        self.vel = VelocityEstimator(gains.velocity_filter_s)
        self.heading0 = math.radians(gains.default_heading_deg)  # ENU yaw of takeoff +x
        self.z: Optional[float] = None  # latest altitude, m
        self.z_time: Optional[float] = None
        self.roll = self.pitch = 0.0  # latest measured attitude, rad
        self.yaw: Optional[float] = None  # latest measured ENU yaw, rad
        self.xy: Optional[np.ndarray] = None  # optional horizontal position, takeoff frame
        self.xy_vel = np.zeros(2)
        self._last_t: Optional[float] = None
        self._saturated = False
        self._ref_hist = collections.deque(maxlen=40)  # (t, z_ref, vz_ref), ~2 s at 20 Hz

    # -- measurements -------------------------------------------------- #
    def on_range(self, t: float, rng: float):
        """Bottom ToF range (m). Corrected for tilt and the sensor's floor offset."""
        z = rng * math.cos(self.roll) * math.cos(self.pitch) - self.g.ground_offset
        self.z, self.z_time = z, t
        self.vel.update(t, z)

    def on_attitude(self, roll: float, pitch: float, yaw: float):
        self.roll, self.pitch, self.yaw = roll, pitch, yaw

    def on_position(self, xy, xy_vel=None):
        self.xy = np.asarray(xy, dtype=float)[:2]
        if xy_vel is not None:
            self.xy_vel = np.asarray(xy_vel, dtype=float)[:2]

    def capture_heading(self):
        """Use the current IMU yaw as the takeoff frame's +x (call at arming)."""
        if self.yaw is not None:
            self.heading0 = self.yaw

    def reset(self):
        self.pid.reset()
        self._last_t = None
        self._saturated = False
        self._ref_hist.clear()

    def _reference_at(self, t: float, z_now: float, vz_now: float) -> Tuple[float, float]:
        """Vertical reference (z, vz) as it was at time ``t`` (clamped to the history)."""
        h = self._ref_hist
        if not h or t >= h[-1][0]:
            return z_now, vz_now
        if t <= h[0][0]:
            return h[0][1], h[0][2]
        ts = [e[0] for e in h]
        i = bisect.bisect_right(ts, t)
        (t0, z0, v0), (t1, z1, v1) = h[i - 1], h[i]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
        return z0 + f * (z1 - z0), v0 + f * (v1 - v0)

    @property
    def yaw_rel(self) -> Optional[float]:
        return None if self.yaw is None else wrap_angle(self.yaw - self.heading0)

    # -- control ------------------------------------------------------- #
    def idle(self, yaw_rel: float = 0.0) -> Command:
        yaw = self.heading0 + yaw_rel
        return Command(self.g.idle_thrust, 0.0, 0.0, yaw, quaternion_from_euler(0.0, 0.0, yaw))

    def update(self, t: float, ref: Reference) -> Command:
        g = self.g
        dt = 0.0 if self._last_t is None else max(t - self._last_t, 0.0)
        self._last_t = t
        pos, vel, acc = (np.asarray(a, dtype=float) for a in (ref.position, ref.velocity, ref.acceleration))

        # Horizontal: desired world acceleration -> tilt.
        a_xy = g.xy_ff * acc[:2]
        if self.xy is not None and self.z is not None and self.z > g.land_detect_m:  # airborne only
            xy_ahead = self.xy + g.xy_lead_s * self.xy_vel
            a_xy += g.xy_kp * (pos[:2] - xy_ahead) + g.xy_kd * (vel[:2] - self.xy_vel)
        psi = self.yaw_rel if self.yaw_rel is not None else ref.yaw
        a_fwd = math.cos(psi) * a_xy[0] + math.sin(psi) * a_xy[1]
        a_left = -math.sin(psi) * a_xy[0] + math.cos(psi) * a_xy[1]
        tilt = math.radians(g.max_tilt_deg)
        pitch = float(np.clip(math.atan2(a_fwd, G), -tilt, tilt))
        roll = float(np.clip(-math.atan2(a_left, G), -tilt, tilt))

        # Vertical: compare the latest sample with the reference of its own time.
        self._ref_hist.append((t, float(pos[2]), float(vel[2])))
        z = self.z if self.z is not None else 0.0
        if self.z_time is not None:
            z_ref, vz_ref = self._reference_at(self.z_time - g.sensor_delay_s, float(pos[2]), float(vel[2]))
        else:
            z_ref, vz_ref = float(pos[2]), float(vel[2])
        err = float(z_ref - z)
        err_rate = float(vz_ref - self.vel.v)
        u = self.pid.step(err, err_rate, dt, accel_ff=float(acc[2]), saturated=self._saturated)
        u *= (1.0 / max(math.cos(roll) * math.cos(pitch), 0.5)) ** (1.0 / g.thrust_exponent)
        thrust = float(min(u, g.thrust_cap))
        self._saturated = u >= g.thrust_cap or u <= 0.0

        yaw = self.heading0 + ref.yaw
        return Command(thrust, roll, pitch, yaw, quaternion_from_euler(roll, pitch, yaw), err, self.pid.last)
