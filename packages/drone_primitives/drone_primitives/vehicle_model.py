"""Point-mass model of the virtual Duckiedrone (pure Python + numpy, no ROS).

Offline stand-in for the Duckiematrix, used by the unit tests and by
``characterize model`` to fill a *model* parameter sheet before (or instead
of) sim time. It takes the same commands PX4 gets over MAVROS (normalized
thrust + attitude) and returns the same measurements the drone publishes
(bottom ToF range, IMU attitude).

Dynamics (ENU, FLU body):
    thrust_actual  -> first-order lag ``tau_thrust`` behind the command
    roll/pitch/yaw -> first-order lag ``tau_att`` / ``tau_yaw`` (PX4's attitude loop)
    a = R(roll, pitch, yaw) [0, 0, g (u / hover_thrust)^n] - [0, 0, g] - diag(drag_xy, drag_xy, drag) v
The floor is z = 0. The bottom ToF reads ``z / (cos roll cos pitch) +
tof_offset``, delayed by ``tof_delay`` and sampled at ``tof_rate``.

CALIBRATION (results/primitives/model_calibration.md): the vertical defaults
were fitted jointly to (1) the two Duckiematrix bounce runs in
results/duckiematrix (LX PID Kp 0.1, Ki 0, Kd 0.08, K 0.70036 tracking a
20 Hz setpoint_z stream; 1.9 cm RMS) and (2) the step responses recorded in
lx-dd-altitude-pid-control/DEMO_hover_sim.md (Kp 0.2, Ki 0.1, Kd 0.15:
~23 % overshoot; the model gives 22-23 %, settling ~0.6 s slower). A
quadratic thrust curve (n = 2) was needed: with n = 1 the bounces undershoot.
Horizontal and yaw parameters are NOT calibrated (no horizontal or yaw data
was recorded); they are plausible values for a small quadrotor under PX4's
attitude controller.
"""

from __future__ import annotations

import collections
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .flight_control import G, euler_from_quaternion, wrap_angle


@dataclass
class ModelParams:
    hover_thrust: float = 0.70036  # thrust at which the sim drone hovers (LX: 0.69 does not lift, 0.70 climbs)
    thrust_exponent: float = 2.0  # force ~ (u / hover_thrust) ** n  (fitted)
    tau_thrust: float = 0.05  # s, motor/thrust lag (fitted)
    drag: float = 0.0  # 1/s, vertical velocity damping (fitted)
    drag_xy: float = 0.3  # 1/s, horizontal velocity damping (NOT calibrated)
    tau_att: float = 0.08  # s, roll/pitch tracking lag
    tau_yaw: float = 0.25  # s, yaw tracking lag
    max_yaw_rate_dps: float = 200.0
    tof_offset: float = 0.0456  # m, bottom ToF reading on the floor (sim telemetry: 0.0456)
    tof_delay: float = 0.0  # s, sensor + transport delay beyond the delivery rate (fitted)
    tof_rate: float = 12.0  # Hz, delivered ToF rate in the sim (telemetry median ~82 ms)
    tof_noise: float = 0.0  # m, std of Gaussian noise
    physics_dt: float = 0.002


class SimDrone:
    """Integrates the model; call :meth:`command` then :meth:`advance`."""

    def __init__(self, params: Optional[ModelParams] = None, seed: int = 0):
        self.p = params or ModelParams()
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.att = np.zeros(3)  # roll, pitch, yaw (ENU, rad)
        self.att[2] = math.radians(90.0)  # boot heading as in the LX (ENU +90 deg)
        self.thrust = 0.0
        self.cmd_thrust = 0.0
        self.cmd_att = self.att.copy()
        self._tof_hist = collections.deque()
        self._next_tof = 0.0
        self.pending_ranges = []  # (t, range) samples delivered since the last read

    def command(self, thrust: float, quaternion: Tuple[float, float, float, float]):
        self.cmd_thrust = float(np.clip(thrust, 0.0, 1.0))
        self.cmd_att = np.array(euler_from_quaternion(*quaternion))

    def _derivatives(self):
        r, pch, y = self.att
        # body z axis in the world frame (ZYX)
        bz = np.array(
            [
                math.cos(y) * math.sin(pch) * math.cos(r) + math.sin(y) * math.sin(r),
                math.sin(y) * math.sin(pch) * math.cos(r) - math.cos(y) * math.sin(r),
                math.cos(pch) * math.cos(r),
            ]
        )
        return bz * G * (self.thrust / self.p.hover_thrust) ** self.p.thrust_exponent - np.array([0.0, 0.0, G]) - np.array([self.p.drag_xy, self.p.drag_xy, self.p.drag]) * self.vel

    def advance(self, duration: float):
        p = self.p
        n = max(1, int(round(duration / p.physics_dt)))
        h = duration / n
        for _ in range(n):
            self.thrust += (self.cmd_thrust - self.thrust) * (h / (p.tau_thrust + h))
            self.att[:2] += (self.cmd_att[:2] - self.att[:2]) * (h / (p.tau_att + h))
            dyaw = wrap_angle(self.cmd_att[2] - self.att[2]) * (h / (p.tau_yaw + h))
            lim = math.radians(p.max_yaw_rate_dps) * h
            self.att[2] = wrap_angle(self.att[2] + float(np.clip(dyaw, -lim, lim)))
            acc = self._derivatives()
            self.vel += acc * h
            self.pos += self.vel * h
            if self.pos[2] <= 0.0:  # floor
                self.pos[2] = 0.0
                self.vel[:2] = 0.0  # friction holds it in place on the floor
                self.vel[2] = max(self.vel[2], 0.0)
            self.t += h
            self._sample_tof()

    def _sample_tof(self):
        p = self.p
        rng = self.pos[2] / max(math.cos(self.att[0]) * math.cos(self.att[1]), 0.5) + p.tof_offset
        self._tof_hist.append((self.t, rng))
        while self._tof_hist and self._tof_hist[0][0] < self.t - p.tof_delay - 0.5:
            self._tof_hist.popleft()
        if self.t >= self._next_tof:
            self._next_tof += 1.0 / p.tof_rate
            target = self.t - p.tof_delay
            old = [r for (ts, r) in self._tof_hist if ts <= target]
            value = old[-1] if old else p.tof_offset
            if p.tof_noise > 0:
                value += float(self.rng.normal(0.0, p.tof_noise))
            self.pending_ranges.append((self.t, value))

    def read_ranges(self):
        out, self.pending_ranges = self.pending_ranges, []
        return out

    @property
    def attitude(self) -> Tuple[float, float, float]:
        return tuple(float(a) for a in self.att)
