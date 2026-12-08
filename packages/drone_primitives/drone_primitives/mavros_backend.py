"""MAVROS backend of primitives_node: the code that actually flies the drone.

Imported only when primitives_node runs with ``backend:=mavros``, so the rest
of the package (and the teammates' in-process tests) never needs mavros_msgs.

Same interface and safety habits as lx-dd-altitude-pid-control's
``altitude_pid_node`` (that node must NOT run at the same time: both would
publish setpoints):

  publishes   /mavros/setpoint_attitude/attitude  geometry_msgs/PoseStamped  20 Hz, always
              /mavros/setpoint_attitude/thrust    mavros_msgs/Thrust         20 Hz, always
              /mavros/manual_control/send         mavros_msgs/ManualControl  neutral sticks
                                                  (stands in for the missing RC receiver)
  subscribes  <range_topic>   sensor_msgs/Range        bottom ToF -> altitude
              <imu_topic>     sensor_msgs/Imu          attitude (yaw)
              /mavros/state   mavros_msgs/State
              <pose_topic>    geometry_msgs/PoseStamped optional horizontal position
  clients     /mavros/set_mode, /mavros/cmd/arming, /mavros/cmd/command (force disarm)

State machine
  PREFLIGHT  stream zero thrust until MAVROS is connected and 100 setpoints
             went out (PX4 refuses OFFBOARD without a setpoint stream)
  GROUNDED   idle thrust; waits for request_arm() (the takeoff command)
  ARMING     request OFFBOARD, then arm (retried every second, 10 s timeout);
             motions are held back until armed (``ready_for_motion``)
  FLYING     FlightController output
  LANDING    after the land motion: keep control until the ToF reads the
             floor (or 3 s)
  TOUCHDOWN  zero thrust and PX4's AUTO.LAND mode, whose land detector
             disarms the drone (force disarm after 15 s); with
             disarm_after_landing: false (sim) it stays armed at idle instead,
             and the next takeoff needs no re-arming
Failsafes: ToF older than 1 s while flying -> sink at slightly below hover
thrust for up to 4 s, then idle + disarm. Node shutdown while still armed ->
AUTO.LAND if on the ground (PX4 disarms itself), else force disarm.
"""

from __future__ import annotations

import enum
import math
import time
from typing import Optional

import numpy as np
from geometry_msgs.msg import PoseStamped, Quaternion
from mavros_msgs.msg import ManualControl, State, StatusText, Thrust
from mavros_msgs.srv import CommandBool, CommandLong, SetMode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range

from .flight_control import FlightController, FlightGains, Reference, VelocityEstimator, euler_from_quaternion


class Phase(enum.Enum):
    PREFLIGHT = "preflight"
    GROUNDED = "grounded"
    ARMING = "arming"
    FLYING = "flying"
    LANDING = "landing"
    TOUCHDOWN = "touchdown"
    FAILSAFE = "failsafe"


class MavrosBackend:
    PREFLIGHT_COUNT = 100
    RANGE_TIMEOUT = 1.0
    POSE_TIMEOUT = 0.5  # s: an older horizontal pose is dropped (open loop again) rather than used
    POSE_VEL_TAU = 0.1  # s: low-pass on the velocity differentiated from the pose
    ARM_TIMEOUT = 10.0
    TOUCHDOWN_TIMEOUT = 3.0
    DISARM_TIMEOUT = 40.0  # s on the floor waiting for PX4 (LAND mode) to disarm by itself
    FAILSAFE_SINK_S = 4.0
    FAILSAFE_SINK_THRUST = 0.95  # x hover thrust

    def __init__(self, node, gains: FlightGains, range_topic: str, imu_topic: str, pose_topic: str = ""):
        self.node = node
        self.log = node.get_logger()
        self.ctl = FlightController(gains)
        self.phase = Phase.PREFLIGHT
        self.state = State()
        self._preflight = 0
        self._last_request = 0.0
        self._arm_started = 0.0
        self._phase_since = time.monotonic()
        self.last_cmd = None

        self.pub_att = node.create_publisher(PoseStamped, "/mavros/setpoint_attitude/attitude", 10)
        self.pub_thrust = node.create_publisher(Thrust, "/mavros/setpoint_attitude/thrust", 10)
        self.pub_manual = node.create_publisher(ManualControl, "/mavros/manual_control/send", 10)
        node.create_subscription(Range, range_topic, self._on_range, qos_profile_sensor_data)
        node.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
        node.create_subscription(State, "/mavros/state", self._on_state, 10)
        node.create_subscription(StatusText, "/mavros/statustext/recv", self._on_statustext, 10)
        if pose_topic:
            node.create_subscription(PoseStamped, pose_topic, self._on_pose, qos_profile_sensor_data)
        self.cli_mode = node.create_client(SetMode, "/mavros/set_mode")
        self.cli_arm = node.create_client(CommandBool, "/mavros/cmd/arming")
        self.cli_cmd = node.create_client(CommandLong, "/mavros/cmd/command")
        self._pose0: Optional[np.ndarray] = None
        self._last_pose_xy: Optional[np.ndarray] = None
        self._pose_time = -math.inf
        self._pose_vel = (VelocityEstimator(self.POSE_VEL_TAU), VelocityEstimator(self.POSE_VEL_TAU))
        self.on_abort = None  # set by primitives_node: called with a reason when a takeoff cannot happen
        self.log.info(f"MAVROS backend: range={range_topic} imu={imu_topic} pose={pose_topic or '(none: open-loop xy)'}")

    # ------------------------------------------------------------------ #
    # Measurements
    # ------------------------------------------------------------------ #
    def _on_range(self, msg: Range):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.ctl.on_range(time.monotonic(), float(msg.range))

    def _on_imu(self, msg: Imu):
        q = msg.orientation
        self.ctl.on_attitude(*euler_from_quaternion(q.x, q.y, q.z, q.w))

    def _on_state(self, msg: State):
        self.state = msg

    def _on_statustext(self, msg):
        """Relay PX4's own messages (pre-arm check failures etc.) into this node's log."""
        text = getattr(msg, "text", "")
        if getattr(msg, "severity", 6) <= 4:
            self.log.warn(f"PX4: {text}")
        else:
            self.log.info(f"PX4: {text}")

    def _on_pose(self, msg: PoseStamped):
        p = np.array([msg.pose.position.x, msg.pose.position.y])
        self._last_pose_xy = p  # captured as the origin at arming
        if self._pose0 is None:
            return
        now = time.monotonic()
        d = p - self._pose0
        h = self.ctl.heading0  # ENU -> takeoff frame
        xy = (math.cos(h) * d[0] + math.sin(h) * d[1], -math.sin(h) * d[0] + math.cos(h) * d[1])
        vel = [est.update(now, v) for est, v in zip(self._pose_vel, xy)]
        self._pose_time = now
        self.ctl.on_position(xy, vel)

    def _check_pose_age(self, now: float):
        """Fall back to open-loop horizontal control when the pose stops arriving."""
        if self.ctl.xy is not None and now - self._pose_time > self.POSE_TIMEOUT:
            self.log.warn(f"Horizontal pose older than {self.POSE_TIMEOUT:.1f} s: open-loop xy until it returns.")
            self.ctl.xy = None
            for est in self._pose_vel:
                est.reset()

    @property
    def range_age(self) -> float:
        return float("inf") if self.ctl.z_time is None else time.monotonic() - self.ctl.z_time

    # ------------------------------------------------------------------ #
    # Hooks called by PrimitivesNode
    # ------------------------------------------------------------------ #
    def ready_for_motion(self) -> bool:
        return self.phase in (Phase.FLYING, Phase.LANDING)

    def request_arm(self):
        if self.phase in (Phase.FLYING, Phase.ARMING):
            return
        if self.phase == Phase.PREFLIGHT:
            self.log.warn("Takeoff requested during preflight: will arm as soon as MAVROS is ready.")
        self._set_phase(Phase.ARMING)
        self._arm_started = time.monotonic()
        self._last_request = 0.0

    def request_disarm(self):
        """Called when the land motion has finished: confirm touchdown, then disarm."""
        if self.phase == Phase.FLYING:
            self._set_phase(Phase.LANDING)

    def send(self, position, yaw, velocity, acceleration, yaw_rate):
        now = time.monotonic()
        ph = self.phase
        cmd = None

        if ph == Phase.PREFLIGHT:
            self._preflight += 1
            if self._preflight >= self.PREFLIGHT_COUNT and self.state.connected:
                self.log.info("Preflight complete, MAVROS connected.")
                self._set_phase(Phase.GROUNDED)
            self._publish(0.0, self.ctl.idle(0.0).quaternion)
            return
        if ph == Phase.ARMING:
            if self.state.connected and now - self._last_request > 1.0:
                self._last_request = now
                if self.state.mode != "OFFBOARD":
                    self._call(self.cli_mode, SetMode.Request(custom_mode="OFFBOARD"), "set OFFBOARD")
                elif not self.state.armed:
                    self._call(self.cli_arm, CommandBool.Request(value=True), "arm")
            if self.state.armed and self.state.mode == "OFFBOARD":
                if self.range_age > self.RANGE_TIMEOUT:
                    self.log.error("Armed but no bottom ToF data: refusing to fly, disarming.")
                    self._disarm()
                    self._abort("no bottom ToF data")
                    return
                self.ctl.capture_heading()
                self.ctl.reset()
                self._pose0 = self._last_pose_xy
                self.ctl.xy = None  # until the first pose relative to the new origin
                for est in self._pose_vel:
                    est.reset()
                self.log.info(f"Armed in OFFBOARD at z={self.ctl.z:.3f} m: flying.")
                self._set_phase(Phase.FLYING)
            elif now - self._arm_started > self.ARM_TIMEOUT:
                self.log.error(f"Could not arm within {self.ARM_TIMEOUT:.0f} s (mode={self.state.mode}).")
                self._set_phase(Phase.GROUNDED)
                self._abort("arming failed")
            self._publish(self.ctl.g.idle_thrust, self.ctl.idle(0.0).quaternion)
            return

        if ph in (Phase.FLYING, Phase.LANDING):
            if self.range_age > self.RANGE_TIMEOUT:
                self.log.error("Bottom ToF lost while flying: failsafe descent.")
                self._set_phase(Phase.FAILSAFE)
            elif not self.state.armed:
                self.log.warn("Vehicle disarmed externally.")
                self._set_phase(Phase.GROUNDED)
            else:
                self._check_pose_age(now)
                ref = Reference(np.asarray(position, float), np.asarray(velocity, float),
                                np.asarray(acceleration, float), float(yaw))
                cmd = self.ctl.update(now, ref)
                self.last_cmd = cmd
                self._publish(cmd.thrust, cmd.quaternion)
                if ph == Phase.LANDING and self.ctl.z is not None:
                    down = self.ctl.z < self.ctl.g.land_detect_m
                    if down or now - self._phase_since > self.TOUCHDOWN_TIMEOUT:
                        self.log.info(f"Touchdown (z={self.ctl.z:.3f} m): idle thrust until PX4 accepts a disarm.")
                        self._set_phase(Phase.TOUCHDOWN)
                        self._last_request = 0.0
                return

        if ph == Phase.TOUCHDOWN:
            # PX4 refuses a disarm until its own land detector agrees ("Disarming
            # denied: not landed"), and that detector does not run under OFFBOARD
            # attitude control. So hand the landed drone to PX4's LAND mode, which
            # detects the landing and disarms by itself. Force-disarm only as a last
            # resort: in the Duckiematrix the kill command left PX4 with stale
            # compass/baro, unable to arm again until the drone was restarted.
            if not self.state.armed:
                self.log.info("Disarmed.")
                self._set_phase(Phase.GROUNDED)
            elif not self.ctl.g.disarm_after_landing:
                self.log.info("On the ground: staying armed at idle thrust (disarm_after_landing: false).")
                self._set_phase(Phase.GROUNDED)
            elif now - self._phase_since > self.DISARM_TIMEOUT:
                self.log.error("PX4 did not disarm in LAND mode: force-disarming.")
                self._force_disarm_async()
                self._set_phase(Phase.GROUNDED)
            elif now - self._last_request > 1.0:
                self._last_request = now
                self._request_land_mode()
            self._publish(0.0, self.ctl.idle(0.0).quaternion)
            return

        if self.phase == Phase.FAILSAFE:
            if now - self._phase_since > self.FAILSAFE_SINK_S or not self.state.armed:
                self._disarm()
            else:
                self._publish(self.FAILSAFE_SINK_THRUST * self.ctl.g.k, self.ctl.idle(0.0).quaternion)
            return

        # GROUNDED
        self._publish(self.ctl.g.idle_thrust if self.state.armed else 0.0, self.ctl.idle(0.0).quaternion)

    def status(self) -> dict:
        c = self.last_cmd
        return {
            "phase": self.phase.value,
            "armed": bool(self.state.armed),
            "mode": self.state.mode,
            "z": self.ctl.z,
            "yaw_rel": self.ctl.yaw_rel,
            "xy": None if self.ctl.xy is None else [float(v) for v in self.ctl.xy],
            "thrust": None if c is None else c.thrust,
            "roll": None if c is None else c.roll,
            "pitch": None if c is None else c.pitch,
            "range_age": self.range_age if math.isfinite(self.range_age) else None,
        }

    def shutdown(self, timeout: float = 2.0):
        """Leave the vehicle disarmed.

        On the ground: switch to PX4's LAND mode and wait (up to
        DISARM_TIMEOUT) for PX4 to disarm by itself. Airborne, or if that does
        not happen: force-disarm (PX4 kill code), as the LX node does. The kill
        is avoided when possible because in the Duckiematrix it left PX4 unable
        to arm again until the virtual drone was restarted."""
        import rclpy

        def spin_until(pred, seconds):
            t0 = time.time()
            while rclpy.ok() and not pred() and time.time() - t0 < seconds:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            return pred()

        if not self.state.armed:
            self.log.info("Shutdown: vehicle already disarmed.")
            return
        on_ground = self.ctl.z is not None and self.ctl.z < self.ctl.g.land_detect_m and self.range_age < 1.0
        # After a failsafe descent the ToF may be gone, but the vehicle is down (GROUNDED):
        # LAND mode still disarms it without the kill.
        if on_ground or self.phase in (Phase.GROUNDED, Phase.TOUCHDOWN):
            self.log.info("Shutdown on the ground: LAND mode, waiting for PX4 to disarm ...")
            t_end = time.time() + self.DISARM_TIMEOUT
            while time.time() < t_end and self.state.armed:
                self._request_land_mode()
                spin_until(lambda: not self.state.armed, 1.0)
            if not self.state.armed:
                self.log.info("Shutdown: disarmed by PX4.")
                return
            self.log.error("Shutdown: PX4 did not disarm in LAND mode.")

        req = CommandLong.Request(broadcast=False, command=400, confirmation=0, param1=0.0, param2=21196.0,
                                  param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0)
        if not self.cli_cmd.service_is_ready():
            self.log.error("Shutdown: /mavros/cmd/command not available, FCU may still be armed.")
            return
        fut = self.cli_cmd.call_async(req)
        if spin_until(fut.done, timeout):
            self.log.warn("Shutdown force-disarm acknowledged.")
        else:
            self.log.error("Shutdown force-disarm NOT acknowledged: verify the FCU is disarmed.")

    # ------------------------------------------------------------------ #
    def _set_phase(self, phase: Phase):
        if phase != self.phase:
            self.log.info(f"phase {self.phase.value} -> {phase.value}")
        self.phase = phase
        self._phase_since = time.monotonic()

    def _request_land_mode(self):
        if self.state.mode != "AUTO.LAND":
            self._call(self.cli_mode, SetMode.Request(custom_mode="AUTO.LAND"), "set AUTO.LAND")

    def _force_disarm_async(self):
        req = CommandLong.Request(broadcast=False, command=400, confirmation=0, param1=0.0, param2=21196.0,
                                  param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0)
        self._call(self.cli_cmd, req, "force disarm")

    def _abort(self, reason: str):
        if self.on_abort is not None:
            self.on_abort(reason)

    def _disarm(self):
        self._call(self.cli_arm, CommandBool.Request(value=False), "disarm")
        self._publish(0.0, self.ctl.idle(0.0).quaternion)
        self._set_phase(Phase.GROUNDED)

    def _call(self, client, request, what: str):
        if not client.service_is_ready():
            self.log.warn(f"{what}: service not available yet")
            return
        fut = client.call_async(request)

        def done(f):
            res = f.result()
            ok = res is not None and bool(getattr(res, "success", getattr(res, "mode_sent", True)))
            detail = f" (result={getattr(res, 'result', '?')})" if res is not None and not ok else ""
            # rclpy forbids logging at two severities from one call site: keep two calls
            if ok:
                self.log.info(f"{what}: ok")
            else:
                self.log.warn(f"{what}: REJECTED{detail}")

        fut.add_done_callback(done)

    def _publish(self, thrust: float, q):
        stamp = self.node.get_clock().now().to_msg()
        att = PoseStamped()
        att.header.stamp = stamp
        att.header.frame_id = "map"
        att.pose.orientation = Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))
        self.pub_att.publish(att)
        th = Thrust()
        th.header.stamp = stamp
        th.thrust = float(thrust)
        self.pub_thrust.publish(th)
        mc = ManualControl()
        mc.header.stamp = stamp
        mc.x = mc.y = mc.z = mc.r = 0.0
        self.pub_manual.publish(mc)
