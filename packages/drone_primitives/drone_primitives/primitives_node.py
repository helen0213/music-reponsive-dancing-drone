#!/usr/bin/env python3
"""primitives_node: executes movement primitives and patterns as smooth setpoint streams.

Interface (all names are OUR OWN internal topics, not Duckietown's):

  subscribes  show/cmd_safe     std_msgs/String   JSON command, already vetted by safety_node
                                {"primitive": "bounce", "params": {"dz": 0.15},
                                 "duration": 0.9, "emergency": false, "abort": false}
  publishes   show/motion_event std_msgs/String   JSON {"event": "motion_start"|"motion_end",
                                "primitive": ..., "wall_time_s": ..., "duration_s": ...}
              primitives/state  std_msgs/String   JSON at the control rate: reference
                                (x, y, z, yaw) and, with the MAVROS backend, the measured
                                altitude / yaw, thrust, tilt and flight phase (telemetry)
  actions     primitives/<name> drone_interfaces/action/Primitive, one server per primitive
                                (hover, ascend, descend, translate, yaw, takeoff, land,
                                bounce, side_step, circle, spin). Only if drone_interfaces
                                is built. Actions bypass safety_node: they are for testing
                                and characterization (sim_runner); the show uses the topics.

Commands are queued and executed one after the other. ``emergency`` or ``land``
flushes the queue and descends; ``abort`` flushes the queue and freezes in
place before running the command (used by the safety watchdog's hover).

Backends (parameter ``backend``):
  none    log only (default, also what the in-process tests and subclasses use)
  mavros  fly through PX4 OFFBOARD via MAVROS: see mavros_backend.py and
          flight_control.py (altitude PID on the bottom ToF + feedforward,
          yaw in the attitude setpoint, open-loop tilt for horizontal moves)
Subclasses may still override ``send_setpoint`` / ``request_arm`` /
``request_disarm`` (as tests/duckiematrix_playback.py does).
"""

import collections
import json
import math
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .primitives import Motion, build_motion, motion_reference
from .trajectory import PEAK_VEL_FACTOR, Limits, time_scale_for_limits


class Job:
    """Completion handle for a motion submitted through :meth:`PrimitivesNode.submit`."""

    def __init__(self, motion: Motion):
        self.motion = motion
        self.done = threading.Event()
        self.success = False
        self.message = ""
        self.started: Optional[float] = None  # monotonic
        self.ended: Optional[float] = None

    def finish(self, success: bool, message: str = ""):
        if not self.done.is_set():
            self.success, self.message, self.ended = success, message, time.monotonic()
            self.done.set()


class PrimitivesNode(Node):
    def __init__(self):
        super().__init__("primitives_node")
        self.declare_parameter("config_path", "")
        self.declare_parameter("hover_altitude", 1.0)  # m, takeoff target
        self.declare_parameter("control_rate", 20.0)  # Hz, setpoint stream rate (PX4 needs > 2 Hz)
        self.declare_parameter("land_speed", 0.25)  # m/s, nominal descent speed
        self.declare_parameter("backend", "none")  # none | mavros
        self.declare_parameter("flight_config", "")  # flight.yaml (gains)
        self.declare_parameter("flight_profile", "sim")  # section of flight.yaml
        self.declare_parameter("imu_topic", "/mavros/imu/data")
        self.declare_parameter("pose_topic", "")  # optional geometry_msgs/PoseStamped, ENU
        self.declare_parameter("enable_actions", True)
        # False only for characterization sweeps (sim_runner): motions that
        # exceed limits.yaml are then flown as commanded instead of stretched.
        self.declare_parameter("enforce_limits", True)

        cfg = self.get_parameter("config_path").value
        if cfg:
            self.limits = Limits.from_yaml(cfg)
        else:
            self.limits = Limits()
            self.get_logger().warn("No config_path given: using default limits.")
        self.hover_altitude = float(self.get_parameter("hover_altitude").value)
        self.land_speed = float(self.get_parameter("land_speed").value)
        rate = float(self.get_parameter("control_rate").value)

        # Current commanded state (relative to the takeoff point).
        self.anchor = np.zeros(3)
        self.anchor_yaw = 0.0
        self.position = np.zeros(3)
        self.yaw = 0.0
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)
        self.queue = collections.deque()
        self.current: Optional[Motion] = None
        self.current_start = 0.0
        self.landing = False
        self._lock = threading.RLock()
        self._jobs = {}  # id(queued Motion) -> Job
        self._current_job: Optional[Job] = None

        self.backend = self._make_backend()
        if self.backend is not None:
            self.backend.on_abort = lambda reason: self._freeze(f"takeoff aborted: {reason}")

        self.create_subscription(String, "show/cmd_safe", self._on_cmd, 10)
        self.pub_event = self.create_publisher(String, "show/motion_event", 10)
        self.pub_state = self.create_publisher(String, "primitives/state", 10)
        self.create_timer(1.0 / rate, self._step)
        self._action_servers = self._make_action_servers() if self.get_parameter("enable_actions").value else []
        self.get_logger().info(f"primitives_node ready (backend={self.get_parameter('backend').value}).")

    # ------------------------------------------------------------------ #
    # Backend / drone-facing hooks (subclasses may override these three)
    # ------------------------------------------------------------------ #
    def _make_backend(self):
        kind = str(self.get_parameter("backend").value or "none")
        if kind == "none":
            return None
        if kind != "mavros":
            raise ValueError(f"unknown backend '{kind}' (none | mavros)")
        import os

        from .flight_control import FlightGains
        from .mavros_backend import MavrosBackend

        path = self.get_parameter("flight_config").value
        profile = self.get_parameter("flight_profile").value
        gains = FlightGains.from_yaml(path, profile) if path else FlightGains()
        if not path:
            self.get_logger().warn("No flight_config given: using the built-in (sim) gains.")
        try:
            range_topic = self.get_parameter("range_topic").value
        except Exception:  # not declared yet (the player declares it in the same process)
            vehicle = os.environ.get("VEHICLE_NAME", "dd24")
            self.declare_parameter("range_topic", f"/{vehicle}/bottom_tof_driver_node/range")
            range_topic = self.get_parameter("range_topic").value
        return MavrosBackend(self, gains, range_topic, self.get_parameter("imu_topic").value,
                             self.get_parameter("pose_topic").value)

    def send_setpoint(self, position, yaw, velocity, yaw_rate):
        """Send one setpoint (position m and yaw rad relative to the takeoff
        point/heading, velocity m/s, yaw_rate rad/s; ``self.acceleration`` holds
        the reference acceleration). No-op without a backend."""
        if self.backend is not None:
            self.backend.send(position, yaw, velocity, self.acceleration, yaw_rate)
        else:
            self.get_logger().debug(
                f"[no-op send_setpoint] pos={np.round(position, 3)} yaw={yaw:.3f}",
                throttle_duration_sec=1.0,
            )

    def request_arm(self):
        """Arm + OFFBOARD before takeoff (the backend holds motions until armed)."""
        if self.backend is not None:
            self.backend.request_arm()
        else:
            self.get_logger().warn("request_arm(): no backend (no-op).")

    def request_disarm(self):
        """After the land motion: the backend waits for touchdown, then disarms."""
        if self.backend is not None:
            self.backend.request_disarm()
        else:
            self.get_logger().warn("request_disarm(): no backend (no-op).")

    def ready_for_motion(self) -> bool:
        return self.backend is None or self.backend.ready_for_motion()

    def shutdown_backend(self):
        if self.backend is not None:
            self.backend.shutdown()

    # ------------------------------------------------------------------ #
    # Commands
    # ------------------------------------------------------------------ #
    def _on_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            name = cmd["primitive"]
            params = dict(cmd.get("params") or {})
            duration = float(cmd["duration"]) if "duration" in cmd else None
            emergency = bool(cmd.get("emergency", False))
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f"Bad command {msg.data!r}: {exc}")
            return

        if emergency or name == "land":
            self._begin_landing(emergency)
            return
        if cmd.get("abort"):  # e.g. watchdog hover: drop everything, freeze in place
            self._freeze("aborted by safety")
        try:
            self.submit(name, params, duration)
        except (KeyError, ValueError) as exc:
            self.get_logger().error(f"Rejected '{name}': {exc}")

    def submit(self, name: str, params: dict, duration: Optional[float], check_envelope: bool = False) -> Job:
        """Queue a primitive; returns a :class:`Job` that completes when it ends.

        Raises ValueError/KeyError if it cannot be built (or, with
        ``check_envelope``, if it would leave the altitude band or geofence)."""
        params = dict(params or {})
        if name == "land":
            return self._begin_landing(False)
        with self._lock:
            if self.landing:
                raise ValueError("landing in progress")
            if name == "takeoff":
                params.setdefault("altitude", self.hover_altitude)
                duration = duration or max(2.0, PEAK_VEL_FACTOR * params["altitude"] / self.land_speed)
            motion = build_motion(name, params, duration)
            if check_envelope:
                self._check_envelope(motion)
            if name == "takeoff":
                self.request_arm()
            job = Job(motion)
            self._jobs[id(motion)] = job
            self.queue.append(motion)
            return job

    def _check_envelope(self, motion: Motion):
        """Altitude band / geofence check for commands that bypass safety_node."""
        lim = self.limits
        start = self.anchor.copy()
        for m in ([self.current] if self.current is not None else []) + list(self.queue):
            start = start + m.final_offset[0]
        pk = motion.peaks()
        lo, hi = start + pk.offset_min, start + pk.offset_max
        if motion.name != "takeoff" and (lo[2] < lim.altitude_min - 1e-6 or hi[2] > lim.altitude_max + 1e-6):
            raise ValueError(f"z range [{lo[2]:.2f}, {hi[2]:.2f}] outside [{lim.altitude_min}, {lim.altitude_max}] m")
        if max(abs(lo[0]), abs(hi[0])) > lim.geofence_half_x + 1e-6 or max(abs(lo[1]), abs(hi[1])) > lim.geofence_half_y + 1e-6:
            raise ValueError("motion leaves the geofence")

    def _drop_queue(self, reason: str):
        for m in self.queue:
            job = self._jobs.pop(id(m), None)
            if job:
                job.finish(False, reason)
        self.queue.clear()

    def _freeze(self, reason: str):
        """Drop the queue and stop the current motion where it is."""
        with self._lock:
            self._drop_queue(reason)
            if self.current is not None:
                self.anchor = self.position.copy()
                self.anchor_yaw = self.yaw
                self.current = None
                if self._current_job:
                    self._current_job.finish(False, reason)
                    self._current_job = None

    def cancel(self, job: Job):
        """Cancel a submitted job: drop it if queued, freeze in place if running."""
        with self._lock:
            if self._current_job is job:
                self._freeze("canceled")
                return
            for m in list(self.queue):
                if self._jobs.get(id(m)) is job:
                    self.queue.remove(m)
                    self._jobs.pop(id(m), None)
                    job.finish(False, "canceled")

    def _begin_landing(self, emergency: bool) -> Job:
        """Flush everything and descend from the current commanded height."""
        self._freeze("landing")
        with self._lock:
            self.landing = True
            z = max(float(self.position[2]), 0.0)
            duration = max(2.0, PEAK_VEL_FACTOR * z / self.land_speed)
            motion = build_motion("land", {"altitude": z}, duration)
            job = Job(motion)
            self._jobs[id(motion)] = job
            self.queue.append(motion)
        self.get_logger().warn(f"{'EMERGENCY ' if emergency else ''}landing from z={z:.2f} m over {duration:.1f} s")
        return job

    def _limit_motion(self, motion: Motion) -> Motion:
        """Stretch a motion in time so it respects the configured limits."""
        if not self.get_parameter("enforce_limits").value:
            return motion
        pk = motion.peaks()
        f = time_scale_for_limits(pk.velocity, pk.acceleration, pk.yaw_rate_dps, self.limits)
        if f > 1.0 + 1e-6 and motion.name not in ("land",):
            self.get_logger().warn(f"'{motion.name}' exceeds limits: slowing x{f:.2f}.")
            return motion.with_duration(motion.duration * f)
        return motion

    def _publish_event(self, event: str, motion: Motion):
        m = String()
        m.data = json.dumps(
            {"event": event, "primitive": motion.name, "wall_time_s": time.time(), "duration_s": motion.duration}
        )
        self.pub_event.publish(m)

    def _publish_state(self, now: float):
        state = {
            "t": now,
            "wall_time_s": time.time(),
            "primitive": self.current.name if self.current is not None else None,
            "ref": [float(v) for v in self.position] + [float(self.yaw)],
        }
        if self.backend is not None:
            state.update(self.backend.status())
        m = String()
        m.data = json.dumps(state)
        self.pub_state.publish(m)

    # ------------------------------------------------------------------ #
    def _step(self):
        now = time.monotonic()
        with self._lock:
            if self.current is None and self.queue and self.ready_for_motion():
                queued = self.queue.popleft()
                self._current_job = self._jobs.pop(id(queued), None)
                self.current = self._limit_motion(queued)
                self.current_start = now
                if self._current_job:
                    self._current_job.started = now
                self._publish_event("motion_start", self.current)

            velocity = np.zeros(3)
            acceleration = np.zeros(3)
            yaw_rate = 0.0
            if self.current is not None:
                t = now - self.current_start
                off, velocity, acceleration, yaw_off, yaw_rate = motion_reference(self.current, t)
                self.position = self.anchor + off
                self.yaw = self.anchor_yaw + yaw_off
                if t >= self.current.duration:
                    off_f, yaw_f = self.current.final_offset
                    self.anchor = self.anchor + off_f
                    self.anchor_yaw += yaw_f
                    self._publish_event("motion_end", self.current)
                    finished = self.current
                    self.current = None
                    if self._current_job:
                        self._current_job.finish(True, "done")
                        self._current_job = None
                    if finished.name == "land":
                        self.anchor[2] = 0.0
                        self.position = self.anchor.copy()
                        self.request_disarm()
                        self.landing = False
            else:
                self.position = self.anchor.copy()
                self.yaw = self.anchor_yaw
            self.velocity, self.acceleration = velocity, acceleration

        self.send_setpoint(self.position, self.yaw, velocity, yaw_rate)
        self._publish_state(now)

    # ------------------------------------------------------------------ #
    # ROS 2 actions (Track A item 1)
    # ------------------------------------------------------------------ #
    def _make_action_servers(self):
        try:
            from drone_interfaces.action import Primitive
            from rclpy.action import ActionServer, CancelResponse, GoalResponse
            from rclpy.callback_groups import ReentrantCallbackGroup
        except ImportError:
            self.get_logger().warn("drone_interfaces not built: action servers disabled (topics still work).")
            return []
        from .primitives import PRIMITIVES

        group = ReentrantCallbackGroup()
        servers = []
        for name in PRIMITIVES:
            servers.append(
                ActionServer(
                    self,
                    Primitive,
                    f"primitives/{name}",
                    execute_callback=lambda gh, n=name: self._execute_action(gh, n, Primitive),
                    goal_callback=lambda _req: GoalResponse.ACCEPT,
                    cancel_callback=lambda _gh: CancelResponse.ACCEPT,
                    callback_group=group,
                )
            )
        return servers

    def _execute_action(self, goal_handle, name: str, Primitive):
        req = goal_handle.request
        result = Primitive.Result()
        try:
            params = json.loads(req.params_json) if req.params_json else {}
            job = self.submit(name, params, req.duration if req.duration > 0 else None, check_envelope=True)
        except (ValueError, KeyError, TypeError) as exc:
            goal_handle.abort()
            result.success, result.message = False, f"rejected: {exc}"
            return result

        fb = Primitive.Feedback()
        while not job.done.wait(0.1):
            if goal_handle.is_cancel_requested:
                self.cancel(job)
                break
            with self._lock:
                running = self._current_job is job
                elapsed = time.monotonic() - job.started if job.started else 0.0
                fb.state = "running" if running else "queued"
                fb.elapsed_s = float(elapsed)
                fb.progress = float(min(elapsed / self.current.duration, 1.0)) if running and self.current else 0.0
                fb.z_ref, fb.yaw_ref_deg = float(self.position[2]), math.degrees(self.yaw)
            st = self.backend.status() if self.backend is not None else {}
            fb.z = float(st["z"]) if st.get("z") is not None else float("nan")
            fb.yaw_deg = math.degrees(st["yaw_rel"]) if st.get("yaw_rel") is not None else float("nan")
            goal_handle.publish_feedback(fb)

        job.done.wait(1.0)
        st = self.backend.status() if self.backend is not None else {}
        result.success, result.message = job.success, job.message
        result.duration_s = float((job.ended or time.monotonic()) - (job.started or time.monotonic()))
        result.final_error_z = float(self.position[2] - st["z"]) if st.get("z") is not None else float("nan")
        result.final_error_yaw_deg = (
            math.degrees(math.atan2(math.sin(self.yaw - st["yaw_rel"]), math.cos(self.yaw - st["yaw_rel"])))
            if st.get("yaw_rel") is not None else float("nan")
        )
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif job.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main(args=None):
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    # Keep the ROS context alive on Ctrl-C so the force-disarm below can still
    # reach MAVROS (same pattern as the LX's altitude_pid_node).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PrimitivesNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        node.shutdown_backend()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
