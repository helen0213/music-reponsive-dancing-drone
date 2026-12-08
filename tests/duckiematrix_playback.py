"""Run Part D against the running piddemo workbench's altitude PID and bottom ToF."""
import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for directory in ("packages/show_runner", "packages/drone_primitives", "libraries/music_tools"):
    sys.path.insert(0, str(ROOT / directory))

RANGE_TOPIC = "/piddemo/bottom_tof_driver_node/range"
FIXTURE = ROOT / "assets/schemas/part_d_bounces.json"


def hold_attitude(dx, dy, vx, vy):
    """ENU error (target minus position) and velocity to a bounded tilt at yaw +90°."""
    east = 1.2 * dx - 1.6 * vx
    north = 1.2 * dy - 1.6 * vy
    scale = max(1.0, math.hypot(east, north) / (9.81 * math.tan(math.radians(8))))
    east, north = east / scale, north / scale
    pitch = math.atan2(north, 9.81)
    roll = math.atan2(east, math.hypot(9.81, north))
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    h = math.sqrt(0.5)
    return (h * (sr * cp - cr * sp), h * (cr * sp + sr * cp),
            h * (cr * cp - sr * sp), h * (cr * cp + sr * sp))


def run(out, heat_waves=False):
    marker = Path("/data/config/robot_hardware")
    if (os.getenv("VEHICLE_NAME") != "piddemo" or not marker.is_file()
            or marker.read_text().strip() != "virtual"):
        raise RuntimeError("Run inside the piddemo Duckiematrix virtual workbench.")

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import State
    from sensor_msgs.msg import Range
    from std_msgs.msg import Empty, Float64
    from std_srvs.srv import Trigger
    from drone_primitives.primitives_node import PrimitivesNode
    from show_runner.player_node import PlayerNode
    from show_runner.safety_node import SafetyNode

    hover_altitude = 0.8 if heat_waves else 0.5  # heat_waves: the show altitude the schedule is generated for
    schedule = ROOT / "assets/music/heat_waves_clip.bounce.schedule.json" if heat_waves else FIXTURE
    fixture = json.loads(schedule.read_text())
    if any(m["primitive"] not in ("bounce", "hover") for m in fixture):
        raise ValueError("This checkpoint measures vertical bounces only.")

    highest_target = hover_altitude + max([0.0] + [m["params"]["dz"] for m in fixture if m["primitive"] == "bounce"])
    highest_measured = hover_altitude + 1.25 * (highest_target - hover_altitude) + 0.05
    config_dir = ROOT / ("assets/config" if heat_waves else "tests/duckiematrix_config")

    class VerticalExecutor(PrimitivesNode):
        """Bridge only the validated vertical fixture to the existing PID parameter."""
        def __init__(self):
            super().__init__()
            self.pid = AsyncParameterClient(self, "/altitude_pid_node")
            self.enabled = False
            self.pending = None
            self.last_target = None
            self.finished = False

        def request_arm(self):
            pass  # The virtual PID owns MAVROS arming.

        def request_disarm(self):
            self.finished = True  # Wait for ToF touchdown before stopping control.

        def send_setpoint(self, position, yaw, velocity, yaw_rate):
            if not self.enabled:
                return
            if self.pending is not None:
                if not self.pending.done():
                    if time.monotonic() - self.sent_at > 1:
                        raise RuntimeError("PID setpoint response timed out")
                    return
                check_write(self.pending.result())
                self.pending = None
            z = float(position[2])
            if any(abs(v) > 1e-6 for v in (*position[:2], yaw)) or not 0 <= z <= (highest_target + 1e-6 if heat_waves else 0.7):
                raise ValueError("Setpoint outside the vertical checkpoint envelope")
            if z != self.last_target:
                self.pending = self.pid.set_parameters([Parameter("setpoint_z", value=z)])
                self.sent_at = time.monotonic()
                self.last_target = z

    def check_write(response):
        if not response or not response.results or not all(r.successful for r in response.results):
            raise RuntimeError("Virtual PID rejected the parameter update")

    limits_args = []
    if heat_waves:
        for name in ("safety_node", "primitives_node"):
            limits_args.extend(["-p", f"{name}:config_path:={config_dir / 'limits.yaml'}"])

    rclpy.init(args=[*limits_args,"--ros-args", "-p", f"schedule_path:={schedule}",
                     "-p", f"player_node:config_path:={config_dir}",
                     "-p", f"log_dir:={out.resolve()}", "-p", f"hover_altitude:={hover_altitude}", "-p", "takeoff_duration_s:=10.0",
                     "-p", f"range_topic:={RANGE_TOPIC}"])
    executor = SingleThreadedExecutor()
    probe = Node("part_d_duckiematrix_probe")
    nodes = [probe]
    executor.add_node(probe)
    active = False
    z = None
    stamp = 0.0
    state = None

    xy = velocity = anchor = None
    pose_time = velocity_time = -math.inf
    peak_drift = 0.0
    drift = math.inf

    def on_pose(msg):
        nonlocal xy, pose_time
        pos = msg.pose.position
        if math.isfinite(pos.x) and math.isfinite(pos.y):
            xy, pose_time = (pos.x, pos.y), time.monotonic()

    def on_velocity(msg):
        nonlocal velocity, velocity_time
        v = msg.twist.linear
        if math.isfinite(v.x) and math.isfinite(v.y):
            velocity, velocity_time = (v.x, v.y), time.monotonic()

    def horizontal_ready():
        return time.monotonic() - min(pose_time, velocity_time) < 0.5

    def hold_xy():
        nonlocal peak_drift, drift
        if anchor is None or not horizontal_ready():
            return
        dx, dy = anchor[0] - xy[0], anchor[1] - xy[1]
        drift = math.hypot(dx, dy)
        peak_drift = max(peak_drift, drift)
        msg = PoseStamped()
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = hold_attitude(dx, dy, *velocity)
        attitude.publish(msg)

    last_range = None

    def on_range(msg):
        nonlocal z, stamp, last_range
        last_range = (msg.range, msg.min_range, msg.max_range)
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            z, stamp = msg.range, time.monotonic()

    def on_state(msg):
        nonlocal state
        state = msg

    def wait_for(predicate, seconds, label, monitor=False):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            executor.spin_once(timeout_sec=0.05)
            if monitor and heat_waves and not horizontal_ready():
                raise RuntimeError("Lost MAVROS horizontal pose or velocity")
            if monitor and (time.monotonic() - stamp > 0.5 or z > (highest_measured if heat_waves else 0.85)):
                raise RuntimeError("Lost bottom ToF or exceeded virtual altitude envelope")

    def result(future):
        wait_for(future.done, 5, "ROS service response")
        return future.result()

    try:
        if heat_waves:
            probe.create_subscription(PoseStamped, "/mavros/local_position/pose", on_pose, qos_profile_sensor_data)
            probe.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", on_velocity, qos_profile_sensor_data)
            attitude = probe.create_publisher(PoseStamped, "/dd24/attitude_override", 10)
            probe.create_timer(0.05, hold_xy)
        probe.create_subscription(Range, RANGE_TOPIC, on_range, qos_profile_sensor_data)
        # MAVROS can latch the last state. A late volatile subscriber may
        # receive nothing until the vehicle changes state again.
        state_topic = "/mavros/state"
        def preflight_status():
            now = time.monotonic()
            age = None if z is None else round(now - stamp, 2)
            flags = {"connected": bool(state and state.connected),
                     "armed": bool(state and state.armed),
                     "OFFBOARD": bool(state and state.mode == "OFFBOARD"),
                     "live_ToF": z is not None and now - stamp < 0.5,
                     "grounded": z is not None and z < 0.08}
            if heat_waves:
                flags["live_xy"] = horizontal_ready()
                flags["attitude_input"] = attitude.get_subscription_count() > 0
            return {"ready": all(flags.values()), "waiting_for": [k for k, v in flags.items() if not v],
                    "state_received": state is not None, "mode": state.mode if state else None,
                    "state_publishers": probe.count_publishers(state_topic),
                    "tof_publishers": probe.count_publishers(RANGE_TOPIC), "valid_z_m": z,
                    "valid_tof_age_s": age,
                    "last_range_min_max": [str(v) for v in last_range] if last_range else None,
                    "pid_service": gate.service_is_ready()}

        # Cover volatile and transient-local publishers, even if MAVROS
        # starts after discovery. The callbacks only replace the last state.
        probe.create_subscription(State, state_topic, on_state, qos_profile_sensor_data)
        probe.create_subscription(State, state_topic, on_state,
                                  QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                             durability=DurabilityPolicy.TRANSIENT_LOCAL))
        takeoff = probe.create_publisher(Empty, "show/takeoff", 10)
        start = probe.create_publisher(Float64, "show/start_at" if heat_waves else "show/start_in", 10)
        gate = probe.create_client(Trigger, "/enable_altitude_control")
        next_print = 0.0
        def ready():
            nonlocal next_print
            now = time.monotonic()
            if now >= next_print:
                print("PREFLIGHT", json.dumps(preflight_status()), flush=True)
                next_print = now + 5
            return (state and state.connected and state.armed and state.mode == "OFFBOARD"
                    and z is not None and z < 0.08 and now - stamp < 0.5
                    and (not heat_waves or (horizontal_ready() and attitude.get_subscription_count() > 0)))

        try:
            wait_for(ready, 40, "virtual vehicle preflight")
        except TimeoutError:
            status = preflight_status()
            out.mkdir(parents=True, exist_ok=True)
            (out / f"show_{time.time_ns()}.preflight.json").write_text(json.dumps(status, indent=2))
            raise SystemExit("PREFLIGHT timeout: " + json.dumps(status))
        for topic in ("/show/cmd_in", "/show/cmd_safe", "/show/motion_event"):
            if probe.count_publishers(topic):
                raise RuntimeError(f"Another show is running on {topic}")

        for cls in (PlayerNode, SafetyNode, VerticalExecutor):
            node = cls()
            nodes.append(node)
            executor.add_node(node)
        _, player, safety, motion = nodes
        lead = player.latency.lead_s("bounce")
        if not heat_waves and not math.isclose(lead, 0.470):
            raise RuntimeError(f"Expected 470 ms bounce lead; loaded {lead * 1000:g} ms")
        print(f"Duckiematrix bounce lead: {lead * 1000:g} ms", flush=True)
        player._log("trial_config", detail=f"bounce_lead_ms={lead * 1000:g} hover_m={hover_altitude}")
        wait_for(lambda: motion.pid.services_are_ready() and gate.service_is_ready()
                 and takeoff.get_subscription_count() and start.get_subscription_count()
                 and player.pub_cmd.get_subscription_count() and safety.pub_safe.get_subscription_count()
                 and motion.pub_event.get_subscription_count(), 15, "waiting for ROS graph discovery")

        names = ["kp", "ki", "kd", "k", "thrust_cap", "range_topic"]
        values = result(motion.pid.get_parameters(names)).values
        if (values[-1].string_value != RANGE_TOPIC or
                any(abs(v.double_value - expected) > 1e-6
                    for v, expected in zip(values, [0.1, 0, 0.08, 0.70036, 0.85]))):
            raise RuntimeError("PID configuration differs from the verified piddemo configuration")
        check_write(result(motion.pid.set_parameters([Parameter("setpoint_z", value=0.0)])))
        if heat_waves:
            if not horizontal_ready():
                raise RuntimeError("Lost horizontal feedback before takeoff")
            anchor = xy
            hold_xy()
            print(f"XY hold anchored at {anchor} m", flush=True)
        active = True  # Also clean up if the enable response is lost.
        reply = result(gate.call_async(Trigger.Request()))
        if not reply.success or "enabled" not in reply.message.lower():
            active = not (reply.success and "disabled" in reply.message.lower())
            raise RuntimeError(f"Start with PID idle. Gate replied: {reply.message}")
        motion.enabled = True
        takeoff.publish(Empty())
        stable_since = None

        def settled():
            nonlocal stable_since
            if heat_waves and (drift > 0.15 or math.hypot(*velocity) > 0.15):
                stable_since = None
                return False
            if motion.current is not None or not safety.logic.flying or abs(z - hover_altitude) >= 0.025:
                stable_since = None
                return False
            if stable_since is None:
                stable_since = stamp
            return stamp - stable_since >= 1.0

        wait_for(settled, 35, "takeoff did not settle", True)
        if heat_waves:
            # Mac playback and the player use the same nominal Unix song origin.
            print(f"XY drift at countdown: {drift:.3f} m (peak {peak_drift:.3f} m)", flush=True)
            player._log("xy_at_countdown", detail=f"drift_m={drift:.3f} peak_m={peak_drift:.3f}")
            origin = time.time() + 4.0
            print(f"AUDIO_START_AT {origin:.6f}", flush=True)
            start.publish(Float64(data=origin))
            player._log("audio_reference", detail="heat_waves_clip.wav; scheduled Mac playback")
        else:
            start.publish(Float64(data=1.0))
        wait_for(lambda: motion.finished and z < 0.08, 45, "show or landing incomplete", True)
    finally:
        if anchor is not None:
            player._log("xy_hold_end", detail=f"peak_m={peak_drift:.3f}")
            print(f"XY hold peak drift: {peak_drift:.3f} m", flush=True)
            anchor = None
        try:
            if active:
                motion.enabled = False
                # The PID gate toggles and can already have idled on stale range.
                # Zero gains first so an ambiguous gate state cannot produce thrust.
                check_write(result(motion.pid.set_parameters(
                    [Parameter(k, value=0.0) for k in ("kp", "ki", "kd", "k", "setpoint_z")])))
                reply = result(gate.call_async(Trigger.Request()))
                if reply.success and "enabled" in reply.message.lower():
                    reply = result(gate.call_async(Trigger.Request()))
                if not reply.success or "disabled" not in reply.message.lower():
                    raise RuntimeError(f"Could not confirm PID idle: {reply.message}")
                check_write(result(motion.pid.set_parameters(
                    [Parameter(k, value=v) for k, v in zip(names[:4], (0.1, 0.0, 0.08, 0.70036))])))
        finally:
            for node in reversed(nodes):
                node.destroy_node()
            executor.shutdown()
            rclpy.shutdown()

    with player.log_path.open() as f:
        rows = list(csv.DictReader(f))
    for event in ("cmd_sent", "motion:motion_end"):
        expected = [m["primitive"] for m in fixture]
        actual = [r["primitive"] for r in rows if r["event"] == event and r["primitive"] in ("bounce", "hover")]
        if actual != expected:
            raise RuntimeError(f"Incomplete {event} sequence; inspect {player.log_path}")
    from music_tools.sync_eval import main as evaluate
    report = player.log_path.with_suffix(".metrics.json")
    evaluate(["--log", str(player.log_path), "--telemetry", str(player.telemetry_path), "-o", str(report)])
    print(f"Duckiematrix log: {player.log_path}\nBottom ToF: {player.telemetry_path}\nMetrics: {report}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "logs/duckiematrix")
    parser.add_argument("--heat-waves", action="store_true", help="play the full Heat Waves clip demo")
    args = parser.parse_args()
    destination = args.out
    if sys.platform == "darwin":
        from piddemo_host import run_from_mac
        run_from_mac(ROOT, destination, args.heat_waves)
    else:
        run(destination, args.heat_waves)
