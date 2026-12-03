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


def run(out):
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
    from mavros_msgs.msg import State
    from sensor_msgs.msg import Range
    from std_msgs.msg import Empty, Float64
    from std_srvs.srv import Trigger
    from drone_primitives.primitives_node import PrimitivesNode
    from show_runner.player_node import PlayerNode
    from show_runner.safety_node import SafetyNode

    fixture = json.loads(FIXTURE.read_text())
    if any(m["primitive"] != "bounce" for m in fixture):
        raise ValueError("This checkpoint measures vertical bounces only.")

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
            if any(abs(v) > 1e-6 for v in (*position[:2], yaw)) or not 0 <= z <= 0.7:
                raise ValueError("Setpoint outside the vertical checkpoint envelope")
            if z != self.last_target:
                self.pending = self.pid.set_parameters([Parameter("setpoint_z", value=z)])
                self.sent_at = time.monotonic()
                self.last_target = z

    def check_write(response):
        if not response or not response.results or not all(r.successful for r in response.results):
            raise RuntimeError("Virtual PID rejected the parameter update")

    rclpy.init(args=["--ros-args", "-p", f"schedule_path:={FIXTURE}",
                     "-p", f"player_node:config_path:={ROOT / 'tests/duckiematrix_config'}",
                     "-p", f"log_dir:={out.resolve()}", "-p", "hover_altitude:=0.5", "-p", "takeoff_duration_s:=10.0",
                     "-p", f"range_topic:={RANGE_TOPIC}"])
    executor = SingleThreadedExecutor()
    probe = Node("part_d_duckiematrix_probe")
    nodes = [probe]
    executor.add_node(probe)
    active = False
    z = None
    stamp = 0.0
    state = None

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
            if monitor and (time.monotonic() - stamp > 0.5 or z > 0.85):
                raise RuntimeError("Lost bottom ToF or exceeded virtual altitude envelope")

    def result(future):
        wait_for(future.done, 5, "ROS service response")
        return future.result()

    try:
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
        start = probe.create_publisher(Float64, "show/start_in", 10)
        gate = probe.create_client(Trigger, "/enable_altitude_control")
        next_print = 0.0
        def ready():
            nonlocal next_print
            now = time.monotonic()
            if now >= next_print:
                print("PREFLIGHT", json.dumps(preflight_status()), flush=True)
                next_print = now + 5
            return (state and state.connected and state.armed and state.mode == "OFFBOARD"
                    and z is not None and z < 0.08 and now - stamp < 0.5)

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
        if not math.isclose(lead, 0.470):
            raise RuntimeError(f"Expected 470 ms bounce lead; loaded {lead * 1000:g} ms")
        print(f"Duckiematrix bounce lead: {lead * 1000:g} ms", flush=True)
        player._log("trial_config", detail=f"bounce_lead_ms={lead * 1000:g}")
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
            if motion.current is not None or not safety.logic.flying or abs(z - 0.5) >= 0.025:
                stable_since = None
                return False
            if stable_since is None:
                stable_since = stamp
            return stamp - stable_since >= 1.0

        wait_for(settled, 35, "takeoff did not settle", True)
        start.publish(Float64(data=1.0))
        wait_for(lambda: motion.finished and z < 0.08, 45, "show or landing incomplete", True)
    finally:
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
        if sum(r["event"] == event and r["primitive"] == "bounce" for r in rows) != len(fixture):
            raise RuntimeError(f"Incomplete {event} sequence; inspect {player.log_path}")
    from music_tools.sync_eval import main as evaluate
    report = player.log_path.with_suffix(".metrics.json")
    evaluate(["--log", str(player.log_path), "--telemetry", str(player.telemetry_path), "-o", str(report)])
    print(f"Duckiematrix log: {player.log_path}\nBottom ToF: {player.telemetry_path}\nMetrics: {report}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "logs/duckiematrix")
    destination = parser.parse_args().out
    if sys.platform == "darwin":
        from piddemo_host import run_from_mac
        run_from_mac(ROOT, destination)
    else:
        run(destination)
