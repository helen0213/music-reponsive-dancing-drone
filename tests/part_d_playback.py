"""Run the production callbacks with an in-process topic bus and virtual clock.

Run from the repository root with a Python containing numpy, PyYAML and scipy.
This checks node logic and file formats; ROS discovery, QoS and hardware are external.
"""
import argparse
import csv
import json
import sys
from collections import defaultdict
from contextlib import ExitStack
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
for directory in ("packages/show_runner", "packages/drone_primitives", "libraries/music_tools"):
    sys.path.insert(0, str(ROOT / directory))


def run(out):
    from music_tools import sync_eval

    callbacks = defaultdict(list)
    timers = []
    settings = {"log_dir": str(out), "range_topic": "show/model_range",
                "schedule_path": str(ROOT / "assets/schemas/part_d_bounces.json")}
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.time = lambda: 1700000000.0 + clock.t

    def deliver(topic, msg):
        for callback in callbacks[topic]:
            callback(msg)

    class Node:
        def __init__(self, name):
            self.params = {}

        def declare_parameter(self, key, default):
            self.params[key] = settings.get(key, default)

        def get_parameter(self, key):
            return SimpleNamespace(value=self.params[key])

        def create_publisher(self, msg_type, topic, qos):
            return SimpleNamespace(publish=lambda msg: deliver(topic, msg))

        def create_subscription(self, msg_type, topic, callback, qos):
            callbacks[topic].append(callback)

        def create_timer(self, period, callback):
            timers.append((round(period * 100), callback))

        def create_service(self, *args):
            pass

        def get_logger(self):
            return Mock()

        def get_clock(self):
            return Mock()

        def destroy_node(self):
            pass

    class Range:
        INFRARED = 1

        def __init__(self):
            self.header = SimpleNamespace()

    modules = {}
    for name, attrs in {
        "rclpy": {}, "rclpy.node": {"Node": Node}, "rclpy.qos": {"qos_profile_sensor_data": 1},
        "sensor_msgs.msg": {"Range": Range}, "std_srvs.srv": {"Trigger": object},
        "std_msgs.msg": dict.fromkeys(("String", "Empty", "Float64"), SimpleNamespace),
    }.items():
        modules.setdefault(name.split(".")[0], ModuleType(name.split(".")[0]))
        modules[name] = ModuleType(name)
        vars(modules[name]).update(attrs)

    with ExitStack() as stack:
        stack.enter_context(patch.dict(sys.modules, modules))
        from show_runner import altitude_model, player_node, safety_node
        from drone_primitives import primitives_node

        for module in (altitude_model, primitives_node, player_node, safety_node):
            stack.enter_context(patch.object(module, "time", clock))
        safety = safety_node.SafetyNode()
        model = altitude_model.AltitudeModel()
        player = player_node.PlayerNode()
        deliver("show/takeoff", SimpleNamespace())
        for step in range(2701):
            clock.t = step / 100
            if step == 600:
                deliver("show/start_at", SimpleNamespace(data=clock.time()))
            for period, tick in timers:
                if step % period == 0:
                    tick()
        player.destroy_node()
        assert safety.logic.landing and model.height < 0.01
        with player.log_path.open() as f:
            rows = list(csv.DictReader(f))
        assert sum(r["event"] == "cmd_sent" for r in rows) == 3
        assert sum(r["event"] == "motion:motion_end" and r["primitive"] == "bounce" for r in rows) == 3
        assert not any(r["event"] in ("safety:watchdog", "safety:rejected", "safety:kill") for r in rows)
        report = out / "model_sync.json"
        sync_eval.main(["--log", str(player.log_path), "--telemetry", str(player.telemetry_path),
                        "-o", str(report)])
        metrics = json.loads(report.read_text())
        assert metrics["n_beats"] == metrics["n_matched"] == 3
        assert 0 < metrics["mean_abs_error_ms"] < 300
        # A missed send is still a target, even if no command was dispatched.
        from tempfile import TemporaryDirectory
        tmp = stack.enter_context(TemporaryDirectory())
        log = Path(tmp) / "missed.csv"
        with log.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(r for r in rows if r["event"] in ("start", "beat_target"))
        assert len(sync_eval.load_player_log(log)[1]) == 3
        # Exercise kill and link loss on separate safety-node instances.
        for fault in ("kill", "link_loss"):
            callbacks.clear()
            gate = safety_node.SafetyNode()
            commands = []
            callbacks["show/cmd_safe"].append(lambda msg: commands.append(json.loads(msg.data)))
            def move(name, **kwargs):
                deliver("show/cmd_in", SimpleNamespace(data=json.dumps({"primitive": name, **kwargs})))
            move("takeoff")
            move("ascend", params={"dz": 2.0})
            assert len(commands) == 1
            if fault == "kill":
                deliver("show/kill", SimpleNamespace())
                move("bounce")
                assert commands[-1] == {"primitive": "land", "emergency": True}
            else:
                clock.t += 0.6
                gate._on_watchdog()
                assert commands[-1]["abort"]
                clock.t += 1.1
                gate._on_watchdog()
                assert commands[-1]["primitive"] == "land"
        print(player.log_path)
        print(player.telemetry_path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "logs/part_d_model")
    run(parser.parse_args().out)
