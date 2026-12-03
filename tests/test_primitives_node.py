"""primitives_node logic under a fake rclpy: backend gating, jobs, cancel, landing.

ROS itself (discovery, QoS, actions, MAVROS) is not exercised here.
"""

import json
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest


class FakeNode:
    params = {}

    def __init__(self, name):
        self._declared = {}
        self.published = {}
        self.timers = []
        self.subs = {}

    def declare_parameter(self, key, default):
        self._declared[key] = self.params.get(key, default)

    def get_parameter(self, key):
        return SimpleNamespace(value=self._declared[key])

    def create_publisher(self, msg_type, topic, qos):
        self.published[topic] = []
        return SimpleNamespace(publish=lambda m, t=topic: self.published[t].append(m))

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subs[topic] = callback

    def create_timer(self, period, callback):
        self.timers.append(callback)

    def get_logger(self):
        return Mock()


class Clock:
    t = 100.0

    def monotonic(self):
        return self.t

    def time(self):
        return 1.7e9 + self.t


class FakeBackend:
    def __init__(self):
        self.ready = False
        self.sent = []
        self.armed = 0
        self.disarmed = 0

    def ready_for_motion(self):
        return self.ready

    def request_arm(self):
        self.armed += 1

    def request_disarm(self):
        self.disarmed += 1

    def send(self, position, yaw, velocity, acceleration, yaw_rate):
        self.sent.append((np.array(position), yaw, np.array(velocity), np.array(acceleration)))

    def status(self):
        return {"phase": "flying" if self.ready else "arming", "z": float(self.sent[-1][0][2]) if self.sent else None}


@pytest.fixture
def node_env():
    modules = {
        "rclpy": ModuleType("rclpy"),
        "rclpy.node": ModuleType("rclpy.node"),
        "std_msgs": ModuleType("std_msgs"),
        "std_msgs.msg": ModuleType("std_msgs.msg"),
    }
    modules["rclpy.node"].Node = FakeNode
    modules["std_msgs.msg"].String = SimpleNamespace
    clock = Clock()
    with patch.dict(sys.modules, modules):
        sys.modules.pop("drone_primitives.primitives_node", None)
        from drone_primitives import primitives_node

        with patch.object(primitives_node, "time", clock):
            backend = FakeBackend()

            class Node(primitives_node.PrimitivesNode):
                def _make_backend(self):
                    return backend

            FakeNode.params = {"hover_altitude": 0.7, "enable_actions": False}
            node = Node()

            def run(seconds):
                for _ in range(int(round(seconds * 20))):
                    clock.t += 0.05
                    node._step()

            yield SimpleNamespace(node=node, backend=backend, run=run, clock=clock)
        sys.modules.pop("drone_primitives.primitives_node", None)


def test_motions_wait_for_the_backend(node_env):
    n, b = node_env.node, node_env.backend
    job = n.submit("takeoff", {}, 3.0)
    assert b.armed == 1
    node_env.run(1.0)
    assert n.current is None and not job.done.is_set()  # still arming
    assert all(s[0][2] == 0.0 for s in b.sent)  # setpoints stream anyway (OFFBOARD heartbeat)
    b.ready = True
    node_env.run(3.2)
    assert job.done.is_set() and job.success
    assert n.anchor[2] == pytest.approx(0.7)


def test_backend_gets_reference_acceleration(node_env):
    n, b = node_env.node, node_env.backend
    b.ready = True
    n.anchor[:] = [0, 0, 0.7]
    n.submit("bounce", {"dz": 0.15}, 2.0)
    node_env.run(0.3)
    pos, _, vel, acc = b.sent[-1]
    assert vel[2] > 0 and acc[2] > 0  # accelerating upward early in the bounce
    states = [json.loads(m.data) for m in n.published["primitives/state"]]
    assert states[-1]["primitive"] == "bounce" and states[-1]["ref"][2] == pytest.approx(pos[2])


def test_cancel_freezes_in_place(node_env):
    n, b = node_env.node, node_env.backend
    b.ready = True
    n.anchor[:] = [0, 0, 0.7]
    job = n.submit("ascend", {"dz": 0.2}, 2.0)
    queued = n.submit("yaw", {"angle_deg": 90}, 2.0)
    node_env.run(1.0)
    n.cancel(job)
    assert job.done.is_set() and not job.success and job.message == "canceled"
    assert queued.done.is_set() and not queued.success  # the queue is dropped too
    z = n.anchor[2]
    assert 0.7 < z < 0.9
    node_env.run(0.5)
    assert b.sent[-1][0][2] == pytest.approx(z)  # holding


def test_land_command_disarms_at_the_end(node_env):
    n, b = node_env.node, node_env.backend
    b.ready = True
    n.submit("takeoff", {"altitude": 0.5}, 2.0)
    node_env.run(2.2)
    n._on_cmd(SimpleNamespace(data=json.dumps({"primitive": "land"})))
    with pytest.raises(ValueError):
        n.submit("bounce", {}, 1.0)  # refused while landing
    node_env.run(5.0)
    assert b.disarmed == 1 and n.anchor[2] == 0.0 and not n.landing


def test_envelope_check_for_actions(node_env):
    n, b = node_env.node, node_env.backend
    b.ready = True
    n.anchor[:] = [0, 0, 1.4]
    with pytest.raises(ValueError, match="outside"):
        n.submit("ascend", {"dz": 0.2}, 2.0, check_envelope=True)
    with pytest.raises(ValueError, match="geofence"):
        n.submit("translate", {"dx": 1.5}, 3.0, check_envelope=True)
    n.submit("descend", {"dz": 0.2}, 2.0, check_envelope=True)  # fine


def test_limits_stretch_unless_disabled(node_env):
    n, b = node_env.node, node_env.backend
    b.ready = True
    n.anchor[:] = [0, 0, 0.7]
    n.submit("bounce", {"dz": 0.15}, 0.5)  # far beyond 1 m/s^2
    node_env.run(0.05)
    assert n.current.duration > 0.5
    n._declared["enforce_limits"] = False
    n._freeze("test")
    n.submit("bounce", {"dz": 0.15}, 0.5)
    node_env.run(0.05)
    assert n.current.duration == 0.5
