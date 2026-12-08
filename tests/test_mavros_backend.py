"""MavrosBackend state machine with fake MAVROS / ROS message types.

Checks the phases (preflight -> grounded -> arming -> flying -> landing),
what is published in each, and the failsafes. Real MAVROS/PX4 behaviour is
not exercised here.
"""

import math
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import pytest

# Import before sys.modules is patched, so these stay loaded across tests.
import drone_primitives.flight_control  # noqa: F401


class Msg(SimpleNamespace):
    def __init__(self, **kw):
        super().__init__(header=SimpleNamespace(stamp=None, frame_id=""), **kw)


class PoseStamped(Msg):
    def __init__(self, **kw):
        super().__init__(pose=SimpleNamespace(orientation=None, position=SimpleNamespace(x=0, y=0, z=0)), **kw)


def _req(**defaults):
    class Req(SimpleNamespace):
        def __init__(self, **kw):
            super().__init__(**{**defaults, **kw})

    return SimpleNamespace(Request=Req)


class Client:
    def __init__(self, name):
        self.name, self.calls = name, []

    def service_is_ready(self):
        return True

    def call_async(self, req):
        self.calls.append(req)
        return SimpleNamespace(add_done_callback=lambda cb: None, done=lambda: True)


class Node:
    def __init__(self):
        self.pubs, self.subs, self.clients = {}, {}, {}

    def get_logger(self):
        return Mock()

    def create_publisher(self, t, topic, q):
        self.pubs[topic] = []
        return SimpleNamespace(publish=lambda m, tp=topic: self.pubs[tp].append(m))

    def create_subscription(self, t, topic, cb, q):
        self.subs[topic] = cb

    def create_client(self, t, name):
        self.clients[name] = Client(name)
        return self.clients[name]

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))


class Clock:
    t = 50.0

    def monotonic(self):
        return self.t

    def time(self):
        return self.t


@pytest.fixture
def env(request):
    mods = {n: ModuleType(n) for n in ("geometry_msgs", "geometry_msgs.msg", "mavros_msgs", "mavros_msgs.msg",
                                       "mavros_msgs.srv", "rclpy", "rclpy.qos", "sensor_msgs", "sensor_msgs.msg")}
    mods["geometry_msgs.msg"].PoseStamped = PoseStamped
    mods["geometry_msgs.msg"].Quaternion = lambda **kw: SimpleNamespace(**kw)
    mods["mavros_msgs.msg"].Thrust = Msg
    mods["mavros_msgs.msg"].ManualControl = Msg
    mods["mavros_msgs.msg"].StatusText = object
    mods["mavros_msgs.msg"].State = lambda: SimpleNamespace(connected=False, armed=False, mode="")
    mods["mavros_msgs.srv"].SetMode = _req(custom_mode="")
    mods["mavros_msgs.srv"].CommandBool = _req(value=False)
    mods["mavros_msgs.srv"].CommandLong = _req()
    mods["rclpy.qos"].qos_profile_sensor_data = 1
    mods["sensor_msgs.msg"].Range = object
    mods["sensor_msgs.msg"].Imu = object
    clock = Clock()
    with patch.dict(sys.modules, mods):
        sys.modules.pop("drone_primitives.mavros_backend", None)
        from drone_primitives import mavros_backend as mb
        from drone_primitives.flight_control import FlightGains

        with patch.object(mb, "time", clock):
            node = Node()
            pose_topic = getattr(request, "param", "")  # parametrize indirectly to add a pose topic
            be = mb.MavrosBackend(node, FlightGains(), "/d/range", "/mavros/imu/data", pose_topic)

            def tof(z):
                node.subs["/d/range"](SimpleNamespace(range=z, min_range=0.0, max_range=4.0))

            def imu(yaw=math.pi / 2):
                q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
                node.subs["/mavros/imu/data"](SimpleNamespace(orientation=SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3])))

            def state(**kw):
                s = SimpleNamespace(connected=True, armed=False, mode="POSCTL")
                vars(s).update(kw)
                node.subs["/mavros/state"](s)

            def pose(x, y):
                node.subs["/pose"](SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.0))))

            def tick(n=1, pos=(0, 0, 0), z=None, xy=None):
                for _ in range(n):
                    clock.t += 0.05
                    if z is not None:
                        tof(z)
                    if xy is not None:
                        pose(*xy)
                    be.send(pos, 0.0, (0, 0, 0), (0, 0, 0), 0.0)

            yield SimpleNamespace(be=be, node=node, mb=mb, tof=tof, imu=imu, state=state, tick=tick, clock=clock,
                                  pose=pose)
        sys.modules.pop("drone_primitives.mavros_backend", None)


def thrusts(env):
    return [m.thrust for m in env.node.pubs["/mavros/setpoint_attitude/thrust"]]


def _to_flying(env):
    env.state()
    env.imu()
    env.tick(100, z=0.0)
    assert env.be.phase == env.mb.Phase.GROUNDED
    env.be.request_arm()
    env.tick(1, z=0.0)
    assert env.node.clients["/mavros/set_mode"].calls[-1].custom_mode == "OFFBOARD"
    env.state(mode="OFFBOARD")
    env.tick(21, z=0.0)
    assert env.node.clients["/mavros/cmd/arming"].calls[-1].value is True
    env.state(mode="OFFBOARD", armed=True)
    env.tick(1, z=0.0)
    assert env.be.phase == env.mb.Phase.FLYING


def test_preflight_streams_zero_then_grounded(env):
    env.tick(50, z=0.0)
    assert env.be.phase == env.mb.Phase.PREFLIGHT  # not connected yet
    env.state()
    env.tick(60, z=0.0)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert set(thrusts(env)) == {0.0}
    assert len(env.node.pubs["/mavros/setpoint_attitude/attitude"]) == 110  # never stops streaming
    assert len(env.node.pubs["/mavros/manual_control/send"]) == 110


def test_arm_then_fly_with_controller(env):
    _to_flying(env)
    assert env.be.ready_for_motion()
    env.tick(10, pos=(0, 0, 0.3), z=0.0)
    assert thrusts(env)[-1] > env.be.ctl.g.k  # climbing toward 0.3 m
    assert env.be.status()["phase"] == "flying"


def test_refuses_to_fly_without_tof(env):
    env.state()
    env.tick(100)
    env.be.request_arm()
    env.state(mode="OFFBOARD", armed=True)
    env.tick(2)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert env.node.clients["/mavros/cmd/arming"].calls[-1].value is False


def test_tof_loss_triggers_failsafe_then_disarm(env):
    _to_flying(env)
    env.tick(5, pos=(0, 0, 0.5), z=0.5)
    env.tick(25, pos=(0, 0, 0.5))  # no ToF for 1.25 s
    assert env.be.phase == env.mb.Phase.FAILSAFE
    assert thrusts(env)[-1] == pytest.approx(env.be.FAILSAFE_SINK_THRUST * env.be.ctl.g.k)
    env.tick(int(env.be.FAILSAFE_SINK_S / 0.05) + 2)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert env.node.clients["/mavros/cmd/arming"].calls[-1].value is False


def test_landing_hands_over_to_px4_land_mode(env):
    _to_flying(env)
    env.be.request_disarm()
    assert env.be.phase == env.mb.Phase.LANDING
    env.tick(3, pos=(0, 0, 0.0), z=0.2)
    assert env.be.phase == env.mb.Phase.LANDING
    env.tick(1, pos=(0, 0, 0.0), z=0.05)
    assert env.be.phase == env.mb.Phase.TOUCHDOWN
    env.tick(30, z=0.05)  # PX4 still armed: keep requesting LAND at zero thrust
    assert env.be.phase == env.mb.Phase.TOUCHDOWN
    assert thrusts(env)[-1] == 0.0
    assert env.node.clients["/mavros/set_mode"].calls[-1].custom_mode == "AUTO.LAND"
    assert not env.node.clients["/mavros/cmd/command"].calls  # no kill command
    env.state(mode="AUTO.LAND", armed=False)
    env.tick(1, z=0.05)
    assert env.be.phase == env.mb.Phase.GROUNDED


def test_force_disarm_only_if_px4_never_disarms(env):
    _to_flying(env)
    env.be.request_disarm()
    env.tick(1, pos=(0, 0, 0.0), z=0.05)
    env.tick(int(env.be.DISARM_TIMEOUT / 0.05) + 2, z=0.05)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert env.node.clients["/mavros/cmd/command"].calls[-1].param2 == 21196.0


def test_arm_timeout_returns_to_grounded_and_aborts(env):
    reasons = []
    env.be.on_abort = reasons.append
    env.state()
    env.tick(100, z=0.0)
    env.be.request_arm()
    env.tick(int(env.be.ARM_TIMEOUT / 0.05) + 2, z=0.0)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert reasons == ["arming failed"]


def test_heading_captured_at_arming(env):
    env.state()
    env.imu(yaw=1.0)
    env.tick(100, z=0.0)
    env.be.request_arm()
    env.state(mode="OFFBOARD", armed=True)
    env.tick(1, z=0.0)
    assert env.be.ctl.heading0 == pytest.approx(1.0)
    q = env.node.pubs["/mavros/setpoint_attitude/attitude"][-1].pose.orientation
    assert 2 * math.atan2(q.z, q.w) == pytest.approx(1.0)  # holds the boot heading


def test_sim_profile_stays_armed_and_takes_off_again(env):
    env.be.ctl.g.disarm_after_landing = False
    _to_flying(env)
    env.be.request_disarm()
    env.tick(1, pos=(0, 0, 0.0), z=0.05)
    env.tick(1, z=0.05)
    assert env.be.phase == env.mb.Phase.GROUNDED
    assert not any(c.value is False for c in env.node.clients["/mavros/cmd/arming"].calls)
    env.tick(1, z=0.05)
    assert thrusts(env)[-1] == env.be.ctl.g.idle_thrust  # armed on the ground: idle, OFFBOARD alive
    env.be.request_arm()
    env.tick(1, z=0.05)
    assert env.be.phase == env.mb.Phase.FLYING  # already armed: no new arming round


# --------------------------------------------------------------------------- #
# Horizontal position loop (pose_topic)
# --------------------------------------------------------------------------- #
with_pose = pytest.mark.parametrize("env", ["/pose"], indirect=True)


@with_pose
def test_pose_origin_is_captured_at_arming(env):
    env.pose(5.0, -2.0)  # wherever the drone sits before takeoff
    _to_flying(env)
    env.tick(1, pos=(0, 0, 0.5), z=0.5, xy=(5.0, -2.0))
    assert env.be.ctl.xy == pytest.approx([0.0, 0.0], abs=1e-9)


@with_pose
def test_pose_is_rotated_into_the_takeoff_frame_with_velocity(env):
    env.pose(0.0, 0.0)
    _to_flying(env)  # IMU yaw = ENU +90 deg: takeoff +x is ENU +y
    for k in range(20):  # ENU +y at 0.2 m/s -> takeoff +x
        env.tick(1, pos=(0, 0, 0.5), z=0.5, xy=(0.0, 0.01 * (k + 1)))
    assert env.be.ctl.xy == pytest.approx([0.2, 0.0], abs=1e-6)
    assert env.be.ctl.xy_vel[0] == pytest.approx(0.2, abs=0.03)
    assert env.be.ctl.xy_vel[1] == pytest.approx(0.0, abs=1e-6)


@with_pose
def test_pose_tilts_the_drone_back_toward_the_reference(env):
    env.pose(0.0, 0.0)
    _to_flying(env)
    env.tick(10, pos=(0, 0, 0.5), z=0.5, xy=(0.0, 0.3))  # 0.3 m ahead of the takeoff point
    assert env.be.last_cmd.pitch < 0.0  # pitch back (negative = toward -x of the takeoff frame)


@with_pose
def test_stale_pose_falls_back_to_open_loop(env):
    env.pose(0.0, 0.0)
    _to_flying(env)
    env.tick(2, pos=(0, 0, 0.5), z=0.5, xy=(0.0, 0.3))
    assert env.be.ctl.xy is not None
    env.tick(int(env.mb.MavrosBackend.POSE_TIMEOUT / 0.05) + 2, pos=(0, 0, 0.5), z=0.5)
    assert env.be.ctl.xy is None
    assert env.be.last_cmd.pitch == pytest.approx(0.0) and env.be.last_cmd.roll == pytest.approx(0.0)
    env.tick(1, pos=(0, 0, 0.5), z=0.5, xy=(0.0, 0.3))  # the loop resumes when the pose returns
    assert env.be.ctl.xy is not None


@with_pose
def test_no_horizontal_correction_on_the_floor(env):
    env.pose(0.0, 0.0)
    _to_flying(env)
    env.tick(3, pos=(0, 0, 0.0), z=0.0, xy=(0.0, 0.3))
    assert env.be.ctl.xy is not None
    assert env.be.last_cmd.pitch == pytest.approx(0.0) and env.be.last_cmd.roll == pytest.approx(0.0)
