"""Duckiematrix true pose -> ROS 2 PoseStamped (simulation only).

The Duckiematrix engine publishes every robot's true pose on its world-side
DTPS server (port 7501), e.g. ``robot/map_0/vehicle_0/state/pose``. This node
polls that topic over HTTP and republishes it as ``geometry_msgs/PoseStamped``,
so primitives_node can close its horizontal position loop
(``pose_topic:=/matrix/true_pose``). Without it the virtual drone has no
horizontal position measurement and drifts (about 2 m in a 16 s hover).

A real drone has no such topic: this is the simulator's equivalent of a
motion-capture system. Say so when presenting results flown with it.

Parameters:
  url          world-side server (default http://host.docker.internal:7501,
               reachable from the virtual drone's containers)
  entity       map_0/vehicle_0
  topic        matrix/true_pose
  rate_hz      20.0 (the engine updates the pose at roughly 10-20 Hz)
  frame_id     map
  mirror_y     false: negate y (and yaw) if the engine's frame turns out to
               be left-handed relative to ENU
  yaw_offset_deg  0.0: rotate the engine frame about z onto ENU

Run (inside the virtual drone's ROS container):
  python3 -m drone_primitives.matrix_pose_bridge
"""

import math
import struct
import threading
import time
import urllib.request
from typing import Any, Tuple

# --------------------------------------------------------------------------- #
# CBOR (RFC 8949) decoding: the engine's messages are CBOR maps. cbor2 is used
# when installed; the fallback covers what the pose message needs.
# --------------------------------------------------------------------------- #


def _decode_half(h: int) -> float:
    s, e, f = (h >> 15) & 1, (h >> 10) & 0x1F, h & 0x3FF
    if e == 0:
        v = f * 2.0**-24
    elif e == 31:
        v = math.inf if f == 0 else math.nan
    else:
        v = (1 + f / 1024.0) * 2.0 ** (e - 15)
    return -v if s else v


def _cbor_item(b: bytes, i: int) -> Tuple[Any, int]:
    ib = b[i]
    major, info = ib >> 5, ib & 0x1F
    i += 1
    if major == 7:
        if info == 20:
            return False, i
        if info == 21:
            return True, i
        if info in (22, 23):
            return None, i
        if info == 25:
            return _decode_half(struct.unpack(">H", b[i:i + 2])[0]), i + 2
        if info == 26:
            return struct.unpack(">f", b[i:i + 4])[0], i + 4
        if info == 27:
            return struct.unpack(">d", b[i:i + 8])[0], i + 8
        raise ValueError(f"unsupported CBOR simple value {info}")
    if info < 24:
        n = info
    elif info in (24, 25, 26, 27):
        size = 1 << (info - 24)
        n = int.from_bytes(b[i:i + size], "big")
        i += size
    else:
        raise ValueError("indefinite-length CBOR items are not supported")
    if major == 0:
        return n, i
    if major == 1:
        return -1 - n, i
    if major == 2:
        return bytes(b[i:i + n]), i + n
    if major == 3:
        return b[i:i + n].decode("utf-8"), i + n
    if major == 4:
        out = []
        for _ in range(n):
            v, i = _cbor_item(b, i)
            out.append(v)
        return out, i
    if major == 5:
        out = {}
        for _ in range(n):
            k, i = _cbor_item(b, i)
            v, i = _cbor_item(b, i)
            out[k] = v
        return out, i
    if major == 6:  # tag: keep the tagged value
        return _cbor_item(b, i)
    raise ValueError(f"bad CBOR major type {major}")


def cbor_loads(data: bytes) -> Any:
    try:
        import cbor2

        return cbor2.loads(data)
    except ImportError:
        value, _ = _cbor_item(data, 0)
        return value


# --------------------------------------------------------------------------- #
# Frame conversion (pure, tested)
# --------------------------------------------------------------------------- #
def yaw_from_quaternion(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def engine_pose_to_enu(msg: dict, mirror_y: bool = False, yaw_offset: float = 0.0):
    """Engine Transformation message -> (x, y, z, yaw) in ENU, z up.

    Only position and yaw are converted: the controller uses horizontal
    position, and PX4's IMU gives the attitude."""
    p, q = msg["position"], msg["rotation"]
    x, y, z = float(p["x"]), float(p["y"]), float(p["z"])
    yaw = yaw_from_quaternion(float(q["w"]), float(q["x"]), float(q["y"]), float(q["z"]))
    if mirror_y:
        y, yaw = -y, -yaw
    c, s = math.cos(yaw_offset), math.sin(yaw_offset)
    return c * x - s * y, s * x + c * y, z, yaw + yaw_offset


# --------------------------------------------------------------------------- #
# Node
# --------------------------------------------------------------------------- #
def main(args=None):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node

    rclpy.init(args=args)
    node = Node("matrix_pose_bridge")
    for name, default in (("url", "http://host.docker.internal:7501"), ("entity", "map_0/vehicle_0"),
                          ("topic", "matrix/true_pose"), ("rate_hz", 20.0), ("frame_id", "map"),
                          ("mirror_y", False), ("yaw_offset_deg", 0.0)):
        node.declare_parameter(name, default)
    par = {n: node.get_parameter(n).value for n in ("url", "entity", "topic", "rate_hz", "frame_id",
                                                    "mirror_y", "yaw_offset_deg")}
    url = f"{par['url'].rstrip('/')}/robot/{par['entity']}/state/pose/"
    pub = node.create_publisher(PoseStamped, par["topic"], 10)
    log = node.get_logger()
    log.info(f"Duckiematrix true pose {url} -> {par['topic']} (simulation only)")
    stop = threading.Event()

    def poll():
        period, n, errors, last_log = 1.0 / float(par["rate_hz"]), 0, 0, time.monotonic()
        while not stop.is_set():
            t0 = time.monotonic()
            try:
                msg = cbor_loads(urllib.request.urlopen(url, timeout=1.0).read())
                x, y, z, yaw = engine_pose_to_enu(msg, bool(par["mirror_y"]), math.radians(par["yaw_offset_deg"]))
                out = PoseStamped()
                out.header.stamp = node.get_clock().now().to_msg()
                out.header.frame_id = par["frame_id"]
                out.pose.position.x, out.pose.position.y, out.pose.position.z = x, y, z
                out.pose.orientation.z, out.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                pub.publish(out)
                n += 1
            except Exception as e:  # keep polling; primitives_node drops a stale pose by itself
                errors += 1
                if errors in (1, 10) or errors % 100 == 0:
                    log.warn(f"true pose unavailable ({errors}x): {e}")
            if time.monotonic() - last_log > 30.0:
                log.info(f"published {n} poses in the last {time.monotonic() - last_log:.0f} s")
                n, last_log = 0, time.monotonic()
            stop.wait(max(0.0, period - (time.monotonic() - t0)))

    worker = threading.Thread(target=poll, daemon=True)
    worker.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
