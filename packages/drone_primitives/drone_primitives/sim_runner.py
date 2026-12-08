#!/usr/bin/env python3
"""Track A checkpoint runner: fly every primitive N times and fill the parameter sheet.

Runs on the virtual (or physical) Duckiedrone's ROS graph. Sequence:
take off to ``--altitude``, then per run fly hover, ascend, descend, bounce,
yaw, spin, translate (+x then back), side_step and circle (each separated by
a hover), optionally a duration sweep (``--sweep``), then land. Every move is
recorded from ``primitives/state`` (reference + bottom ToF altitude + IMU yaw +
thrust/tilt) into one trace CSV, and ``characterize.build_sheet`` turns them
into ``parameter_sheet.yaml/.md`` in ``--out``.

Two ways to reach the drone:

  actions     (default) a separately running primitives_node with
              backend:=mavros (``ros2 launch drone_primitives primitives_launch.py``),
              goals go to the ``primitives/<name>`` action servers.
              Needs the colcon-built drone_interfaces package.
  --inprocess the runner creates the primitives_node itself (backend mavros)
              in its own executor. No build needed: works in the
              lx-dd-altitude-pid-control workbench shell with this repository
              on PYTHONPATH (see the README, "Part A").

Only one node may publish MAVROS setpoints: stop the LX's altitude_pid_node
first. The runner refuses to start if another publisher is present.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

from .characterize import (HOLD_AFTER, HOLD_BEFORE, PLAN, TraceRecorder, build_sheet, sheet_markdown, trace_filename,
                           write_sheet)
from .flight_control import FlightGains

THRUST_TOPIC = "/mavros/setpoint_attitude/thrust"

# Steps are (primitive, params, duration, scored). Unscored steps only bring
# the drone back (yaw back, translate back, climb before a timed descend) so
# it stays inside the altitude band and geofence; they are not in the sheet.
def _return_step(name, params, duration):
    if name == "translate":
        return ("translate", {"dx": -params["dx"]}, duration, False)
    if name in ("yaw", "spin"):
        return (name, {"angle_deg": -params["angle_deg"]}, duration, False)
    if name == "ascend":
        return ("descend", PLAN["descend"][0], PLAN["descend"][1][0], False)
    return None


def run_sequence():
    """One checkpoint run: every primitive once at its test duration."""
    seq = []
    for name in ("hover", "ascend", "descend", "bounce", "yaw", "spin", "translate", "side_step", "circle"):
        params, durations = PLAN[name]
        seq.append((name, params, durations[0], True))
        ret = _return_step(name, params, durations[0])
        if ret and name != "ascend":  # the scored descend right after brings it back
            seq.append(ret)
    return seq


def sweep_sequence():
    """Every primitive once at each sweep duration (for the minimum duration)."""
    seq = []
    for name, (params, durations) in PLAN.items():
        for d in durations[1:]:
            if name == "descend":
                seq.append(("ascend", PLAN["ascend"][0], PLAN["ascend"][1][0], False))
            seq.append((name, params, d, True))
            ret = _return_step(name, params, PLAN[name][1][0])
            if ret:
                seq.append(ret)
    return seq


class Runner:
    def __init__(self, args):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import String

        self.args = args
        self.rclpy = rclpy
        self.node = Node("primitives_sim_runner")
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.states = []  # (t, dict)
        self.node.create_subscription(String, "primitives/state", self._on_state, 50)
        self.prims = None
        self.clients = {}
        if args.inprocess:
            from .primitives_node import PrimitivesNode

            self.prims = PrimitivesNode()
            self.executor.add_node(self.prims)
        else:
            from drone_interfaces.action import Primitive
            from rclpy.action import ActionClient

            self.Primitive = Primitive
            for name in ("takeoff", "land", *PLAN):
                self.clients[name] = ActionClient(self.node, Primitive, f"primitives/{name}")

    def _on_state(self, msg):
        d = json.loads(msg.data)
        self.states.append((d["t"], d))

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)

    def spin_until(self, predicate, timeout: float, what: str):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > end:
                raise TimeoutError(what)
            self.executor.spin_once(timeout_sec=0.02)

    def latest(self) -> dict:
        return self.states[-1][1] if self.states else {}

    # -- executing one primitive -------------------------------------- #
    def execute(self, name: str, params: dict, duration: float, timeout: float = 60.0) -> dict:
        """Run one primitive to completion; returns {'ok', 'message', 'sent_t'}."""
        sent_t = self.latest().get("t", time.monotonic())
        if self.prims is not None:
            job = self.prims.submit(name, params, duration if duration > 0 else None, check_envelope=True)
            self.spin_until(job.done.is_set, timeout, f"{name} did not finish")
            return {"ok": job.success, "message": job.message, "sent_t": sent_t}
        client = self.clients[name]
        self.spin_until(lambda: client.server_is_ready(), 10.0, f"action server primitives/{name}")
        goal = self.Primitive.Goal(params_json=json.dumps(params), duration=float(duration))
        fut = client.send_goal_async(goal)
        self.spin_until(fut.done, 5.0, f"{name} goal response")
        handle = fut.result()
        if not handle.accepted:
            return {"ok": False, "message": "goal rejected", "sent_t": sent_t}
        res = handle.get_result_async()
        self.spin_until(res.done, timeout, f"{name} result")
        r = res.result().result
        return {"ok": r.success, "message": r.message, "sent_t": sent_t}

    def wait_settled(self, tol_z: float = 0.015, tol_yaw_deg: float = 3.0, hold: float = 0.5, timeout: float = 8.0):
        """Hover until altitude and yaw have been within tolerance for ``hold`` s
        (or ``timeout``), so the next move starts from rest."""
        t_end = time.monotonic() + timeout
        since = None
        while time.monotonic() < t_end:
            self.executor.spin_once(timeout_sec=0.02)
            d = self.latest()
            if d.get("z") is None:
                continue
            ez = abs(d["ref"][2] - d["z"])
            ey = abs(math.degrees(math.atan2(math.sin(d["ref"][3] - (d.get("yaw_rel") or 0.0)),
                                             math.cos(d["ref"][3] - (d.get("yaw_rel") or 0.0)))))
            if ez < tol_z and ey < tol_yaw_deg:
                since = since or time.monotonic()
                if time.monotonic() - since >= hold:
                    return True
            else:
                since = None
        print(f"  (not settled after {timeout:.0f} s: z err {ez * 100:.1f} cm, yaw err {ey:.1f} deg)", flush=True)
        return False

    def trace(self, name, params, duration, run, sent_t, source):
        """Cut the recorded state stream around the move that started after sent_t."""
        starts = [t for t, d in self.states if t >= sent_t and d.get("primitive") == name]
        if not starts:
            return None
        t0 = starts[0]
        actual = max(t for t, d in self.states if t >= t0 and d.get("primitive") == name) - t0
        rec = TraceRecorder({"primitive": name, "params": params, "duration": round(actual, 2),
                             "commanded_duration": duration, "run": run, "source": source})
        for t, d in self.states:
            if t0 - HOLD_BEFORE <= t <= t0 + actual + HOLD_AFTER:
                ref = d["ref"]
                rec.add(t - t0, ref[:3], ref[3], d.get("z"), d.get("yaw_rel"), d.get("xy"),
                        d.get("thrust") if d.get("thrust") is not None else math.nan,
                        d.get("roll") if d.get("roll") is not None else math.nan,
                        d.get("pitch") if d.get("pitch") is not None else math.nan)
        return rec.trace()

    # -- the whole checkpoint ------------------------------------------ #
    def run(self):
        a = self.args
        out = Path(a.out)
        vehicle = os.environ.get("VEHICLE_NAME", "unknown")
        source = f"{'duckiematrix' if a.virtual else 'physical'}:{vehicle} {time.strftime('%Y-%m-%d %H:%M')}"

        self.spin_until(lambda: bool(self.states), 10.0, "no primitives/state: is primitives_node running?")
        self.spin_for(1.0)
        n_pub = self.node.count_publishers(THRUST_TOPIC)
        if n_pub != 1:
            raise SystemExit(f"{n_pub} publishers on {THRUST_TOPIC}: exactly one (primitives_node) is required. "
                             "Stop the LX altitude_pid_node first.")
        self.spin_until(lambda: self.latest().get("phase") == "grounded", 30.0,
                        "MAVROS preflight did not complete (phase != grounded)")
        z0 = self.latest().get("z")
        if z0 is None or z0 > 0.1:
            raise SystemExit(f"Not on the ground according to the bottom ToF (z={z0}).")

        traces = []
        print(f"Taking off to {a.altitude} m ...", flush=True)
        r = self.execute("takeoff", {"altitude": a.altitude}, a.takeoff_s)
        if not r["ok"]:
            raise SystemExit(f"takeoff failed: {r['message']}")
        try:
            self.spin_for(3.0)  # settle
            z = self.latest().get("z")
            if z is None or abs(z - a.altitude) > 0.15:
                # e.g. the Duckiematrix ignores PX4 (keyboard mode after a world reset)
                raise RuntimeError(f"did not climb: z={z} m after takeoff to {a.altitude} m")
            plan = [(run, *m) for run in range(a.runs) for m in run_sequence()]
            if a.sweep:
                plan += [(0, *m) for m in sweep_sequence()]
            if a.primitives:  # keep the return steps that follow a selected primitive
                keep, selected = [], False
                for p in plan:
                    if p[4]:
                        selected = p[1] in a.primitives
                    if selected or (not p[4] and p[1] == "ascend" and "descend" in a.primitives):
                        keep.append(p)
                plan = keep
            for i, (run, name, params, duration, scored) in enumerate(plan):
                if self.latest().get("phase") != "flying":
                    raise RuntimeError(f"phase is {self.latest().get('phase')}, not flying: stopping")
                r = self.execute(name, params, duration)
                self.spin_for(HOLD_AFTER)
                self.wait_settled()
                status = "ok" if r["ok"] else f"FAILED ({r['message']})"
                print(f"[{i + 1}/{len(plan)}] run {run} {name} {params} {duration}s"
                      f"{'' if scored else ' (return, not scored)'}: {status}", flush=True)
                if not (scored and r["ok"]):
                    continue
                tr = self.trace(name, params, duration, run, r["sent_t"], source)
                if tr is not None:
                    tr.write(out / "traces" / trace_filename(name, params, duration, run, i))
                    traces.append(tr)
        finally:
            if self.latest().get("phase") == "flying":
                print("Landing ...", flush=True)
                self.execute("land", {}, 0.0, timeout=30.0)
            else:  # e.g. after a failsafe descent: already down, shutdown hands over to AUTO.LAND
                print(f"Not landing: phase is {self.latest().get('phase')}", flush=True)
            self.spin_until(lambda: self.latest().get("phase") == "grounded", 30.0, "touchdown + disarm")
        return traces


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="Output folder (traces/ + parameter sheet)")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--altitude", type=float, default=0.8, help="Hover height for the tests, m")
    ap.add_argument("--takeoff-s", type=float, default=6.0)
    ap.add_argument("--sweep", action="store_true", help="Also fly the duration sweep (minimum duration)")
    ap.add_argument("--primitives", nargs="*", help="Only these primitives")
    ap.add_argument("--inprocess", action="store_true", help="Run primitives_node in this process")
    ap.add_argument("--physical", dest="virtual", action="store_false", help="Label the data as physical")
    ap.add_argument("--flight-config", default="", help="flight.yaml (for --inprocess and the sheet's gains)")
    ap.add_argument("--profile", default="sim")
    ap.add_argument("--apply", default="", help="assets/config folder to write the results into")
    args, ros_args = ap.parse_known_args(argv)
    args.enforce_limits = not args.sweep

    import rclpy

    node_params = []
    if args.inprocess:
        node_params = ["-p", "backend:=mavros", "-p", f"enforce_limits:={str(args.enforce_limits).lower()}"]
        if args.flight_config:
            node_params += ["-p", f"flight_config:={args.flight_config}", "-p", f"flight_profile:={args.profile}"]
            limits = Path(args.flight_config).with_name("limits.yaml")
            if limits.is_file():
                node_params += ["-p", f"config_path:={limits}"]
    rclpy.init(args=[sys.argv[0], "--ros-args", *node_params, *[a for a in ros_args if a != "--ros-args"]])
    runner = Runner(args)
    try:
        traces = runner.run()
    finally:
        if runner.prims is not None:
            runner.executor.remove_node(runner.prims)
            runner.prims.shutdown_backend()
        runner.executor.shutdown()
        rclpy.shutdown()

    gains = FlightGains.from_yaml(args.flight_config, args.profile) if args.flight_config else FlightGains()
    sheet = build_sheet(traces, gains, traces[0].meta["source"] if traces else "no traces")
    write_sheet(sheet, Path(args.out))
    print(sheet_markdown(sheet))
    if args.apply:
        from .characterize import apply_sheet

        for line in apply_sheet(sheet, Path(args.apply)):
            print("updated", line)


if __name__ == "__main__":
    main()
