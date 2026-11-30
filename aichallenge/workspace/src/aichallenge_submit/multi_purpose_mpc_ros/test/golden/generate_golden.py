#!/usr/bin/env python3
"""Generate golden data from the Python MPC for the C++ equivalence tests.

The Python ``MPCController`` is driven cycle by cycle with a fake clock and a
simple kinematic vehicle simulation. Every input given to the controller and
every output it produces are written to JSON files under ``test/data/golden``.
The C++ tests replay the same inputs and compare the outputs.

Run inside the autoware container after ``make autoware-build``::

    source /opt/ros/humble/setup.bash
    source /autoware/install/setup.bash
    source /aichallenge/workspace/install/setup.bash
    PKG=/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros
    "$(ros2 pkg prefix multi_purpose_mpc_ros)/.venv/bin/python3" \
        "$PKG/test/golden/generate_golden.py" --output "$PKG/test/data/golden"
"""

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import types
from typing import Dict, List, Optional

import numpy as np

PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SRC_DIR = os.path.abspath(os.path.join(PKG_DIR, ".."))
TRAJECTORY_CSV = {
    "citycircuit": os.path.join(
        SRC_DIR, "simple_trajectory_generator", "data", "raceline_awsim_30km.csv"),
    "kashiwanoha": os.path.join(
        SRC_DIR, "simple_trajectory_generator", "data", "kashiwanoha", "raceline_awsim_30km.csv"),
}
CONFIG_FILE = {"citycircuit": "config.yaml", "kashiwanoha": "config_kashiwanoha.yaml"}

START_TIME_SEC = 1000.0
OSQP_INFTY = 1e30
QP_RECORD_INTERVAL = 10

# Parameters changed at run time in "citycircuit_tuning" (names of the ROS parameters).
TUNING_PARAMETERS = [
    ("v_max", 15.0), ("steering_tire_angle_gain_var", 1.5), ("Q0", 2000000.0),
    ("R0", 50000.0), ("QN1", 2000.0), ("ay_max", 5.0), ("accel_low_pass_gain", 0.5),
    ("steer_low_pass_gain", 0.5), ("wp_id_offset", 3),
]

SCENARIOS = {
    # Normal driving on the closed course, including one rebuild of the reference path.
    "citycircuit_basic": {
        "track": "citycircuit", "cycles": 130, "start_index": 5, "lateral_offset": 0.3,
        "initial_speed": 5.0,
    },
    # Stop request at cycle 40; continues until the command becomes 0 below 0.5 m/s.
    "citycircuit_stop_request": {
        "track": "citycircuit", "cycles": 200, "start_index": 40, "lateral_offset": -0.2,
        "initial_speed": 5.0, "stop_cycle": 40,
    },
    # Obstacle avoidance with a parked vehicle and a slowly moving vehicle.
    "citycircuit_avoidance": {
        "track": "citycircuit", "avoidance": True, "cycles": 130, "start_index": 5,
        "lateral_offset": 0.0, "initial_speed": 5.0,
    },
    # V2X position jump and too high velocity (both reset the velocity to zero).
    "citycircuit_v2x_anomaly": {
        "track": "citycircuit", "avoidance": True, "cycles": 60, "start_index": 20,
        "lateral_offset": 0.0, "initial_speed": 5.0, "v2x_anomaly": True,
    },
    # Parameters changed at run time (including the km/h value kept for the deceleration),
    # then a stop request.
    "citycircuit_tuning": {
        "track": "citycircuit", "cycles": 90, "start_index": 60, "lateral_offset": 0.1,
        "initial_speed": 5.0, "tuning_cycle": 20, "stop_cycle": 60,
    },
    # The odometry is moved 5 m sideways for 25 cycles: the QP is infeasible and the previous
    # solution is used, then the problem is solved again.
    "citycircuit_infeasible": {
        "track": "citycircuit", "cycles": 70, "start_index": 80, "lateral_offset": 0.0,
        "initial_speed": 5.0, "lateral_shift": (20, 45, 5.0),
    },
    # Open path (circular: false) near its end: the horizon becomes shorter than N and the
    # Python implementation raises an exception.
    "citycircuit_open_path_end": {
        "track": "citycircuit", "cycles": 120, "start_index": 110, "lateral_offset": 0.0,
        "initial_speed": 5.0, "config_overrides": {"reference_path.circular": False},
    },
    # Kashiwanoha (the safety margin is relaxed every cycle).
    "kashiwanoha_basic": {
        "track": "kashiwanoha", "cycles": 60, "start_index": 10, "lateral_offset": 0.2,
        "initial_speed": 1.0,
    },
}


def read_trajectory_csv(path: str):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return [
        {
            "x": float(r["x"]), "y": float(r["y"]), "z": float(r["z"]),
            "qx": float(r["x_quat"]), "qy": float(r["y_quat"]),
            "qz": float(r["z_quat"]), "qw": float(r["w_quat"]),
            "v": float(r["speed"]),
        }
        for r in rows
    ]


def to_list(a) -> List:
    return [float(v) for v in np.asarray(a, dtype=np.float64).ravel()]


def sparse_to_triplets(m) -> Dict:
    coo = m.tocoo()
    return {
        "rows": int(m.shape[0]), "cols": int(m.shape[1]),
        "i": [int(v) for v in coo.row], "j": [int(v) for v in coo.col],
        "v": to_list(coo.data),
    }


class FakeClock:

    def __init__(self, start_ns: int):
        self.ns = start_ns

    def now(self):
        from rclpy.time import Time
        return Time(nanoseconds=self.ns)


class NoSleepRate:

    def sleep(self):
        pass


class StopRun(Exception):
    pass


class RecordingOsqp:
    """Drop-in for ``osqp.OSQP`` that records every QP set up by ``MPC``."""

    records: List[Dict] = []
    record_full = False
    record_vectors = False

    def __init__(self):
        import osqp
        self._solver = osqp.OSQP()  # the real class; only MPC's module reference is replaced
        self._entry: Optional[Dict] = None

    def setup(self, P, q, A, l, u, **settings):  # noqa: E741
        self._solver.setup(P=P, q=q, A=A, l=l, u=u, **settings)
        entry: Dict = {}
        if RecordingOsqp.record_vectors:
            # Infinite bounds are clipped to OSQP_INFTY by osqp-python before the setup.
            entry.update({"q": to_list(q), "l": to_list(np.maximum(l, -OSQP_INFTY)),
                          "u": to_list(np.minimum(u, OSQP_INFTY))})
        if RecordingOsqp.record_full:
            entry.update({"P": sparse_to_triplets(P), "A": sparse_to_triplets(A)})
        self._entry = entry
        RecordingOsqp.records.append(entry)

    def solve(self):
        result = self._solver.solve()
        if self._entry is not None:
            self._entry["status"] = str(result.info.status)
            if RecordingOsqp.record_vectors and result.x is not None and result.x[0] is not None:
                self._entry["x"] = to_list(result.x)
        return result


def make_odometry(x: float, y: float, yaw: float, v: float):
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    msg.twist.twist.linear.x = v
    return msg


def make_trajectory(points):
    from autoware_auto_planning_msgs.msg import Trajectory, TrajectoryPoint
    msg = Trajectory()
    msg.header.frame_id = "map"
    for p in points:
        tp = TrajectoryPoint()
        tp.pose.position.x = p["x"]
        tp.pose.position.y = p["y"]
        tp.pose.position.z = p["z"]
        tp.pose.orientation.x = p["qx"]
        tp.pose.orientation.y = p["qy"]
        tp.pose.orientation.z = p["qz"]
        tp.pose.orientation.w = p["qw"]
        # float32 field: round as the message received over ROS would be.
        tp.longitudinal_velocity_mps = float(np.float32(p["v"]))
        msg.points.append(tp)
    return msg


def make_v2x(stamp_ns: int, vehicles):
    from v2x_msgs.msg import V2XVehiclePosition, V2XVehiclePositionArray
    msg = V2XVehiclePositionArray()
    msg.header.frame_id = "map"
    for vid, x, y in vehicles:
        v = V2XVehiclePosition()
        v.header.frame_id = "map"
        v.header.stamp.sec = stamp_ns // 1_000_000_000
        v.header.stamp.nanosec = stamp_ns % 1_000_000_000
        v.vehicle_id = vid
        v.position.x = x
        v.position.y = y
        msg.vehicles.append(v)
    return msg


def serialize_reference_path(ref_path) -> Dict:
    wps = ref_path.waypoints
    return {
        "x": [float(w.x) for w in wps],
        "y": [float(w.y) for w in wps],
        "psi": [float(w.psi) for w in wps],
        "kappa": [float(w.kappa) for w in wps],
        "v_ref": [float(w.v_ref) for w in wps],
        "ub": [float(w.ub) for w in wps],
        "lb": [float(w.lb) for w in wps],
        "static_border_cells": [
            [float(w.static_border_cells[0][0]), float(w.static_border_cells[0][1]),
             float(w.static_border_cells[1][0]), float(w.static_border_cells[1][1])]
            for w in wps
        ],
        "segment_lengths": [float(s) for s in ref_path.segment_lengths],
    }


def write_config(track: str, overrides: Dict, output_dir: str) -> str:
    import yaml
    config_path = os.path.join(PKG_DIR, "config", CONFIG_FILE[track])
    if not overrides:
        return config_path
    with open(config_path) as f:
        cfg = yaml.safe_load(f)
    for key, value in overrides.items():
        section, name = key.split(".")
        cfg[section][name] = value
    path = os.path.join(output_dir, f".tmp_{track}_config.yaml")
    with open(path, "w") as f:
        yaml.safe_dump(cfg, f)
    return path


def scenario_v2x_vehicles(node, k: int, anomaly: bool, other_vehicles: Dict):
    if not other_vehicles:
        ref = node._reference_path
        ahead = ref.get_waypoint(node._car.wp_id + 12)
        moving = ref.get_waypoint(node._car.wp_id + 30)
        other_vehicles["d1"] = (float(ahead.x) + 0.3, float(ahead.y))
        other_vehicles["d2"] = (float(moving.x), float(moving.y))
    if not anomaly:
        # One vehicle parked on the path ahead and one slowly moving vehicle.
        return [
            ("d1", other_vehicles["d1"][0], other_vehicles["d1"][1]),
            ("d2", other_vehicles["d2"][0] + 0.02 * k, other_vehicles["d2"][1]),
        ]
    # d3 jumps by 10 m (> position_jump_threshold) at cycle 24, d4 moves 4 m every message
    # (40 m/s > v_max_safety).
    d3_x = other_vehicles["d1"][0] + (10.0 if k >= 24 else 0.0)
    return [
        ("d1", other_vehicles["d1"][0], other_vehicles["d1"][1]),
        ("d3", d3_x, other_vehicles["d1"][1] + 1.0),
        ("d4", other_vehicles["d2"][0] + k, other_vehicles["d2"][1]),
    ]


def run_scenario(name: str, output_dir: str) -> None:
    sc = SCENARIOS[name]
    track = sc["track"]
    use_avoidance = sc.get("avoidance", False)
    n_cycles = sc["cycles"]
    stop_cycle = sc.get("stop_cycle")
    tuning_cycle = sc.get("tuning_cycle")
    lateral_shift = sc.get("lateral_shift")
    overrides = sc.get("config_overrides", {})

    import contextlib
    import io
    import rclpy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Empty
    from multi_purpose_mpc_ros.core import MPC as mpc_module
    from multi_purpose_mpc_ros.mpc_controller import MPCController

    # Replace only the name seen by core/MPC.py (not the osqp module itself).
    mpc_module.osqp = types.SimpleNamespace(OSQP=RecordingOsqp)

    rclpy.init(args=[
        "--ros-args", "-p", f"use_obstacle_avoidance:={'true' if use_avoidance else 'false'}"])
    config_path = write_config(track, overrides, output_dir)
    node = MPCController(config_path)
    if config_path.startswith(output_dir):
        os.remove(config_path)

    dt_ns = int(round(1e9 / float(node._cfg.mpc.control_rate)))
    clock = FakeClock(int(START_TIME_SEC * 1e9))
    node.get_clock = lambda: clock

    points = read_trajectory_csv(TRAJECTORY_CSV[track])
    node._trajectory = make_trajectory(points)

    # Start slightly off the path, heading along it.
    p0, p1 = points[sc["start_index"]], points[sc["start_index"] + 1]
    yaw = math.atan2(p1["y"] - p0["y"], p1["x"] - p0["x"])
    sim = {
        "x": p0["x"] - sc["lateral_offset"] * math.sin(yaw),
        "y": p0["y"] + sc["lateral_offset"] * math.cos(yaw),
        "yaw": yaw,
        "v": sc["initial_speed"],
    }
    node._odom = make_odometry(sim["x"], sim["y"], sim["yaw"], sim["v"])

    golden: Dict = {
        "scenario": name,
        "config_file": CONFIG_FILE[track],
        "config_overrides": overrides,
        "use_obstacle_avoidance": use_avoidance,
        "start_time_ns": clock.ns,
        "control_period_ns": dt_ns,
        "trajectory": {"x": [p["x"] for p in points], "y": [p["y"] for p in points],
                       "v": [float(np.float32(p["v"])) for p in points]},
        "cycles": [],
        "exception": None,
    }
    published: Dict = {}

    def record_command(stamp, u, acc):
        published["command"] = {
            "stamp_ns": int(stamp.nanoseconds),
            "speed": float(u[0]),
            "acceleration": float(acc),
            "steering_raw": float(u[1]),
            "steering": float(u[1]) * float(node._mpc_cfg.steering_tire_angle_gain_var),
        }

    def record_prediction(x_pred, y_pred):
        published["prediction"] = {"x": to_list(x_pred), "y": to_list(y_pred)}

    def record_ref_path(ref_path):
        golden["reference_path_initial"] = serialize_reference_path(ref_path)

    node._publish_control_command = record_command
    node._publish_mpc_pred_marker = record_prediction
    node._publish_ref_path_marker = record_ref_path

    v2x_warnings: List[str] = []
    if use_avoidance:
        node._v2x_tracker._warn = v2x_warnings.append

    original_control = node._control
    wheel_base = float(node._cfg.bicycle_model.length)
    cycle_index = {"value": 0}
    other_vehicles: Dict = {}

    def control_step():
        k = cycle_index["value"]
        if k >= n_cycles:
            raise StopRun()
        node._control_rate = NoSleepRate()
        clock.ns += dt_ns

        odom = {"x": sim["x"], "y": sim["y"], "yaw": sim["yaw"], "v": sim["v"]}
        if lateral_shift is not None and lateral_shift[0] <= k < lateral_shift[1]:
            odom["x"] -= lateral_shift[2] * math.sin(sim["yaw"])
            odom["y"] += lateral_shift[2] * math.cos(sim["yaw"])
        cycle: Dict = {
            "stamp_ns": clock.ns,
            "odom": odom,
            "stop_request": False,
            "v2x": None,
            "v2x_warnings": [],
            "parameters": None,
        }
        golden["cycles"].append(cycle)
        node._odom = make_odometry(odom["x"], odom["y"], odom["yaw"], odom["v"])

        if stop_cycle is not None and k == stop_cycle:
            node._stop_request_callback(Empty())
            cycle["stop_request"] = True

        if tuning_cycle is not None and k == tuning_cycle:
            node.set_parameters([Parameter(n, value=v) for n, v in TUNING_PARAMETERS])
            cycle["parameters"] = [{"name": n, "value": v} for n, v in TUNING_PARAMETERS]

        if use_avoidance and k % 4 == 0:
            vehicles = scenario_v2x_vehicles(node, k, sc.get("v2x_anomaly", False),
                                             other_vehicles)
            v2x_warnings.clear()
            node._v2x_callback(make_v2x(clock.ns, vehicles))
            cycle["v2x"] = [{"id": vid, "x": x, "y": y} for vid, x, y in vehicles]
            cycle["v2x_warnings"] = list(v2x_warnings)

        RecordingOsqp.records = []
        RecordingOsqp.record_vectors = (k % QP_RECORD_INTERVAL == 0)
        RecordingOsqp.record_full = (k == 0)
        published.clear()

        stdout = io.StringIO()
        try:
            with contextlib.redirect_stdout(stdout):
                original_control()
        except Exception as e:  # noqa: BLE001 - recorded as the expected result
            cycle["printed"] = stdout.getvalue().splitlines()
            golden["exception"] = {"cycle": k, "type": type(e).__name__, "message": str(e)}
            raise StopRun()

        cycle["printed"] = stdout.getvalue().splitlines()
        cycle["command"] = published["command"]
        cycle["prediction"] = published.get("prediction")
        cycle["wp_id"] = int(node._car.wp_id)
        cycle["spatial_state"] = to_list(node._car.spatial_state[:])
        cycle["qp"] = [r for r in RecordingOsqp.records if r] or None
        cycle["qp_setup_count"] = len(RecordingOsqp.records)
        cycle["path_rebuilt"] = (node._loop % 100 == 0)

        # Kinematic bicycle model driven by the published command (first-order speed response).
        cmd = published["command"]
        dt = dt_ns * 1e-9
        sim["v"] = max(0.0, sim["v"] + cmd["acceleration"] * dt)
        sim["x"] += sim["v"] * math.cos(sim["yaw"]) * dt
        sim["y"] += sim["v"] * math.sin(sim["yaw"]) * dt
        sim["yaw"] += sim["v"] / wheel_base * math.tan(cmd["steering_raw"]) * dt
        cycle_index["value"] = k + 1

    node._control = control_step
    try:
        node.run()
    except StopRun:
        pass

    # Map state after the scenario (obstacles drawn by the avoidance logic).
    golden["final_occupied_cells_added"] = int(
        np.sum((node._map.data == 0) & (node._map.data_backup == 1)))

    with open(os.path.join(output_dir, f"{name}.json"), "w") as f:
        json.dump(golden, f, separators=(",", ":"))
        f.write("\n")
    node.destroy_node()
    rclpy.shutdown()


def write_map_golden(output_dir: str) -> None:
    import yaml
    import matplotlib.image as mpimg
    from skimage.draw import line_aa
    from multi_purpose_mpc_ros.core.map import Map

    result: Dict = {"maps": {}}
    for track, rel in [("citycircuit", "data/occupancy_grid_map.yaml"),
                       ("kashiwanoha", "data/kashiwanoha/occupancy_grid_map.yaml")]:
        yaml_path = os.path.join(PKG_DIR, rel)
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        raw = np.array(mpimg.imread(os.path.join(os.path.dirname(yaml_path), meta["image"])))
        binarized = np.where(raw >= meta["occupied_thresh"], 1, 0)
        processed = Map(yaml_path).data
        filled = np.argwhere(processed != binarized)
        result["maps"][track] = {
            "yaml_path": rel,
            "height": int(processed.shape[0]),
            "width": int(processed.shape[1]),
            "free_cell_count": int(np.sum(processed == 1)),
            "filled_cells": [[int(r), int(c)] for r, c in filled],
        }

    rng = np.random.default_rng(0)
    lines = []
    for _ in range(40):
        r0, c0, r1, c1 = (int(v) for v in rng.integers(0, 30, size=4))
        rr, cc, _ = line_aa(r0, c0, r1, c1)
        lines.append({"r0": r0, "c0": c0, "r1": r1, "c1": c1,
                      "rr": [int(v) for v in rr], "cc": [int(v) for v in cc]})
    result["line_aa"] = lines

    with open(os.path.join(output_dir, "map.json"), "w") as f:
        json.dump(result, f, separators=(",", ":"))
        f.write("\n")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--scenario", default=None, help="run only this scenario (internal)")
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)

    if args.scenario is not None:
        run_scenario(args.scenario, args.output)
        return

    write_map_golden(args.output)
    # Each scenario runs in its own process so that ROS parameters and module patches
    # do not leak between scenarios.
    for name in SCENARIOS:
        subprocess.run(
            [sys.executable, __file__, "--output", args.output, "--scenario", name], check=True)
        print(f"generated {name}")


if __name__ == "__main__":
    main()
