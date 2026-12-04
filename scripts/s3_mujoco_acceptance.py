#!/usr/bin/env python3
"""Explicit mapping, reload and prior-map LIO experiments; raw evidence stays outside source trees.

Run after sourcing install/setup.bash. Navigation only receives ROS goals.
Ground truth is consumed exclusively by this evaluator.
"""
import argparse
import csv
from contextlib import ExitStack, contextmanager
import hashlib
import json
import math
import os
import re
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "src/sim/ats_mujoco_sim"


FINAL_TOLERANCE_M = 0.08
WAYPOINT_TOLERANCE_M = 0.15


def truth_path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def route_metrics(path, endpoints, minimum_displacement, final_tolerance=FINAL_TOLERANCE_M):
    length = truth_path_length(path)
    errors = [math.dist(path[-1], endpoint) for endpoint in endpoints[-1:]] if path else []
    return {
        "path_length_m": length,
        "final_error_m": errors[-1] if errors else None,
        "passed": bool(errors) and length >= minimum_displacement and max(errors) <= final_tolerance,
    }


def split_gate_collisions(statuses, executed_references):
    """Separate READY collisions of references the MPC was told to execute from transients.

    A READY status carries the reference stamp it committed.  Only a reference that the
    goal manager later dispatched with an EXECUTE command can drive the vehicle; READY
    collisions of references that were replaced or never dispatched are recorded only.
    """
    executed, transient = [], []
    for status in statuses:
        if status.state != status.STATE_REFERENCE_READY or status.gate_collision_count <= 0:
            continue
        key = (status.goal_id, stamp(status.reference_stamp))
        (executed if key in executed_references else transient).append(
            {"goal_id": status.goal_id, "plan_request_sequence": status.plan_request_sequence,
             "reference_stamp": key[1], "gate_collision_count": status.gate_collision_count})
    return executed, transient


def route_deviation(path, waypoints):
    """Distance from each independent truth sample to the configured polyline."""
    import numpy as np
    distances = []
    for point in path:
        best = math.inf
        for start, end in zip(waypoints, waypoints[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            norm = dx * dx + dy * dy
            t = min(1.0, max(0.0, ((point[0] - start[0]) * dx +
                                   (point[1] - start[1]) * dy) / norm)) if norm else 0.0
            best = min(best, math.hypot(point[0] - start[0] - t * dx,
                                       point[1] - start[1] - t * dy))
        if math.isfinite(best):
            distances.append(best)
    return {"samples": len(distances),
            "mean_m": float(np.mean(distances)) if distances else None,
            "p95_m": float(np.percentile(distances, 95)) if distances else None,
            "maximum_m": max(distances) if distances else None}


def load_profile(config_path, name, route=None):
    """Return one profile; profiles with a routes table need an explicit route name."""
    profile = dict(yaml.safe_load(Path(config_path).read_text())[name])
    routes = profile.pop("routes", None)
    if routes is None:
        if route:
            raise ValueError(f"profile {name} has no named routes")
        return profile
    route = route or profile.get("default_route")
    if route not in routes:
        raise ValueError(f"profile {name} needs --route in {sorted(routes)}")
    profile.update(routes[route])
    profile["route"] = route
    return profile


def load_tunnel_truth(config_dir, names):
    """Evaluator-only tunnel geometry; navigation never receives these files."""
    known = {}
    for file in ("tunnels_2027.yaml", "passages_2027.yaml"):
        for tunnel in yaml.safe_load((Path(config_dir) / file).read_text()).get("tunnels", []):
            known[tunnel["name"]] = tunnel
    missing = [name for name in names if name not in known]
    if missing:
        raise ValueError(f"unknown tunnels: {missing}")
    return [known[name] for name in names]


def tunnel_report(samples, tunnels, robot_width=0.571, contact_counts=None, evaluator_active=False):
    """Per-tunnel passes and axis lateral error from independent truth samples.

    samples are (x, y, yaw). A pass is a full traversal of the entry-exit axis in
    either direction: the sample sequence reaches one corridor end zone, stays
    within the walled corridor, and reaches the other end zone. Configured goal
    portals can lie outside the walls; use their axis clipped to the corridor
    for counting. Passing around the tunnel does not count.
    """
    if contact_counts is not None and len(contact_counts) != len(samples):
        raise ValueError("truth/contact diagnostic sample count mismatch")
    report = {}
    end_zone = 0.15
    for tunnel in tunnels:
        entry, exit_ = tunnel["entry"][:2], tunnel["exit"][:2]
        dx, dy = exit_[0] - entry[0], exit_[1] - entry[1]
        length = math.hypot(dx, dy)
        ux, uy = dx / length, dy / length
        xs = [p[0] for p in tunnel["corridor_polygon"]]
        ys = [p[1] for p in tunnel["corridor_polygon"]]
        axis_bounds = [(p[0] - entry[0]) * ux + (p[1] - entry[1]) * uy
                       for p in tunnel["corridor_polygon"]]
        corridor_start = max(0.0, min(axis_bounds))
        corridor_end = min(length, max(axis_bounds))
        zone_width = min(end_zone, (corridor_end - corridor_start) / 3.0)
        lateral, yaw_errors, contacts, passes = [], [], [], {"forward": 0, "reverse": 0}
        end = None
        for sample_index, (x, y, heading) in enumerate(samples):
            inside = min(xs) <= x <= max(xs) and min(ys) <= y <= max(ys)
            along = (x - entry[0]) * ux + (y - entry[1]) * uy
            offset = -(x - entry[0]) * uy + (y - entry[1]) * ux
            if inside and 0.0 <= along <= length:
                lateral.append(abs(offset))
                contacts.append(None if contact_counts is None else contact_counts[sample_index])
                error = heading - float(tunnel["axis_yaw"])
                yaw_errors.append(abs(0.5 * math.atan2(math.sin(2 * error), math.cos(2 * error))))
            if not inside:
                end = None
                continue
            zone = ("entry" if along <= corridor_start + zone_width else
                    "exit" if along >= corridor_end - zone_width else None)
            if zone and end and zone != end:
                passes["forward" if zone == "exit" else "reverse"] += 1
            if zone:
                end = zone
        limit = (float(tunnel["width"]) - robot_width) / 2.0
        ordered = sorted(lateral)
        contact_complete = (bool(contacts) and all(c is not None for c in contacts)
                            and all(b >= a for a, b in zip(contacts, contacts[1:])))
        contact_delta = contacts[-1] - contacts[0] if contact_complete else None
        if evaluator_active and contact_complete:
            tunnel_contact_status = "passed" if contact_delta == 0 else "failed"
        else:
            tunnel_contact_status = "unverified"
        report[tunnel["name"]] = {
            "forward_passes": passes["forward"], "reverse_passes": passes["reverse"],
            "counted_axis_interval_m": [corridor_start, corridor_end],
            "end_zone_m": zone_width,
            "corridor_samples": len(lateral),
            "axis_lateral_max_m": max(lateral) if lateral else None,
            "axis_lateral_p95_m": ordered[int(0.95 * (len(ordered) - 1))] if ordered else None,
            "axis_lateral_limit_m": limit,
            "yaw_error_max_rad": max(yaw_errors) if yaw_errors else None,
            "within_walls": bool(lateral) and max(lateral) <= limit,
            "contact_counter_delta": contact_delta,
            "contact_diagnostic_samples": sum(c is not None for c in contacts),
            "contact_diagnostic_scope": (
                "mujoco_geom_normal_v1 illegal-contact delta across tunnel corridor"
                if evaluator_active
                else "latest received counter at each truth callback; not atomic"
            ),
            "physical_contact_acceptance": tunnel_contact_status}
    return report


def required_tunnel_report(profile, samples, config_dir, contact_counts=None, evaluator_active=False):
    requirements = profile.get("tunnels", [])
    report = tunnel_report(samples, load_tunnel_truth(config_dir, [t["name"] for t in requirements]),
                           contact_counts=contact_counts, evaluator_active=evaluator_active)
    for want in requirements:
        got = report[want["name"]]
        got["required_passes"] = {k: want.get(k, 0) for k in ("forward_passes", "reverse_passes")}
        got["passed"] = bool(got["within_walls"] and
                             got["forward_passes"] >= want.get("forward_passes", 0) and
                             got["reverse_passes"] >= want.get("reverse_passes", 0))
    return report


def configure_mapping_bounds(parameters, profile):
    if "odom_layer_origin" not in profile:
        return
    x, y = map(float, profile["odom_layer_origin"])
    layer = parameters["ats_rog_map"]["ros__parameters"]
    layer.update({"odom_layer.origin_x": x, "odom_layer.origin_y": y})
    # The registration target must retain the same field as the global layer.
    # A centered [-20,20) target clips the far end of the 28 m field when the
    # mapping start is near its western boundary. Bounds use initial odom axes.
    parameters["small_gicp_relocalization"]["ros__parameters"]["mapping.origin"] = [x, y, -10.0]


def make_test_scene(source, target, size, test_obstacle=False, test_barrier=False):
    """Reuse the production robot; replace field geometry with explicit test walls."""
    # MuJoCo accepts comments containing CLI options with '--'; XML's strict
    # parser does not. Comments carry no model data and source stays untouched.
    tree = ET.ElementTree(ET.fromstring(re.sub(r"<!--.*?-->", "", source.read_text(), flags=re.S)))
    root = tree.getroot()
    root.set("model", "s3_mapping_10x10")
    asset = root.find("asset")
    for element in list(asset):
        if element.tag == "hfield" or element.get("name", "").startswith("rmuc_2027"):
            asset.remove(element)
        elif "file" in element.attrib:
            element.set("file", str((source.parent / element.get("file")).resolve()))
    world = root.find("worldbody")
    for element in list(world):
        if element.tag != "light" and not (element.tag == "body" and element.get("name") == "base_link"):
            world.remove(element)
    for include in list(root.findall("include")):
        root.remove(include)
    ET.SubElement(world, "geom", name="s3_floor", type="plane", pos="0 0 0",
                  size=f"{size / 2} {size / 2} 0.05", material="grid", group="2")
    h = size / 2
    boxes = [(-h, 0.0, 0.05, h), (h, 0.0, 0.05, h),
             (0.0, -h, h, 0.05), (0.0, h, h, 0.05),
             (2.0, 2.0, 0.25, 0.60), (-2.0, 2.6, 0.40, 0.20)]
    for index, (x, y, dx, dy) in enumerate(boxes):
        ET.SubElement(world, "geom", name=f"s3_wall_{index}", type="box",
                      pos=f"{x} {y} 0.5", size=f"{dx} {dy} 0.5",
                      rgba="0.6 0.6 0.6 1", group="2")
    if test_obstacle:
        body = ET.SubElement(world, "body", name="s3_test_obstacle", pos="2 0 -10")
        ET.SubElement(body, "freejoint", name="s3_test_obstacle_joint")
        ET.SubElement(body, "geom", name="s3_test_obstacle_geom", type="box",
                      size="0.3 0.3 0.3", mass="1", group="2", rgba="1 0.2 0.1 1")
    if test_barrier:
        ET.SubElement(world, "geom", name="s3_no_path_barrier", type="box", pos="1.5 0 0.125",
                      size="0.15 4.95 0.125", group="2", rgba="0.7 0.2 0.1 1")
    target.parent.mkdir(parents=True, exist_ok=True)
    mesh_link = target.parent / "meshes/mid360.obj"
    mesh_link.parent.mkdir(exist_ok=True)
    if not mesh_link.exists():
        mesh_link.symlink_to((source.parent / "meshes/mid360.obj").resolve())
    tree.write(target, encoding="unicode")
    return boxes


def prepare_scene(profile, directory, fixture=False, barrier=False, chassis_type="swerve"):
    """Keep full-field geometry intact; only explicit small profiles replace it."""
    extra = []
    suffix = "_omni.xml" if chassis_type == "omni_x" else "_swerve.xml"
    source = SIM / "models" / profile["launch"].replace("_mujoco.launch.py", suffix)
    if not source.exists():
        source = SIM / "models" / profile["launch"].replace("_mujoco.launch.py", "_swerve.xml")
    scene = source
    if "generated_size" in profile:
        scene = directory / "scene.xml"
        base_xml = SIM / ("models/rmuc_2027_omni.xml" if chassis_type == "omni_x" else "models/rmuc_2027_swerve.xml")
        truth = make_test_scene(base_xml, scene,
                                profile["generated_size"], test_obstacle=fixture,
                                test_barrier=barrier)
        (directory / "truth_walls.json").write_text(json.dumps(truth) + "\n")
        scene_parameters = {"ats_rog_map": {"ros__parameters": {
            "core.map_size": [12.0, 12.0, 3.0], "core.fix_map_origin": [0.0, 0.0, 0.5],
            "core.virtual_ground_height": -0.5, "core.virtual_ceil_height": 2.0}}}
        scene_profile = directory / "scene_parameters.yaml"
        scene_profile.write_text(yaml.safe_dump(scene_parameters))
        extra.append(f"scene_navigation_profile:={scene_profile}")
    elif barrier:
        # Full-field no-path evidence selects a genuinely observed, disconnected
        # free cell from the live grid. The official geometry stays unchanged;
        # absence of a qualifying cell is a failed experiment, never a pass.
        (directory / "no-path-policy.json").write_text(json.dumps({
            "target_selection": "live_known_free_disconnected",
            "scene_modified": False, "source_model": str(source),
        }, indent=2) + "\n")
    elif fixture:
        from s3_fixture_scene import make_fixture_scene
        scene = directory / "scene.xml"
        provenance = make_fixture_scene(source, scene)
        (directory / "scene-provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")
    if scene != source:
        extra.append(f"model_file:={scene}")
    if fixture:
        extra.append("enable_test_obstacle_fixture:=true")
    return extra, scene


def stamp(message):
    return message.sec + message.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Probe:
    def __init__(self, directory, observe_obstacle_clouds=False, record_column_inputs=False):
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rclpy.action import ActionClient
        from ats_navigation_interfaces.action import NavigateToPose
        from ats_navigation_interfaces.msg import ExecutionCommand, LocalizationStatus, PlanningMapStatus, PlannerGoal, PlannerStatus, RelocalizationObservation, PlanningMapSnapshot
        from ats_navigation_interfaces.msg import SwerveTelemetry
        from planning_snapshot_grid import PLANNING_SNAPSHOT_TOPIC, snapshot_to_grid
        from nav_msgs.msg import Odometry, OccupancyGrid, Path as PathMessage
        from geometry_msgs.msg import Twist
        from manda_can_control.msg import MotionCtrl
        from std_msgs.msg import Bool, String
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.node = rclpy.create_node("s3_acceptance_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.directory = directory
        self.events = (directory / "events.jsonl").open("w", buffering=1)
        self.truth_file = (directory / "truth.csv").open("w", buffering=1)
        self.truth_csv = csv.writer(self.truth_file)
        self.truth_csv.writerow(["wall_s", "sim_s", "x", "y", "z", "yaw", "vx", "vy", "wz"])
        self.path, self.latest, self.counts, self.goals, self.planner_statuses = [], {}, {}, [], []
        self.truth_samples = []
        self.truth_contact_counts = []
        self.contact_seen = {"max_violation_count": 0, "max_force": 0.0}
        self.contact_evaluation = None
        self.endpoint_results = []
        self.history = {}
        self.execution_events = []
        self.executed_references = set()
        self.latency_p95_limit_ms = 250.0
        self.waypoint_tolerance_m = WAYPOINT_TOLERANCE_M
        self.final_tolerance_m = FINAL_TOLERANCE_M
        self.waypoint_control_tolerance_m = 0.0
        self.last_execute = None
        self.obstacle_clouds = []
        self.fixture_site = None
        self.scene_model = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.column_input_recorder = None
        if record_column_inputs:
            from s3_column_input_recorder import ColumnInputRecorder
            self.column_input_recorder = ColumnInputRecorder(self.node, directory / 'column_inputs')
        self.action = ActionClient(self.node, NavigateToPose, "/ats_navigate_to_pose")
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = []
        topics = [
            (Odometry, "/simulation/ground_truth/odometry", qos_profile_sensor_data, self.on_truth),
            (SwerveTelemetry, "/swerve/telemetry", 10, self.on_telemetry),
            (String, "/simulation/contact_evaluation", durable, self.on_contact_evaluation),
            (Odometry, "/localization", qos_profile_sensor_data, None),
            (LocalizationStatus, "/localization/status", durable, None),
            (RelocalizationObservation, "/relocalization_observation", 10, None),
            (PlanningMapSnapshot, PLANNING_SNAPSHOT_TOPIC, durable, None),
            (OccupancyGrid, "/rog_map/odom_layer", durable, None),
            (OccupancyGrid, "/traversability_grid", 10, None),
            (OccupancyGrid, "/traversability_slope_grid", 10, None),
            (PlanningMapStatus, "/rog_map_adapter/status", durable, None),
            (Bool, "/rog_map_adapter/ready", durable, None),
            (Bool, "/planner/emergency_stop", durable, None),
            (PlannerGoal, "/ats_goal_manager/planner_goal", 10, self.on_goal),
            (PlannerStatus, "/minco/planning_status", 10, self.on_planner_status),
            (ExecutionCommand, "/planner/execution_command", durable, self.on_execution),
            (Twist, "/cmd_vel/autonomy_raw", 10, None),
            (Twist, "/cmd_vel/selected", 10, None),
            (MotionCtrl, "/motion_control", 10, None),
            (PathMessage, "/minco/raw_path", 10, None),
            (PathMessage, "/minco/reference_path", 10, None),
            (PathMessage, "/ats_swerve_mpc/reference_horizon", 10, None),
            (PathMessage, "/ats_swerve_mpc/predicted_path", 10, None),
        ]
        for kind, topic, qos, callback in topics:
            def receive(msg, topic=topic, callback=callback):
                if topic == PLANNING_SNAPSHOT_TOPIC:
                    msg = snapshot_to_grid(msg)
                received = time.monotonic()
                self.latest[topic] = (msg, received)
                self.counts[topic] = self.counts.get(topic, 0) + 1
                if topic in ("/cmd_vel/autonomy_raw", "/cmd_vel/selected", "/motion_control"):
                    values = ([msg.linear_x, msg.linear_y, msg.angular_z] if topic == "/motion_control"
                              else [msg.linear.x, msg.linear.y, msg.angular.z])
                    self.history.setdefault(topic, []).append((received, values))
                    self.event(topic, {"velocity": values})
                elif topic == "/rog_map_adapter/ready":
                    self.history.setdefault(topic, []).append((received, msg.data))
                    self.event(topic, {"ready": msg.data})
                elif topic == "/rog_map_adapter/planning_snapshot":
                    self.history.setdefault(topic, []).append((received, msg))
                    # Retain enough transitions for fault evidence without keeping
                    # every full grid throughout a long field coverage route.
                    self.history[topic] = self.history[topic][-40:]
                elif topic == "/localization":
                    self.history.setdefault(topic, []).append((received, msg))
                    # 5 Hz planning-frame pose: what goal_manager and the MPC actually see
                    # (yaw/speed), needed to tell a yaw-convergence stall from a position one.
                    pose_stamp = stamp(msg.header.stamp)
                    if pose_stamp - self.__dict__.get("last_pose_event_stamp", -1.0) >= 0.2:
                        self.last_pose_event_stamp = pose_stamp
                        q = msg.pose.pose.orientation
                        self.event("localization_pose", {
                            "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                            "yaw": math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                              1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
                            "vx": msg.twist.twist.linear.x, "vy": msg.twist.twist.linear.y,
                            "wz": msg.twist.twist.angular.z})
                    status = self.latest.get("/localization/status")
                    if status:
                        self.check_localization_health(status[0])
                elif topic == "/localization/status":
                    self.event(topic, self.message_dict(msg))
                    self.check_localization_health(msg)
                elif topic == "/ats_swerve_mpc/reference_horizon":
                    horizon_stamp = stamp(msg.header.stamp)
                    if horizon_stamp - self.__dict__.get('last_horizon_event_stamp', -1.0) >= 0.2:
                        self.last_horizon_event_stamp = horizon_stamp
                        self.event('mpc_reference_horizon', self.message_dict(msg))
                if callback:
                    callback(msg)
                elif topic in ("/rog_map_adapter/status", "/planner/emergency_stop",
                               "/relocalization_observation"):
                    self.event(topic, self.message_dict(msg))
            self.subscriptions.append(self.node.create_subscription(kind, topic, receive, qos))
        if observe_obstacle_clouds:
            from sensor_msgs.msg import PointCloud2
            self.subscriptions.append(self.node.create_subscription(
                PointCloud2, "/registered_scan", self.on_obstacle_cloud, qos_profile_sensor_data))

    def on_obstacle_cloud(self, msg):
        import numpy as np
        if self.fixture_site is None:
            return
        received_ns = time.monotonic_ns()
        offsets = {f.name: f.offset for f in msg.fields}
        count = msg.width * msg.height
        xyz = [np.ndarray((count,), dtype=(">f4" if msg.is_bigendian else "<f4"),
                          buffer=msg.data, offset=offsets[name], strides=(msg.point_step,))
               for name in ("x", "y", "z")]
        center = self.fixture_site["odom_position"]
        extent = self.fixture_site["odom_half_extent"]
        mask = ((np.abs(xyz[0] - center[0]) < extent[0] + .15) &
                (np.abs(xyz[1] - center[1]) < extent[1] + .15) &
                (xyz[2] > center[2] - extent[2] + .15) &
                (xyz[2] < center[2] + extent[2] + .15))
        hits = int(mask.sum())
        record = {"received_ns": received_ns, "stamp_ns": msg.header.stamp.sec * 10**9 +
                  msg.header.stamp.nanosec, "obstacle_points": hits}
        if hits:
            record["points"] = np.column_stack(xyz)[mask].tolist()
        self.obstacle_clouds.append(record)
        self.event("registered_scan_obstacle", record)

    @staticmethod
    def message_dict(msg):
        from rosidl_runtime_py.convert import message_to_ordereddict
        return message_to_ordereddict(msg)

    def event(self, kind, data):
        self.events.write(json.dumps({"wall_s": time.monotonic(), "sim_s": self.sim_time(),
                                      "event": kind, "data": data}) + "\n")

    def sim_time(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        p, v = msg.pose.pose, msg.twist.twist
        self.path.append((p.position.x, p.position.y))
        self.truth_samples.append((p.position.x, p.position.y, yaw(p.orientation)))
        self.truth_contact_counts.append(self.contact_seen.get("last_violation_count"))
        self.truth_csv.writerow([time.monotonic(), stamp(msg.header.stamp), p.position.x,
                                p.position.y, p.position.z, yaw(p.orientation), v.linear.x,
                                v.linear.y, v.angular.z])

    def on_goal(self, msg):
        accepted = self.latest.get("/localization/status")
        accepted = bool(accepted and stamp(accepted[0].last_observation_stamp) > 0)
        self.goals.append((msg, accepted))
        self.event("planner_goal", {"accepted_before_dispatch": accepted, **self.message_dict(msg)})

    def on_telemetry(self, msg):
        diagnostic = {"contact_violation_count": msg.contact_violation_count,
                      "max_contact_force": msg.max_contact_force}
        self.event("contact_diagnostic", diagnostic)
        seen = self.__dict__.setdefault("contact_seen", {"max_violation_count": 0, "max_force": 0.0})
        count = int(msg.contact_violation_count)
        seen.setdefault("first_violation_count", count)
        seen["counter_resets"] = seen.get("counter_resets", 0) + int(
            count < seen.get("last_violation_count", count))
        seen["last_violation_count"] = count
        seen["violation_delta"] = (count - seen["first_violation_count"]
                                    if not seen["counter_resets"] else None)
        seen["max_violation_count"] = max(seen["max_violation_count"], msg.contact_violation_count)
        seen["max_force"] = max(seen["max_force"], msg.max_contact_force)

    def on_contact_evaluation(self, msg):
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict) and "illegal_contact_count" in payload:
            self.contact_evaluation = payload
            self.event("contact_evaluation", {
                "illegal_contact_count": payload.get("illegal_contact_count", 0),
                "illegal_chassis_count": payload.get("illegal_chassis_count", 0),
                "illegal_wheel_side_count": payload.get("illegal_wheel_side_count", 0),
                "illegal_wheel_ceiling_count": payload.get("illegal_wheel_ceiling_count", 0),
                "illegal_obstacle_count": payload.get("illegal_obstacle_count", 0),
                "illegal_max_force_n": payload.get("illegal_max_force_n", 0.0),
                "legal_wheel_drivable_deck_count": payload.get("legal_wheel_drivable_deck_count", 0),
                "speculative_margin_count": payload.get("speculative_margin_count", 0),
            })

    @contextmanager
    def expect_localization_loss(self, timeout):
        """Observe an injected outage; all identity and motion gates still apply.

        The caller closes this window as soon as recovery is measured. A failed
        experiment or expired deadline restores the nominal LOST rejection.
        """
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("expected localization loss requires a finite positive timeout")
        if getattr(self, '_expected_localization_loss_deadline', None) is not None:
            raise RuntimeError("nested localization loss windows are forbidden")
        self._expected_localization_loss_deadline = time.monotonic() + timeout
        self.event('expected_localization_loss_begin', {'timeout_wall_s': timeout})

        def finish():
            if self._expected_localization_loss_deadline is not None:
                self._expected_localization_loss_deadline = None
                self.event('expected_localization_loss_end', {})

        try:
            yield finish
        finally:
            finish()

    def check_localization_health(self, msg):
        if msg.odom_identity_latched:
            raise RuntimeError("localization identity latched")
        if getattr(msg, 'odom_instance_id', 0) and getattr(msg, 'odom_epoch', 0):
            self._frontend_identity_seen = True
        if "/localization" in self.latest and msg.state == msg.STATE_LOST:
            # Status and localization have independent DDS ordering. Before the
            # first identified status arrives, a pre-input LOST may be paired
            # with the first localization callback. ready() still requires
            # healthy identified status/map evidence before any goal is sent.
            if (not getattr(self, '_frontend_identity_seen', False)
                    and getattr(msg, 'odom_instance_id', None) == 0
                    and getattr(msg, 'odom_epoch', None) == 0):
                return
            deadline = getattr(self, '_expected_localization_loss_deadline', None)
            if deadline is None or time.monotonic() >= deadline:
                raise RuntimeError("localization lost after odometry input")

    def check_executed_collisions(self):
        executed, _ = split_gate_collisions(self.planner_statuses, self.executed_references)
        if executed:
            raise RuntimeError(f"executed reference footprint collision: {executed}")

    def on_planner_status(self, msg):
        self.planner_statuses.append(msg)
        self.event("planner_status", self.message_dict(msg))
        if msg.state == msg.STATE_FAILED:
            failures = self.__dict__.setdefault('saved_planner_failures', set())
            key = (msg.goal_id, msg.failure_reason)
            if key not in failures:
                failures.add(key)
                self.save_grid(f'failure_g{msg.goal_id}_reason{msg.failure_reason}',
                    ('/rog_map_adapter/planning_snapshot', '/rog_map/odom_layer',
                     '/traversability_grid', '/traversability_slope_grid'))
        if msg.state == msg.STATE_REFERENCE_READY and msg.gate_collision_count > 0:
            # Keep the exact grid the committed reference was gated on, plus the
            # reference and pose, so a READY collision can be traced afterwards.
            name = f"collision_g{msg.goal_id}_s{msg.plan_request_sequence}"
            self.save_grid(name, ('/rog_map_adapter/planning_snapshot', '/rog_map/odom_layer',
                                  '/traversability_grid', '/traversability_slope_grid'))
            reference = self.latest.get("/minco/reference_path")
            pose = self.latest.get("/localization")
            (self.directory / f"{name}_context.json").write_text(json.dumps({
                "indices": msg.gate_collision_indices,
                "reference": self.message_dict(reference[0]) if reference else None,
                "localization": self.message_dict(pose[0]) if pose else None}) + "\n")
        self.check_executed_collisions()

    def on_execution(self, msg):
        if msg.mode == msg.MODE_EXECUTE:
            self.last_execute = msg
            identity = (msg.goal_id, stamp(msg.reference.header.stamp))
            if identity not in self.executed_references and msg.reference.poses:
                # Save once per committed reference, not once per renewal heartbeat.
                # Retain pose stamps/yaw to replay tracker projection and terminal motion.
                self.event('committed_reference', {
                    'manager': msg.manager_incarnation, 'sequence': msg.command_sequence,
                    'goal': msg.goal_id, 'epoch': msg.localization_epoch,
                    'map_generation': msg.map_generation,
                    'reference': self.message_dict(msg.reference)})
            self.executed_references.add(identity)
        record = {"mode": msg.mode, "manager": msg.manager_incarnation,
                  "sequence": msg.command_sequence, "goal": msg.goal_id,
                  "epoch": msg.localization_epoch, "map_generation": msg.map_generation,
                  "reference_stamp": stamp(msg.reference.header.stamp),
                  "reference_points": len(msg.reference.poses)}
        self.execution_events.append((time.monotonic(), record))
        self.event("execution_command", record)
        self.check_executed_collisions()

    def spin_until(self, predicate, wall_timeout, label):
        end = time.monotonic() + wall_timeout
        while time.monotonic() < end:
            if predicate():
                return True
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.event("timeout", {"label": label, "latest": self.health_summary()})
        return False

    def health_summary(self):
        return {topic: self.message_dict(self.latest[topic][0]) for topic in
                ("/localization/status", "/rog_map_adapter/status", "/planner/emergency_stop")
                if topic in self.latest}

    expected_grid_frame = "odom"

    def ready(self):
        loc = self.latest.get("/localization/status")
        map_status = self.latest.get("/rog_map_adapter/status")
        grid = self.latest.get("/rog_map_adapter/planning_snapshot")
        return bool(loc and map_status and grid and stamp(loc[0].last_observation_stamp) > 0 and
                    map_status[0].ready and loc[0].epoch == map_status[0].localization_epoch and
                    grid[0].header.frame_id == self.expected_grid_frame and time.monotonic() - map_status[1] < 5.0)

    def graph(self):
        result = {}
        for topic in ("/rog_map_adapter/planning_snapshot", "/cmd_vel/autonomy_raw",
                      "/cmd_vel/selected", "/motion_control", "/simulation/ground_truth/odometry"):
            result[topic] = {
                "publishers": [x.node_name for x in self.node.get_publishers_info_by_topic(topic)],
                "subscribers": [x.node_name for x in self.node.get_subscriptions_info_by_topic(topic)],
            }
        (self.directory / "graph.json").write_text(json.dumps(result, indent=2) + "\n")
        return result

    def navigate(self, waypoint, timeout, final=True):
        from ats_navigation_interfaces.action import NavigateToPose
        self.action.wait_for_server(timeout_sec=10.0)
        goal = NavigateToPose.Goal()
        goal.goal_pose.header.frame_id = "map"
        goal.goal_pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y = waypoint[:2]
        goal.goal_pose.pose.orientation.z = math.sin(waypoint[2] / 2)
        goal.goal_pose.pose.orientation.w = math.cos(waypoint[2] / 2)
        goal.timeout.sec = int(timeout)
        goal.position_tolerance = 0.0 if final else self.waypoint_control_tolerance_m
        self.event("send_goal", {"waypoint": waypoint, "final": final,
                                 "position_tolerance_m": goal.position_tolerance})
        future = self.action.send_goal_async(goal)
        if not self.spin_until(future.done, 10.0, "goal acknowledgement") or not future.result().accepted:
            raise RuntimeError("goal was not accepted")
        handle = future.result()
        self.finish_goal(handle, waypoint, timeout, final)

    def finish_goal(self, handle, waypoint, timeout, final=True):
        from ats_navigation_interfaces.action import NavigateToPose
        result = handle.get_result_async()
        if not self.spin_until(result.done, timeout * 10.0 + 30.0, "navigation result"):
            handle.cancel_goal_async()
            raise RuntimeError("navigation wall timeout")
        response = result.result().result
        truth = self.latest["/simulation/ground_truth/odometry"][0]
        p = truth.pose.pose.position
        error = math.hypot(p.x - waypoint[0], p.y - waypoint[1])
        tolerance = self.final_tolerance_m if final else self.waypoint_tolerance_m
        record = {"goal": waypoint, "final": final, "tolerance_m": tolerance,
                  "result_code": response.result_code, "message": response.message,
                  "truth": [p.x, p.y, p.z], "truth_error_m": error,
                  "estimated_error_m": response.final_distance, "sim_s": self.sim_time()}
        self.endpoint_results.append(record)
        self.event("goal_result", record)
        print(json.dumps(record), flush=True)
        self.save_grid(f"goal_{len(self.endpoint_results)}")
        if response.result_code != NavigateToPose.Result.RESULT_SUCCEEDED:
            raise RuntimeError(f"navigation action failed: {record}")
        if error > tolerance:
            raise RuntimeError(f"goal failed independent truth gate: {record}")

    def save_grid(self, name, topics=("/rog_map_adapter/planning_snapshot", "/rog_map/odom_layer")):
        import numpy as np
        for topic in topics:
            if topic not in self.latest:
                continue
            grid = self.latest[topic][0]
            prefix = self.directory / f"{name}_{topic.rsplit('/', 1)[1]}"
            np.save(str(prefix) + ".npy", np.asarray(grid.data, dtype=np.int8))
            (Path(str(prefix) + ".json")).write_text(json.dumps({
                "header": self.message_dict(grid.header), "info": self.message_dict(grid.info),
                "sha256": hashlib.sha256(bytes((v % 256 for v in grid.data))).hexdigest()}) + "\n")

    def save_map(self, name="map"):
        from ats_rog_map_interfaces.srv import SaveOdomMap
        from save_s3_map import pcd_points, pgm_occupied_pixels
        client = self.node.create_client(SaveOdomMap, "/rog_map/save_map")
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("save service unavailable")
        prefix = self.directory / name
        future = client.call_async(SaveOdomMap.Request(output_prefix=str(prefix)))
        if not self.spin_until(future.done, 30.0, "explicit map save"):
            client.remove_pending_request(future)
            raise RuntimeError("save service timeout")
        result = future.result()
        self.event("save_map", self.message_dict(result))
        if not result.success or result.persistent_voxels == 0:
            raise RuntimeError(f"save failed: {result.message}")
        assert pcd_points(Path(str(prefix) + ".pcd")) == result.persistent_voxels
        assert pcd_points(Path(str(prefix) + ".cells.pcd")) == result.persistent_cells
        assert pgm_occupied_pixels(Path(str(prefix) + ".pgm")) == result.raster_occupied_cells
        return self.message_dict(result)

    def close(self):
        if self.column_input_recorder is not None:
            self.column_input_recorder.close()
        self.save_grid("final", ('/rog_map_adapter/planning_snapshot', '/rog_map/odom_layer',
                                 '/traversability_grid', '/traversability_slope_grid'))
        self.events.close()
        self.truth_file.close()
        self.node.destroy_node()


def stop_owned_launch(process):
    """Stop only the process group created by this runner's Popen call."""
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        process.wait(timeout=12.0)
        return
    try:
        process.wait(timeout=12.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10.0)


def run(args):
    import rclpy
    profile = load_profile(SIM / "config/s3_mapping_routes.yaml", args.profile,
                           getattr(args, "route", None))
    prior = getattr(args, "prior", None)
    map_prefix = prior or args.reload
    map_inputs = None
    if map_prefix:
        prefix = Path(map_prefix).resolve()
        yaml_path, pcd_path = Path(str(prefix) + ".yaml"), Path(str(prefix) + ".pcd")
        if not pcd_path.exists():
            alt_pcd = yaml_path.parent.parent / "pcd" / f"{prefix.name}.pcd"
            if alt_pcd.exists():
                pcd_path = alt_pcd
        metadata = yaml.safe_load(yaml_path.read_text())
        image_path = yaml_path.parent / metadata["image"]
        map_inputs = {str(path.resolve()): {"bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
            for path in (yaml_path, pcd_path, image_path)}
    directory = Path(args.output).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    parameters = yaml.safe_load((ROOT / "src/ats_sentry_bringup/params/node_params.yaml").read_text())
    configure_mapping_bounds(parameters, profile)
    if getattr(args, "registration_details", False):
        registration = parameters["small_gicp_relocalization"]["ros__parameters"]
        registration["log_registration_details"] = True
        registration["log_throttle_ms"] = 250
    fixture_case = args.case in ("obstacle_latency", "dynamic_save", "unsafe", "b2_detour") or bool(args.post_route_case)
    if fixture_case:
        parameters["minco_planner"]["ros__parameters"]["map_commit_trace_enabled"] = True
        parameters["ats_rog_map"]["ros__parameters"]["map_update_trace_enabled"] = True
    if getattr(args, "latency_static_baseline", False):
        parameters.setdefault("ats_goal_manager", {}).setdefault("ros__parameters", {})["idle_spin_enabled"] = False
    chassis_type = (getattr(args, "chassis_type", "") or "").strip().lower()
    for item in args.launch_arg:
        if item.startswith("chassis_type:="):
            chassis_type = item.split(":=", 1)[1].strip().lower()
    cfg_chassis = ((parameters.get("chassis_profile") or {}).get("ros__parameters") or {}).get("chassis_type", "")
    chassis_type = chassis_type or str(cfg_chassis).strip().lower()
    if chassis_type not in ("swerve", "omni_x"):
        raise RuntimeError(f"Unsupported chassis_type: {chassis_type!r}")
    parameters.setdefault("chassis_profile", {}).setdefault("ros__parameters", {})["chassis_type"] = chassis_type
    extra, scene = prepare_scene(profile, directory, fixture=fixture_case,
                                 barrier=args.case == "no_path", chassis_type=chassis_type)
    parameter_path = directory / "params.yaml"
    parameter_path.write_text(yaml.safe_dump(parameters, sort_keys=False))
    start = profile["start"]
    command = ["ros2", "launch", "ats_mujoco_sim", profile["launch"],
               f"chassis_type:={chassis_type}",
               "localization_source:=lio", f"slam:={'false' if map_prefix else 'true'}",
               "use_identified_odometry:=true", "planning_grid_owner:=rog_map",
               "use_viewer:=false", "show_viewer:=false", "use_rviz:=false",
               "launch_mujoco_rviz:=false", "lidar_threads:=8", "lidar_downsample:=1",
               "nav_start_delay_sec:=4.0", "rog_map_start_delay_sec:=8.0",
               f"params_file:={parameter_path}",
               *[f"{key}:={val}" for key, val in zip(("start_x", "start_y", "start_z", "start_yaw"), start)],
               *extra]
    if map_prefix:
        command += [f"map_yaml_file:={yaml_path}", f"prior_pcd_file:={pcd_path}"]
    else:
        command += [f"map_yaml_file:={directory}/absent.yaml", f"prior_pcd_file:={directory}/absent.pcd"]
    command += args.launch_arg
    (directory / "command.json").write_text(json.dumps({"command": command,
        "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID"), "profile": profile, "map_inputs": map_inputs}, indent=2) + "\n")
    print("COMMAND", " ".join(command), flush=True)
    cleanup = ExitStack()
    probe = None
    summary = {"profile": args.profile, "reload": args.reload, "prior": prior, "passed": False}
    try:
        log = cleanup.enter_context((directory / "launch.log").open("w"))
        process = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
        cleanup.callback(stop_owned_launch, process)
        rclpy.init()
        cleanup.callback(rclpy.try_shutdown)
        probe = Probe(directory, observe_obstacle_clouds=fixture_case,
                      record_column_inputs=getattr(args, 'record_column_inputs', False))
        cleanup.callback(probe.close)
        probe.scene_model = scene
        probe.latency_p95_limit_ms = getattr(args, "latency_p95_limit_ms", 250.0)
        probe.latency_static_baseline = bool(getattr(args, "latency_static_baseline", False))
        probe.latency_gate_mode = str(getattr(args, "latency_gate_mode", "raw"))
        probe.expected_grid_frame = "map" if map_prefix else "odom"
        if args.case.startswith("correction_"):
            from s3_fault_scenarios import run_case
            summary.update(run_case(args.case, probe, process))
            summary["scope"] = args.case
            return
        if not probe.spin_until(probe.ready, args.startup_timeout, "accepted localization and odom planning map"):
            raise RuntimeError("startup failed: " + json.dumps(probe.health_summary()))
        graph = probe.graph()
        summary["graph"] = graph
        summary["A"] = graph["/rog_map_adapter/planning_snapshot"]["publishers"] == ["ats_rog_map_adapter"]
        print("Graph", json.dumps(graph), flush=True)
        if args.case != "route":
            from s3_fault_scenarios import run_case
            summary.update(run_case(args.case, probe, process))
            summary["passed"] = summary["passed"] and summary["A"]
            summary["scope"] = args.case
            summary["topic_counts"] = probe.counts
            print(json.dumps(summary, indent=2), flush=True)
            return
        waypoints = profile["waypoints"][:args.max_goals or None]
        if args.reload:
            waypoints = waypoints[:1]
        summary["waypoints_planned"] = len(waypoints)
        summary["waypoints_reached"] = 0
        probe.waypoint_tolerance_m = getattr(args, "waypoint_tolerance_m", WAYPOINT_TOLERANCE_M)
        probe.final_tolerance_m = getattr(args, "final_tolerance_m", FINAL_TOLERANCE_M)
        probe.waypoint_control_tolerance_m = getattr(args, "waypoint_control_tolerance_m", 0.0)
        from s3_tracking_evidence import TrackingLeg
        route_path_end = 0
        for index, point in enumerate(waypoints):
            with TrackingLeg(probe, index):
                probe.navigate(point, profile["goal_timeout_sim_s"], final=index == len(waypoints) - 1)
                summary["waypoints_reached"] += 1
                route_path_end = len(probe.path)
        if not map_prefix:
            summary["save"] = probe.save_map()
        minimum = 0.2 if args.reload or args.max_goals else profile["minimum_displacement_m"]
        route_path = probe.path[:route_path_end] if route_path_end > 0 else probe.path
        summary.update(route_metrics(route_path, [waypoints[-1][:2]], minimum,
                                     probe.final_tolerance_m))
        if probe.path:
            summary["post_stop_final_error_m"] = math.dist(probe.path[-1], waypoints[-1][:2])
        summary["J"] = bool(probe.goals) and all(accepted for _, accepted in probe.goals)
        summary["endpoints"] = probe.endpoint_results
        summary["route_deviation"] = route_deviation(probe.path, [profile["start"][:2]] +
                                                     [p[:2] for p in waypoints])
        summary["topic_counts"] = probe.counts
        executed, transient = split_gate_collisions(probe.planner_statuses,
                                                    probe.executed_references)
        summary["footprint_gate_collisions"] = sum(e["gate_collision_count"] for e in executed)
        summary["footprint_gate_collisions_executed"] = executed
        summary["footprint_gate_collisions_transient_ready"] = transient
        summary["tolerances_m"] = {"waypoint": probe.waypoint_tolerance_m,
                                   "final": probe.final_tolerance_m}
        contact_eval = probe.contact_evaluation
        evaluator_active = isinstance(contact_eval, dict) and "illegal_contact_count" in contact_eval
        contact_acceptance = (
            ("passed" if int(contact_eval["illegal_contact_count"]) == 0 else "failed")
            if evaluator_active
            else "unverified"
        )
        if profile.get("tunnels") and not args.max_goals and not args.reload:
            summary["route"] = profile.get("route")
            summary["tunnels"] = required_tunnel_report(
                profile, probe.truth_samples, SIM / "config", probe.truth_contact_counts,
                evaluator_active=evaluator_active)
            summary["contact_diagnostic"] = dict(probe.contact_seen,
                                                 physical_contact_acceptance=contact_acceptance)
        if evaluator_active:
            summary["physical_contact_evaluation"] = contact_eval
        summary["physical_contact_acceptance"] = contact_acceptance
        tunnels_ok = all(t["passed"] for t in summary.get("tunnels", {}).values())
        tracking_ok = all(leg["passed"] for leg in probe.__dict__.get("tracking_results", []))
        contact_ok = (contact_acceptance != "failed")
        summary["passed"] = bool(summary["passed"] and summary["A"] and summary["J"] and
                                  tunnels_ok and tracking_ok and contact_ok and
                                  summary["footprint_gate_collisions"] == 0)
        if not summary["passed"]:
            raise RuntimeError("route evidence gates failed")
        if args.post_route_case:
            from s3_fault_scenarios import run_case
            cases = (("obstacle_latency", "dynamic_save") if args.post_route_case == "obstacle_and_dynamic"
                     else (args.post_route_case,))
            for case in cases:
                evidence = run_case(case, probe, process)
                summary[case] = evidence
                if not evidence["passed"]:
                    raise RuntimeError(f"post-route experiment failed: {case}")
    except BaseException as error:
        summary["passed"] = False
        summary["error"] = type(error).__name__ + ": " + str(error)
        if probe is None:
            summary["scope"] = "startup"
        else:
            summary["health"] = probe.health_summary()
            summary["endpoints"] = probe.endpoint_results
        raise
    finally:
        with cleanup:
            if probe is not None:
                if summary.get("waypoints_planned"):
                    summary["route_completed_ratio"] = summary["waypoints_reached"] / summary["waypoints_planned"]
                    if "path_length_m" not in summary and probe.path:
                        summary["path_length_m"] = truth_path_length(probe.path)
                contact_eval = probe.__dict__.get("contact_evaluation")
                evaluator_active = isinstance(contact_eval, dict) and "illegal_contact_count" in contact_eval
                contact_acceptance = (
                    ("passed" if int(contact_eval["illegal_contact_count"]) == 0 else "failed")
                    if evaluator_active
                    else "unverified"
                )
                if profile.get("tunnels"):
                    summary["route"] = profile.get("route")
                    if "tunnels" not in summary:
                        summary["tunnels"] = required_tunnel_report(
                            profile, probe.truth_samples, SIM / "config", probe.truth_contact_counts,
                            evaluator_active=evaluator_active)
                    summary["tunnel_evidence_scope"] = "all received truth, including an incomplete failed route"
                summary["nav_tracking"] = probe.__dict__.get("tracking_results", [])
                summary["contact_diagnostic"] = dict(probe.__dict__.get("contact_seen", {}),
                                                     physical_contact_acceptance=contact_acceptance)
                if evaluator_active:
                    summary["physical_contact_evaluation"] = contact_eval
                summary["physical_contact_acceptance"] = contact_acceptance
            (directory / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, choices=("small_10x10", "rmuc_2025", "rmuc_2027", "rmuc_2027_tunnels"))
    parser.add_argument("--output", required=True)
    parser.add_argument("--route", help="named route of a profile with a routes table")
    parser.add_argument("--record-column-inputs", action="store_true",
                        help="save delivered registered scans, localization/identity and runtime TF for replay")
    parser.add_argument("--registration-details", action="store_true",
                        help="enable existing GICP iteration/quality logs; no acceptance gate changes")
    maps = parser.add_mutually_exclusive_group()
    maps.add_argument("--reload", help="saved map prefix; verify TRACKING and the first goal only")
    maps.add_argument("--prior", help="map YAML/PCD prefix; run the complete selected route in localization mode")
    maps.add_argument("--mapless", action="store_true",
                      help="start from an empty map (slam:=true); 2027 routes otherwise load the rmuc_2027 prior")
    parser.add_argument("--max-goals", type=int, default=0)
    parser.add_argument("--post-route-case", choices=("obstacle_latency", "dynamic_save", "obstacle_and_dynamic"),
                        help="run physical fixture evidence after completing the selected route")
    parser.add_argument("--case", choices=("route", "point_lio_restart", "adapter_lease", "b2_detour",
                                          "obstacle_latency", "dynamic_save", "unsafe", "service_timeout", "unknown",
                                          "no_path", "correction_0.05", "correction_0.15", "correction_0.30"), default="route")
    parser.add_argument("--waypoint-tolerance-m", type=float, default=WAYPOINT_TOLERANCE_M, help="intermediate truth error limit")
    parser.add_argument("--final-tolerance-m", type=float, default=FINAL_TOLERANCE_M, help="final/reload truth error limit")
    parser.add_argument("--waypoint-control-tolerance-m", type=float, default=0.0,
                        help="intermediate control/admission radius (0 uses defaults); truth gates unchanged")
    parser.add_argument("--latency-p95-limit-ms", type=float, default=250.0, help="obstacle visibility p95 limit")
    parser.add_argument("--latency-static-baseline", action="store_true",
                        help="disable MODE_IDLE_SPIN in temp run params and place fixture inside static Mid360 FOV")
    parser.add_argument("--latency-gate-mode", choices=("raw", "visible_window"), default="raw",
                        help="gate obstacle_latency on raw all-sample p95 or TF-verified visible_window + pipeline p95")
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    parser.add_argument("--chassis-type", choices=("", "swerve", "omni_x"), default="", help="empty reads node_params.yaml")
    parser.add_argument("--launch-arg", action="append", default=[])
    args = parser.parse_args()
    if args.post_route_case and (args.case != "route" or args.reload or args.prior):
        parser.error("post-route fixtures require a mapping route")
    # Simulation defaults to prior-map mode on the 2027 map; mapping-only cases stay mapless.
    if (args.case == "route" and not args.post_route_case and not args.mapless and not args.reload and not args.prior
            and load_profile(SIM / "config/s3_mapping_routes.yaml", args.profile, args.route)["launch"] == "rmuc_2027_mujoco.launch.py"):
        args.prior = str(ROOT / "src/ats_sentry_bringup/map/rmuc_2027")
    domain = int(os.environ.get("ROS_DOMAIN_ID", "-1"))
    if domain < 0 or domain > 232 or domain == 77:
        parser.error("choose an isolated ROS_DOMAIN_ID in 0..232, excluding 77")
    run(args)


if __name__ == "__main__":
    main()
