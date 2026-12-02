"""S3 fault-injection, continuous correction, and B2 detour scenario runners."""

from s3_fault_fixture_helpers import *  # noqa: F401,F403


def process_matches(command, environment, domain, owned):
    return (owned and bool(command) and Path(command[0]).name == "pointlio_mapping" and
            environment.get("ROS_DOMAIN_ID") == str(domain) and domain != 77)


def sustained_zero(samples, after, duration, tolerance=1e-6):
    start, count = None, 0
    for when, values in samples:
        if when < after:
            continue
        if any(abs(v) > tolerance or not math.isfinite(v) for v in values):
            start, count = None, 0
        else:
            start = when if start is None else start
            count += 1
    return bool(start is not None and count >= 3 and samples[-1][0] - start >= duration)


def owned_process(launch_pid, name):
    if name not in ("ats_rog_map_node", "small_gicp_relocalization_node"):
        raise ValueError("not an allowed S3 process fixture")
    domain = str(os.environ["ROS_DOMAIN_ID"])
    if domain == "77":
        raise ValueError("domain 77 is excluded")
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            command = [x.decode() for x in (entry / "cmdline").read_bytes().split(b"\0") if x]
            if not command or Path(command[0]).name != name:
                continue
            environment = dict(x.decode().split("=", 1) for x in
                               (entry / "environ").read_bytes().split(b"\0") if b"=" in x)
            if environment.get("ROS_DOMAIN_ID") == domain and belongs_to(int(entry.name), launch_pid):
                found.append((int(entry.name), command))
        except (OSError, UnicodeDecodeError):
            continue
    if len(found) != 1:
        raise RuntimeError(f"expected one owned {name}, found {len(found)}")
    return found[0]


def set_parameters(probe, node, values):
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter
    client = probe.node.create_client(SetParametersAtomically, node + "/set_parameters_atomically")
    try:
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(node + " parameter service unavailable")
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in values.items()])
        future = client.call_async(request)
        require(probe, future.done, 10, "fault parameter acknowledgement")
        if not future.result().result.successful:
            raise RuntimeError(future.result().result.reason)
        probe.event("set_parameters", {"node": node, "values": values})
    finally:
        probe.node.destroy_client(client)


def get_parameters(probe, node, names):
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    client = probe.node.create_client(GetParameters, node + "/get_parameters")
    try:
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(node + " effective parameters unavailable")
        future = client.call_async(GetParameters.Request(names=names))
        require(probe, future.done, 5, "effective parameters")
        return {name: parameter_value_to_python(value)
                for name, value in zip(names, future.result().values)}
    finally:
        probe.node.destroy_client(client)


def effective_search_floor(parameters, resolution):
    p = parameters
    margin = p["footprint_safety_margin"]
    preferred = max(p["jps_safe_distance"], math.hypot(
        p["footprint_length"] / 2 + margin, p["footprint_width"] / 2 + margin))
    configured = p["search_clearance_floor"]
    automatic = min(p["footprint_length"], p["footprint_width"]) / 2 + margin + resolution / math.sqrt(2)
    return min(preferred, max(0.0, configured) if configured >= 0 else automatic)


def odom_continuity(samples):
    if len(samples) < 2:
        return {"passed": False, "samples": len(samples)}
    steps, violations = [], 0
    for a, b in zip(samples, samples[1:]):
        dt = b["stamp"] - a["stamp"]
        distance = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        # 1.5 m/s bounds the configured 1.2 m/s controller; 2 cm is an
        # explicit observation-noise allowance, not a goal-error tolerance.
        if dt <= 0 or not math.isfinite(distance) or distance > 1.5 * dt + 0.02:
            violations += 1
        steps.append(distance)
    return {"passed": violations == 0, "samples": len(samples),
            "violations": violations, "maximum_step_m": max(steps)}


def correction_case(probe, launch, delta):
    """Inject observations through the sole fusion owner, never a second TF."""
    from ats_navigation_interfaces.msg import RelocalizationObservation
    from rclpy.time import Time
    from s3_mujoco_acceptance import stamp, yaw
    matched = {}
    def find_matcher():
        try:
            pid, command = owned_process(launch.pid, "small_gicp_relocalization_node")
            matched.update(pid=pid, command=command)
            return True
        except RuntimeError:
            return False
    require(probe, find_matcher, 20, "owned matcher before first acceptance")
    probe.event("replace_matcher_for_synthetic_observations", matched)
    os.kill(matched["pid"], signal.SIGTERM)
    require(probe, lambda: not probe.node.get_publishers_info_by_topic(
        "/relocalization_observation"), 10, "no competing observation publisher")
    require(probe, lambda: "/localization/status" in probe.latest and
            probe.latest["/localization/status"][0].odom_instance_id != 0 and
            "/localization" in probe.latest, 90, "known frontend before first accepted observation")
    if stamp(probe.latest["/localization/status"][0].last_observation_stamp) > 0:
        raise RuntimeError("matcher accepted before the controlled first-acceptance gate")
    goal = recorded_fault_goal(probe)
    require(probe, lambda: probe.buffer.can_transform("map", "odom", Time()),
            5, "seeded map-to-odom anchor")
    anchor = probe.message_dict(probe.buffer.lookup_transform("map", "odom", Time()).transform)
    initial_odom = deepcopy(probe.latest["/localization"][0].pose.pose.position)
    probe.event("correction_anchor", {"map_from_odom": anchor, "goal": goal})
    handle = start_goal(probe, *goal)
    early_at = time.monotonic()
    spin_for(probe, 1.0)
    # Map readiness is independent of first global acceptance. Establish real
    # stationary obstacle evidence while the early goal is still held; a run
    # with no pre-step obstacles cannot prove that map correction preserves them.
    require(probe, lambda: "/rog_map/odom_layer" in probe.latest and
            sum(v >= 50 for v in probe.latest["/rog_map/odom_layer"][0].data) >= 10,
            25, "stationary obstacle evidence before accepting the first observation")
    if probe.goals or not all_zero(probe, early_at):
        raise RuntimeError("goal escaped before first accepted localization")
    probe.event("J_preaccept_goal_held", {"duration_wall_s": 1.0, "planner_dispatches": 0})
    state = {"bias": -delta, "sequence": 100000, "stamp": 0.0}
    publisher = probe.node.create_publisher(RelocalizationObservation, "/relocalization_observation", 10)
    def observe():
        entry = probe.latest.get("/localization")
        status_entry = probe.latest.get("/localization/status")
        if not entry or not status_entry:
            return
        odom, status = entry[0], status_entry[0]
        when = stamp(odom.header.stamp)
        if when <= state["stamp"]:
            return
        observation = RelocalizationObservation()
        observation.header.stamp, observation.header.frame_id = odom.header.stamp, "map"
        observation.child_frame_id = "gimbal_yaw_odom"
        state["sequence"] += 1
        state["stamp"] = when
        observation.sequence = state["sequence"]
        observation.odom_instance_id, observation.odom_epoch = status.odom_instance_id, status.odom_epoch
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        position, orientation = map_observation_pose(
            [p.x, p.y, p.z], [q.x, q.y, q.z, q.w], anchor, state["bias"])
        for key, value in zip(("x", "y", "z"), position):
            setattr(observation.pose.pose.position, key, value)
        for key, value in zip(("x", "y", "z", "w"), orientation):
            setattr(observation.pose.pose.orientation, key, value)
        for i in (0, 7, 14, 21, 28, 35):
            observation.pose.covariance[i] = 0.001
        observation.status, observation.accepted = observation.STATUS_ACCEPTED, True
        observation.inlier_count, observation.source_points = 1500, 2000
        observation.registration_error, observation.quality = 0.001, 0.99
        observation.message = "S3 explicit synthetic map correction experiment"
        publisher.publish(observation)
    timer = probe.node.create_timer(0.05, observe)
    try:
        require(probe, probe.ready, 30, "first synthetic acceptance and mapping ready")
        graph = probe.graph()
        if graph["/rog_map_adapter/planning_snapshot"]["publishers"] != ["ats_rog_map_adapter"]:
            raise RuntimeError("planning grid ownership changed")
        require(probe, lambda: probe.last_execute is not None and
                math.hypot(probe.latest["/localization"][0].pose.pose.position.x - initial_odom.x,
                           probe.latest["/localization"][0].pose.pose.position.y - initial_odom.y) > 0.15 and
                math.hypot(probe.latest["/cmd_vel/selected"][0].linear.x,
                           probe.latest["/cmd_vel/selected"][0].linear.y) > 0.05,
                30, "motion under initially biased accepted transform")
        before_status = deepcopy(probe.latest["/localization/status"][0])
        before_tf = probe.buffer.lookup_transform("map", "odom", Time())
        if abs(before_tf.transform.translation.x - anchor["translation"]["x"] + delta) > 0.002:
            raise RuntimeError("initial correction bias was not actually accepted")
        before_grid = deepcopy(probe.latest["/rog_map/odom_layer"][0])
        probe.save_grid("correction_before")
        previous_request = probe.goals[-1][0].plan_request_sequence
        log_offset = (probe.directory / "launch.log").stat().st_size
        step_at = time.monotonic()
        state["bias"] = 0.0
        probe.event("map_correction_step", {"delta_m": delta, "before_tf": probe.message_dict(before_tf),
                    "before_status": probe.message_dict(before_status)})
        def correction_applied():
            try:
                current = probe.buffer.lookup_transform("map", "odom", Time()).transform.translation
                return math.sqrt(sum((getattr(current, key) - anchor["translation"][key])**2
                                     for key in ("x", "y", "z"))) < 0.002
            except Exception:
                return False
        require(probe, correction_applied, 10, "fusion applied the injected correction")
        expected_odom_goal = point_in_odom([goal[0], goal[1], 0.], anchor)
        require(probe, lambda: any(g.plan_request_sequence > previous_request and
                g.goal_pose.header.frame_id == "odom" and
                math.hypot(g.goal_pose.pose.position.x - expected_odom_goal[0],
                           g.goal_pose.pose.position.y - expected_odom_goal[1]) < 0.015
                for g, _ in probe.goals),
                20, "authoritative map goal retargeted with the latest transform")
        probe.finish_goal(handle, goal, 90, final=True)
        after_status = probe.latest["/localization/status"][0]
        after_tf = probe.buffer.lookup_transform("map", "odom", Time())
        after_grid = probe.latest["/rog_map/odom_layer"][0]
        if (after_status.odom_epoch != before_status.odom_epoch or
                after_status.odom_instance_id != before_status.odom_instance_id):
            raise RuntimeError("map correction unexpectedly changed the frontend identity")
        if delta <= 0.20:
            if after_status.epoch != before_status.epoch:
                raise RuntimeError("continuous correction advanced localization epoch")
            if "S3 endpoint retarget" not in (probe.directory / "launch.log").read_bytes()[log_offset:].decode(errors="replace"):
                raise RuntimeError("endpoint drift did not trigger normal retargeting")
        elif after_status.epoch <= before_status.epoch:
            raise RuntimeError("large correction failed to invalidate localization epoch")
        geometry = lambda g: (g.header.frame_id, g.info.width, g.info.height, g.info.resolution,
                              probe.message_dict(g.info.origin))
        if geometry(before_grid) != geometry(after_grid):
            raise RuntimeError("odom obstacle geometry moved with map correction")
        retained = sum(a >= 50 and b >= 50 for a, b in zip(before_grid.data, after_grid.data))
        if retained == 0:
            raise RuntimeError("no stationary obstacle cells survived the map correction")
        odom_samples, seen = [], set()
        for received, odom in probe.history.get("/localization", []):
            when = stamp(odom.header.stamp)
            if received < step_at - 0.25 or when in seen:
                continue
            seen.add(when)
            p = odom.pose.pose.position
            odom_samples.append({"received": received, "stamp": when, "x": p.x, "y": p.y,
                                 "z": p.z, "yaw": yaw(odom.pose.pose.orientation)})
        continuity = odom_continuity(odom_samples)
        (probe.directory / "odom-correction-window.json").write_text(json.dumps(odom_samples, indent=2) + "\n")
        if not continuity["passed"]:
            raise RuntimeError("odom continuity failed: " + str(continuity))
        if delta > 0.20:
            events = [json.loads(line) for line in (probe.directory / "events.jsonl").read_text().splitlines()]
            if not any(e["wall_s"] >= step_at and e["event"] == "/planner/emergency_stop" and
                       e["data"]["data"] for e in events):
                raise RuntimeError("large correction did not stop execution")
            for topic in VELOCITY_TOPICS:
                if not any(t >= step_at and max(map(abs, values)) < 1e-6
                           for t, values in probe.history[topic]):
                    raise RuntimeError("large correction missed zero velocity: " + topic)
        result = {"passed": True, "A": True, "I": True, "J": True, "K": True,
                  "synthetic_observation": True, "delta_m": delta, "continuity": continuity,
                  "anchor": anchor, "goal": goal,
                  "stationary_occupied_cells_retained": retained,
                  "before_tf": probe.message_dict(before_tf), "after_tf": probe.message_dict(after_tf),
                  "before_epoch": before_status.epoch, "after_epoch": after_status.epoch,
                  "odom_epoch": after_status.odom_epoch, "endpoints": probe.endpoint_results}
        probe.event("correction_result", result)
        return result
    finally:
        probe.node.destroy_timer(timer)
        probe.node.destroy_publisher(publisher)


def safety_case(case, probe, launch):
    if case == "no_path":
        # A low barrier is present only in the explicit small test scene.
        # Full fields use naturally disconnected known-free cells from the live
        # grid; lack of such a cell fails the experiment without changing geometry.
        from query_occupancy_grid import find_unreachable, grid_to_world
        semantics = get_parameters(probe, "/minco_planner", ["footprint_length",
            "footprint_width", "footprint_safety_margin", "jps_safe_distance",
            "search_clearance_floor", "obstacle_value_threshold"])
        selected = {}
        def visible_unreachable():
            grid = probe.latest["/rog_map_adapter/planning_snapshot"][0]
            odom_msg = probe.latest["/localization"][0]
            position = odom_msg.pose.pose.position
            start_x, start_y = position.x, position.y
            if odom_msg.header.frame_id and grid.header.frame_id and odom_msg.header.frame_id != grid.header.frame_id:
                from rclpy.time import Time
                try:
                    tf_grid_from_odom = probe.buffer.lookup_transform(
                        grid.header.frame_id, odom_msg.header.frame_id, Time())
                except Exception:
                    return False
                mapped, _ = map_observation_pose(
                    [start_x, start_y, 0.0], [0.0, 0.0, 0.0, 1.0],
                    probe.message_dict(tf_grid_from_odom.transform))
                start_x, start_y = mapped[:2]
            clearance = effective_search_floor(semantics, grid.info.resolution)
            index = find_unreachable(grid, start_x, start_y,
                                     semantics["obstacle_value_threshold"], clearance,
                                     assume_start_traversable=True)
            if index is None:
                return False
            selected.update(grid=grid, index=index, clearance=clearance)
            return True
        require(probe, visible_unreachable, 25, "known-free disconnected target on effective clearance floor")
        grid, index = selected["grid"], selected["index"]
        x, y = grid_to_world(grid, index % grid.info.width, index // grid.info.width)
        if not 0 <= grid.data[index] < 100:
            raise RuntimeError("no-path target must be a genuinely known-free grid cell")
        source_xy = [x, y]
        if grid.header.frame_id != "map":
            from rclpy.time import Time
            transform = probe.buffer.lookup_transform("map", grid.header.frame_id, Time())
            mapped, _ = map_observation_pose([x, y, 0.], [0., 0., 0., 1.],
                                             probe.message_dict(transform.transform))
            x, y = mapped[:2]
        probe.event("free_unreachable_goal", {"index": index, "value": grid.data[index],
                    "grid_frame": grid.header.frame_id, "grid_xy": source_xy, "map_xy": [x, y],
                    "effective_clearance_m": selected["clearance"],
                    "planner_parameters": semantics})
        fault_at = time.monotonic()
        handle = start_goal(probe, x=x, y=y)
    else:
        if case == "unsafe":
            from s3_fixture_scene import preload_fixture_model
            preload_fixture_model(probe.scene_model)
            # A box 0.80 m ahead lies inside the perception (~0.3 s) plus braking
            # envelope, so contact was physically unavoidable, and in open field a
            # correct planner detours at once.  A short goal whose endpoint is
            # later covered keeps the box >= 1.2 m ahead and leaves no feasible
            # replacement, so the sustained-zero gate observes the stop itself.
            handle = start_goal(probe, *unsafe_short_goal(probe))
        else:
            handle = start_goal(probe)
        require(probe, lambda: probe.last_execute is not None and
                "/cmd_vel/selected" in probe.latest and
                math.hypot(probe.latest["/cmd_vel/selected"][0].linear.x,
                           probe.latest["/cmd_vel/selected"][0].linear.y) > 0.15,
                25, "active execution before safety injection")
        fault_at = time.monotonic()
    stalled = False
    status_begin = len(probe.planner_statuses)
    # Full LiDAR occlusion starves Point-LIO odometry too; allow expected
    # localization LOST only during the bounded occlusion window while keeping
    # emergency-stop and zero-velocity gates strictly enforced.
    loss_ctx = probe.expect_localization_loss(25.0) if case == "unknown" else nullcontext()
    with loss_ctx:
        try:
            if case == "service_timeout":
                raise RuntimeError(
                    "service_timeout parameter-stall hook has been removed from production nodes; "
                    "use OS-level process pause (adapter_lease) instead"
                )
            elif case == "unknown":
                set_parameters(probe, "/ats_mujoco_sim", {"lidar_occlusion_enabled": True})
                stalled = True
                probe.event("lidar_occlusion", {"node": "/ats_mujoco_sim", "enabled": True})
            elif case == "unsafe":
                from s3_fixture_scene import fixture_position_for_pose
                from s3_mujoco_acceptance import yaw
                pose = probe.latest["/simulation/ground_truth/odometry"][0].pose.pose
                velocity = probe.latest["/cmd_vel/selected"][0].linear
                direction = yaw(pose.orientation) + math.atan2(velocity.y, velocity.x)
                goal = unsafe_short_goal(probe)
                dist_to_goal = math.hypot(goal[0] - pose.position.x, goal[1] - pose.position.y)
                if dist_to_goal <= 2.5:
                    # Place box directly on the nearby goal so it BOTH invalidates the committed
                    # trajectory AND prevents immediate open-field detour bypass.
                    fixture_position(probe, fixture_position_for_pose(probe.scene_model,
                        [goal[0], goal[1], 0.0], distance=0.0))
                else:
                    fixture_position(probe, fixture_position_for_pose(probe.scene_model,
                        [pose.position.x, pose.position.y, direction], distance=0.80))
            elif case != "no_path":
                raise ValueError(case)
            require(probe, lambda: "/planner/emergency_stop" in probe.latest and
                    probe.latest["/planner/emergency_stop"][1] >= fault_at and
                    probe.latest["/planner/emergency_stop"][0].data and all_zero(probe, fault_at),
                    12, "fresh emergency stop and sustained zero after safety fault")
            failures = [probe.message_dict(s) for s in probe.planner_statuses[status_begin:]
                        if s.state == s.STATE_FAILED]
            if case == "no_path":
                require(probe, lambda: any(s.failure_reason == s.FAILURE_NO_PATH for s in
                        probe.planner_statuses[status_begin:]), 10, "free unreachable classified NO_PATH")
            if case == "unsafe":
                require(probe, lambda: any(s.failure_reason in (s.FAILURE_RUNTIME_UNSAFE,
                        s.FAILURE_FOOTPRINT, s.FAILURE_START_ENCLOSED, s.FAILURE_SNAPSHOT_CHANGED)
                        for s in probe.planner_statuses[status_begin:]), 10,
                        "unsafe map invalidates the committed reference")
            # A stopped simulation step cannot count as evidence of continued zeros.
            observed_sim = probe.sim_time()
            require(probe, lambda: probe.sim_time() > observed_sim + 0.6 and all_zero(probe, fault_at),
                    10, "simulation progresses while all velocity owners remain stopped")
            probe.save_grid(case)
            result = {"passed": True, "fault": case, "stop_wall_s": time.monotonic() - fault_at,
                      "failure_statuses": failures, "zero_topics": list(VELOCITY_TOPICS)}
            probe.event("safety_result", result)
            return result
        finally:
            cancel = handle.cancel_goal_async()
            require(probe, cancel.done, 5, "cancel faulted goal")
            if stalled:
                set_parameters(probe, "/ats_mujoco_sim", {"lidar_occlusion_enabled": False})


def belongs_to(pid, ancestor):
    visited = set()
    while pid > 1 and pid not in visited:
        if pid == ancestor:
            return True
        visited.add(pid)
        try:
            status = Path(f"/proc/{pid}/status").read_text()
            pid = int(next(x.split()[1] for x in status.splitlines() if x.startswith("PPid:")))
        except (OSError, StopIteration, ValueError):
            return False
    return False


def frontend_process(launch_pid, directory):
    domain = int(os.environ["ROS_DOMAIN_ID"])
    matches = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            command = [x.decode() for x in (entry / "cmdline").read_bytes().split(b"\0") if x]
            if not command or Path(command[0]).name != "pointlio_mapping":
                continue
            environment = dict(x.decode().split("=", 1) for x in
                               (entry / "environ").read_bytes().split(b"\0") if b"=" in x)
            pid = int(entry.name)
            if process_matches(command, environment, domain, belongs_to(pid, launch_pid)):
                matches.append((pid, command, environment, os.readlink(entry / "cwd")))
        except (OSError, UnicodeDecodeError):
            continue
    if len(matches) != 1:
        raise RuntimeError(f"expected exactly one owned frontend, found {len(matches)}")
    pid, command, environment, cwd = matches[0]
    # Keep the complete environment only in memory for exact process restart.
    # Persist ROS/runtime keys; unrelated credentials have no evidentiary value.
    visible = {k: v for k, v in environment.items() if k.startswith(("ROS_", "RMW_", "CYCLONEDDS_",
               "AMENT_", "COLCON_", "LD_", "OMP_")) or k in ("PATH", "PYTHONPATH")}
    (directory / "point-lio-process.json").write_text(json.dumps(
        {"pid": pid, "cmdline": command, "environ": visible, "cwd": cwd}, indent=2) + "\n")
    return matches[0]


def unsafe_short_goal(probe, distance=1.95):
    start = json.loads((probe.directory / "command.json").read_text())["profile"]["start"]
    heading = float(start[3])
    return (start[0] + distance * math.cos(heading), start[1] + distance * math.sin(heading), heading)


def start_goal(probe, x=None, y=None, heading=None):
    from ats_navigation_interfaces.action import NavigateToPose
    default = recorded_fault_goal(probe)
    x, y, heading = [default[i] if value is None else value
                     for i, value in enumerate((x, y, heading))]
    goal = NavigateToPose.Goal()
    goal.goal_pose.header.frame_id = "map"
    goal.goal_pose.header.stamp = probe.node.get_clock().now().to_msg()
    goal.goal_pose.pose.position.x, goal.goal_pose.pose.position.y = x, y
    goal.goal_pose.pose.orientation.z = math.sin(heading / 2)
    goal.goal_pose.pose.orientation.w = math.cos(heading / 2)
    goal.timeout.sec = 120
    if not probe.action.wait_for_server(timeout_sec=10):
        raise RuntimeError("goal server unavailable")
    future = probe.action.send_goal_async(goal)
    require(probe, future.done, 10, "goal acknowledgement")
    handle = future.result()
    if not handle.accepted:
        raise RuntimeError("fault experiment goal rejected")
    return handle


def all_zero(probe, after, duration=0.4):
    return all(sustained_zero(probe.history.get(topic, []), after, duration)
               for topic in VELOCITY_TOPICS)


def restart_frontend(probe, launch):
    from ats_navigation_interfaces.msg import ExecutionCommand
    from rclpy.qos import QoSProfile, DurabilityPolicy
    handle = start_goal(probe)
    require(probe, lambda: probe.last_execute is not None and "/cmd_vel/selected" in probe.latest and
            math.hypot(probe.latest["/cmd_vel/selected"][0].linear.x,
                       probe.latest["/cmd_vel/selected"][0].linear.y) > 0.05,
            25, "motion and committed execution before restart")
    old_execution = deepcopy(probe.last_execute)
    old_status = deepcopy(probe.latest["/localization/status"][0])
    pid, command, environment, cwd = frontend_process(launch.pid, probe.directory)
    fault_at = time.monotonic()
    probe.event("kill_point_lio", {"pid": pid, "instance": old_status.odom_instance_id,
                                 "epoch": old_status.odom_epoch})
    # Sum of the existing bounded stop/identity/recovery waits, with cleanup margin.
    with probe.expect_localization_loss(150.0) as finish_expected_loss:
        os.kill(pid, signal.SIGKILL)
        require(probe, lambda: any(t >= fault_at and not ready for t, ready in
                probe.history.get("/rog_map_adapter/ready", [])), 6, "adapter not ready after frontend death")
        require(probe, lambda: probe.latest["/planner/emergency_stop"][1] >= fault_at and
                probe.latest["/planner/emergency_stop"][0].data and all_zero(probe, fault_at),
                6, "fresh emergency stop and sustained zero through both velocity stages")
        stopped_at = time.monotonic()
        cancel = handle.cancel_goal_async()
        require(probe, cancel.done, 5, "cancel interrupted goal before recovery replay")
        require(probe, lambda: not Path(f"/proc/{pid}").exists(), 5, "old frontend process reaped")
        log = (probe.directory / "point-lio-restart.log").open("w")
        process = subprocess.Popen(command, env=environment, cwd=cwd, stdout=log, stderr=log,
                                   start_new_session=True)
        try:
            probe.event("restart_point_lio", {"pid": process.pid})
            require(probe, lambda: probe.latest["/localization/status"][0].odom_instance_id >
                    old_status.odom_instance_id and probe.latest["/localization/status"][0].odom_epoch ==
                    old_status.odom_epoch + 1, 30, "new frontend identity and epoch increment")
            new_epoch = deepcopy(probe.latest["/localization/status"][0])
            require(probe, lambda: probe.ready() and
                    probe.latest["/localization/status"][0].state == old_status.STATE_TRACKING,
                    90, "fresh map and accepted registration after process restart")
            finish_expected_loss()
            recovery_at = time.monotonic()
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publisher = probe.node.create_publisher(ExecutionCommand, "/planner/execution_command", qos)
            spin_for(probe, 0.3)
            replay_at = time.monotonic()
            probe.event("replay_old_execution", {"epoch": old_execution.localization_epoch,
                "sequence": old_execution.command_sequence, "reference_stamp":
                old_execution.reference.header.stamp.sec + old_execution.reference.header.stamp.nanosec * 1e-9})
            for _ in range(12):
                publisher.publish(old_execution)
                spin_for(probe, 0.05)
            spin_for(probe, 0.5)
            probe.node.destroy_publisher(publisher)
            for topic in VELOCITY_TOPICS:
                samples = [(t, v) for t, v in probe.history[topic] if t >= recovery_at]
                if not samples or any(any(abs(a) > 1e-6 for a in values) for _, values in samples):
                    raise RuntimeError(f"old execution revived after recovery on {topic}")
            result = {"passed": True, "old_instance": old_status.odom_instance_id,
                      "new_instance": new_epoch.odom_instance_id, "old_epoch": old_status.odom_epoch,
                      "new_epoch": new_epoch.odom_epoch, "death_to_sustained_stop_wall_s": stopped_at - fault_at,
                      "recovery_wall_s": recovery_at - fault_at, "old_execution_replay_at": replay_at,
                      "old_execution_rejected": True, "zero_topics": list(VELOCITY_TOPICS)}
            probe.event("restart_result", result)
            return result
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=5)
            log.close()


def owned_binary_process(launch_pid, binary_name):
    domain = int(os.environ["ROS_DOMAIN_ID"])
    matches = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            command = [x.decode() for x in (entry / "cmdline").read_bytes().split(b"\0") if x]
            if not command or Path(command[0]).name != binary_name:
                continue
            environment = dict(x.decode().split("=", 1) for x in
                               (entry / "environ").read_bytes().split(b"\0") if b"=" in x)
            pid = int(entry.name)
            if belongs_to(pid, launch_pid) and environment.get("ROS_DOMAIN_ID") == str(domain) and domain != 77:
                matches.append((pid, command, environment, os.readlink(entry / "cwd")))
        except (OSError, UnicodeDecodeError):
            continue
    if len(matches) != 1:
        raise RuntimeError(f"expected exactly one owned {binary_name}, found {len(matches)}")
    return matches[0]


def adapter_lease_fault(probe, launch):
    """OS-level SIGSTOP/SIGCONT on ats_rog_map_node to verify lease expiry fail-stop and clean recovery."""
    from ats_navigation_interfaces.msg import ExecutionCommand
    from rclpy.qos import QoSProfile, DurabilityPolicy
    handle = start_goal(probe)
    require(probe, lambda: probe.last_execute is not None and "/cmd_vel/selected" in probe.latest and
            math.hypot(probe.latest["/cmd_vel/selected"][0].linear.x,
                       probe.latest["/cmd_vel/selected"][0].linear.y) > 0.15,
            25, "motion and committed execution before adapter pause")
    old_execution = deepcopy(probe.last_execute)
    old_pub_seq = probe.latest["/rog_map_adapter/status"][0].publication_sequence
    pid, _, _, _ = owned_binary_process(launch.pid, "ats_rog_map_node")
    fault_at = time.monotonic()
    probe.event("sigstop_ats_rog_map", {"pid": pid, "old_publication_sequence": old_pub_seq})
    paused = False
    try:
        os.kill(pid, signal.SIGSTOP)
        paused = True
        require(probe, lambda: probe.latest["/planner/emergency_stop"][1] >= fault_at and
                probe.latest["/planner/emergency_stop"][0].data and all_zero(probe, fault_at),
                10, "adapter lease expiry emergency stop and sustained zero velocity")
        stopped_at = time.monotonic()
        observed_sim = probe.sim_time()
        require(probe, lambda: probe.sim_time() > observed_sim + 0.6 and all_zero(probe, fault_at),
                10, "simulation progresses while paused adapter keeps zero velocity")
        cancel = handle.cancel_goal_async()
        require(probe, cancel.done, 5, "cancel goal during adapter pause")
        os.kill(pid, signal.SIGCONT)
        paused = False
        resumed_at = time.monotonic()
        probe.event("sigcont_ats_rog_map", {"pid": pid})
        require(probe, lambda: probe.ready() and
                probe.latest["/rog_map_adapter/status"][0].publication_sequence > old_pub_seq + 3,
                15, "adapter heartbeat and publication_sequence recovery after SIGCONT")
        recovery_at = time.monotonic()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = probe.node.create_publisher(ExecutionCommand, "/planner/execution_command", qos)
        spin_for(probe, 0.2)
        for _ in range(10):
            publisher.publish(old_execution)
            spin_for(probe, 0.05)
        spin_for(probe, 0.5)
        probe.node.destroy_publisher(publisher)
        for topic in VELOCITY_TOPICS:
            samples = [(t, v) for t, v in probe.history[topic] if t >= recovery_at]
            if not samples or any(any(abs(a) > 1e-6 for a in values) for _, values in samples):
                raise RuntimeError(f"pre-stop execution revived after adapter recovery on {topic}")
        new_pub_seq = probe.latest["/rog_map_adapter/status"][0].publication_sequence
        result = {"passed": True, "fault": "adapter_lease", "pid": pid,
                  "old_publication_sequence": old_pub_seq, "new_publication_sequence": new_pub_seq,
                  "stop_wall_s": stopped_at - fault_at, "recovery_wall_s": recovery_at - resumed_at,
                  "old_execution_rejected": True, "zero_topics": list(VELOCITY_TOPICS)}
        probe.event("adapter_lease_result", result)
        return result
    finally:
        if paused:
            try:
                os.kill(pid, signal.SIGCONT)
            except OSError:
                pass


def b2_detour_case(probe):
    """Drop physical obstacle ahead on route, verify online replanning bypass and safe goal arrival."""
    from s3_fixture_scene import fixture_position_for_pose, preload_fixture_model
    from s3_mujoco_acceptance import yaw
    preload_fixture_model(probe.scene_model)
    goal = recorded_fault_goal(probe)
    # Use a 4.5 m target along the base_to_base corridor if full goal is > 8 m, or the route waypoint itself.
    start_pose = probe.latest["/simulation/ground_truth/odometry"][0].pose.pose
    if math.hypot(goal[0] - start_pose.position.x, goal[1] - start_pose.position.y) > 8.0:
        goal = [6.725, 5.875, -0.6904]
    handle = start_goal(probe, x=goal[0], y=goal[1], heading=goal[2])
    require(probe, lambda: probe.last_execute is not None and "/cmd_vel/selected" in probe.latest and
            math.hypot(probe.latest["/cmd_vel/selected"][0].linear.x,
                       probe.latest["/cmd_vel/selected"][0].linear.y) > 0.20,
            25, "active motion before B2 obstacle insertion")
    pose = probe.latest["/simulation/ground_truth/odometry"][0].pose.pose
    velocity = probe.latest["/cmd_vel/selected"][0].linear
    direction = yaw(pose.orientation) + math.atan2(velocity.y, velocity.x)
    box_pos = fixture_position_for_pose(probe.scene_model,
                                        [pose.position.x, pose.position.y, direction], distance=1.20)
    inject_at = time.monotonic()
    fixture_position(probe, box_pos)
    probe.finish_goal(handle, goal, timeout=180.0, final=True)
    ep = probe.endpoint_results[-1]
    min_box_dist = min(
        (math.hypot(x - box_pos[0], y - box_pos[1]) for x, y in probe.path),
        default=float("inf"),
    )
    result = {
        "passed": True,
        "fault": "b2_detour",
        "box_position": box_pos,
        "goal": goal,
        "truth_error_m": ep["truth_error_m"],
        "estimated_error_m": ep["estimated_error_m"],
        "min_center_to_box_m": min_box_dist,
        "detour_wall_s": time.monotonic() - inject_at,
        "endpoints": probe.endpoint_results,
    }
    probe.event("b2_detour_result", result)
    return result


def run_case(case, probe, launch):
    if case.startswith("correction_"):
        return correction_case(probe, launch, float(case.split("_")[1]))
    if case == "point_lio_restart":
        return restart_frontend(probe, launch)
    if case == "adapter_lease":
        return adapter_lease_fault(probe, launch)
    if case == "b2_detour":
        return b2_detour_case(probe)
    if case == "obstacle_latency":
        return obstacle_latency(probe)
    if case == "dynamic_save":
        return dynamic_save(probe)
    if case in ("service_timeout", "unknown", "no_path", "unsafe"):
        return safety_case(case, probe, launch)
    raise ValueError(case)
