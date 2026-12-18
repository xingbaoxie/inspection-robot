"""Read-only ROSOrin telemetry for the platform bridge, with loopback RGB snapshots."""
from collections import deque
from typing import NamedTuple
import base64
import hashlib
import ipaddress
import json
import math
import os
import ssl
import struct
import threading
import time
import urllib.request
from urllib.parse import urlsplit
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from action_msgs.msg import GoalStatusArray
from nav2_msgs.srv import ClearCostmapAroundRobot, GetCostmap, SetInitialPose
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import UInt16
from std_srvs.srv import Empty


# Initial limits for the kaifashi field check. Covariance is uncertainty, not a ground-truth error.
STATIONARY_POSITION_LIMIT_M = 0.10
STATIONARY_YAW_LIMIT_RAD = math.radians(3)
STATIONARY_SETTLE_SEC = 0.5
STATIONARY_YAW_RATE_RAD_S = 0.05
AMCL_POSITION_STD_LIMIT_M = 0.35
AMCL_YAW_STD_LIMIT_RAD = math.radians(15)


class AmclEstimate(NamedTuple):
    stamp_ns: int
    pose: tuple
    variance: tuple


def planar_pose(pose):
    p, q = pose.position, pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def stationary_pose_changed(reference, pose):
    yaw = pose[2] - reference[2]
    return (math.hypot(pose[0] - reference[0], pose[1] - reference[1]) > STATIONARY_POSITION_LIMIT_M
            or abs(math.atan2(math.sin(yaw), math.cos(yaw))) > STATIONARY_YAW_LIMIT_RAD)


class Observer(Node):
    def __init__(self):
        super().__init__("rosorin_platform_observer")
        self.lock = threading.Lock()
        self.seen = {}
        self.rgb = None
        self.battery = None
        self.scans = deque(maxlen=12)
        self.last_missing_scan_log = 0.
        self.calibration_token = None
        self.map_publishers = set()
        self.map_snapshot = None
        self.map_revision = ""
        self.map_stamp = None
        self.launches = []
        self.drivers = []
        self.grid_hash = ""
        self.amcl = None
        self.pose_confirmation_issue = ""
        self.mask_topic = self.mask_sub = self.mask_hash = None
        self.filter_grid = None
        self.filter_costmap = self.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.filter_check = None
        self.filter_check_after = 0.
        self.filter_applied = False
        self.free_cells = None
        self.odom_motion = None
        self.odom_twist = None
        self.odom_stationary_since = None
        self.odom_pose = None
        self.odom_stationary_pose = None
        self.odom_stationary_drift = False
        self.odom_source_ns = 0
        self.imu_yaw_rate = math.nan
        self.nav_goals = {}
        self.pose_client = self.create_client(SetInitialPose, "/set_initial_pose")
        self.clear_obstacles = self.create_client(
            ClearCostmapAroundRobot, "/global_costmap/clear_around_global_costmap")
        self.nomotion_client = self.create_client(Empty, "/request_nomotion_update")
        for action in ("navigate_to_pose", "navigate_through_poses", "follow_waypoints", "follow_path"):
            self.create_subscription(GoalStatusArray, "/" + action + "/_action/status",
                                     lambda msg, a=action: self.receive_goals(a, msg),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.nav_states = {}
        self.state_calls = {}
        self.state_clients = {name: self.create_client(GetState, "/" + name + "/get_state")
                              for name in ("map_server", "amcl", "bt_navigator", "controller_server", "rosorin_mask_server", "rosorin_filter_info")}
        self.create_timer(2, self.poll_navigation)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.receive_amcl,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.transforms = Buffer()
        self.create_subscription(OccupancyGrid, "/map", self.receive_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(UInt16, "/ros_robot_controller/battery", self.receive_battery,
                                 qos_profile_sensor_data)
        # Subscriptions on this reader are taken by timers on the main executor.
        self.sensor_reader = Node("rosorin_imu_health_reader", context=self.context,
                                  enable_rosout=False, start_parameter_services=False)
        self.listener = TransformListener(self.transforms, self.sensor_reader,
                                          qos=QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.025, self.sample_transforms)
        # Health and stop detection need the latest IMU sample. Take it
        # on a timer so the main executor need not wake for every IMU frame.
        self.imu_subscription = self.sensor_reader.create_subscription(
            Imu, "/imu", lambda msg: None,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.1, self.sample_imu)
        for topic, kind in [("/odom", Odometry), ("/scan_raw", LaserScan)]:
            self.create_subscription(kind, topic, lambda msg, t=topic: self.receive(t, msg),
                                     qos_profile_sensor_data)
        # A second node in the same context would still share the TF receive socket.
        self.rgb_context = Context()
        self.rgb_context.init(domain_id=self.context.get_domain_id())
        self.rgb_reader = Node("rosorin_rgb_reader", context=self.rgb_context,
                               enable_rosout=False, start_parameter_services=False)
        self.rgb_topic = "/ascamera/camera_publisher/rgb0/image"
        self.rgb_subscription = self.rgb_reader.create_subscription(
            Image, self.rgb_topic, lambda msg: None,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.05, self.sample_rgb)

    def sample_rgb(self):
        with self.rgb_subscription.handle:
            sample = self.rgb_subscription.handle.take_message(Image, False)
        if sample is not None:
            self.receive(self.rgb_topic, sample[0])

    def destroy_node(self):
        self.rgb_reader.destroy_node()
        self.rgb_context.try_shutdown()
        self.sensor_reader.destroy_node()
        return super().destroy_node()

    def capture_checkpoint(self, state, point, worker):
        from datetime import datetime, timezone
        identity = f'{state["start"]["executionId"]}:{state["cycle"]}:{state["index"]}:ARRIVAL'
        existing = worker.store.inspection_image_upload_by_identity(identity)
        if existing:
            return {"capture_task_id": existing["capture_task_id"]}
        with self.lock:
            frame, motion, since = self.rgb, self.odom_motion, self.odom_stationary_since
            now = time.monotonic()
            if (not frame or now - frame[0] > 1 or not motion or not motion[1] or now - motion[0] > 0.35
                    or since is None or motion[0] - since < 0.5 or frame[0] < since + 0.5):
                return None
            msg = frame[1]
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= state["stoppedStamp"] or not 0 <= self.get_clock().now().nanoseconds - stamp <= 10**9:
                return None
        image = CvBridge().imgmsg_to_cv2(msg, "bgr8")
        # Reject empty / near-uniform frames. Scene-specific focus still needs review.
        if image.size == 0 or cv2.meanStdDev(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))[1].item() < 2.0:
            raise ValueError("CAPTURE_NO_CONTRAST")
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if not ok:
            raise ValueError("JPEG_ENCODING_FAILED")
        captured = datetime.fromtimestamp(stamp / 1e9, timezone.utc).isoformat()
        result = worker.enqueue(dict(capture_identity=identity, task_id=state["start"]["taskId"],
                                     execution_id=state["start"]["executionId"], checkpoint_id=point["id"],
                                     kind="ARRIVAL", captured_at=captured), data.tobytes())
        return {"capture_task_id": result["capture_task_id"]}

    def receive_amcl(self, msg):
        if msg.header.frame_id == "map":
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            variance = msg.pose.covariance
            estimate = AmclEstimate(stamp, planar_pose(msg.pose.pose), (variance[0], variance[7], variance[35]))
            with self.lock:
                if self.amcl is None or stamp > self.amcl.stamp_ns:
                    self.amcl = estimate

    def localization_issue(self, pose, scan, calibration_odom=None):
        with self.lock:
            amcl, motion = self.amcl, self.odom_motion
            active = self.nav_states.get("amcl") == "active"
            odom = self.odom_pose
            drifting = self.odom_stationary_drift if calibration_odom is None else (
                odom is None or not all(math.isfinite(v) for v in odom)
                or stationary_pose_changed(calibration_odom, odom)
            )
            confirmation = self.pose_confirmation_issue
        if (not active or not amcl or not pose or not all(math.isfinite(v) for v in amcl.pose)
                or not all(math.isfinite(pose[k]) for k in ("x", "y", "yaw"))):
            return "AMCL_NOT_READY"
        if not scan:
            return "LOCALIZATION_SCAN_MISSING"
        if not motion or time.monotonic() - motion[0] > 0.35:
            return "LOCALIZATION_ODOM_STALE"
        if drifting:
            return "LOCALIZATION_ODOM_DRIFT"
        vx, vy, vyaw = amcl.variance
        if (not all(math.isfinite(v) and v >= 0 for v in amcl.variance) or not any(amcl.variance)
                or max(vx, vy) > AMCL_POSITION_STD_LIMIT_M**2 or vyaw > AMCL_YAW_STD_LIMIT_RAD**2):
            return "LOCALIZATION_UNCERTAIN"
        return confirmation if calibration_odom is None else ""

    def receive_goals(self, action, msg):
        with self.lock:
            self.nav_goals[action] = any(goal.status in (1, 2, 3) for goal in msg.status_list)

    def validate_initial_pose(self, params):
        from mapping import OperationError
        with self.lock:
            if not self.map_snapshot or self.map_revision != params["revision"]:
                raise OperationError(409, "MAP_CHANGED")
            if self.nav_states.get("amcl") != "active" or not self.pose_client.service_is_ready():
                raise OperationError(409, "AMCL_NOT_READY")
            if any(self.nav_goals.values()) or not self.odom_motion:
                raise OperationError(409, "ROBOT_NOT_STATIONARY")
            received, stationary = self.odom_motion
            if not stationary or time.monotonic() - received > 1:
                raise OperationError(409, "ROBOT_NOT_STATIONARY")
            meta = self.map_snapshot
            ox, oy, yaw = meta["origin"]
            dx, dy = params["x"] - ox, params["y"] - oy
            col = math.floor((dx * math.cos(yaw) + dy * math.sin(yaw)) / meta["resolution"])
            row = math.floor((-dx * math.sin(yaw) + dy * math.cos(yaw)) / meta["resolution"])
            if (abs(params["yaw"]) > math.pi or not 0 <= col < meta["width"]
                    or not 0 <= row < meta["height"] or not self.free_cells[row, col]):
                raise OperationError(422, "INVALID_MAP_POSE")

    def set_initial_pose(self, params, on_ack, session_current):
        from mapping import OperationError

        token = object()
        request = SetInitialPose.Request()
        now = self.get_clock().now()
        request.pose.header.frame_id = "map"
        request.pose.header.stamp = now.to_msg()
        pose = request.pose.pose
        pose.pose.position.x, pose.pose.position.y = float(params["x"]), float(params["y"])
        pose.pose.orientation.z = math.sin(params["yaw"] / 2)
        pose.pose.orientation.w = math.cos(params["yaw"] / 2)
        pose.covariance[0], pose.covariance[7], pose.covariance[35] = 0.25, 0.25, 0.0685
        with self.lock:
            calibration_odom = self.odom_pose
            if calibration_odom is None or not all(math.isfinite(v) for v in calibration_odom):
                raise RuntimeError("LOCALIZATION_ODOM_STALE")
            self.calibration_token = token
            stationary_since = self.odom_stationary_since
            self.pose_confirmation_issue = "CHECKING_LOCALIZATION"
        issue = "POSE_SERVICE_UNCONFIRMED"
        try:
            future = self.pose_client.call_async(request)
            completed = threading.Event()
            future.add_done_callback(lambda _: completed.set())
            if not completed.wait(5):
                self.pose_client.remove_pending_request(future)
                raise RuntimeError(issue)
            future.result()
            on_ack()
            issue = "AMCL_UPDATE_UNCONFIRMED"
            self.confirm_localization(params, now.nanoseconds, calibration_odom, token, stationary_since,
                                      session_current)
            issue = ""
        except (OperationError, RuntimeError) as exc:
            issue = str(exc)
            raise
        finally:
            with self.lock:
                if self.calibration_token is token and self.map_revision == params["revision"] and self.pose_confirmation_issue == "CHECKING_LOCALIZATION":
                    self.pose_confirmation_issue = issue
            if issue in ("LOCALIZATION_NOT_STABLE", "LOCALIZATION_UNCERTAIN", "AMCL_UPDATE_UNCONFIRMED",
                         "LOCALIZATION_SCAN_MISSING"):
                threading.Thread(target=self.recheck_localization,
                                 args=(params, calibration_odom, token, stationary_since, session_current),
                                 daemon=True).start()

    def recheck_localization(self, params, origin, token, stationary_since, session_current):
        # Start a new run of evidence. Never publish another initial pose on retry.
        with self.lock:
            if self.calibration_token is not token:
                return
            self.pose_confirmation_issue = "RECHECKING_LOCALIZATION"
        try:
            self.confirm_localization(params, self.get_clock().now().nanoseconds, origin, token,
                                      stationary_since, session_current, recheck=True)
        except Exception as exc:
            with self.lock:
                if self.calibration_token is token and self.pose_confirmation_issue == "RECHECKING_LOCALIZATION":
                    self.pose_confirmation_issue = str(exc)
            self.get_logger().info(f"localization_recheck_ended reason={exc}")

    def refresh_obstacles(self, params, token, stationary_since, session_current, calibration_odom):
        # Only map -> odom changed. Preserve the odom-frame local voxel layer.
        # ClearAround uses the full side length and skips static layers and filters.
        def check_session():
            if not session_current():
                raise RuntimeError("SESSION_CHANGED")
            self.validate_initial_pose(params)
            with self.lock:
                if self.calibration_token is not token or self.odom_stationary_since != stationary_since:
                    raise RuntimeError("SESSION_CHANGED")
                if not self.odom_pose or stationary_pose_changed(calibration_odom, self.odom_pose):
                    raise RuntimeError("LOCALIZATION_ODOM_DRIFT")
                return self.map_snapshot

        stamps = {}
        def updated(msg, frame):
            if msg.header.frame_id == frame and len(msg.data) == msg.info.width * msg.info.height > 0:
                stamps[frame] = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds

        subscriptions = []
        try:
            for scope, frame in (("global", "map"), ("local", "odom")):
                subscriptions.append(self.create_subscription(
                    OccupancyGrid, f"/{scope}_costmap/costmap",
                    lambda msg, f=frame: updated(msg, f), qos_profile_sensor_data))
            if not self.clear_obstacles.service_is_ready():
                raise RuntimeError("COSTMAP_REFRESH_UNAVAILABLE")
            meta = check_session()
            request = ClearCostmapAroundRobot.Request()
            request.reset_distance = 2.0 * max(meta["width"], meta["height"]) * meta["resolution"]
            future = self.clear_obstacles.call_async(request)
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(3):
                self.clear_obstacles.remove_pending_request(future)
                raise RuntimeError("COSTMAP_REFRESH_TIMEOUT")
            future.result()
            cleared = self.get_clock().now().nanoseconds
            self.get_logger().info("calibration_global_obstacles_cleared")
            # Require a projectable post-clear scan, then fresh publications from
            # both costmaps. Service completion alone doesn't mean they rebuilt.
            deadline = time.monotonic() + 8
            after_scan = None
            while time.monotonic() < deadline:
                with self.lock:
                    scans = [(t, m) for t, m in reversed(self.scans)
                             if rclpy.time.Time.from_msg(m.header.stamp).nanoseconds > cleared]
                if after_scan is None and self.scan_points(scans):
                    after_scan = self.get_clock().now().nanoseconds
                if after_scan and all(stamps.get(f, 0) > after_scan for f in ("map", "odom")):
                    check_session()
                    live = self.live(params["revision"], calibration_odom=calibration_odom)
                    if not live["navigation"]["localizationIssue"]:
                        self.get_logger().info(f"calibration_costmaps_ready scan={after_scan} stamps={stamps}")
                        return
                time.sleep(.1)
            raise RuntimeError("COSTMAP_REFRESH_TIMEOUT")
        finally:
            for sub in subscriptions:
                self.destroy_subscription(sub)

    def confirm_localization(self, params, after_ns, calibration_odom, token, stationary_since,
                             session_current, recheck=False):
        started = time.monotonic()
        next_request = 0.
        pending = None
        last_stamp = after_ns
        baseline = None
        stable_count = 0
        reason = "AMCL_UPDATE_UNCONFIRMED"
        next_session_check = 0.
        try:
            while recheck or time.monotonic() - started < 8:
                if recheck and time.monotonic() >= next_session_check:
                    if not session_current():
                        raise RuntimeError("SESSION_CHANGED")
                    next_session_check = time.monotonic() + 1
                with self.lock:
                    if self.calibration_token is not token:
                        raise RuntimeError("SESSION_CHANGED")
                    if self.odom_stationary_since != stationary_since:
                        raise RuntimeError("ROBOT_NOT_STATIONARY")
                self.validate_initial_pose(params)
                if pending is not None and pending.done():
                    pending.result()
                    pending = None
                with self.lock:
                    amcl = self.amcl
                if amcl and amcl.stamp_ns > last_stamp:
                    if amcl.stamp_ns - last_stamp > 3_000_000_000:
                        baseline = None
                        stable_count = 0
                    last_stamp = amcl.stamp_ns
                    if not 0 <= self.get_clock().now().nanoseconds - last_stamp <= 2_000_000_000:
                        stable_count = 0
                        baseline = None
                        reason = "AMCL_UPDATE_UNCONFIRMED"
                        continue
                    live = self.live(params["revision"], calibration_odom=calibration_odom)
                    if live["revision"] != params["revision"]:
                        raise RuntimeError("MAP_CHANGED")
                    quality_issue = live["navigation"]["localizationIssue"]
                    reason = quality_issue or "LOCALIZATION_NOT_STABLE"
                    if reason == "LOCALIZATION_ODOM_DRIFT":
                        break
                    if quality_issue:
                        stable_count = 0
                        baseline = None
                    elif baseline is None or stationary_pose_changed(baseline.pose, amcl.pose):
                        baseline = amcl
                        stable_count = 1
                    else:
                        stable_count += 1
                        if stable_count >= 3 and amcl.stamp_ns - baseline.stamp_ns >= 1_000_000_000:
                            pose = live["pose"]
                            if stationary_pose_changed(amcl.pose, (pose["x"], pose["y"], pose["yaw"])):
                                continue
                            self.refresh_obstacles(params, token, stationary_since, session_current, calibration_odom)
                            with self.lock:
                                if (self.calibration_token is not token or self.map_revision != params["revision"]
                                        or self.odom_stationary_since != stationary_since):
                                    raise RuntimeError("SESSION_CHANGED")
                                odom = self.odom_pose
                                if (odom is None or not all(math.isfinite(v) for v in odom)
                                        or stationary_pose_changed(calibration_odom, odom)):
                                    raise RuntimeError("LOCALIZATION_ODOM_DRIFT")
                                # AMCL has corrected the accumulated map error. Measure new drift from here.
                                self.odom_stationary_pose = odom
                                self.odom_stationary_drift = False
                                self.pose_confirmation_issue = ""
                            self.get_logger().info(f"localization_confirmed revision={params['revision']} "
                                                   f"pose={amcl.pose} variance={amcl.variance}")
                            return
                # After the active retry window, only evaluate naturally arriving fresh estimates.
                if (time.monotonic() - started < 24 and pending is None and time.monotonic() >= next_request
                        and self.nomotion_client.service_is_ready()):
                    pending = self.nomotion_client.call_async(Empty.Request())
                    next_request = time.monotonic() + (1.0 if recheck else 0.6)
                time.sleep(0.1)
        finally:
            if pending is not None and not pending.done():
                self.nomotion_client.remove_pending_request(pending)
        self.get_logger().warning(f"localization_unconfirmed revision={params['revision']} reason={reason}")
        raise RuntimeError(reason)

    def poll_navigation(self):
        for name, client in self.state_clients.items():
            pending = self.state_calls.get(name)
            label = "unknown"
            if pending:
                future, started = pending
                if future.done():
                    try:
                        label = future.result().current_state.label
                    except Exception as exc:
                        self.get_logger().debug(str(exc))
                    del self.state_calls[name]
                elif time.monotonic() - started < 4:
                    continue
                else:
                    client.remove_pending_request(future)
                    del self.state_calls[name]
            if client.service_is_ready():
                self.state_calls[name] = (client.call_async(GetState.Request()), time.monotonic())
            else:
                label = "unavailable"
            with self.lock:
                self.nav_states[name] = label
                if name == "amcl" and label == "unavailable":
                    self.amcl = None
                    self.calibration_token = None
                    self.pose_confirmation_issue = ""

    def sample_transforms(self):
        for subscription, callback in ((self.listener.tf_static_sub, self.listener.static_callback),
                                       (self.listener.tf_sub, self.listener.callback)):
            with subscription.handle:
                # Bound work per timer tick so a burst cannot monopolize the executor.
                for _ in range(64):
                    sample = subscription.handle.take_message(TFMessage, False)
                    if sample is None:
                        break
                    callback(sample[0])

    def sample_imu(self):
        with self.imu_subscription.handle:
            sample = self.imu_subscription.handle.take_message(Imu, False)
        if sample is not None:
            msg, info = sample
            now = time.monotonic()
            received = info["received_timestamp"]
            age = max(0, time.time_ns() - received) / 1e9 if received > 0 else 0
            with self.lock:
                self.seen["/imu"] = (now - age, msg.header.stamp)
                self.imu_yaw_rate = msg.angular_velocity.z if msg.angular_velocity_covariance[0] != -1 else math.nan

    def imu_at_rest(self, now, now_ns):
        if not math.isfinite(self.imu_yaw_rate):
            return False
        received, stamp = self.seen["/imu"]
        age_ns = now_ns - (stamp.sec * 10**9 + stamp.nanosec)
        return (0 <= now - received <= 0.25 and 0 <= age_ns <= 250_000_000
                and abs(self.imu_yaw_rate) < STATIONARY_YAW_RATE_RAD_S)

    def receive(self, topic, msg):
        with self.lock:
            self.seen[topic] = (time.monotonic(), msg.header.stamp)
            if isinstance(msg, Odometry):
                twist = msg.twist.twist
                now = time.monotonic()
                now_ns = self.get_clock().now().nanoseconds
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                fresh = (stamp > self.odom_source_ns and
                         0 <= now_ns - stamp <= 350_000_000)
                self.odom_pose = planar_pose(msg.pose.pose) if fresh else None
                self.odom_twist = (twist.linear.x, twist.linear.y, twist.angular.z) if fresh else None
                # Wheel speed can reach zero while the chassis is still rotating.
                # Start the fixed drift baseline only after both sensors have settled.
                speed = math.hypot(twist.linear.x, twist.linear.y)
                turn_rate = abs(twist.angular.z)
                moving = speed >= 0.02 or turn_rate >= STATIONARY_YAW_RATE_RAD_S
                quiet = (fresh and not moving and math.isfinite(speed) and math.isfinite(turn_rate)
                         and all(math.isfinite(v) for v in self.odom_pose) and self.imu_at_rest(now, now_ns))
                if not quiet:
                    self.odom_stationary_since = None
                    self.odom_stationary_pose = None
                    if fresh and moving:
                        self.odom_stationary_drift = False
                elif self.odom_stationary_since is None or now - self.odom_motion[0] > 0.35:
                    self.odom_stationary_since = now
                    self.odom_stationary_pose = None
                stationary = quiet and now - self.odom_stationary_since >= STATIONARY_SETTLE_SEC
                if stationary:
                    if self.odom_stationary_pose is None:
                        self.odom_stationary_pose = self.odom_pose
                    self.odom_stationary_drift |= stationary_pose_changed(self.odom_stationary_pose, self.odom_pose)
                self.odom_motion = (now, stationary)
                self.odom_source_ns = stamp
            if isinstance(msg, Image):
                self.rgb = (time.monotonic(), msg)
            elif isinstance(msg, LaserScan):
                self.scans.append((time.monotonic(), msg))

    def update_launches(self):
        from mapping import FACTORY_BRINGUP
        # Manual launches from the rollback tree must still block a second stack.
        legacy = Path("/home/ubuntu/shared/rosorin-original-20261216a")
        launches, drivers = [], []
        parents, launch_names = {}, {}
        driver_names = {"aurora930_node": "RGB-D", "ldlidar_stl_ros2_node": "雷达",
                        "ldlidar_stl_ros2": "雷达", "ros_robot_controller_node": "控制板",
                        "odom_publisher": "底盘里程", "odom_publisher_node": "底盘里程"}
        expected = {("navigation", "navigation.launch.py"): "厂商导航",
                    ("slam", "slam.launch.py"): "厂商建图"}
        for proc in Path("/proc").glob("[0-9]*"):
            try:
                args = (proc / "cmdline").read_bytes().decode(errors="replace").split("\0")
                if not args[0]:
                    continue
                stat = (proc / "stat").read_text().rsplit(")", 1)[1].split()
                pid = int(proc.name)
                parents[pid] = int(stat[1])
                for arg in args[:2]:
                    name = Path(arg).stem
                    if name in driver_names:
                        drivers.append(dict(role=driver_names[name], name=name, pid=pid, parentPid=parents[pid]))
                        break
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            for index in range(min(2, len(args))):
                if Path(args[index]).name == "ros2" and args[index+1:index+2] == ["launch"]:
                    launch_names[pid] = " ".join(args[index+2:index+4])
                    mode = expected.get(tuple(args[index+2:index+4]))
                    if args[index+2:index+3] in (["/home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py"],
                                                [str(FACTORY_BRINGUP)], [str(legacy / "factory.launch.py")],
                                                [str(legacy / "navigation-point1-b/launch/include/bringup.launch.py")],
                                                [str(Path(__file__).with_name("keepout.launch.py"))]):
                        mode = "厂商导航"
                    if os.environ.get("INSPECTION_ROBOT_MAPPING_DIR") and len(args) > index+2:
                        entry = Path(args[index+2])
                        root = Path(os.environ["INSPECTION_ROBOT_MAPPING_DIR"])
                        if entry.parent.parent.parent == root and entry.parts[-2:] == ("navigation", "bringup.launch.py"):
                            mode = "厂商导航"
                    if mode:
                        launches.append(dict(mode=mode, pid=int(proc.name)))
        for driver in drivers:
            owner = driver["parentPid"]
            while owner > 1 and owner in parents and owner not in launch_names:
                owner = parents[owner]
            if owner in launch_names:
                driver.update(launchPid=owner, launch=launch_names[owner])
        publishers = self.publisher_ids()
        with self.lock:
            self.drivers = drivers
            self.launches = launches
            if self.map_publishers and self.map_publishers.isdisjoint(publishers):
                self.map_revision = ""
                self.map_stamp = None
                self.map_snapshot = None
                self.free_cells = None
                self.grid_hash = ""
                self.map_publishers = set()
                self.amcl = None
                self.calibration_token = None
                self.pose_confirmation_issue = ""

    def publisher_ids(self):
        return {bytes(endpoint.endpoint_gid) for endpoint in self.get_publishers_info_by_topic("/map")}

    def mask_matches(self, binding):
        topic = binding["topic"] + "/mask"
        with self.lock:
            if self.mask_topic != topic:
                if self.mask_sub:
                    self.destroy_subscription(self.mask_sub)
                self.mask_topic, self.mask_hash = topic, None
                self.filter_grid, self.filter_applied = None, False
                if self.filter_check is not None:
                    self.filter_costmap.remove_pending_request(self.filter_check)
                    self.filter_check = None
                self.mask_sub = self.create_subscription(
                    OccupancyGrid, topic, lambda msg: self.read_mask(topic, msg),
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            if self.mask_hash != binding["maskSha"] or not all(
                    self.nav_states.get(n) == "active" for n in ("rosorin_mask_server", "rosorin_filter_info")):
                self.filter_applied = False
                return False
            if self.filter_applied:
                return True
            if self.filter_check is not None:
                if not self.filter_check.done():
                    if time.monotonic() < self.filter_check_after + 3:
                        return False
                    self.filter_costmap.remove_pending_request(self.filter_check)
                else:
                    try:
                        self.filter_applied = self.costmap_has_mask(self.filter_check.result().map)
                    except Exception as exc:
                        self.get_logger().debug(str(exc))
                self.filter_check = None
            if not self.filter_applied and time.monotonic() >= self.filter_check_after and self.filter_costmap.service_is_ready():
                self.filter_check = self.filter_costmap.call_async(GetCostmap.Request())
                self.filter_check_after = time.monotonic() + 1.
            return self.filter_applied

    def costmap_has_mask(self, costmap):
        if self.filter_grid is None:
            return False
        width, height, resolution, x, y, blocked = self.filter_grid
        m = costmap.metadata
        if (costmap.header.frame_id != "map" or (width, height) != (m.size_x, m.size_y)
                or abs(m.resolution - resolution) > 1e-6 or abs(m.origin.position.x - x) > 1e-5
                or abs(m.origin.position.y - y) > 1e-5 or len(costmap.data) != width * height):
            return False
        return bool(np.all(np.frombuffer(costmap.data, dtype=np.uint8)[blocked] == 254))

    def read_mask(self, topic, msg):
        info = msg.info
        origin = info.origin
        q = origin.orientation
        valid = (msg.header.frame_id == "map" and len(msg.data) == info.width * info.height
                 and (q.x, q.y, q.z, abs(q.w)) == (0., 0., 0., 1.))
        geometry = struct.pack("<IIfddd", info.width, info.height, info.resolution,
                               origin.position.x, origin.position.y, 0.)
        digest = hashlib.sha256(geometry + bytes(msg.data)).hexdigest() if valid else None
        with self.lock:
            if self.mask_topic == topic:
                self.mask_hash = digest
                self.filter_applied = False
                self.filter_grid = (info.width, info.height, info.resolution, origin.position.x, origin.position.y,
                                    np.frombuffer(msg.data, dtype=np.int8) == 100) if valid else None

    def receive_map(self, msg):
        info = msg.info
        if (msg.header.frame_id != "map" or info.width * info.height != len(msg.data)
                or not len(msg.data) or info.resolution <= 0):
            return
        cells = np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width)
        pixels = np.where(cells < 0, 205, np.rint(254 * (1 - cells / 100))).astype(np.uint8)
        origin = info.origin
        q = origin.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        snapshot = dict(width=info.width, height=info.height, resolution=info.resolution,
                        origin=[origin.position.x, origin.position.y, yaw], negate=0)
        data = pixels[::-1].tobytes()
        revision = hashlib.sha256(json.dumps(snapshot).encode() + data).hexdigest()
        map_stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        publishers = self.publisher_ids()
        with self.lock:
            self.map_publishers = publishers
            if revision != self.map_revision:
                # On observer restart the latched AMCL estimate may arrive before the map.
                if self.map_revision or (self.amcl and self.amcl.stamp_ns < map_stamp_ns):
                    self.amcl = None
                self.calibration_token = None
                self.pose_confirmation_issue = ""
                self.free_cells = cells == 0
                snapshot["pgm_base64"] = base64.b64encode(data).decode()
                self.map_snapshot, self.map_revision = snapshot, revision
                geometry = struct.pack("<IIfddd", info.width, info.height, info.resolution,
                                       origin.position.x, origin.position.y, yaw)
                self.grid_hash = hashlib.sha256(geometry + cells.tobytes()).hexdigest()
            self.map_stamp = map_stamp_ns / 1e9

    def live(self, known_revision, calibration_odom=None):
        pose = None
        try:
            tf = self.transforms.lookup_transform("map", "base_footprint", rclpy.time.Time())
            stamp = tf.header.stamp
            age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
            if -1 <= age <= 2:
                t, q = tf.transform.translation, tf.transform.rotation
                pose = dict(x=t.x, y=t.y, yaw=math.atan2(2*(q.w*q.z + q.x*q.y),
                                                        1-2*(q.y*q.y + q.z*q.z)), ageSec=age)
        except TransformException:
            pass
        with self.lock:
            result = dict(revision=self.map_revision, stamp=self.map_stamp, pose=pose,
                          navigation=dict(gridSha256=self.grid_hash, lifecycle=dict(self.nav_states),
                                          amclStamp=self.amcl.stamp_ns / 1e9 if self.amcl else None))
            if known_revision != self.map_revision:
                result["snapshot"] = self.map_snapshot
            scans = list(reversed(self.scans))
        result["scan"] = self.scan_points(scans)
        result["navigation"]["localizationIssue"] = self.localization_issue(pose, result["scan"], calibration_odom)
        result["health"] = self.health()
        return result

    def stationary_scans(self):
        with self.lock:
            since = self.odom_stationary_since
            scans = list(reversed(self.scans))
        frames = {}
        for received, msg in scans:
            if since is None or received < since or time.monotonic() - received > 1.5:
                break
            stamp = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
            if not 0 <= self.get_clock().now().nanoseconds - stamp < 1_500_000_000:
                continue
            points = self.scan_points([(received, msg)], "base_footprint")
            if points:
                frames[stamp] = points
            if len(frames) == 3:
                return list(frames.values())
        raise RuntimeError("INSUFFICIENT_SCAN")

    def scan_points(self, scans, target="map", *, full=False):
        now_ns = self.get_clock().now().nanoseconds
        for received, msg in scans:
            if time.monotonic() - received > 2:
                return []
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            if not 0 <= now_ns - stamp.nanoseconds <= 2_000_000_000:
                continue
            try:
                tf = self.transforms.lookup_transform(target, msg.header.frame_id, stamp)
                break
            except TransformException:
                continue
        else:
            if target == "map" and scans and self.nav_states.get("amcl") == "active" and time.monotonic() - self.last_missing_scan_log > 5:
                self.last_missing_scan_log = time.monotonic()
                latest = rclpy.time.Time.from_msg(scans[0][1].header.stamp)
                details = []
                for target, source in (("map", "odom"), ("odom", scans[0][1].header.frame_id)):
                    valid, reason = self.transforms.can_transform(target, source, latest, return_debug_tuple=True)[:2]
                    details.append(f"{target}<-{source}: {reason if not valid else 'available'}")
                self.get_logger().info(f"scan_projection_missing scan_age_ms={(now_ns-latest.nanoseconds)/1e6:.0f} "
                                       + " | ".join(details))
            return []
        q, t = tf.transform.rotation, tf.transform.translation
        # Project the laser plane into map XY, including any sensor roll or pitch.
        xx, xy = 1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y-q.z*q.w)
        yx, yy = 2*(q.x*q.y+q.z*q.w), 1-2*(q.x*q.x+q.z*q.z)
        points = []
        for i in range(0, len(msg.ranges), 1 if full else max(1, math.ceil(len(msg.ranges)/180))):
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                angle = msg.angle_min + i * msg.angle_increment
                x, y = r*math.cos(angle), r*math.sin(angle)
                points.append([round(t.x + xx*x + xy*y, 3), round(t.y + yx*x + yy*y, 3)])
        return points

    def receive_battery(self, msg):
        with self.lock:
            self.battery = (time.monotonic(), msg.data)

    def health(self):
        with self.lock:
            topics = {topic: {"ageMs": int((time.monotonic() - seen) * 1000),
                            "sourceStampNs": stamp.sec * 10**9 + stamp.nanosec}
                    for topic, (seen, stamp) in self.seen.items()}
            health = {"topics": topics, "launches": self.launches, "drivers": self.drivers}
            if self.battery:
                seen, millivolts = self.battery
                health["battery"] = {"millivolts": millivolts, "ageMs": int((time.monotonic() - seen) * 1000)}
            return health


def preview_peers(host, heartbeat_url):
    if host != "0.0.0.0":
        return None
    # A wildcard listener survives DHCP changes. Only the configured platform
    # and local diagnostics may reach it, even on other network interfaces.
    platform = ipaddress.IPv4Address(urlsplit(heartbeat_url).hostname)
    if platform.is_unspecified or platform.is_multicast:
        raise ValueError("Expected a unicast IPv4 platform address")
    return frozenset(("127.0.0.1", str(platform)))


def snapshot_handler(node, operations=None, peers=None):
    bridge = CvBridge()
    preview_lock = threading.Lock()
    cached_frame = cached_jpeg = None

    def latest_preview():
        nonlocal cached_frame, cached_jpeg
        with preview_lock:
            with node.lock:
                frame = node.rgb
            if frame is None or time.monotonic() - frame[0] > 2:
                return None, None
            msg = frame[1]
            if msg is not cached_frame:
                image = bridge.imgmsg_to_cv2(msg, "bgr8")
                ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not ok:
                    return msg, None
                cached_frame, cached_jpeg = msg, jpeg.tobytes()
            return msg, cached_jpeg

    class Snapshot(BaseHTTPRequestHandler):
        def handle(self):
            if peers is not None and self.client_address[0] not in peers:
                return
            super().handle()

        def end_headers(self):
            # Tell pooled HTTP clients this HTTP/1.0 connection ends after the response.
            if self.close_connection and not any(
                header.lower().startswith(b"connection:") for header in self._headers_buffer
            ):
                self.send_header("Connection", "close")
            super().end_headers()

        timeout = 4

        def operation_request(self, write=False):
            from mapping import OperationError
            try:
                if not operations:
                    raise OperationError(503, "OPERATIONS_DISABLED")
                operations.auth(self.headers.get("Authorization", ""))
                operator = self.headers.get("X-Operator", "")
                if not operator:
                    raise OperationError(422, "OPERATOR_REQUIRED")
                prefix = "/adapter/v1/operations"
                suffix = self.path[len(prefix):]
                if write and suffix.startswith("/"):
                    size = int(self.headers.get("Content-Length", "0"))
                    if not 0 < size <= 4096:
                        raise OperationError(422, "INVALID_REQUEST_SIZE")
                    result = operations.submit(suffix[1:], operator, json.loads(self.rfile.read(size)))
                elif not write and suffix == "?active=true":
                    result = operations.summary(operator)
                elif not write and suffix.startswith("/"):
                    result = operations.result(suffix[1:], operator)
                else:
                    raise OperationError(404, "NOT_FOUND")
                code = 202 if write else 200
            except OperationError as exc:
                code, result = exc.status, {"reason": str(exc)}
            except (ValueError, TypeError):
                code, result = 422, {"reason": "INVALID_REQUEST"}
            data = json.dumps(result).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_PUT(self):
            if self.path.startswith("/adapter/v1/operations/"):
                self.operation_request(True)
            else:
                self.send_error(404)

        def do_GET(self):
            if self.path.startswith("/adapter/v1/operations"):
                self.operation_request()
                return
            path, _, revision = self.path.partition("?known=")
            if path == "/live":
                data = json.dumps(node.live(revision)).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if self.path != "/preview.jpg":
                self.send_error(404)
                return
            msg, data = latest_preview()
            if msg is None:
                self.send_error(503, "RGB stream stale")
                return
            if data is None:
                self.send_error(503, "JPEG unavailable")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-Source-Stamp-Ns", str(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec))
            self.end_headers()
            self.wfile.write(data)

    return Snapshot


class LanObserverServer(ThreadingHTTPServer):
    def __init__(self, address, handler, tls):
        self.tls = tls
        super().__init__(address, handler)

    def finish_request(self, request, client_address):
        request.settimeout(4)
        with self.tls.wrap_socket(request, server_side=True) as secure:
            super().finish_request(secure, client_address)


def main():
    robot = os.environ["INSPECTION_ROBOT_DEVICE_ID"]
    token = Path(os.environ["INSPECTION_ROBOT_DEVICE_TOKEN_FILE"]).read_text().strip()
    url = os.environ["INSPECTION_ROBOT_HEARTBEAT_URL"]
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    rclpy.init()
    node = Observer()
    operations = None
    if os.getenv("INSPECTION_ROBOT_OPERATIONS_TOKEN_FILE"):
        from mapping import MappingOperations
        from inspection_robot_bridge.platform_store import DeploymentStore
        from inspection_robot_bridge.map_upload import MapUploadWorker
        root = Path(os.environ["INSPECTION_ROBOT_MAPPING_DIR"])
        uploader = MapUploadWorker(DeploymentStore(root / "upload"), robot)
        uploader.token = token
        uploader.start()
        single_goal = None
        if os.getenv("INSPECTION_ROBOT_SINGLE_GOAL_LINK_TIMEOUT_SEC"):
            from single_goal import SingleGoal
            timeout = float(os.environ["INSPECTION_ROBOT_SINGLE_GOAL_LINK_TIMEOUT_SEC"])
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("Invalid single-goal link timeout")
            single_goal = SingleGoal(node, timeout)
        operations = MappingOperations(node, root, Path(os.environ["INSPECTION_ROBOT_OPERATIONS_TOKEN_FILE"]).read_text().strip(),
                                       uploader, single_goal)
    host = os.getenv("INSPECTION_ROBOT_PREVIEW_HOST") or "127.0.0.1"
    address = (host, int(os.getenv("INSPECTION_ROBOT_PREVIEW_PORT", "18086")))
    handler = snapshot_handler(node, operations, preview_peers(host, url))
    if not (os.getenv("INSPECTION_ROBOT_PREVIEW_CERT") or os.getenv("INSPECTION_ROBOT_PREVIEW_KEY")):
        server = ThreadingHTTPServer(address, handler)
    else:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(os.environ["INSPECTION_ROBOT_PREVIEW_CERT"], os.environ["INSPECTION_ROBOT_PREVIEW_KEY"])
        server = LanObserverServer(address, handler, tls)
    heartbeat_tls = ssl.create_default_context(cafile=os.getenv("INSPECTION_CLOUD_CA_FILE")) if url.startswith("https://") else None
    stopped = threading.Event()

    def heartbeat():
        failures = 0
        last_success = None
        while not stopped.is_set():
            node.update_launches()
            body = {"robotId": robot, "bootId": boot, "softwareVersion": "inspection-robot/1",
                    "state": "idle", "protocolVersion": "1.0", "latestLocalEventSequence": 0,
                    "acceptCommands": False, "health": node.health(),
                    "capabilities": {"remoteImmediateStart": False, "localConfirmStart": False}}
            request_id = uuid.uuid4().hex
            started = time.monotonic()
            req = urllib.request.Request(url, json.dumps(body).encode(), headers={
                "Content-Type": "application/json", "Authorization": "Bearer " + token,
                "X-Request-ID": request_id})
            try:
                with urllib.request.urlopen(req, timeout=2, context=heartbeat_tls) as response:
                    reply = json.load(response)
                    if operations and operations.single_goal and isinstance(reply, dict) and "command" in reply:
                        operations.single_goal.heartbeat()
                    if isinstance(reply, dict) and reply.get("command"):
                        node.get_logger().error("Unexpected command ignored by observer")
                elapsed = time.monotonic() - started
                if failures or last_success is None or elapsed >= 1:
                    node.get_logger().info(f"heartbeat_ok request={request_id} elapsed_ms={elapsed*1000:.0f} "
                                           f"previous_failures={failures}")
                failures = 0
                last_success = time.monotonic()
            except (ValueError, OSError) as exc:
                failures += 1
                elapsed = time.monotonic() - started
                age = f"{time.monotonic()-last_success:.1f}" if last_success is not None else "unknown"
                try:
                    wireless = next((line.strip() for line in Path("/proc/net/wireless").read_text().splitlines()
                                     if line.lstrip().startswith("wlan0:")), "unavailable")
                except OSError:
                    wireless = "unavailable"
                node.get_logger().warning(f"heartbeat_failed request={request_id} elapsed_ms={elapsed*1000:.0f} "
                                          f"failures={failures} last_ok_age_s={age} load1={os.getloadavg()[0]:.2f} "
                                          f"wireless='{wireless}' error={exc}")
            stopped.wait(3)

    threading.Thread(target=server.serve_forever, daemon=True).start()
    patrol = client = images = None
    if os.getenv("INSPECTION_ROBOT_PATROL_ENABLED", "false").lower() == "true":
        from patrol import RosorinPatrol
        from inspection_robot_bridge.inspection_image_upload import InspectionImageUploadWorker
        from inspection_robot_bridge.platform_cloud_client import PlatformCloudClient
        if operations is None or operations.single_goal is None:
            raise ValueError("patrol requires managed navigation operations and the goal watchdog")
        os.environ["INSPECTION_CLOUD_ROBOT_TOKEN"] = token
        store = DeploymentStore(Path(os.environ["INSPECTION_ROBOT_PATROL_STORE"]))
        os.environ.setdefault("INSPECTION_IMAGE_MIN_FREE_BYTES", str(128 * 1024 * 1024))
        images = InspectionImageUploadWorker(store, robot)
        patrol = RosorinPatrol(operations, store, images, robot, boot, node.capture_checkpoint)
        client = PlatformCloudClient(store, patrol, robot, boot)
        if not client.desired_enabled or client.read_only:
            raise ValueError("patrol requires an enabled HTTPS device client")
        images.start()
        threading.Thread(target=patrol.run, daemon=True).start()
        client.start()
    else:
        threading.Thread(target=heartbeat, daemon=True).start()
    try:
        rclpy.spin(node)
    finally:
        stopped.set()
        if patrol:
            patrol.stop.set()
            client.stop()
            images.stop()
        server.shutdown()
        server.server_close()
        node.destroy_node()


if __name__ == "__main__":
    main()
