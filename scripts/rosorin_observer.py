"""Read-only ROSOrin telemetry for the platform bridge, with loopback RGB snapshots."""
from collections import deque
import base64
import hashlib
import json
import math
import os
import ssl
import struct
import threading
import time
import urllib.request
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
from nav2_msgs.srv import GetCostmap, SetInitialPose
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import UInt16


class Observer(Node):
    def __init__(self):
        super().__init__("rosorin_platform_observer")
        self.lock = threading.Lock()
        self.seen = {}
        self.rgb = None
        self.battery = None
        self.scans = deque(maxlen=12)
        self.map_publishers = set()
        self.map_snapshot = None
        self.map_revision = ""
        self.map_stamp = None
        self.launches = []
        self.drivers = []
        self.grid_hash = ""
        self.amcl = None
        self.mask_topic = self.mask_sub = self.mask_hash = None
        self.filter_grid = None
        self.filter_costmap = self.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.filter_check = None
        self.filter_check_after = 0.
        self.filter_applied = False
        self.free_cells = None
        self.odom_motion = None
        self.odom_stationary_since = None
        self.odom_source_ns = 0
        self.nav_goals = {}
        self.pose_client = self.create_client(SetInitialPose, "/set_initial_pose")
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
        self.listener = TransformListener(self.transforms, self.sensor_reader)
        self.create_timer(0.025, self.sample_transforms)
        # Health needs the newest IMU timestamp. Keep one DDS sample and take it
        # on a timer so the main executor need not wake for every IMU frame.
        self.imu_subscription = self.sensor_reader.create_subscription(
            Imu, "/imu", lambda msg: None,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.1, self.sample_imu)
        for topic, kind in [("/odom", Odometry), ("/scan_raw", LaserScan),
                            ("/ascamera/camera_publisher/rgb0/image", Image)]:
            self.create_subscription(kind, topic, lambda msg, t=topic: self.receive(t, msg),
                                     qos_profile_sensor_data)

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
            with self.lock:
                self.amcl = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    def receive_goals(self, action, msg):
        with self.lock:
            self.nav_goals[action] = any(goal.status in (1, 2, 3) for goal in msg.status_list)

    def validate_initial_pose(self, params):
        from rosorin_mapping import OperationError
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

    def set_initial_pose(self, params):
        request = SetInitialPose.Request()
        now = self.get_clock().now()
        request.pose.header.frame_id = "map"
        request.pose.header.stamp = now.to_msg()
        pose = request.pose.pose
        pose.pose.position.x, pose.pose.position.y = float(params["x"]), float(params["y"])
        pose.pose.orientation.z = math.sin(params["yaw"] / 2)
        pose.pose.orientation.w = math.cos(params["yaw"] / 2)
        pose.covariance[0], pose.covariance[7], pose.covariance[35] = 0.25, 0.25, 0.0685
        future = self.pose_client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(5):
            self.pose_client.remove_pending_request(future)
            raise RuntimeError("POSE_SERVICE_UNCONFIRMED")
        future.result()
        for _ in range(60):
            with self.lock:
                if self.map_revision != params["revision"]:
                    raise RuntimeError("MAP_CHANGED")
                if self.amcl and self.amcl > now.nanoseconds / 1e9:
                    return
            time.sleep(0.1)
        raise RuntimeError("AMCL_UPDATE_UNCONFIRMED")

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

    def receive(self, topic, msg):
        with self.lock:
            self.seen[topic] = (time.monotonic(), msg.header.stamp)
            if isinstance(msg, Odometry):
                twist = msg.twist.twist
                now = time.monotonic()
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                fresh = (stamp > self.odom_source_ns and
                         0 <= self.get_clock().now().nanoseconds - stamp <= 350_000_000)
                stationary = fresh and math.hypot(twist.linear.x, twist.linear.y) < 0.02 and abs(twist.angular.z) < 0.05
                if not stationary:
                    self.odom_stationary_since = None
                elif self.odom_stationary_since is None or now - self.odom_motion[0] > 0.35:
                    self.odom_stationary_since = now
                self.odom_motion = (now, stationary)
                self.odom_source_ns = stamp
            if isinstance(msg, Image):
                self.rgb = (time.monotonic(), msg)
            elif isinstance(msg, LaserScan):
                self.scans.append((time.monotonic(), msg))

    def update_launches(self):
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
                                                [str(Path(__file__).with_name("rosorin_keepout.launch.py"))]):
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
        publishers = self.publisher_ids()
        with self.lock:
            self.map_publishers = publishers
            if revision != self.map_revision:
                self.free_cells = cells == 0
                snapshot["pgm_base64"] = base64.b64encode(data).decode()
                self.map_snapshot, self.map_revision = snapshot, revision
                geometry = struct.pack("<IIfddd", info.width, info.height, info.resolution,
                                       origin.position.x, origin.position.y, yaw)
                self.grid_hash = hashlib.sha256(geometry + cells.tobytes()).hexdigest()
            self.map_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    def live(self, known_revision):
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
                                          amclStamp=self.amcl))
            if known_revision != self.map_revision:
                result["snapshot"] = self.map_snapshot
            scans = list(reversed(self.scans))
        result["scan"] = self.scan_points(scans)
        result["health"] = self.health()
        return result

    def scan_points(self, scans):
        for received, msg in scans:
            if time.monotonic() - received > 2:
                return []
            try:
                tf = self.transforms.lookup_transform("map", msg.header.frame_id,
                                                      rclpy.time.Time.from_msg(msg.header.stamp))
                break
            except TransformException:
                continue
        else:
            return []
        q, t = tf.transform.rotation, tf.transform.translation
        # Project the laser plane into map XY, including any sensor roll or pitch.
        xx, xy = 1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y-q.z*q.w)
        yx, yy = 2*(q.x*q.y+q.z*q.w), 1-2*(q.x*q.x+q.z*q.z)
        points = []
        for i in range(0, len(msg.ranges), max(1, math.ceil(len(msg.ranges)/180))):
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


def snapshot_handler(node, operations=None):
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
        def end_headers(self):
            # Tell pooled HTTP clients this HTTP/1.0 connection ends after the response.
            if self.close_connection and not any(
                header.lower().startswith(b"connection:") for header in self._headers_buffer
            ):
                self.send_header("Connection", "close")
            super().end_headers()

        timeout = 4

        def operation_request(self, write=False):
            from rosorin_mapping import OperationError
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
    robot = os.environ["ROSORIN_DEVICE_ID"]
    token = Path(os.environ["ROSORIN_DEVICE_TOKEN_FILE"]).read_text().strip()
    url = os.environ["ROSORIN_HEARTBEAT_URL"]
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    rclpy.init()
    node = Observer()
    operations = None
    if os.getenv("ROSORIN_OPERATIONS_TOKEN_FILE"):
        from rosorin_mapping import MappingOperations
        from ylhb_mobile_bridge.platform_store import DeploymentStore
        from ylhb_mobile_bridge.map_upload import MapUploadWorker
        root = Path(os.environ["ROSORIN_MAPPING_DIR"])
        uploader = MapUploadWorker(DeploymentStore(root / "upload"), robot)
        uploader.token = token
        uploader.start()
        single_goal = None
        if os.getenv("ROSORIN_SINGLE_GOAL_LINK_TIMEOUT_SEC"):
            from rosorin_single_goal import SingleGoal
            timeout = float(os.environ["ROSORIN_SINGLE_GOAL_LINK_TIMEOUT_SEC"])
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("Invalid single-goal link timeout")
            single_goal = SingleGoal(node, timeout)
        operations = MappingOperations(node, root, Path(os.environ["ROSORIN_OPERATIONS_TOKEN_FILE"]).read_text().strip(),
                                       uploader, single_goal)
    host = os.getenv("ROSORIN_PREVIEW_HOST") or "127.0.0.1"
    address = (host, int(os.getenv("ROSORIN_PREVIEW_PORT", "18086")))
    handler = snapshot_handler(node, operations)
    if not (os.getenv("ROSORIN_PREVIEW_CERT") or os.getenv("ROSORIN_PREVIEW_KEY")):
        server = ThreadingHTTPServer(address, handler)
    else:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(os.environ["ROSORIN_PREVIEW_CERT"], os.environ["ROSORIN_PREVIEW_KEY"])
        server = LanObserverServer(address, handler, tls)
    heartbeat_tls = ssl.create_default_context(cafile=os.getenv("YLHB_CLOUD_CA_FILE")) if url.startswith("https://") else None
    stopped = threading.Event()

    def heartbeat():
        failures = 0
        last_success = None
        while not stopped.is_set():
            node.update_launches()
            body = {"robotId": robot, "bootId": boot, "softwareVersion": "rosorin-observer/1",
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
    if os.getenv("ROSORIN_PATROL_ENABLED", "false").lower() == "true":
        from rosorin_patrol import RosorinPatrol
        from ylhb_mobile_bridge.inspection_image_upload import InspectionImageUploadWorker
        from ylhb_mobile_bridge.platform_cloud_client import PlatformCloudClient
        if operations is None or operations.single_goal is None:
            raise ValueError("patrol requires managed navigation operations and the goal watchdog")
        os.environ["YLHB_CLOUD_ROBOT_TOKEN"] = token
        store = DeploymentStore(Path(os.environ["ROSORIN_PATROL_STORE"]))
        os.environ.setdefault("YLHB_INSPECTION_IMAGE_MIN_FREE_BYTES", str(128 * 1024 * 1024))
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
        node.sensor_reader.destroy_node()
        node.destroy_node()


if __name__ == "__main__":
    main()
