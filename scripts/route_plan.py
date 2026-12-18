"""Read the current global plan and request non-driving Nav2 path previews."""
import json
import math
import threading
import time
from uuid import UUID

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile

from mapping import OperationError


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def path_data(path, target):
    if path.header.frame_id != "map" or not 2 <= len(path.poses) <= 10000:
        return None
    xy = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    if (not all(math.isfinite(x) and math.isfinite(y) for x, y in xy)
            or any(p.header.frame_id not in ("", "map") for p in path.poses)):
        return None
    length = sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))
    error = math.dist(xy[-1], (target["x"], target["y"]))
    if not math.isfinite(length + error):
        return None
    # Keep the sharpest bend in each interval as well as both endpoints.
    if len(xy) > 200:
        def bend(i):
            a, b, c = xy[i-1:i+2]
            return math.dist(a, b) + math.dist(b, c) - math.dist(a, c)
        edges = [1 + i * (len(xy)-2) // 198 for i in range(199)]
        xy = [xy[0]] + [xy[max(range(a, b), key=bend)] for a, b in zip(edges, edges[1:])] + [xy[-1]]
    return dict(plan=xy, lengthM=length, endpointErrorM=error)


def set_pose(pose, data, stamp):
    pose.header.frame_id = "map"
    pose.header.stamp = stamp
    pose.pose.position.x = float(data["x"])
    pose.pose.position.y = float(data["y"])
    pose.pose.orientation.z = math.sin(data["yaw"] / 2)
    pose.pose.orientation.w = math.cos(data["yaw"] / 2)


def valid_pose(value):
    return (isinstance(value, dict) and set(value) == {"x", "y", "yaw"}
            and all(type(v) in (int, float) and abs(v) <= 1e9 for v in value.values())
            and abs(value["yaw"]) <= math.pi)


class RoutePlans:
    def __init__(self, operations):
        self.ops = operations
        self.node = node = operations.node
        self.client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        self.pending = None
        self.accepted = None
        self.latest = None
        node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self._status, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Path, "/plan", self._path, 1)

    def _status(self, msg):
        active = [s for s in msg.status_list if s.status in (1, 2, 3)]
        goal = active[0].goal_info if len(active) == 1 and active[0].status in (1, 2) else None
        key = (bytes(goal.goal_id.uuid), stamp_ns(goal.stamp)) if goal else None
        if key != self.accepted:
            self.latest = None
            self.accepted = key

    def _path(self, msg):
        key = self.accepted
        if not key or self.pending or self.node.count_publishers("/plan") != 1:
            self.latest = None
            return
        ns = stamp_ns(msg.header.stamp)
        if ns < key[1] or (self.latest and ns < self.latest[1]):
            return
        self.latest = (key, ns, msg)

    def describe(self, state):
        state["pathPreviewEnabled"] = self.client.server_is_ready()
        if self.pending and (not state["pathPreviewEnabled"] or state["mode"] != "MANAGED_NAVIGATION"):
            self.pending = None
        state["previewBusy"] = self.pending is not None
        if self.pending or state["mode"] != "MANAGED_NAVIGATION":
            return
        rows = self.ops.db.execute("SELECT id,body,reason FROM operations WHERE state='RUNNING' "
                                   "AND json_extract(body,'$.kind')='NAV_GOAL' LIMIT 2").fetchall()
        if len(rows) != 1:
            return
        row = rows[0]
        params = json.loads(row["body"])["params"]
        if (params["sessionId"] != state["sessionId"] or params["revision"] != state["liveRevision"]
                or row["reason"] in ("CANCEL_REQUESTED", "CANCEL_ACCEPTED", "WAITING_STOP_OBSERVATION")):
            return
        run = dict(goalId=row["id"], sessionId=params["sessionId"], revision=params["revision"],
                   target=[params["x"], params["y"]])
        state["execution"] = run
        if params.get("fixedPath"):
            with self.node.lock:
                if self.node.nav_goals.get("follow_path") and not self.node.nav_goals.get("navigate_to_pose"):
                    xy = [[p["x"], p["y"]] for p in params["fixedPath"]]
                    run.update(plan=xy, travelMode="fixed", endpointErrorM=0.,
                               lengthM=sum(math.dist(a,b) for a,b in zip(xy, xy[1:])),
                               stamp=str(self.node.get_clock().now().nanoseconds), ageMs=0)
            return
        sample = self.latest
        if not sample or sample[0][1] <= 0 or sample[0] != self.accepted or sample[0][0] != UUID(row["id"]).bytes:
            return
        with self.node.lock:
            if (self.node.nav_goals.get("navigate_through_poses") or self.node.nav_goals.get("follow_waypoints")
                    or not self.node.nav_goals.get("navigate_to_pose")):
                return
        age = self.node.get_clock().now().nanoseconds - sample[1]
        if not 0 <= age < 2_000_000_000 or self.node.count_publishers("/plan") != 1:
            return
        data = path_data(sample[2], params)
        if data and data["endpointErrorM"] <= .10 and sample[0] == self.accepted:
            run.update(data, stamp=str(sample[1]), ageMs=age//10**6)

    def _check(self, operator, params):
        ops = self.ops
        if ops.patrol_active or ops.db.execute(
                "SELECT 1 FROM operations WHERE state='RUNNING' OR (state='UNCONFIRMED' AND "
                "json_extract(body,'$.params.sessionId')=?) LIMIT 1", (params["sessionId"],)).fetchone():
            raise OperationError(409, "OPERATION_BUSY")
        state = ops.status()
        if state.get("operator") != operator:
            raise OperationError(409, "OWNER_CONFLICT")
        if params["deploymentId"] != (state.get("keepout") or {}).get("deploymentId", ""):
            raise OperationError(409, "KEEPOUT_VERSION_MISMATCH")
        common = {k: params[k] for k in ("sessionId", "revision", "goalWindow")}
        ops.validate_goal(state, {**common, **params["target"]}, manual=True)
        if params["start"] is not None:
            ops.validate_pose(state, {**common, **params["start"]})
        with self.node.lock:
            since = self.node.odom_stationary_since
            motion = self.node.odom_motion
            if (not motion or not motion[1] or since is None or motion[0] - since < .5
                    or time.monotonic() - motion[0] >= .35):
                raise OperationError(409, "ROBOT_NOT_STATIONARY")

    def preview(self, op_id, operator, params):
        if (set(params) != {"sessionId", "revision", "goalWindow", "deploymentId", "start", "target"}
                or any(not isinstance(params[k], str) for k in ("sessionId", "revision", "goalWindow", "deploymentId"))
                or not valid_pose(params["target"])
                or (params["start"] is not None and not valid_pose(params["start"]))):
            raise OperationError(422, "INVALID_PARAMETERS")
        # This request never enters the durable motion queue or changes lastOperation.
        done = threading.Event()
        with self.ops.lock:
            if self.pending:
                raise OperationError(409, "OPERATION_BUSY")
            self._check(operator, params)
            if not self.client.server_is_ready():
                raise OperationError(409, "PLANNER_NOT_READY")
            goal = ComputePathToPose.Goal()
            goal.planner_id = "GridBased"
            goal.use_start = params["start"] is not None
            stamp = self.node.get_clock().now().to_msg()
            set_pose(goal.goal, params["target"], stamp)
            if goal.use_start:
                set_pose(goal.start, params["start"], stamp)
            self.latest = None
            self.pending = done

        # The ROS executor owns spinning. Never hold the operations lock over DDS waits.
        result = []
        def finish(value):
            result.append(value)
            with self.ops.lock:
                if self.pending is done:
                    self.pending = None
                done.set()

        def returned(future):
            try:
                reply = future.result()
                finish(reply.result.path if reply.status == GoalStatus.STATUS_SUCCEEDED else None)
            except Exception:
                finish(None)

        def accepted(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    finish(None)
                    return
                handle.get_result_async().add_done_callback(returned)
                if expired.is_set():
                    handle.cancel_goal_async()
            except Exception:
                finish(None)

        expired = threading.Event()
        try:
            request = self.client.send_goal_async(goal)
            request.add_done_callback(accepted)
        except Exception:
            finish(None)
            raise OperationError(503, "PLANNER_NOT_READY")
        if not done.wait(3.0):
            expired.set()
            try:
                if request.done() and request.result().accepted:
                    request.result().cancel_goal_async()
            except Exception:
                pass
            # A lost server reply must not wedge the observer. A late preview
            # cannot become an execution path: require a newer action acceptance.
            with self.ops.lock:
                if self.pending is done and not self.client.server_is_ready():
                    self.pending = None
            raise OperationError(504, "PLAN_TIMEOUT")
        with self.ops.lock:
            self._check(operator, params)
        data = path_data(result[0], params["target"]) if result[0] else None
        if not data:
            raise OperationError(409, "PLAN_UNAVAILABLE")
        if data["endpointErrorM"] > .10:
            raise OperationError(409, "PLAN_ENDPOINT_MISMATCH")
        return dict(opId=op_id, sessionId=params["sessionId"], revision=params["revision"],
                    deploymentId=params["deploymentId"], **data)
