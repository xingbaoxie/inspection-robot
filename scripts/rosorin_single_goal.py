"""Supervise a single NavigateToPose request using its persistent operation UUID."""
import math
import threading
import time
from uuid import UUID

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from unique_identifier_msgs.msg import UUID as RosUUID


class SingleGoal:
    def __init__(self, node, link_timeout):
        self.node = node
        self.link_timeout = link_timeout
        self.client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        self.cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.results = node.create_client(NavigateToPose.Impl.GetResultService,
                                          "/navigate_to_pose/_action/get_result")
        self.lock = threading.Lock()
        self.last_heartbeat = None

    def stationary(self, stopped_after=0.):
        with self.node.lock:
            motion = self.node.odom_motion
            since = self.node.odom_stationary_since
            return bool(motion and motion[1] and since is not None
                        and 0 <= time.monotonic() - motion[0] < .35
                        and motion[0] - max(since, stopped_after) >= .5)

    def safety_issue(self):
        # Input freshness only. Obstacle handling belongs to the factory Nav2 stack.
        with self.node.lock:
            now = time.monotonic()
            motion = self.node.odom_motion
            if not motion or self.node.odom_pose is None or not 0 <= now - motion[0] < .35:
                return "SAFETY_ODOM_UNAVAILABLE"
            if not self.node.scans:
                return "SAFETY_SCAN_UNAVAILABLE"
            received, scan = self.node.scans[-1]
            stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
            if not (0 <= now - received < 2 and
                    0 <= self.node.get_clock().now().nanoseconds - stamp < 2_000_000_000):
                return "SAFETY_SCAN_UNAVAILABLE"
        return ""

    def heartbeat(self):
        with self.lock:
            self.last_heartbeat = time.monotonic()

    def link_ok(self):
        with self.lock:
            return self.last_heartbeat is not None and time.monotonic() - self.last_heartbeat < self.link_timeout

    def execute(self, op_id, params, cancellation, phase, recover=False, filter_ready=None):
        """Called on a worker thread. Only the ROS executor processes ROS futures."""
        goal_id = RosUUID(uuid=list(UUID(op_id).bytes))
        reason = "PROCESS_RESTARTED" if recover else ""
        send = None
        if not recover:
            if cancellation.is_set():
                return "CANCELED", "OPERATOR_CANCEL"
            if not self.link_ok() or not self.client.server_is_ready():
                return "FAILED", "NAV_OR_LINK_UNAVAILABLE"
            issue = self.safety_issue()
            if issue:
                return "FAILED", issue
            goal = NavigateToPose.Goal()
            # Leave behavior_tree empty to use the Point1 B route check and recovery tree.
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            pose = goal.pose.pose
            pose.position.x, pose.position.y = float(params["x"]), float(params["y"])
            pose.orientation.z = math.sin(params["yaw"] / 2)
            pose.orientation.w = math.cos(params["yaw"] / 2)
            send = self.client.send_goal_async(goal, goal_uuid=goal_id)
        dispatched = time.monotonic()
        result = cancel = None
        last_cancel = 0.
        accepted_cancel = False
        next_filter_check = 0.0
        last_phase = None
        next_query = 0.
        unknown = False
        while True:
            if not reason:
                reason = self.safety_issue()
                if not reason and cancellation.is_set():
                    reason = "OPERATOR_CANCEL"
            if send is not None and send.done():
                handle = send.result()
                if not handle.accepted:
                    return "FAILED", "GOAL_REJECTED"
                result = handle.get_result_async()
                send = None
            if ((recover or unknown) and result is None and time.monotonic() >= next_query
                    and self.results.service_is_ready()):
                req = NavigateToPose.Impl.GetResultService.Request()
                req.goal_id = goal_id
                result = self.results.call_async(req)
            if result is not None and result.done():
                status = result.result().status
                if status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED,
                                  GoalStatus.STATUS_ABORTED):
                    # Reconcile only this UUID. Cancel acceptance never proves a terminal result.
                    unknown = True
                    reason = reason or "GOAL_RESULT_UNKNOWN"
                    result = None
                    next_query = time.monotonic() + 2.
                    continue
                if reason == "OPERATOR_CANCEL":
                    return "CANCELED", reason
                if reason:
                    return "FAILED", reason
                if status == GoalStatus.STATUS_CANCELED:
                    return "CANCELED", reason
                if status == GoalStatus.STATUS_SUCCEEDED:
                    return "SUCCEEDED", ""
                return "FAILED", "NAV_ABORTED"
            if not reason:
                if cancellation.is_set():
                    reason = "OPERATOR_CANCEL"
                elif send is not None and time.monotonic() - dispatched >= 5:
                    reason = "ACCEPTANCE_TIMEOUT"
                elif filter_ready and time.monotonic() >= next_filter_check:
                    next_filter_check = time.monotonic() + 0.5
                    try:
                        connected = filter_ready()
                    except Exception:
                        connected = False
                    if not connected:
                        reason = "KEEPOUT_FILTER_LOST"
                if not reason and not self.link_ok():
                    reason = "PLATFORM_LINK_LOST"
            if cancel is not None and cancel.done():
                reply = cancel.result()
                accepted_cancel = reply.return_code == 0 and any(
                    bytes(entry.goal_id.uuid) == bytes(goal_id.uuid) for entry in reply.goals_canceling)
                cancel = None
            if reason and not accepted_cancel and cancel is None and self.cancel_client.service_is_ready():
                now = time.monotonic()
                if now - last_cancel >= 0.5:
                    req = CancelGoal.Request()
                    req.goal_info.goal_id = goal_id
                    cancel = self.cancel_client.call_async(req)
                    last_cancel = now
            current = ("CANCEL_ACCEPTED" if accepted_cancel else "CANCEL_REQUESTED") if reason else (
                "NAV_EXECUTING" if result is not None else "WAITING_ACCEPTANCE")
            if unknown:
                current = "GOAL_RESULT_UNKNOWN"
            if current != last_phase:
                phase(current)
                last_phase = current
            time.sleep(0.05)
