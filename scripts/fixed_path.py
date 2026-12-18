"""Fixed incoming legs. Only Nav2 may command the base."""
import math
import time
from pathlib import Path

# Padded base_footprint extents in metres, shared with route validation.
# ROSOrin geometry: 0.15 forward, 0.14 rear, 0.115 each side + 0.015 padding.
FRONT, REAR, SIDE = .165, .155, .130
CORNER = math.hypot(max(FRONT, REAR), SIDE)
LOOKAHEAD = .30
PREDICT_SEC = 1.0

PLUGIN = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
LIBRARY = Path("/opt/ros/humble/lib/libnav2_regulated_pure_pursuit_controller.so")
CONTROLLER = dict(plugin=PLUGIN, desired_linear_vel=0.09, lookahead_dist=0.16,
                  use_velocity_scaled_lookahead_dist=False, use_collision_detection=True,
                  max_allowed_time_to_collision_up_to_carrot=1.5, use_rotate_to_heading=True,
                  rotate_to_heading_angular_vel=0.35, rotate_to_heading_min_angle=0.55,
                  max_angular_accel=1.0, allow_reversing=False, min_approach_linear_velocity=0.025,
                  regulated_linear_scaling_min_speed=0.035, use_regulated_linear_velocity_scaling=True,
                  use_cost_regulated_linear_velocity_scaling=False, max_robot_pose_search_dist=0.35)


def install_controller(config):
    params = config["controller_server"]["ros__parameters"]
    if params["controller_plugins"] != ["FollowPath"] or "FixedPath" in params:
        raise ValueError("UNEXPECTED_NAV_CONTROLLER_CONFIG")
    params["controller_plugins"].append("FixedPath")
    if "controller_plugin_types" in params:
        params["controller_plugin_types"].append(PLUGIN)
    params["FixedPath"] = CONTROLLER.copy()


def distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def segment(a, b):
    length = distance(a, b)
    if not 0.12 <= length <= 100:
        raise ValueError("FIXED_PATH_LENGTH")
    return length, (b["x"] - a["x"]) / length, (b["y"] - a["y"]) / length


def validate(state, node):
    """Check every fixed corridor on the currently loaded occupancy grid."""
    import numpy as np
    route, home = state["route"], state["home"]
    guides = route.get("guide_points", [])
    mode = route.get("return_travel_mode", "auto")
    if mode not in ("auto", "fixed") or (mode == "fixed" and not route.get("return_to_start")):
        raise ValueError("INVALID_RETURN_TRAVEL_MODE")
    points = list(state["points"])
    if route.get("return_to_start"):
        points.append(dict(id="start_pose", pose=home["pose"], travel_mode=mode))
    previous, cursor, fixed = home["pose"], 0, False
    if mode == "auto" and all(p.get("travel_mode", "auto") == "auto" for p in points + guides):
        return False
    with node.lock:
        grid, free = node.map_snapshot, node.free_cells
    for dest in points:
        chain = []
        while cursor < len(guides) and guides[cursor]["to_id"] == dest["id"]:
            chain.append(guides[cursor])
            cursor += 1
        for item in chain + [dest]:
            mode = item.get("travel_mode", "auto")
            if mode not in ("auto", "fixed"):
                raise ValueError("INVALID_TRAVEL_MODE")
            a, previous = previous, item["pose"]
            if mode == "auto":
                continue
            fixed = True
            length, ux, uy = segment(a, previous)
            res = grid["resolution"]
            if not res >= 0.005 or length/res > 5000:
                raise ValueError("FIXED_GRID_RESOLUTION")
            ox, oy, yaw = grid["origin"]
            # Match the padded ROSOrin rectangle in rosorin-geometry.json.
            # Translate along the tangent and check both changes of heading.
            step = res / 2
            def samples(lo, hi):
                return np.linspace(lo, hi, math.ceil((hi-lo)/step)+1)

            def check(x, y):
                x, y = x - ox, y - oy
                col = np.floor((x*math.cos(yaw)+y*math.sin(yaw))/res).astype(int)
                row = np.floor((y*math.cos(yaw)-x*math.sin(yaw))/res).astype(int)
                if (np.any(col < 0) or np.any(row < 0) or np.any(col >= grid["width"])
                        or np.any(row >= grid["height"]) or not free[row, col].all()):
                    raise ValueError("FIXED_PATH_NOT_FREE:" + item["id"])

            side = samples(-SIDE, SIDE)
            along = samples(-REAR, length+FRONT)[:, None]
            check(a["x"] + along*ux-side*uy, a["y"] + along*uy+side*ux)
            tangent = math.atan2(uy, ux)
            front = samples(-REAR, FRONT)[:, None]
            for end in (a, previous):
                delta = end["yaw"] - tangent
                turn = math.atan2(math.sin(delta), math.cos(delta))
                for angle in np.linspace(tangent, tangent + turn, math.ceil(abs(turn)*.22/step)+1):
                    c, s = math.cos(angle), math.sin(angle)
                    check(end["x"] + front*c-side*s, end["y"] + front*s+side*c)
    return fixed


def section(state):
    """One action up to the next AUTO boundary or inspection. Never skip a dwell."""
    if state.get("failure"):
        return []
    route, points, index = state["route"], state["points"], state["index"]
    home = state["home"]
    dest = points[index] if index < len(points) else dict(
        id="start_pose", pose=home["pose"], travel_mode=route.get("return_travel_mode"))
    guides, cursor = route.get("guide_points", []), state.get("guide_index", 0)
    previous = points[index-1] if index else home
    if cursor and guides[cursor-1]["to_id"] == dest["id"]:
        previous = guides[cursor-1]
    path = [previous["pose"]]
    for guide in guides[cursor:]:
        if guide["to_id"] != dest["id"]:
            break
        if guide.get("travel_mode") != "fixed":
            return path if len(path) > 1 else []
        path.append(guide["pose"])
    if dest.get("travel_mode") == "fixed":
        path.append(dest["pose"])
    return path if len(path) > 1 else []


def _hit(scan, x, y, yaw, margin=0., forward=0.):
    """Exact sweep for a straight translation in the current body frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    for px, py in scan:
        dx, dy = px-x, py-y
        longitudinal, lateral = c*dx + s*dy, -s*dx + c*dy
        if (-REAR-margin <= longitudinal <= FRONT+forward+margin
                and abs(lateral) <= SIDE+margin):
            return px, py
    return None


def _arc(scan, x, y, heading, vx, vy, turn):
    """Integrate a constant body twist over a unit interval, including pure spins.

    Limit any corner's travel between samples to 1 cm. Expand each box by
    half the interval's travel bound to include contacts between samples.
    """
    travel = math.hypot(vx, vy) + abs(turn)*CORNER
    steps = max(1, math.ceil(travel / .01))
    margin = travel / (2*steps)
    for i in range(steps+1):
        fraction = i/steps
        angle = turn*fraction
        mid = heading + angle/2
        scale = fraction if not angle else 2*math.sin(angle/2)/turn
        dx = scale*(vx*math.cos(mid)-vy*math.sin(mid))
        dy = scale*(vx*math.sin(mid)+vy*math.cos(mid))
        hit = _hit(scan, x+dx, y+dy, heading+angle, margin)
        if hit:
            return hit
    return None


def _turn(scan, x, y, before, after):
    delta = math.remainder(after-before, 2*math.pi)
    hit = _arc(scan, x, y, before, 0., 0., delta)
    if not hit and abs(delta) > math.pi - .05:
        # An about-face can start in either direction.
        hit = _arc(scan, x, y, before, 0., 0., delta-math.copysign(2*math.pi, delta))
    return hit


def collision(path, edge, along, pose, scan, twist):
    """Check actual chassis motion and the intended polyline independently."""
    x, y, yaw = pose["x"], pose["y"], pose["yaw"]
    vx, vy, wz = twist
    # Broad phase only. Include the full allowed cross-track error and corners.
    radius = max(LOOKAHEAD+.10, math.hypot(vx, vy)*PREDICT_SEC) + CORNER + .01
    nearby = [(px, py) for px, py in scan if math.hypot(px-x, py-y) <= radius]
    if not nearby:
        return None
    hit = _arc(nearby, x, y, yaw, vx*PREDICT_SEC, vy*PREDICT_SEC, wz*PREDICT_SEC)
    if hit:
        return "motion", hit
    left = LOOKAHEAD
    for j in range(edge, len(path)-1):
        a, b = path[j:j+2]
        size, ux, uy = segment(a, b)
        start = along if j == edge else 0.
        advance = min(left, size-start)
        heading = math.atan2(uy, ux)
        sx, sy = a["x"]+start*ux, a["y"]+start*uy
        if j == edge:
            # Start at the measured pose, even while correcting a lateral offset.
            hit = _turn(nearby, x, y, yaw, heading)
            if hit:
                return "alignment", hit
            c, s = math.cos(heading), math.sin(heading)
            dx, dy = sx-x, sy-y
            hit = _arc(nearby, x, y, heading, dx*c+dy*s, -dx*s+dy*c, 0.)
            if hit:
                return "correction", hit
        hit = _hit(nearby, sx, sy, heading, forward=advance)
        if hit:
            return "straight", hit
        if advance < size-start:
            break
        # Through-guides turn toward the following leg. Only the final
        # destination requires the configured arrival yaw.
        if j+2 < len(path):
            nxt = path[j+2]
            target = math.atan2(nxt["y"]-b["y"], nxt["x"]-b["x"])
        else:
            target = b["yaw"]
        hit = _turn(nearby, b["x"], b["y"], heading, target)
        if hit:
            return "turn", hit
        left -= advance
        if left <= 0:
            break
    return None


class Tracker:
    """Progress is monotone and local to one edge, even on a crossing path."""
    def __init__(self, path):
        self.path = path
        self.edge = 0
        self.along = 0.
        self.last = None
        self.blocked = None

    def observe(self, pose, scan, passed, twist):
        a, b = self.path[self.edge:self.edge+2]
        length, ux, uy = segment(a, b)
        t = min(length, max(0., (pose["x"]-a["x"])*ux + (pose["y"]-a["y"])*uy))
        if (math.hypot(pose["x"]-a["x"]-t*ux, pose["y"]-a["y"]-t*uy) > .10
                or t < self.along - .10 or (self.last and distance(self.last, pose) > .12)):
            return "FIXED_PATH_DEVIATION"
        self.along, self.last = max(self.along, t), pose
        if len(scan) < 12 or not all(math.isfinite(x) and math.isfinite(y) for x, y in scan):
            return "SAFETY_SCAN_UNAVAILABLE"
        if (twist is None or not all(math.isfinite(v) for v in twist)
                or math.hypot(*twist[:2]) > 1. or abs(twist[2]) > 4.):
            return "SAFETY_ODOM_UNAVAILABLE"
        self.blocked = collision(self.path, self.edge, t, pose, scan, twist)
        if self.blocked:
            return "FIXED_PATH_BLOCKED"
        if self.edge < len(self.path)-2 and distance(pose, b) <= .075:
            passed()
            self.edge += 1
            self.along = 0.
        return ""

    def check(self, node, revision, passed):
        live = node.live(revision)
        if revision != live["revision"]:
            return "MAP_CHANGED"
        nav, pose = live["navigation"], live["pose"]
        if nav["localizationIssue"] or not pose or pose["ageSec"] > .5:
            return nav["localizationIssue"] or "LOCALIZATION_STALE"
        if nav["lifecycle"].get("controller_server") != "active":
            return "FIXED_CONTROLLER_UNAVAILABLE"
        with node.lock:
            scans = list(reversed(node.scans))
            twist = node.odom_twist
            if not node.odom_motion or not 0 <= time.monotonic()-node.odom_motion[0] < .35:
                return "SAFETY_ODOM_UNAVAILABLE"
            if any(active for name, active in node.nav_goals.items() if name != "follow_path"):
                return "NAVIGATION_CONFLICT"
        now_ns = node.get_clock().now().nanoseconds
        fresh = [(ts, msg) for ts, msg in scans if time.monotonic()-ts < .45 and
                 0 <= now_ns-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec < 450_000_000]
        issue = self.observe(pose, node.scan_points(fresh, full=True), passed, twist)
        if issue == "FIXED_PATH_BLOCKED":
            phase, (x, y) = self.blocked
            node.get_logger().warning(
                f"fixed_path_blocked phase={phase} edge={self.edge} hit=({x:.3f},{y:.3f}) "
                f"pose=({pose['x']:.3f},{pose['y']:.3f},{pose['yaw']:.3f}) twist={twist}")
        return issue

    def samples(self):
        for j in range(self.edge, len(self.path)-1):
            a, b = self.path[j:j+2]
            length, ux, uy = segment(a, b)
            start = self.along if j == self.edge else 0.
            count = max(1, math.ceil((length - start)/.025))
            for k in range(count):
                t = start + (length-start)*k/count
                yield dict(x=a["x"] + ux*t, y=a["y"] + uy*t, yaw=math.atan2(uy, ux))
        yield self.path[-1]
