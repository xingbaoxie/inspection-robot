"""Persist and supervise ROSOrin mapping jobs, including ownership of the launch group."""
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import threading
import time
from uuid import UUID


FACTORY_NAV = Path("/home/ubuntu/shared/inspection-robot/navigation/point1-b")
FACTORY_BRINGUP = FACTORY_NAV / "launch/include/bringup.launch.py"

# Platform arrival checks are independent of Nav2 controller tolerances.
GOAL_DISTANCE_M = 0.10
GOAL_HEADING_RAD = 0.35


class OperationError(Exception):
    def __init__(self, status, reason):
        self.status = status
        super().__init__(reason)


def process_key(pid):
    stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    if stat[0] == "Z":
        raise ProcessLookupError(pid)
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    return f"{boot}:{pid}:{stat[19]}"


def group_has_live_members(pgid):
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    # A zombie keeps its process group visible to killpg until its parent reaps it.
    for path in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = path.read_text(errors="replace").rsplit(")", 1)[1].split()
        except (FileNotFoundError, ProcessLookupError):
            continue
        if int(fields[2]) == pgid and fields[0] not in ("Z", "X"):
            return True
    return False


class MappingOperations:
    def __init__(self, node, root, token, uploader, single_goal=None):
        from nav2_msgs.srv import ManageLifecycleNodes

        self.node = node
        self.shutdown_clients = {
            name: node.create_client(ManageLifecycleNodes, f"/{name}/manage_nodes")
            for name in ("lifecycle_manager_navigation", "lifecycle_manager_localization",
                         "rosorin_filter_lifecycle")
        }
        self.single_goal = single_goal
        if os.getenv("INSPECTION_ROBOT_NAV_EVALUATION") == "1":
            raise RuntimeError("Legacy observation-only environment is incompatible with Point1 B")
        self.goal_cancellations = {}
        self.patrol_active = False
        self.patrol = None
        self.localized = None
        self.plans = None
        if single_goal:
            from route_plan import RoutePlans
            self.plans = RoutePlans(self)
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.token = token
        self.uploader = uploader
        self.lock = threading.RLock()
        self.db = sqlite3.connect(self.root / "operations.sqlite", check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
          CREATE TABLE IF NOT EXISTS operations (
            id TEXT PRIMARY KEY, operator TEXT NOT NULL, body TEXT NOT NULL, state TEXT NOT NULL,
            reason TEXT NOT NULL DEFAULT '', task TEXT NOT NULL DEFAULT '', updated REAL NOT NULL);
          CREATE TABLE IF NOT EXISTS session (id TEXT PRIMARY KEY, pid INTEGER, operator TEXT);
        """)
        if "kind" not in {r["name"] for r in self.db.execute("PRAGMA table_info(session)")}:
            self.db.execute("ALTER TABLE session ADD COLUMN kind TEXT NOT NULL DEFAULT 'MAP_START'")
        if "binding" not in {r["name"] for r in self.db.execute("PRAGMA table_info(session)")}:
            self.db.execute("ALTER TABLE session ADD COLUMN binding TEXT")
        if "terminal" not in {r["name"] for r in self.db.execute("PRAGMA table_info(operations)")}:
            self.db.execute("ALTER TABLE operations ADD COLUMN terminal TEXT")
        interrupted = self.db.execute("SELECT * FROM operations WHERE state IN ('RUNNING','UNCONFIRMED')").fetchall()
        self.db.execute("UPDATE operations SET state='FAILED',reason='INTERRUPTED' WHERE state='RUNNING'")
        for row in interrupted:
            if json.loads(row["body"])["kind"] == "NAV_GOAL":
                self.db.execute("UPDATE operations SET state='UNCONFIRMED',reason='PROCESS_RESTARTED' WHERE id=?", (row["id"],))
        self.db.commit()
        if single_goal:
            for row in interrupted:
                request = json.loads(row["body"])
                if request["kind"] == "NAV_GOAL":
                    self.start_goal_worker(row["id"], request["params"], recover=True)

    def navigation_asset(self, verify=False):
        config = self.root.parent / "maps" / "selected.json"
        if not config.exists():
            return None
        asset = json.loads(config.read_text())
        asset.pop("siteId", None)
        if not re.fullmatch(r"map_[a-zA-Z0-9_]+", asset["assetId"]) or not re.fullmatch(r"[A-Za-z0-9_-]+", asset["name"]):
            raise OperationError(409, "INVALID_MAP_MANIFEST")
        if verify:
            for ext in ("yaml", "pgm"):
                filename = asset.get("image", asset["name"] + ".pgm") if ext == "pgm" else asset["name"] + ".yaml"
                if Path(filename).name != filename:
                    raise OperationError(409, "INVALID_MAP_MANIFEST")
                path = config.parent / asset["assetId"] / filename
                if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != asset[ext+"Sha256"]:
                    raise OperationError(409, "MAP_FILE_MISMATCH")
        return asset

    def auth(self, header):
        if not self.token or not hmac.compare_digest(header, "Bearer " + self.token):
            raise OperationError(401, "UNAUTHORIZED")

    def status(self):
        self.node.update_launches()
        launches = self.node.health()["launches"]
        owned = self.db.execute("SELECT * FROM session LIMIT 1").fetchone()
        if owned:
            try:
                if process_key(owned["pid"]) == owned["id"]:
                    navigation = owned["kind"] == "MAP_LOAD"
                    asset = self.navigation_asset() if navigation else None
                    return dict(sessionId=owned["id"], mode="MANAGED_NAVIGATION" if navigation else "MANAGED_MAPPING",
                                operator=owned["operator"], keepout=json.loads(owned["binding"] or "null"), ready=self.nav_loaded(asset) if navigation else self.ready())
            except (ProcessLookupError, FileNotFoundError):
                pass
        for launch in launches:
            if launch["mode"] == "厂商建图":
                try:
                    sid = process_key(launch["pid"])
                except (FileNotFoundError, ProcessLookupError):
                    continue
                return dict(sessionId=sid, mode="EXTERNAL_MAPPING", ready=self.ready())
        names = {name for name, _ in self.node.get_node_names_and_namespaces()}
        busy = launches or self.node.publisher_ids() or names.intersection(
            {"amcl", "bt_navigator", "controller_server", "slam_toolbox", "map_server"})
        return dict(sessionId="", mode="EXTERNAL" if busy else "IDLE", ready=False)

    def nav_loaded(self, asset):
        if not asset:
            return False
        with self.node.lock:
            return (self.node.grid_hash == asset["gridSha256"]
                    and self.node.nav_states.get("map_server") == "active")

    def navigation_command(self, asset_id):
        asset = self.navigation_asset(verify=True)
        if not asset or asset["assetId"] != asset_id:
            raise OperationError(409, "MAP_NOT_STAGED")
        base = self.launch_command()
        prefix = self.root.parent / "maps" / asset_id / asset["name"]
        if base[2].endswith("/slam_base.launch.py"):
            profile_path = os.environ.get("INSPECTION_ROBOT_BRINGUP_PROFILE")
            profile = json.loads(Path(profile_path).read_text()) if profile_path else {}
            if (profile.get("HOST") != "/" or profile.get("MACHINE_TYPE") != "ROSOrin_Mecanum"
                    or self.node.count_publishers("/imu") != 1
                    or self.node.health()["topics"].get("/imu", {}).get("ageMs", 99999) > 2000):
                raise OperationError(409, "BASE_NOT_READY")
            params = FACTORY_NAV / "config/nav2_params.yaml"
            if not all(p.is_file() for p in (FACTORY_BRINGUP, params,
                                              FACTORY_BRINGUP.with_name("navigation_base.launch.py"),
                                              FACTORY_BRINGUP.with_name("localization.launch.py"),
                                              FACTORY_NAV / "config/nav2_controller_teb.yaml",
                                              FACTORY_NAV / "lib/librosorin_route_check_bt_node.so",
                                              FACTORY_NAV / "config/behavior_trees/navigate_to_pose_without_backup.xml")):
                raise OperationError(409, "FACTORY_NAV_MISSING")
            return ["ros2", "launch", str(FACTORY_BRINGUP),
                    "map:=" + str(prefix.with_suffix(".yaml")),
                    "params_file:=" + str(params), "use_teb:=true", "use_sim_time:=false", "autostart:=true"]
        if self.node.count_publishers("/imu"):
            raise OperationError(409, "BASE_PARTIALLY_ACTIVE")
        # Never fall back to the installed stack or start a second set of drivers.
        raise OperationError(409, "BASE_NOT_READY")

    def launch_command(self):
        # Refuse to start a second driver when the former launch exited only partially.
        names = {name for name, _ in self.node.get_node_names_and_namespaces()}
        drivers = names.intersection({"LD19", "ros_robot_controller", "aurora930_node", "ekf_filter_node"})
        topics = self.node.health()["topics"]
        fresh = [topics.get(t, {}).get("ageMs", 99999) <= 2000 for t in ("/scan_raw", "/odom")]
        if all(fresh) and all(self.node.count_publishers(t) == 1 for t in ("/scan_raw", "/odom")):
            return ["ros2", "launch", "/home/ubuntu/ros2_ws/src/slam/launch/include/slam_base.launch.py"]
        if drivers or any(fresh) or self.node.count_publishers("/scan_raw") or self.node.count_publishers("/odom"):
            raise OperationError(409, "BASE_PARTIALLY_ACTIVE")
        if not os.environ.get("INSPECTION_ROBOT_BRINGUP_PROFILE"):
            raise OperationError(409, "BASE_NOT_READY")
        return ["ros2", "launch", "slam", "slam.launch.py", "enable_save:=false"]

    def ready(self):
        live = self.node.live("")
        publishers = self.node.publisher_ids()
        with self.node.lock:
            return bool(live["revision"] and live["pose"] and len(publishers) == 1
                        and self.node.map_publishers == publishers)

    def summary(self, operator):
        with self.lock:
            running = self.db.execute("SELECT json_extract(body,'$.kind') AS kind FROM operations "
                                      "WHERE state='RUNNING' LIMIT 1").fetchone()
            transition = {"MAP_START": "STARTING_MAPPING", "MAP_STOP": "STOPPING_MAPPING",
                          "NAV_STOP": "STOPPING_NAVIGATION"}.get(running["kind"]) if running else None
            state = dict(sessionId="", mode=transition, ready=False) if transition else self.status()
            row = self.db.execute("SELECT id FROM operations WHERE operator=? ORDER BY updated DESC LIMIT 1",
                                  (operator,)).fetchone()
            state["patrolActive"] = self.patrol_active
            state["operationBusy"] = bool(running or self.goal_cancellations or self.db.execute(
                "SELECT 1 FROM operations WHERE state='UNCONFIRMED' LIMIT 1").fetchone())
            state["autoPatrolPreparation"] = self.patrol is not None and self.single_goal is not None
            state["guidePointsSupported"] = self.patrol is not None
            state["fixedPathSupported"] = bool(self.patrol is not None and self.single_goal and self.single_goal.fixed_installed)
            state["fixedPathReady"] = bool(state["fixedPathSupported"] and self.single_goal.fixed_ready())
            state["patrolProgress"] = self.patrol.progress() if self.patrol else None
            state["patrolLocalized"] = not self.patrol_active and self.patrol_localized(state)
            with self.node.lock:
                motion = self.node.odom_motion
                since = self.node.odom_stationary_since
                state["stationary"] = bool(motion and motion[1] and since is not None
                                           and time.monotonic() - motion[0] < .35 and motion[0] - since >= .5)
                state["liveRevision"] = self.node.map_revision
            state["singleGoalEnabled"] = self.single_goal is not None and not self.patrol_active
            if self.single_goal:
                issue = self.single_goal.safety_issue()
                state["safety"] = dict(ready=not issue, reason=issue)
                state["goalWindow"] = str(time.monotonic_ns())
                if self.plans:
                    self.plans.describe(state)
            if state.get("keepout"):
                state["filterReady"] = self.filter_ready(state["keepout"])
            state["navigationMap"] = self.navigation_asset()
            state["lastOperation"] = self.result(row["id"], operator) if row else None
            return state

    def result(self, op_id, operator):
        with self.lock:
            row = self.db.execute("SELECT * FROM operations WHERE id=? AND operator=?", (op_id, operator)).fetchone()
            if not row:
                raise OperationError(404, "OPERATION_NOT_FOUND")
            request = json.loads(row["body"])
            state, reason, asset = row["state"], row["reason"], ""
            if row["task"]:
                upload = self.uploader.store.map_upload(row["task"])
                if upload:
                    asset = upload.get("map_asset_id", "")
                    state = "SUCCEEDED" if asset else upload["status"]
                    reason = upload.get("last_error", "")
            goal_id = op_id if request["kind"] == "NAV_GOAL" else request["params"].get("goalId")
            if request["kind"] == "NAV_CANCEL":
                goal = self.db.execute("SELECT state,reason FROM operations WHERE id=?", (goal_id,)).fetchone()
                state, reason = goal["state"], goal["reason"]
            return dict(opId=op_id, goalId=goal_id, kind=request["kind"], state=state, reason=reason, mapAssetId=asset,
                        savedLocally=bool(row["task"] or (self.root / op_id / "saved").exists()))

    def submit(self, op_id, operator, body, *, patrol=False):
        try:
            if str(UUID(op_id)) != op_id or UUID(op_id).int == 0:
                raise ValueError()
        except ValueError:
            raise OperationError(422, "INVALID_REQUEST_ID")
        if not operator or not isinstance(body, dict):
            raise OperationError(422, "INVALID_REQUEST")
        kind, params = body.get("kind"), body.get("params")
        if kind == "NAV_PREVIEW" and isinstance(params, dict):
            if patrol or not self.plans:
                raise OperationError(409, "PLANNER_NOT_READY")
            return self.plans.preview(op_id, operator, params)
        if kind not in ("MAP_STAGE", "MAP_START", "MAP_STOP", "MAP_SAVE", "MAP_LOAD", "NAV_STOP", "SET_INITIAL_POSE", "AUTO_LOCALIZE", "NAV_GOAL", "NAV_CANCEL") or not isinstance(params, dict):
            raise OperationError(422, "INVALID_OPERATION")
        fields = {"MAP_STAGE": {"mapAssetId"}, "MAP_LOAD": {"mapAssetId"}, "NAV_STOP": {"sessionId"}, "MAP_START": set(), "MAP_STOP": {"sessionId"}, "MAP_SAVE": {"sessionId", "name"}}
        pose_fields = {"x", "y", "yaw"} if kind in ("SET_INITIAL_POSE", "NAV_GOAL") else set()
        fields["AUTO_LOCALIZE"] = {"sessionId", "revision", "deploymentId"}
        if kind in ("AUTO_LOCALIZE", "MAP_LOAD") and "deploymentId" in params:
            if not isinstance(params["deploymentId"], str) or not re.fullmatch(r"deploy_[A-Za-z0-9_]{1,120}", params["deploymentId"]):
                raise OperationError(422, "INVALID_DEPLOYMENT_ID")
            fields["MAP_LOAD"].add("deploymentId")
        fields["SET_INITIAL_POSE"] = pose_fields | {"sessionId", "revision"}
        fields["NAV_GOAL"] = fields["SET_INITIAL_POSE"] | {"goalWindow"}
        # Only the frozen patrol document may supply a path, never HTTP callers.
        if patrol and kind == "NAV_GOAL" and "fixedPath" in params:
            fields["NAV_GOAL"].add("fixedPath")
        fields["NAV_CANCEL"] = {"sessionId", "goalId"}
        if (set(params) != fields[kind]
                or any(not isinstance(params[k], str) for k in fields[kind] - pose_fields - {"fixedPath"})
                or any(type(params[k]) not in (int, float) or abs(params[k]) > 1e9
                       or not math.isfinite(params[k]) for k in pose_fields)):
            raise OperationError(422, "INVALID_PARAMETERS")
        if kind == "MAP_SAVE" and not re.fullmatch(r"[\w-]{1,64}", params["name"], re.ASCII):
            raise OperationError(422, "INVALID_MAP_NAME")
        encoded = json.dumps(body, sort_keys=True)
        with self.lock:
            existing = self.db.execute("SELECT * FROM operations WHERE id=?", (op_id,)).fetchone()
            if existing:
                if existing["operator"] != operator or existing["body"] != encoded:
                    raise OperationError(409, "REQUEST_CONFLICT")
                if (kind == "MAP_SAVE" and existing["state"] == "FAILED" and not existing["task"]
                        and (self.root / op_id / "saved").exists()):
                    prefix = self.root / op_id / params["name"]
                    task = self.uploader.enqueue(prefix.with_suffix(".yaml"), prefix.with_suffix(".pgm"))["task_id"]
                    self.db.execute("UPDATE operations SET state='UPLOADING',task=?,reason='' WHERE id=?", (task, op_id))
                    self.db.commit()
                return self.result(op_id, operator)
            if self.plans and self.plans.pending and kind not in ("NAV_CANCEL", "NAV_STOP"):
                raise OperationError(409, "OPERATION_BUSY")
            if self.patrol_active and not patrol:
                raise OperationError(409, "PATROL_IN_PROGRESS")
            if kind == "NAV_CANCEL":
                target = self.db.execute("SELECT * FROM operations WHERE id=? AND operator=?",
                                         (params["goalId"], operator)).fetchone()
                if not target or json.loads(target["body"])["kind"] != "NAV_GOAL":
                    raise OperationError(404, "GOAL_NOT_FOUND")
                if json.loads(target["body"])["params"]["sessionId"] != params["sessionId"]:
                    raise OperationError(409, "SESSION_CHANGED")
                pending_cancel = self.goal_cancellations.get(params["goalId"])
                if pending_cancel:
                    pending_cancel.set()
                elif target["state"] == "UNCONFIRMED" and self.single_goal:
                    self.start_goal_worker(target["id"], json.loads(target["body"])["params"], recover=True)
                    self.goal_cancellations[target["id"]].set()
                self.db.execute("INSERT INTO operations(id,operator,body,state,updated) VALUES(?,?,?,'LINKED',?)",
                                (op_id, operator, encoded, time.time()))
                self.db.commit()
                return self.result(op_id, operator)
            if self.db.execute("SELECT 1 FROM operations WHERE state IN ('RUNNING','UNCONFIRMED')").fetchone():
                raise OperationError(409, "OPERATION_BUSY")
            state = self.status()
            if kind in ("MAP_STAGE", "MAP_START", "MAP_LOAD"):
                if state["mode"] != "IDLE":
                    raise OperationError(409, "MODE_IN_USE")
                if kind == "MAP_STAGE":
                    if not re.fullmatch(r"map_[A-Za-z0-9_]+", params["mapAssetId"]):
                        raise OperationError(422, "INVALID_MAP_ID")
                elif kind == "MAP_LOAD":
                    self.navigation_command(params["mapAssetId"])
                else:
                    self.launch_command()
            else:
                if not state["sessionId"] or state["sessionId"] != params["sessionId"]:
                    raise OperationError(409, "SESSION_CHANGED")
                if state.get("operator", operator) != operator:
                    raise OperationError(409, "OWNER_CONFLICT")
                if kind == "MAP_STOP" and state["mode"] != "MANAGED_MAPPING":
                    raise OperationError(409, "EXTERNAL_SESSION")
                if kind == "NAV_GOAL":
                    if self.single_goal is None:
                        raise OperationError(409, "SINGLE_GOAL_DISABLED")
                    self.validate_goal(state, params, manual=not patrol)
                if kind == "AUTO_LOCALIZE":
                    if not self.patrol or not self.single_goal or not state.get("ready") or state["mode"] != "MANAGED_NAVIGATION":
                        raise OperationError(409, "NOT_MANAGED_NAVIGATION")
                    if not self.single_goal.stationary() or self.single_goal.safety_issue():
                        raise OperationError(409, "ROBOT_NOT_STATIONARY")
                if kind == "SET_INITIAL_POSE":
                    self.validate_pose(state, params)
                if kind == "NAV_STOP" and state["mode"] != "MANAGED_NAVIGATION":
                    raise OperationError(409, "NOT_MANAGED_NAVIGATION")
                if kind == "MAP_SAVE" and state["mode"] not in ("MANAGED_MAPPING", "EXTERNAL_MAPPING"):
                    raise OperationError(409, "NOT_MAPPING")
                if kind == "MAP_SAVE" and not state["ready"]:
                    raise OperationError(409, "MAP_NOT_READY")
            self.db.execute("INSERT INTO operations(id,operator,body,state,updated) VALUES(?,?,?,'RUNNING',?)",
                            (op_id, operator, encoded, time.time()))
            self.db.commit()
            if kind == "NAV_GOAL":
                self.start_goal_worker(op_id, params, manual=not patrol)
            else:
                threading.Thread(target=self.run, args=(op_id, operator, kind, params), daemon=True).start()
            return self.result(op_id, operator)

    def validate_goal(self, state, params, manual=False):
        issue = self.single_goal.safety_issue()
        if issue:
            raise OperationError(409, issue)
        if not self.single_goal.stationary():
            raise OperationError(409, "ROBOT_NOT_STATIONARY")
        if "fixedPath" in params and (manual or not self.single_goal.fixed_ready()):
            raise OperationError(409, "FIXED_CONTROLLER_UNAVAILABLE")
        window = params["goalWindow"]
        if (not re.fullmatch(r"[0-9]{1,20}", window)
                or not 0 <= time.monotonic_ns() - int(window) <= 10_000_000_000):
            raise OperationError(409, "GOAL_REQUEST_EXPIRED")
        self.validate_pose(state, params)
        if state.get("keepout") and not self.filter_ready(state["keepout"]):
            raise OperationError(409, "KEEPOUT_NOT_READY")
        live = self.node.live(self.node.map_revision)
        if live["revision"] != params["revision"]:
            raise OperationError(409, "MAP_CHANGED")
        if live["navigation"]["localizationIssue"]:
            raise OperationError(409, live["navigation"]["localizationIssue"])
        lifecycle = live["navigation"]["lifecycle"]
        if (not self.single_goal.link_ok() or not self.single_goal.client.server_is_ready()
                or not live["pose"] or not live["scan"] or not live["navigation"]["amclStamp"]
                or any(lifecycle.get(k) != "active" for k in ("controller_server", "bt_navigator"))):
            raise OperationError(409, "NAV_OR_LINK_UNAVAILABLE")

    def filter_ready(self, binding):
        from keepout import filters_connected
        if not filters_connected(self.node, binding["topic"]):
            with self.node.lock:
                self.node.filter_applied = False
            return False
        return self.node.mask_matches(binding)

    def start_goal_worker(self, op_id, params, recover=False, manual=False):
        cancellation = threading.Event()
        self.goal_cancellations[op_id] = cancellation
        threading.Thread(target=self.track_goal, args=(op_id, params, cancellation, recover, manual), daemon=True).start()

    def check_arrival(self, op_id, params):
        issue = self.single_goal.safety_issue()
        if issue:
            return "FAILED", issue
        session = self.status()
        if (session.get("sessionId") != params["sessionId"] or not session.get("ready")
                or session.get("mode") != "MANAGED_NAVIGATION"):
            return "FAILED", "NAV_ARRIVAL_SESSION_CHANGED"
        if session.get("keepout") and not self.filter_ready(session["keepout"]):
            return "FAILED", "KEEPOUT_FILTER_LOST"
        live = self.node.live(params["revision"])
        pose = live["pose"]
        if (live["navigation"]["localizationIssue"] or live["revision"] != params["revision"] or not pose
                or not all(math.isfinite(pose[k]) for k in ("x", "y", "yaw"))):
            return "FAILED", "NAV_ARRIVAL_POSE_UNAVAILABLE"
        if not self.single_goal.stationary():
            return "FAILED", "NAV_ARRIVAL_NOT_STATIONARY"
        distance = math.hypot(pose["x"] - params["x"], pose["y"] - params["y"])
        yaw = pose["yaw"] - params["yaw"]
        heading = abs(math.atan2(math.sin(yaw), math.cos(yaw)))
        self.node.get_logger().info(
            f"goal_arrival id={op_id} target=({params['x']:.3f},{params['y']:.3f},{params['yaw']:.3f}) "
            f"pose=({pose['x']:.3f},{pose['y']:.3f},{pose['yaw']:.3f}) distance_m={distance:.3f} "
            f"heading_error_deg={math.degrees(heading):.1f}"
        )
        if distance > GOAL_DISTANCE_M or heading > GOAL_HEADING_RAD:
            return "FAILED", f"NAV_ARRIVAL_OUTSIDE_TOLERANCE:{distance:.3f},{math.degrees(heading):.1f}"
        return "SUCCEEDED", ""

    def track_goal(self, op_id, params, cancellation, recover, manual=False):
        def update(state, reason, *, terminal=None, pending=False):
            with self.lock:
                self.db.execute("UPDATE operations SET state=?,reason=?,updated=?,terminal=COALESCE(?,terminal) WHERE id=?",
                                (state, reason, time.time(), terminal, op_id))
                if state != "RUNNING" and not pending:
                    self.goal_cancellations.pop(op_id, None)
                self.db.commit()
        if not recover:
            try:
                with self.lock:
                    self.validate_goal(self.status(), params, manual=manual)
            except Exception as exc:
                update("FAILED", str(exc)[:240])
                return
        with self.lock:
            session = self.db.execute("SELECT binding FROM session WHERE id=?", (params["sessionId"],)).fetchone()
            binding = json.loads(session["binding"] or "null") if session else None
            stored = self.db.execute("SELECT terminal FROM operations WHERE id=?", (op_id,)).fetchone()["terminal"]

        def progress(value):
            update("UNCONFIRMED" if value == "GOAL_RESULT_UNKNOWN" else "RUNNING", value, pending=True)

        def passed():
            with self.lock:
                current = self.patrol.state
                if current.get("goal") != op_id or not self.patrol.active_guide(current):
                    raise ValueError("FIXED_GUIDE_ORDER")
                self.patrol.save({**current, "guide_index": current["guide_index"] + 1})

        try:
            if stored:
                # Nav2 may have discarded the result by restart. Never replay the motion.
                state, reason = json.loads(stored)
            else:
                state, reason = self.single_goal.execute(
                    op_id, params, cancellation, progress, recover,
                    (lambda: self.filter_ready(binding)) if binding else None, passed=passed)
            if state in ("SUCCEEDED", "CANCELED", "FAILED") and reason not in ("GOAL_REJECTED", "NAV_OR_LINK_UNAVAILABLE"):
                update("RUNNING", "WAITING_STOP_OBSERVATION", terminal=json.dumps([state, reason]))
                terminal = time.monotonic()
                timed_out = False
                while True:
                    if self.single_goal.stationary(terminal):
                        break
                    if not timed_out and time.monotonic() - terminal >= 5:
                        # Keep the operation and cancel handle alive until fresh stop evidence.
                        timed_out = True
                        update("UNCONFIRMED", "STOP_UNCONFIRMED", pending=True)
                    time.sleep(0.1)
                if recover or timed_out:
                    state, reason = "FAILED", (reason if reason.startswith("SAFETY_") else
                                               ("PROCESS_RESTARTED:" if recover else "STOP_CONFIRMATION_DELAYED:") + reason)
                elif state == "SUCCEEDED":
                    if cancellation.is_set():
                        state, reason = "CANCELED", "OPERATOR_CANCEL"
                    else:
                        with self.lock:
                            state, reason = self.check_arrival(op_id, params)
        except Exception as exc:
            state, reason = "UNCONFIRMED", str(exc)[:240]
        update(state, reason)

    def patrol_localized(self, state):
        if (not self.localized or not state.get("ready") or not self.single_goal
                or self.localized[:2] != (state["sessionId"], self.node.map_revision)):
            return False
        live = self.node.live(self.node.map_revision)
        nav = live["navigation"]
        if (not live["pose"] or nav["localizationIssue"] or not self.single_goal.link_ok()
                or not self.single_goal.client.server_is_ready()
                or any(nav["lifecycle"].get(k) != "active" for k in ("controller_server", "bt_navigator"))):
            return False
        matcher = self.localized[2]
        if matcher is None:  # Explicit manual calibration has already passed AMCL validation.
            return True
        try:
            return all(matcher.agrees(live["pose"], scan) for scan in self.node.stationary_scans())
        except (ValueError, RuntimeError):
            return False

    def fetch_deployment(self, deployment_id, asset_id=None):
        from inspection_robot_bridge.platform_cloud_client import PlatformCloudClient
        from inspection_robot_bridge.platform_store import DeploymentStore
        store = self.patrol.store if self.patrol else DeploymentStore(
            Path(os.environ.get("INSPECTION_ROBOT_PATROL_STORE") or self.root.parent / "deployments"))
        client = PlatformCloudClient(store, None, os.environ["INSPECTION_ROBOT_DEVICE_ID"], "",
                                     token=Path(os.environ["INSPECTION_ROBOT_DEVICE_TOKEN_FILE"]).read_text().strip())
        if not client.configured:
            raise OperationError(409, "DEVICE_CLOUD_NOT_CONFIGURED")
        selected = self.navigation_asset(verify=True)
        if not selected or (asset_id and selected["assetId"] != asset_id):
            raise OperationError(409, "MAP_NOT_STAGED")
        client.download_deployment(deployment_id,
                                   local_map=lambda manifest: self.deployment_map_files(selected, manifest))
        installed = store.deployment(deployment_id)
        if not installed:
            raise OperationError(409, "MISSING_DEPLOYMENT")
        return installed

    def match_start(self, params):
        from start_localization import StartMatcher
        if not self.patrol.store.deployment(params["deploymentId"]):
            self.fetch_deployment(params["deploymentId"])
        with self.lock:
            mode, doc = self.patrol.deployed_route(params["deploymentId"])
            if mode["sessionId"] != params["sessionId"]:
                raise RuntimeError("SESSION_CHANGED")
        deadline = time.monotonic() + 35
        while True:
            with self.node.lock:
                if params["revision"] != self.node.map_revision:
                    raise RuntimeError("MAP_CHANGED")
                grid = self.node.map_snapshot
                since = self.node.odom_stationary_since
                active = self.node.nav_states.get("amcl") == "active"
            # Navigation servers may be waiting on the first map -> odom transform.
            # Verify them after localization, before permitting START.
            if active and self.node.pose_client.service_is_ready():
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("AMCL_NOT_READY")
            time.sleep(.25)
        matcher = StartMatcher(grid)
        pose = matcher.estimate(doc["start_pose"]["pose"], self.node.stationary_scans())
        if (not self.single_goal.link_ok() or self.single_goal.safety_issue() or not self.single_goal.stationary()
                or since != self.node.odom_stationary_since):
            raise RuntimeError("STATIONARY_OR_LINK_LOST")
        return matcher, pose

    def validate_pose(self, state, params):
        if state["mode"] != "MANAGED_NAVIGATION" or not state["ready"]:
            raise OperationError(409, "NOT_MANAGED_NAVIGATION")
        if state["sessionId"] != params["sessionId"]:
            raise OperationError(409, "SESSION_CHANGED")
        self.node.validate_initial_pose(params)

    def saved_maps(self, asset_id):
        tasks = {row["task_id"] for row in self.uploader.store.map_uploads_for_cleanup()
                 if row.get("map_asset_id") == asset_id}
        if not tasks:
            return
        with self.lock:
            rows = self.db.execute("SELECT id, task, body FROM operations WHERE task != '' "
                                   "AND json_extract(body,'$.kind')='MAP_SAVE' ORDER BY updated DESC").fetchall()
        for row in rows:
            if row["task"] in tasks:
                name = json.loads(row["body"])["params"]["name"]
                prefix = self.root / row["id"] / name
                yield prefix.with_suffix(".yaml"), prefix.with_suffix(".pgm")

    def deployment_map_files(self, selected, manifest):
        from stage_map import matching_files

        if (manifest.get("mapAssetId") != selected["assetId"]
                or manifest.get("mapImageSha256") != selected["pgmSha256"]):
            raise OperationError(409, "KEEPOUT_VERSION_MISMATCH")
        image = selected.get("image", selected["name"] + ".pgm")
        if image != manifest.get("pgmName"):
            return None
        directory = self.root.parent / "maps" / selected["assetId"]
        files = matching_files((directory / (selected["name"] + ".yaml"), directory / image), selected)
        if not files:
            raise OperationError(409, "MAP_FILE_MISMATCH")
        return files

    def shutdown_navigation(self, pid, session_id, keepout):
        """Run on the operation worker. Only the observer executor services futures."""
        from nav2_msgs.srv import ManageLifecycleNodes

        log = self.node.get_logger()
        managers = ["lifecycle_manager_navigation", "lifecycle_manager_localization"]
        if keepout:
            managers.append("rosorin_filter_lifecycle")
        # These services are global. Do not address another launch or ambiguous servers.
        self.node.update_launches()
        if {item["pid"] for item in self.node.health()["launches"]} != {pid}:
            raise RuntimeError("AMBIGUOUS_LAUNCH")
        deadline = time.monotonic() + 7
        for name in managers:
            stage = time.monotonic()
            client = self.shutdown_clients[name]
            if (not client.wait_for_service(timeout_sec=.5)
                    or self.node.get_node_names_and_namespaces().count((name, "/")) != 1):
                raise RuntimeError(f"{name} unavailable or ambiguous")
            if process_key(pid) != session_id or os.getpgid(pid) != pid:
                raise RuntimeError("OWNER_CHANGED")
            if time.monotonic() >= deadline:
                raise RuntimeError(f"{name} shutdown budget exhausted")
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
            future = client.call_async(request)
            while not future.done():
                if time.monotonic() >= deadline:
                    client.remove_pending_request(future)
                    raise RuntimeError(f"{name} shutdown timeout")
                time.sleep(.025)
            if not future.result().success:
                raise RuntimeError(f"{name} shutdown rejected")
            log.info(f"nav_stop pid={pid} manager={name} acknowledged_s={time.monotonic()-stage:.3f}")

    def stop_session(self, session_id, operator, navigation, *, failed_load=False):
        started = time.monotonic()
        with self.lock:
            row = self.db.execute("SELECT * FROM session WHERE id=? AND operator=? AND kind=?",
                                  (session_id, operator, "MAP_LOAD" if navigation else "MAP_START")).fetchone()
            if not row or process_key(row["pid"]) != row["id"] or os.getpgid(row["pid"]) != row["pid"]:
                raise RuntimeError("OWNER_CHANGED")
            pid = row["pid"]
            if navigation and not failed_load:
                if self.patrol_active or self.goal_cancellations:
                    raise RuntimeError("OPERATION_BUSY")
                with self.node.lock:
                    motion = self.node.odom_motion
                    since = self.node.odom_stationary_since
                    if (any(self.node.nav_goals.values()) or not motion or not motion[1]
                            or since is None or motion[0] - since < .5
                            or not 0 <= time.monotonic() - motion[0] < .35):
                        raise RuntimeError("ROBOT_NOT_STATIONARY")

        # MAP_STOP and partial startup cleanup retain the original group signal.
        graceful = False
        log = self.node.get_logger()
        if navigation and not failed_load:
            try:
                self.shutdown_navigation(pid, session_id, bool(json.loads(row["binding"] or "null")))
                graceful = True
            except Exception as exc:
                log.warning(f"nav_stop pid={pid} fallback=group reason={exc}")
        if process_key(pid) != session_id or os.getpgid(pid) != pid:
            raise RuntimeError("OWNER_CHANGED")
        if graceful:
            # Launch forwards SIGINT to its children and handles escalation.
            os.kill(pid, signal.SIGINT)
        else:
            os.killpg(pid, signal.SIGINT)
        if navigation:
            log.info(f"nav_stop pid={pid} signal={'launch' if graceful else 'group'} elapsed_s={time.monotonic()-started:.3f}")
        stop_deadline = started + (40 if navigation else 10)
        stop_error = "STOP_NOT_CONFIRMED"
        exited = None
        while time.monotonic() < stop_deadline:
            if not group_has_live_members(pid):
                if exited is None:
                    exited = time.monotonic()
                    if navigation:
                        log.info(f"nav_stop pid={pid} group_gone_s={exited-started:.3f}")
                with self.lock:
                    if self.status()["mode"] == "IDLE":
                        if navigation:
                            now = time.monotonic()
                            log.info(f"nav_stop pid={pid} graph_wait_s={now-exited:.3f} total_s={now-started:.3f}")
                        return
                stop_error = "NAV_GRAPH_NOT_CLEARED" if navigation else "MAP_GRAPH_NOT_CLEARED"
            time.sleep(.25)
        raise RuntimeError(stop_error)

    def navigation_load_timeout(self, log_path):
        with self.node.lock:
            lifecycle = self.node.nav_states.get("map_server")
            grid_received = bool(self.node.grid_hash)
        if lifecycle == "active":
            return "NAV_MAP_GRID_MISMATCH" if grid_received else "NAV_MAP_GRID_MISSING"
        try:
            with log_path.open("rb") as log:
                log.seek(max(0, log_path.stat().st_size - 65536))
                if any(b"/_container/load_node (timeout)" in line for line in log):
                    return "NAV_COMPONENT_LOAD_TIMEOUT"
        except OSError:
            pass
        return "NAV_MAP_SERVER_NOT_ACTIVE"

    def run(self, op_id, operator, kind, params):
        task, reason, status = "", "", "SUCCEEDED"
        try:
            folder = self.root / op_id
            folder.mkdir()
            if kind == "MAP_STAGE":
                from stage_map import stage_map
                stage_map(self.root.parent / "maps", params["mapAssetId"],
                          saved_maps=self.saved_maps, log=self.node.get_logger().info)
            elif kind in ("SET_INITIAL_POSE", "AUTO_LOCALIZE"):
                with self.lock:
                    self.localized = None
                matcher = None
                if kind == "AUTO_LOCALIZE":
                    matcher, pose = self.match_start(params)
                    params = {**params, **pose}
                with self.lock:
                    self.validate_pose(self.status(), params)
                def checking_localization():
                    with self.lock:
                        self.db.execute("UPDATE operations SET reason=? WHERE id=?",
                                        ("CHECKING_LOCALIZATION", op_id))
                        self.db.commit()
                def session_current():
                    with self.lock:
                        row = self.db.execute("SELECT pid FROM session WHERE id=? AND kind='MAP_LOAD'",
                                              (params["sessionId"],)).fetchone()
                        latest = self.db.execute("SELECT id FROM operations WHERE json_extract(body,'$.kind') "
                                                 "IN ('SET_INITIAL_POSE','AUTO_LOCALIZE','NAV_STOP') ORDER BY rowid DESC LIMIT 1").fetchone()
                        if not row or not latest or latest["id"] != op_id or self.patrol_active:
                            return False
                        try:
                            return process_key(row["pid"]) == params["sessionId"]
                        except (FileNotFoundError, ProcessLookupError):
                            return False

                self.node.set_initial_pose(params, checking_localization, session_current)
                if matcher:
                    deadline = time.monotonic() + 15
                    while True:
                        with self.lock:
                            mode = self.status()
                            ready = (mode.get("ready") and self.single_goal.client.server_is_ready()
                                     and all(self.node.nav_states.get(k) == "active"
                                             for k in ("controller_server", "bt_navigator"))
                                     and (not mode.get("keepout") or self.filter_ready(mode["keepout"])))
                        if ready:
                            break
                        if not session_current() or time.monotonic() >= deadline:
                            raise RuntimeError("NAV_OR_FILTER_NOT_READY")
                        time.sleep(.25)
                with self.lock:
                    if not session_current():
                        raise RuntimeError("SESSION_CHANGED")
                    if matcher:
                        from start_localization import angle_delta
                        actual = self.node.live(params["revision"])["pose"]
                        if (not actual or math.hypot(actual["x"]-params["x"], actual["y"]-params["y"]) > .15
                                or abs(angle_delta(actual["yaw"], params["yaw"])) > .15
                                or not all(matcher.agrees(actual, s) for s in self.node.stationary_scans())):
                            raise RuntimeError("AMCL_START_MISMATCH")
                    self.localized = (params["sessionId"], params["revision"], matcher)
            elif kind == "MAP_SAVE":
                prefix = folder / params["name"]
                subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-t", "/map",
                                "-f", str(prefix), "--mode", "trinary", "--fmt", "pgm",
                                "--free", "0.196", "--occ", "0.65"], cwd=folder, check=True, timeout=25)
                with self.lock:
                    if self.status()["sessionId"] != params["sessionId"]:
                        raise RuntimeError("SESSION_CHANGED")
                (folder / "saved").touch()
                task = self.uploader.enqueue(prefix.with_suffix(".yaml"), prefix.with_suffix(".pgm"))["task_id"]
                status = "UPLOADING"
            elif kind in ("MAP_START", "MAP_LOAD"):
                deployment = None
                binding = None
                if kind == "MAP_LOAD" and params.get("deploymentId"):
                    deployment = self.fetch_deployment(params["deploymentId"], params["mapAssetId"])
                with self.lock:
                    if self.status()["mode"] != "IDLE":
                        raise RuntimeError("MODE_IN_USE")
                    command = self.navigation_command(params["mapAssetId"]) if kind == "MAP_LOAD" else self.launch_command()
                    launch_env = {**os.environ, "need_compile": "False"}
                    if command[2] in ("slam", str(FACTORY_BRINGUP)):
                        profile = json.loads(Path(os.environ["INSPECTION_ROBOT_BRINGUP_PROFILE"]).read_text())
                        for key in ("MACHINE_TYPE", "LIDAR_TYPE", "DEPTH_CAMERA_TYPE", "HOST", "MASTER"):
                            launch_env[key] = profile[key]
                    if deployment:
                        from keepout import prepare
                        profile = json.loads(Path(os.environ["INSPECTION_ROBOT_BRINGUP_PROFILE"]).read_text())
                        if profile.get("HOST") != "/" or profile.get("MACHINE_TYPE") != "ROSOrin_Mecanum":
                            raise ValueError("KEEPOUT_PROFILE_UNSUPPORTED")
                        launch_env.update({k: profile[k] for k in ("MACHINE_TYPE", "HOST", "MASTER")})
                        command, binding = prepare(folder / "keepout", deployment, self.navigation_asset(True),
                                                   FACTORY_NAV, command)
                        binding["deploymentId"] = params["deploymentId"]
                    elif kind == "MAP_LOAD":
                        from keepout import redirect_controller
                        command[2] = redirect_controller(folder / "navigation", FACTORY_NAV)
                    started = time.time()
                    log_path = folder / "slam.log"
                    with log_path.open("w") as log:
                        child = subprocess.Popen(command,
                            env=launch_env, start_new_session=True,
                            stdout=log, stderr=subprocess.STDOUT)
                    thread = threading.Thread(target=child.wait, daemon=True)
                    thread.start()
                    key = process_key(child.pid)
                    self.db.execute("DELETE FROM session")
                    self.db.execute("INSERT INTO session(id,pid,operator,kind,binding) VALUES(?,?,?,?,?)", (key, child.pid, operator, kind, json.dumps(binding)))
                    self.db.commit()
                for _ in range(100):
                    if child.poll() is not None:
                        raise RuntimeError("LAUNCH_EXITED")
                    if kind == "MAP_LOAD":
                        if self.nav_loaded(self.navigation_asset()):
                            break
                    elif self.ready() and self.node.map_stamp and self.node.map_stamp >= started:
                        break
                    time.sleep(.5)
                else:
                    if kind != "MAP_LOAD":
                        raise RuntimeError("MAP_NOT_READY")
                    failure = self.navigation_load_timeout(log_path)
                    try:
                        self.stop_session(key, operator, navigation=True, failed_load=True)
                    except (OSError, RuntimeError) as exc:
                        failure += f"; NAV_FAILURE_CLEANUP: {exc}"
                    raise RuntimeError(failure)
            else:
                self.stop_session(params["sessionId"], operator, navigation=(kind == "NAV_STOP"))
        except Exception as exc:
            status, reason = "FAILED", str(exc)[:240]
        with self.lock:
            self.db.execute("UPDATE operations SET state=?,reason=?,task=?,updated=? WHERE id=?",
                            (status, reason, task, time.time(), op_id))
            self.db.commit()
