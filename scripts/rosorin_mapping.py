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
        self.node = node
        self.single_goal = single_goal
        self.goal_cancellations = {}
        self.patrol_active = False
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
        config = self.root.parent / "navigation" / "selected.json"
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
        prefix = self.root.parent / "navigation" / asset_id / asset["name"]
        if base[2].endswith("/slam_base.launch.py"):
            profile_path = os.environ.get("ROSORIN_BRINGUP_PROFILE")
            profile = json.loads(Path(profile_path).read_text()) if profile_path else {}
            if (profile.get("HOST") != "/" or profile.get("MACHINE_TYPE") != "ROSOrin_Mecanum"
                    or self.node.count_publishers("/imu") != 1
                    or self.node.health()["topics"].get("/imu", {}).get("ageMs", 99999) > 2000):
                raise OperationError(409, "BASE_NOT_READY")
            nav = "/home/ubuntu/ros2_ws/src/navigation"
            return ["ros2", "launch", nav + "/launch/include/bringup.launch.py",
                    "map:=" + str(prefix.with_suffix(".yaml")),
                    "params_file:=" + nav + "/config/nav2_params.yaml", "use_teb:=true"]
        if self.node.count_publishers("/imu"):
            raise OperationError(409, "BASE_PARTIALLY_ACTIVE")
        return ["ros2", "launch", "navigation", "navigation.launch.py", "map:=" + str(prefix)]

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
        if not os.environ.get("ROSORIN_BRINGUP_PROFILE"):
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
            state = self.status()
            row = self.db.execute("SELECT id FROM operations WHERE operator=? ORDER BY updated DESC LIMIT 1",
                                  (operator,)).fetchone()
            state["patrolActive"] = self.patrol_active
            state["singleGoalEnabled"] = self.single_goal is not None and not self.patrol_active
            if self.single_goal:
                state["goalWindow"] = str(time.monotonic_ns())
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
        if kind not in ("MAP_STAGE", "MAP_START", "MAP_STOP", "MAP_SAVE", "MAP_LOAD", "NAV_STOP", "SET_INITIAL_POSE", "NAV_GOAL", "NAV_CANCEL") or not isinstance(params, dict):
            raise OperationError(422, "INVALID_OPERATION")
        fields = {"MAP_STAGE": {"mapAssetId"}, "MAP_LOAD": {"mapAssetId"}, "NAV_STOP": {"sessionId"}, "MAP_START": set(), "MAP_STOP": {"sessionId"}, "MAP_SAVE": {"sessionId", "name"}}
        pose_fields = {"x", "y", "yaw"} if kind in ("SET_INITIAL_POSE", "NAV_GOAL") else set()
        if kind == "MAP_LOAD" and "deploymentId" in params:
            if not isinstance(params["deploymentId"], str) or not re.fullmatch(r"deploy_[A-Za-z0-9_]{1,120}", params["deploymentId"]):
                raise OperationError(422, "INVALID_DEPLOYMENT_ID")
            fields["MAP_LOAD"].add("deploymentId")
        fields["SET_INITIAL_POSE"] = pose_fields | {"sessionId", "revision"}
        fields["NAV_GOAL"] = fields["SET_INITIAL_POSE"] | {"goalWindow"}
        fields["NAV_CANCEL"] = {"sessionId", "goalId"}
        if (set(params) != fields[kind]
                or any(not isinstance(params[k], str) for k in fields[kind] - pose_fields)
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
                self.db.execute("INSERT INTO operations(id,operator,body,state,updated) VALUES(?,?,?,'LINKED',?)",
                                (op_id, operator, encoded, time.time()))
                self.db.commit()
                return self.result(op_id, operator)
            if self.db.execute("SELECT 1 FROM operations WHERE state='RUNNING'").fetchone():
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
                    if self.db.execute("SELECT 1 FROM operations WHERE state='UNCONFIRMED' AND json_extract(body,'$.params.sessionId')=?",
                                       (params["sessionId"],)).fetchone():
                        raise OperationError(409, "GOAL_RESULT_UNKNOWN")
                    self.validate_goal(state, params)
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
                self.start_goal_worker(op_id, params)
            else:
                threading.Thread(target=self.run, args=(op_id, operator, kind, params), daemon=True).start()
            return self.result(op_id, operator)

    def validate_goal(self, state, params):
        window = params["goalWindow"]
        if (not re.fullmatch(r"[0-9]{1,20}", window)
                or not 0 <= time.monotonic_ns() - int(window) <= 10_000_000_000):
            raise OperationError(409, "GOAL_REQUEST_EXPIRED")
        self.validate_pose(state, params)
        if state.get("keepout") and not self.filter_ready(state["keepout"]):
            raise OperationError(409, "KEEPOUT_NOT_READY")
        live = self.node.live(self.node.map_revision)
        lifecycle = live["navigation"]["lifecycle"]
        if (not self.single_goal.link_ok() or not self.single_goal.client.server_is_ready()
                or not live["pose"] or not live["scan"] or not live["navigation"]["amclStamp"]
                or any(lifecycle.get(k) != "active" for k in ("controller_server", "bt_navigator"))):
            raise OperationError(409, "NAV_OR_LINK_UNAVAILABLE")

    def filter_ready(self, binding):
        from rosorin_keepout import filters_connected
        if not filters_connected(self.node, binding["topic"]):
            with self.node.lock:
                self.node.filter_applied = False
            return False
        return self.node.mask_matches(binding)

    def start_goal_worker(self, op_id, params, recover=False):
        cancellation = threading.Event()
        self.goal_cancellations[op_id] = cancellation
        threading.Thread(target=self.track_goal, args=(op_id, params, cancellation, recover), daemon=True).start()

    def track_goal(self, op_id, params, cancellation, recover):
        def update(state, reason):
            with self.lock:
                self.db.execute("UPDATE operations SET state=?,reason=?,updated=? WHERE id=?",
                                (state, reason, time.time(), op_id))
                if state != "RUNNING":
                    self.goal_cancellations.pop(op_id, None)
                self.db.commit()
        if not recover:
            try:
                with self.lock:
                    self.validate_goal(self.status(), params)
            except Exception as exc:
                update("FAILED", str(exc)[:240])
                return
        with self.lock:
            session = self.db.execute("SELECT binding FROM session WHERE id=?", (params["sessionId"],)).fetchone()
            binding = json.loads(session["binding"] or "null") if session else None
        try:
            state, reason = self.single_goal.execute(op_id, params, cancellation,
                                                     lambda value: update("RUNNING", value), recover,
                                                     (lambda: self.filter_ready(binding)) if binding else None)
            if state in ("SUCCEEDED", "CANCELED", "FAILED") and reason not in ("GOAL_REJECTED", "NAV_OR_LINK_UNAVAILABLE"):
                update("RUNNING", "WAITING_STOP_OBSERVATION")
                terminal = time.monotonic()
                for _ in range(50):
                    with self.node.lock:
                        since = self.node.odom_stationary_since
                        motion = self.node.odom_motion
                    if (since is not None and motion and time.monotonic() - motion[0] < 0.35
                            and motion[0] - max(terminal, since) >= 0.5):
                        break
                    time.sleep(0.1)
                else:
                    reason = (reason + " " if reason else "") + "STOP_UNCONFIRMED"
                    state = "UNCONFIRMED"
        except Exception as exc:
            state, reason = "UNCONFIRMED", str(exc)[:240]
        update(state, reason)

    def validate_pose(self, state, params):
        if state["mode"] != "MANAGED_NAVIGATION" or not state["ready"]:
            raise OperationError(409, "NOT_MANAGED_NAVIGATION")
        if state["sessionId"] != params["sessionId"]:
            raise OperationError(409, "SESSION_CHANGED")
        self.node.validate_initial_pose(params)

    def run(self, op_id, operator, kind, params):
        task, reason, status = "", "", "SUCCEEDED"
        try:
            folder = self.root / op_id
            folder.mkdir()
            if kind == "MAP_STAGE":
                from rosorin_stage_map import stage_map
                stage_map(self.root.parent / "navigation", params["mapAssetId"])
            elif kind == "SET_INITIAL_POSE":
                with self.lock:
                    self.validate_pose(self.status(), params)
                self.node.set_initial_pose(params)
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
                    from ylhb_mobile_bridge.platform_cloud_client import PlatformCloudClient
                    from ylhb_mobile_bridge.platform_store import DeploymentStore
                    store = DeploymentStore(Path(os.environ.get("ROSORIN_PATROL_STORE") or self.root / "deployments-cache"))
                    client = PlatformCloudClient(store, None, os.environ["ROSORIN_DEVICE_ID"], "",
                                                 token=Path(os.environ["ROSORIN_DEVICE_TOKEN_FILE"]).read_text().strip())
                    if not client.configured:
                        raise OperationError(409, "DEVICE_HTTPS_NOT_CONFIGURED")
                    client.download_deployment(params["deploymentId"])
                    deployment = store.deployment(params["deploymentId"])
                with self.lock:
                    if self.status()["mode"] != "IDLE":
                        raise RuntimeError("MODE_IN_USE")
                    command = self.navigation_command(params["mapAssetId"]) if kind == "MAP_LOAD" else self.launch_command()
                    launch_env = {**os.environ, "need_compile": "False"}
                    if command[2] in ("slam", "navigation"):
                        profile = json.loads(Path(os.environ["ROSORIN_BRINGUP_PROFILE"]).read_text())
                        for key in ("MACHINE_TYPE", "LIDAR_TYPE", "DEPTH_CAMERA_TYPE", "HOST", "MASTER"):
                            launch_env[key] = profile[key]
                    if deployment:
                        from rosorin_keepout import prepare
                        profile = json.loads(Path(os.environ["ROSORIN_BRINGUP_PROFILE"]).read_text())
                        if profile.get("HOST") != "/" or profile.get("MACHINE_TYPE") != "ROSOrin_Mecanum":
                            raise ValueError("KEEPOUT_PROFILE_UNSUPPORTED")
                        launch_env.update({k: profile[k] for k in ("MACHINE_TYPE", "HOST", "MASTER")})
                        command, binding = prepare(folder / "keepout", deployment, self.navigation_asset(True),
                                                   Path("/home/ubuntu/ros2_ws/src/navigation"), command)
                        binding["deploymentId"] = params["deploymentId"]
                    started = time.time()
                    with (folder / "slam.log").open("w") as log:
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
                    raise RuntimeError("MAP_NOT_READY")
            else:
                with self.lock:
                    row = self.db.execute("SELECT * FROM session WHERE id=? AND operator=?",
                                          (params["sessionId"], operator)).fetchone()
                    if not row or process_key(row["pid"]) != row["id"] or os.getpgid(row["pid"]) != row["pid"]:
                        raise RuntimeError("OWNER_CHANGED")
                    os.killpg(row["pid"], signal.SIGINT)
                # Vendor Nav2 launch can spend ten seconds in each shutdown stage.
                stop_deadline = time.monotonic() + (40 if kind == "NAV_STOP" else 10)
                while time.monotonic() < stop_deadline:
                    if not group_has_live_members(row["pid"]):
                        break
                    time.sleep(.25)
                else:
                    raise RuntimeError("STOP_NOT_CONFIRMED")
        except Exception as exc:
            status, reason = "FAILED", str(exc)[:240]
        with self.lock:
            self.db.execute("UPDATE operations SET state=?,reason=?,task=?,updated=? WHERE id=?",
                            (status, reason, task, time.time(), op_id))
            self.db.commit()
