import copy
import hashlib
import json
import sys
import subprocess
from pathlib import Path

import pytest

from inspection_robot_bridge import patrol_route_store


get_route = patrol_route_store.get_route
load_route_file = patrol_route_store.load_route_file
validate_route_file = patrol_route_store.validate_route_file
FIXTURES = Path(__file__).resolve().parent / "fixtures"
TEST_ROUTE_PATH = FIXTURES / "patrol_routes.json"


def valid_route_data():
    return copy.deepcopy(load_route_file(str(TEST_ROUTE_PATH)))


def valid_v3_map():
    return {
        "yaml": "my_map.yaml",
        "image": "my_map.pgm",
        "resolution": 0.025,
        "origin": [-7.07, -13.3, 0.0],
        "width": 4,
        "height": 3,
        "image_sha256": "0" * 64,
    }


def valid_v3_route_data():
    data = valid_route_data()
    data["version"] = 3
    data["map"] = valid_v3_map()
    data["start_pose"]["frame_id"] = "map"
    data["start_pose"]["location"] = {"type": "map_pose", "frame_id": "map", **data["start_pose"]["pose"]}
    for target in data["targets"]:
        pose = target["pose"]
        target["location"] = {"type": "map_pose", "frame_id": "map", **pose}
    data["keepout_zones"] = []
    return data


def expect_validation_error(data, message_part):
    with pytest.raises(ValueError, match=message_part):
        validate_route_file(data)


def test_valid_v2_example_passes_and_expands_route():
    data = validate_route_file(valid_route_data())
    route_id = data["active_route_id"]

    route = get_route(data, route_id)
    targets = patrol_route_store.expand_route_targets(
        data,
        route_id,
    )

    assert route["id"] == route_id
    assert [target["id"] for target in targets] == [
        "target_001",
        "target_002",
    ]
    assert targets[0]["pose"] == data["targets"][0]["pose"]
    assert data["start_pose"]["publish_initial_pose"] is True


def test_valid_v3_optional_business_fields_are_preserved():
    data = valid_v3_route_data()
    data["site"] = {"id": "site_1", "name": "实训站"}
    data["areas"] = [{"id": "area_1", "name": "核心设备区"}]
    data["targets"][0]["aliases"] = ["巡检点一"]
    data["targets"][0]["area_id"] = "area_1"
    data["targets"][0]["inspection_items"] = ["设备外观"]
    data["routes"][0]["aliases"] = ["默认路线"]
    data["routes"][0]["description"] = "本地巡逻"

    normalized = validate_route_file(data)

    assert normalized["version"] == 3
    assert normalized["site"]["name"] == "实训站"
    assert normalized["areas"][0]["id"] == "area_1"
    assert normalized["targets"][0]["aliases"] == ["巡检点一"]
    assert normalized["targets"][0]["area_id"] == "area_1"
    assert normalized["targets"][0]["inspection_items"] == ["设备外观"]
    assert normalized["routes"][0]["aliases"] == ["默认路线"]
    assert normalized["routes"][0]["description"] == "本地巡逻"


def test_v3_location_map_pose_can_backfill_missing_pose():
    data = valid_v3_route_data()
    del data["targets"][0]["pose"]
    data["targets"][0]["location"] = {
        "type": "map_pose",
        "frame_id": "map",
        "x": 1.0,
        "y": 2.0,
        "yaw": 0.5,
    }

    normalized = validate_route_file(data)

    assert normalized["targets"][0]["pose"] == {"x": 1.0, "y": 2.0, "yaw": 0.5}


def test_v3_pose_and_location_mismatch_fails():
    data = valid_v3_route_data()
    data["targets"][0]["location"] = {
        "type": "map_pose",
        "frame_id": "map",
        "x": data["targets"][0]["pose"]["x"] + 0.01,
        "y": data["targets"][0]["pose"]["y"],
        "yaw": data["targets"][0]["pose"]["yaw"],
    }

    expect_validation_error(data, "pose and location disagree")


def test_v3_start_pose_location_mismatch_fails():
    data = valid_v3_route_data()
    data["start_pose"]["location"]["x"] += 0.01

    expect_validation_error(data, "start_pose.pose and location disagree")


def test_v3_requires_complete_map_identity_and_valid_keepout_polygon():
    data = valid_v3_route_data()
    data["map"].pop("image_sha256")
    expect_validation_error(data, "map.image_sha256")

    data = valid_v3_route_data()
    data["keepout_zones"] = [{
        "id": "keepout_001",
        "type": "hard_keepout",
        "enabled": True,
        "polygon": [
            {"x": 0.0, "y": 0.0},
            {"x": 1.0, "y": 1.0},
            {"x": 0.0, "y": 1.0},
            {"x": 1.0, "y": 0.0},
        ],
    }]
    expect_validation_error(data, "self-intersects")

    data = valid_v3_route_data()
    data["keepout_zones"] = [{
        "id": "keepout_001",
        "type": "hard_keepout",
        "enabled": True,
        "polygon": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0}, {"x": 2.0, "y": 0.0}],
    }]
    expect_validation_error(data, "area must not be zero")


def test_v3_keepout_requires_at_least_three_points():
    data = valid_v3_route_data()
    polygon = [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0}]
    data["keepout_zones"] = [{
        "id": "keepout_001",
        "type": "hard_keepout",
        "enabled": True,
        "polygon": polygon,
    }]
    expect_validation_error(data, "polygon must contain at least 3 points")

    polygon.append({"x": 0.0, "y": 1.0})
    assert validate_route_file(data)["keepout_zones"][0]["polygon"] == polygon


def test_v3_map_binding_rejects_changed_pgm(tmp_path):
    map_yaml = tmp_path / "my_map.yaml"
    map_pgm = tmp_path / "my_map.pgm"
    map_pgm.write_bytes(b"P5\n4 3\n255\n" + bytes([254]) * 12)
    map_yaml.write_text(
        "image: my_map.pgm\nresolution: 0.025\norigin: [-7.07, -13.3, 0]\n",
        encoding="utf-8",
    )
    data = valid_v3_route_data()
    data["map"]["image_sha256"] = hashlib.sha256(map_pgm.read_bytes()).hexdigest()

    patrol_route_store.validate_route_map_binding(data, map_yaml)

    map_pgm.write_bytes(b"P5\n4 3\n255\n" + bytes([0]) * 12)
    with pytest.raises(ValueError, match="当前巡逻标注不属于"):
        patrol_route_store.validate_route_map_binding(data, map_yaml)


def test_v3_route_safety_keeps_start_safe_and_marks_nearby_target(tmp_path):
    root = Path(__file__).resolve().parents[3]
    maps_dir = FIXTURES / "maps"
    route = json.loads((maps_dir / "route_patrol_001.json").read_text())
    point = route["targets"][0]["pose"]
    # Put a small zone just outside the padded forward edge of this test vehicle.
    x, y = point["x"] + 0.37, point["y"]
    route["keepout_zones"] = [{"id": "keepout_001", "type": "hard_keepout", "enabled": True,
                              "polygon": [{"x": x+dx, "y": y+dy} for dx, dy in
                                          [(0, -0.03), (0.04, -0.03), (0.04, 0.03), (0, 0.03)]]}]
    path = tmp_path / "near-zone.json"
    path.write_text(json.dumps(route))
    nav2_params = tmp_path / "nav2-test.yaml"
    nav2_params.write_text(
        """global_costmap:
  global_costmap:
    ros__parameters:
      footprint: "[[0.1865, 0.0], [0.0, 0.17], [-0.22, 0.16], [-0.22, -0.16], [0.0, -0.17]]"
      footprint_padding: 0.01
controller_server:
  ros__parameters:
    goal_checker:
      xy_goal_tolerance: 0.08
""",
        encoding="utf-8",
    )
    result = subprocess.run(
        [
            sys.executable, "tools/validate_route_safety.py",
            "--map", str(maps_dir / "my_map.yaml"),
            "--route", str(path), "--report",
            "--nav2-params", str(nav2_params),
            "--warn-distance", "0.20",
        ],
        cwd=root,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )

    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["targets"]["target_001"]["validation_status"] == "warning"
    assert not report["failures"]


def test_load_route_file_reads_and_validates_json():
    loaded = load_route_file(str(TEST_ROUTE_PATH))

    assert loaded["active_route_id"] == loaded["routes"][0]["id"]


def test_missing_start_pose_fails():
    data = valid_route_data()
    del data["start_pose"]

    expect_validation_error(data, "start_pose")


@pytest.mark.parametrize(
    "pose",
    [
        {"x": 1.0, "y": 2.0},
        {"x": "1", "y": 2.0, "yaw": 0.0},
        {"x": True, "y": 2.0, "yaw": 0.0},
    ],
)
def test_invalid_start_pose_fails(pose):
    data = valid_route_data()
    data["start_pose"]["pose"] = pose

    expect_validation_error(data, "start_pose.pose")


def test_duplicate_target_id_fails():
    data = valid_route_data()
    data["targets"].append(copy.deepcopy(data["targets"][0]))

    expect_validation_error(data, "duplicate target id")


def test_route_referencing_missing_target_fails():
    data = valid_route_data()
    data["routes"][0]["target_ids"].append("missing_target")

    expect_validation_error(data, "unknown target")


def test_non_map_frame_fails():
    data = valid_route_data()
    data["frame_id"] = "odom"

    expect_validation_error(data, "frame_id")


def test_boolean_version_fails():
    data = valid_route_data()
    data["version"] = True

    expect_validation_error(data, "version")


@pytest.mark.parametrize(
    "pose",
    [
        {"x": 1.0, "y": 2.0},
        {"x": "1", "y": 2.0, "yaw": 0.0},
        {"x": True, "y": 2.0, "yaw": 0.0},
    ],
)
def test_invalid_target_pose_fails(pose):
    data = valid_route_data()
    data["targets"][0]["pose"] = pose

    expect_validation_error(data, "targets")


def test_negative_task_duration_fails():
    data = valid_route_data()
    data["targets"][0]["task_duration_sec"] = -0.1

    expect_validation_error(data, "task_duration_sec")


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("enabled", "yes"),
        ("wait_sec", -0.1),
        ("max_cycles", -1),
        ("max_cycles", True),
    ],
)
def test_invalid_loop_configuration_fails(field, value):
    data = valid_route_data()
    data["routes"][0]["loop"][field] = value

    expect_validation_error(data, f"loop.{field}")


def test_return_to_start_requires_start_pose():
    data = valid_route_data()
    del data["start_pose"]

    expect_validation_error(data, "start_pose")


def test_invalid_failure_policy_fails():
    data = valid_route_data()
    data["routes"][0]["failure_policy"] = "continue"

    expect_validation_error(data, "failure_policy")


def test_schedule_referencing_missing_route_fails():
    data = valid_route_data()
    data["schedules"][0]["route_id"] = "missing_route"

    expect_validation_error(data, "unknown route")


@pytest.mark.parametrize(
    "start_pose",
    [
        {
            "name": "起点",
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "publish_initial_pose": "yes",
            "covariance": {"x": 0.25, "y": 0.25, "yaw": 0.0685},
        },
        {
            "name": "起点",
            "pose": {"x": 0.0, "y": 0.0, "yaw": False},
            "publish_initial_pose": True,
            "covariance": {"x": 0.25, "y": 0.25, "yaw": 0.0685},
        },
        {
            "name": "起点",
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "publish_initial_pose": True,
            "covariance": {"x": -0.1, "y": 0.25, "yaw": 0.0685},
        },
    ],
)
def test_invalid_start_pose_configuration_fails(start_pose):
    data = valid_route_data()
    data["start_pose"] = start_pose

    expect_validation_error(data, "start_pose")
