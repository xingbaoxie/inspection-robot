"""Copy the deployed Point1 B tree inside MentorPi without running ROS launch."""
import ast
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

import yaml

SOURCE = Path("/home/ubuntu/shared/rosorin-original-20261216a/navigation-point1-b")
TARGET = Path("/home/ubuntu/shared/inspection-robot/navigation/point1-b")
REFERENCES = {
    "config/nav2_params.yaml": 2,
    "launch/include/bringup.launch.py": 1,
    "launch/include/navigation_base.launch.py": 1,
    "launch/include/localization.launch.py": 1,
}
UNCHANGED = {
    "config/nav2_controller_teb.yaml",
    "config/behavior_trees/navigate_without_backup.xml",
    "config/behavior_trees/navigate_to_pose_without_backup.xml",
    "lib/librosorin_route_check_bt_node.so",
}


def relocate(source, target):
    if target.exists() or target.is_symlink():
        raise FileExistsError(target)
    if source.is_symlink() or any(p.is_symlink() for p in source.rglob("*")):
        raise ValueError("Unexpected symlink in Point1 B")
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as directory:
        stage = Path(directory) / target.name
        shutil.copytree(source, stage, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        files = {p.relative_to(stage).as_posix() for p in stage.rglob("*") if p.is_file()}
        if files != UNCHANGED | REFERENCES.keys():
            raise ValueError(f"Unexpected inventory: {sorted(files)}")
        old, new = bytes(source), bytes(target)
        for name in sorted(files):
            path = stage / name
            data = (source / name).read_bytes()
            if data.count(old) != REFERENCES.get(name, 0):
                raise ValueError(f"Unexpected reference count in {name}")
            if name in REFERENCES:
                path.write_bytes(data.replace(old, new))
            if path.read_bytes().replace(new, old) != data:
                raise ValueError(f"Content mismatch in {name}")
            if path.suffix == ".py":
                ast.parse(path.read_text())
            elif path.suffix == ".yaml":
                yaml.safe_load(path.read_text())
            elif path.suffix == ".xml":
                ET.parse(path)
        stage.rename(target)


if __name__ == "__main__":
    relocate(SOURCE, TARGET)
