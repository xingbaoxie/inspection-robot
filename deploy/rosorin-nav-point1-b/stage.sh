#!/bin/bash
# Run in MentorPi as ubuntu. Prepare files only. No changes to running ROS nodes.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=/home/ubuntu/shared/rosorin-original-20261216a
obs=/home/ubuntu/shared/rosorin-observer
cd "$root"
test ! -e navigation-point1-b
sha256sum -c --quiet checksums
t=$(mktemp -d "$root/.point1b.XXXXXXXX")
trap 'rm -rf "$t"' EXIT
cd "$t"
mkdir navigation
cp -R "$root/navigation-point1-a/config" "$root/navigation-point1-a/launch" navigation/
rm -rf navigation/launch/include/__pycache__
cp "$obs/rosorin_mapping.py" .
sha256sum --quiet -c "$here/before.sha"
patch --batch -F0 -p1 < "$here/point1-b.patch"
sha256sum --quiet -c "$here/after.sha"
mkdir navigation/lib
install -m 755 "$here/librosorin_route_check_bt_node.so" navigation/lib/
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH="$PWD/navigation/lib:$LD_LIBRARY_PATH"
python3 - <<'PY'
import ast, ctypes, os, runpy, yaml
from pathlib import Path
from xml.etree import ElementTree
from rosorin_mapping import FACTORY_NAV
assert FACTORY_NAV == Path.cwd().parent / "navigation-point1-b"
for file in Path("navigation/launch/include").glob("*.py"):
    ast.parse(file.read_text())
    runpy.run_path(str(file))["generate_launch_description"]()
for file in Path("navigation/config").glob("*.yaml"):
    yaml.safe_load(file.read_text())
for file in Path("navigation/config/behavior_trees").glob("*.xml"):
    ElementTree.parse(file)
assert ctypes.CDLL("librosorin_route_check_bt_node.so").BT_RegisterNodesFromPlugin
PY
mv navigation "$root/navigation-point1-b"
install -m 644 rosorin_mapping.py "$root/rosorin_mapping.point1-b"
echo "Staged navigation-point1-b"
