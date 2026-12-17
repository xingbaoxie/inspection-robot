#!/bin/bash
# Run inside MentorPi. Produces a private Nav2 BT plugin without starting ROS.
set -eu
cd "$(dirname "$0")"
prefix=/opt/ros/humble
includes=(-I"$prefix/include")
for pkg in nav_msgs geometry_msgs builtin_interfaces std_msgs rosidl_runtime_cpp rosidl_runtime_c rosidl_typesupport_interface rcutils; do
  includes+=(-I"$prefix/include/$pkg")
done
g++ -std=c++17 -O2 -fPIC -shared -DBT_PLUGIN_EXPORT "${includes[@]}" path_check.cpp \
  -L"$prefix/lib" -lbehaviortree_cpp_v3 -Wl,-z,defs -o librosorin_route_check_bt_node.so
