// Guard the actual NavFn path, including replans, before sending it to FollowPath.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <nav_msgs/msg/path.hpp>
#include <cmath>
#include <cstdio>

namespace {
using Status = BT::NodeStatus;
using Path = nav_msgs::msg::Path;

Status check(BT::TreeNode & node)
{
  const auto path = node.getInput<Path>("path");
  // A planner failure without a path still follows the stock recovery branch.
  if (!path || path.value().poses.empty()) {
    return node.getInput<bool>("recovering").value() ? Status::SUCCESS : Status::FAILURE;
  }
  const auto & poses = path.value().poses;
  const auto & start = poses.front().pose.position;
  const auto & end = poses.back().pose.position;
  const double dx = end.x - start.x, dy = end.y - start.y;
  const double direct = std::hypot(dx, dy);
  double length = 0.0, alignment = 1.0;
  bool sampled = false;
  for (size_t i = 1; i < poses.size(); ++i) {
    const auto & a = poses[i - 1].pose.position;
    const auto & b = poses[i].pose.position;
    length += std::hypot(b.x - a.x, b.y - a.y);
    const double forward = b.x - start.x, lateral = b.y - start.y;
    const double distance = std::hypot(forward, lateral);
    if (!sampled && distance >= 0.30 && direct > 0.0) {
      alignment = (forward * dx + lateral * dy) / (direct * distance);
      sampled = true;
    }
  }
  if (!std::isfinite(length) || !std::isfinite(direct)) return Status::FAILURE;
  // Reject only a large detour departing away from the destination. This
  // compares path geometry, not robot yaw: legitimate turns remain possible.
  if (length > 2.5 * direct && length - direct > 2.0 && alignment < -0.25) {
    std::fprintf(stderr, "Rejected reverse detour: direct=%.2f path=%.2f alignment=%.2f\n",
                 direct, length, alignment);
    return Status::FAILURE;
  }
  return Status::SUCCESS;
}
}  // namespace

BT_REGISTER_NODES(factory)
{
  factory.registerSimpleCondition("CheckRouteDetour", check,
    {BT::InputPort<Path>("path"), BT::InputPort<bool>("recovering", false, "Recovery branch")});
}
