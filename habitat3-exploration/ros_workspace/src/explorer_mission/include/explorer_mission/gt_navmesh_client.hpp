#pragma once

#include <string>

namespace explorer_mission
{

struct NavmeshQueryResult
{
  bool ok{false};
  bool reachable{false};
  double geodesic_m{-1.0};
  std::string error;
};

/// Ask the Habitat engine whether the navmesh connects the robot's current
/// pose to an odom-frame goal. `robot_x/y` and `goal_x/y` are both in the
/// episode odom frame. Failure to reach the socket leaves `ok` false.
NavmeshQueryResult queryNavmeshOdom(
  const std::string & socket_path,
  double robot_x,
  double robot_y,
  double goal_x,
  double goal_y,
  int timeout_ms = 1500);

}  // namespace explorer_mission
