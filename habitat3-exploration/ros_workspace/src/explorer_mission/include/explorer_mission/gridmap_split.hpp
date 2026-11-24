#pragma once

// Global / local grid-map split for discrete lattice navigation.
//
// GLOBAL map: the persistent, add-only /grid_map (FREE never overwrites
// OCCUPIED) with the prudent footprint. Used for frontier detection and to
// produce a SPARSE list of waypoints toward the frontier goal.
//
// LOCAL map: /local_grid_map, a rolling window around the robot where the
// latest depth observation wins (free may clear old occupied cells). Used
// with a smaller footprint to compute the exact DiscreteMove steps between
// waypoints, replanned every few translate steps.
//
// RECOVERY: when the nav-fail policy says "stuck", the global planner plans
// on the global map overlaid with the local map (local observations win),
// with a deflated footprint, toward a recently visited well-clear pose, and
// hands those waypoints to the local planner.
//
// Everything here is pure (no ROS node state) so it can be unit tested.

#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "explorer_mission/discrete_navigator.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace explorer_mission
{

struct XY
{
  double x{0.0};
  double y{0.0};
};

/// Poses visited by executing `plan` from (cx, cy, cyaw_deg) on the lattice.
/// One entry per FORWARD/BACKWARD unit step (turns do not add poses).
std::vector<XY> latticePlanPoses(
  const std::vector<NavigationStep> & plan,
  double cx, double cy, double cyaw_deg,
  double step_m = STEP_M);

/// Sparse waypoints along `poses`: one every `spacing_m` of path length,
/// always including the final pose. The start pose is never included.
std::vector<XY> thinWaypoints(const std::vector<XY> & poses, double spacing_m);

/// Keep turns and at most `max_translate_steps` FORWARD/BACKWARD unit steps
/// from the front of `plan` (receding-horizon execution). 0 keeps everything.
std::vector<NavigationStep> truncatePlanTranslates(
  const std::vector<NavigationStep> & plan, int max_translate_steps);

/// Copy of `global` where every KNOWN cell of `local` (value >= 0) replaces
/// the global value. Local unknown (-1) leaves the global cell untouched.
/// Grids may have different origins/sizes; same resolution is assumed
/// (cells are matched by world coordinate of the global cell center).
nav_msgs::msg::OccupancyGrid overlayLocalOnGlobal(
  const nav_msgs::msg::OccupancyGrid & global,
  const nav_msgs::msg::OccupancyGrid & local);

/// Distance (m) from (x, y) to the nearest occupied cell within `max_r_m`.
/// Returns `max_r_m` when none is found inside the search square, and 0 when
/// the pose is off-grid or itself occupied.
double nearestOccupiedM(
  const nav_msgs::msg::OccupancyGrid & grid,
  double x, double y, double max_r_m, int8_t occupied_threshold = 50);

struct SafeRetreatParams
{
  double min_clearance_m{0.35};
  double min_dist_m{0.75};
  double max_dist_m{6.0};
  std::size_t max_candidates{3};
  /// Do not return two candidates closer than this to each other.
  double min_separation_m{0.5};
};

/// Known-safe retreat targets, newest first: poses from `history` (oldest
/// first, e.g. traversed lattice poses) with at least `min_clearance_m` to
/// the nearest occupied cell on `grid`, between `min_dist_m` and `max_dist_m`
/// from `current`.
std::vector<XY> pickSafeRetreatTargets(
  const std::vector<std::pair<double, double>> & history,
  const nav_msgs::msg::OccupancyGrid & grid,
  XY current,
  const SafeRetreatParams & params = {});

}  // namespace explorer_mission
