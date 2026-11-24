#include "explorer_mission/gridmap_split.hpp"

#include <algorithm>
#include <cmath>

namespace explorer_mission
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

bool toCell(
  const nav_msgs::msg::OccupancyGrid & g, double x, double y, int * col, int * row)
{
  if (g.info.width == 0 || g.info.height == 0 || g.info.resolution <= 0.0) {
    return false;
  }
  const double res = g.info.resolution;
  const int c = static_cast<int>(std::floor((x - g.info.origin.position.x) / res));
  const int r = static_cast<int>(std::floor((y - g.info.origin.position.y) / res));
  if (c < 0 || r < 0 || c >= static_cast<int>(g.info.width) ||
    r >= static_cast<int>(g.info.height))
  {
    return false;
  }
  *col = c;
  *row = r;
  return true;
}

}  // namespace

std::vector<XY> latticePlanPoses(
  const std::vector<NavigationStep> & plan,
  double cx, double cy, double cyaw_deg, double step_m)
{
  std::vector<XY> out;
  double x = cx;
  double y = cy;
  // Mirror the lattice planner: yaw is snapped to TURN_DEG bins.
  double yaw = std::round(cyaw_deg / TURN_DEG) * TURN_DEG;
  for (const auto & s : plan) {
    for (uint32_t i = 0; i < s.steps; ++i) {
      switch (s.direction) {
        case DIR_TURN_LEFT:
          yaw += TURN_DEG;
          break;
        case DIR_TURN_RIGHT:
          yaw -= TURN_DEG;
          break;
        case DIR_FORWARD:
        case DIR_BACKWARD: {
            const double sgn = s.direction == DIR_FORWARD ? 1.0 : -1.0;
            x += sgn * step_m * std::cos(yaw * kPi / 180.0);
            y += sgn * step_m * std::sin(yaw * kPi / 180.0);
            out.push_back(XY{x, y});
            break;
          }
        default:
          break;
      }
    }
  }
  return out;
}

std::vector<XY> thinWaypoints(const std::vector<XY> & poses, double spacing_m)
{
  std::vector<XY> out;
  if (poses.empty()) {
    return out;
  }
  const double spacing = std::max(1e-3, spacing_m);
  double acc = 0.0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (i > 0) {
      acc += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    } else {
      acc += 0.0;
    }
    if (i + 1 == poses.size()) {
      out.push_back(poses[i]);
    } else if (acc + 1e-9 >= spacing) {
      out.push_back(poses[i]);
      acc = 0.0;
    }
  }
  return out;
}

std::vector<NavigationStep> truncatePlanTranslates(
  const std::vector<NavigationStep> & plan, int max_translate_steps)
{
  if (max_translate_steps <= 0) {
    return plan;
  }
  std::vector<NavigationStep> out;
  int budget = max_translate_steps;
  for (const auto & s : plan) {
    const bool translate = s.direction == DIR_FORWARD || s.direction == DIR_BACKWARD;
    if (!translate) {
      out.push_back(s);
      continue;
    }
    if (budget <= 0) {
      break;
    }
    NavigationStep t = s;
    t.steps = std::min<uint32_t>(s.steps, static_cast<uint32_t>(budget));
    budget -= static_cast<int>(t.steps);
    out.push_back(t);
    if (budget <= 0) {
      break;
    }
  }
  return out;
}

nav_msgs::msg::OccupancyGrid overlayLocalOnGlobal(
  const nav_msgs::msg::OccupancyGrid & global,
  const nav_msgs::msg::OccupancyGrid & local)
{
  nav_msgs::msg::OccupancyGrid out = global;
  if (local.data.empty() || global.data.empty() || global.info.resolution <= 0.0) {
    return out;
  }
  const double res = global.info.resolution;
  const int gw = static_cast<int>(global.info.width);
  const int gh = static_cast<int>(global.info.height);
  for (int r = 0; r < gh; ++r) {
    const double y = global.info.origin.position.y + (r + 0.5) * res;
    for (int c = 0; c < gw; ++c) {
      const double x = global.info.origin.position.x + (c + 0.5) * res;
      int lc = 0;
      int lr = 0;
      if (!toCell(local, x, y, &lc, &lr)) {
        continue;
      }
      const int8_t v = local.data[static_cast<std::size_t>(lr) * local.info.width + lc];
      if (v >= 0) {
        out.data[static_cast<std::size_t>(r) * gw + c] = v;
      }
    }
  }
  return out;
}

double nearestOccupiedM(
  const nav_msgs::msg::OccupancyGrid & grid,
  double x, double y, double max_r_m, int8_t occupied_threshold)
{
  int col = 0;
  int row = 0;
  if (!toCell(grid, x, y, &col, &row)) {
    return 0.0;
  }
  const double res = grid.info.resolution;
  const int reach = static_cast<int>(std::ceil(max_r_m / res));
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  double best = max_r_m;
  for (int dr = -reach; dr <= reach; ++dr) {
    for (int dc = -reach; dc <= reach; ++dc) {
      const int c = col + dc;
      const int r = row + dr;
      if (c < 0 || r < 0 || c >= w || r >= h) {
        continue;
      }
      const int8_t v = grid.data[static_cast<std::size_t>(r) * w + c];
      if (v >= occupied_threshold) {
        const double d = std::hypot(static_cast<double>(dc), static_cast<double>(dr)) * res;
        best = std::min(best, d);
      }
    }
  }
  return best;
}

std::vector<XY> pickSafeRetreatTargets(
  const std::vector<std::pair<double, double>> & history,
  const nav_msgs::msg::OccupancyGrid & grid,
  XY current,
  const SafeRetreatParams & params)
{
  std::vector<XY> out;
  for (auto it = history.rbegin(); it != history.rend(); ++it) {
    if (out.size() >= params.max_candidates) {
      break;
    }
    const XY p{it->first, it->second};
    const double d = std::hypot(p.x - current.x, p.y - current.y);
    if (d < params.min_dist_m || d > params.max_dist_m) {
      continue;
    }
    bool too_close = false;
    for (const auto & q : out) {
      if (std::hypot(p.x - q.x, p.y - q.y) < params.min_separation_m) {
        too_close = true;
        break;
      }
    }
    if (too_close) {
      continue;
    }
    const double clr = nearestOccupiedM(
      grid, p.x, p.y, params.min_clearance_m + grid.info.resolution);
    if (clr + 1e-9 < params.min_clearance_m) {
      continue;
    }
    out.push_back(p);
  }
  return out;
}

}  // namespace explorer_mission
