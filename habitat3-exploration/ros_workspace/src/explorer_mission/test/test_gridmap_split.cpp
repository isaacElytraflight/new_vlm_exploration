#include <gtest/gtest.h>

#include <cmath>

#include "explorer_mission/discrete_navigator.hpp"
#include "explorer_mission/gridmap_split.hpp"

using explorer_mission::NavigationStep;
using explorer_mission::XY;

namespace
{

nav_msgs::msg::OccupancyGrid makeGrid(int w, int h, double res, double ox, double oy, int8_t fill)
{
  nav_msgs::msg::OccupancyGrid g;
  g.info.width = w;
  g.info.height = h;
  g.info.resolution = res;
  g.info.origin.position.x = ox;
  g.info.origin.position.y = oy;
  g.data.assign(static_cast<std::size_t>(w * h), fill);
  return g;
}

void setCell(nav_msgs::msg::OccupancyGrid & g, double x, double y, int8_t v)
{
  const int c = static_cast<int>(std::floor((x - g.info.origin.position.x) / g.info.resolution));
  const int r = static_cast<int>(std::floor((y - g.info.origin.position.y) / g.info.resolution));
  g.data[static_cast<std::size_t>(r) * g.info.width + c] = v;
}

int8_t getCell(const nav_msgs::msg::OccupancyGrid & g, double x, double y)
{
  const int c = static_cast<int>(std::floor((x - g.info.origin.position.x) / g.info.resolution));
  const int r = static_cast<int>(std::floor((y - g.info.origin.position.y) / g.info.resolution));
  return g.data[static_cast<std::size_t>(r) * g.info.width + c];
}

}  // namespace

TEST(GridmapSplit, LatticePosesFollowTurnsAndSteps)
{
  std::vector<NavigationStep> plan{
    {explorer_mission::DIR_FORWARD, 2},
    {explorer_mission::DIR_TURN_LEFT, 9},
    {explorer_mission::DIR_FORWARD, 1},
  };
  const auto poses = explorer_mission::latticePlanPoses(plan, 0.0, 0.0, 0.0, 0.25);
  ASSERT_EQ(poses.size(), 3u);
  EXPECT_NEAR(poses[1].x, 0.5, 1e-9);
  EXPECT_NEAR(poses[1].y, 0.0, 1e-9);
  EXPECT_NEAR(poses[2].x, 0.5, 1e-9);
  EXPECT_NEAR(poses[2].y, 0.25, 1e-9);
}

TEST(GridmapSplit, ThinWaypointsIsSparseAndKeepsGoal)
{
  std::vector<XY> poses;
  for (int i = 1; i <= 10; ++i) {
    poses.push_back(XY{0.25 * i, 0.0});
  }
  const auto wps = explorer_mission::thinWaypoints(poses, 1.0);
  // 2.5 m of path at 1 m spacing -> 1.0/2.0 plus the final 2.5.
  ASSERT_EQ(wps.size(), 3u);
  EXPECT_NEAR(wps.back().x, 2.5, 1e-9);
  EXPECT_LT(wps.size(), poses.size());
  EXPECT_TRUE(explorer_mission::thinWaypoints({}, 1.0).empty());
}

TEST(GridmapSplit, TruncateKeepsTurnsAndCapsTranslates)
{
  std::vector<NavigationStep> plan{
    {explorer_mission::DIR_TURN_LEFT, 3},
    {explorer_mission::DIR_FORWARD, 5},
    {explorer_mission::DIR_TURN_RIGHT, 2},
    {explorer_mission::DIR_FORWARD, 4},
  };
  const auto t = explorer_mission::truncatePlanTranslates(plan, 4);
  ASSERT_EQ(t.size(), 2u);
  EXPECT_EQ(t[0].direction, explorer_mission::DIR_TURN_LEFT);
  EXPECT_EQ(t[1].steps, 4u);
  const auto t2 = explorer_mission::truncatePlanTranslates(plan, 7);
  ASSERT_EQ(t2.size(), 4u);
  EXPECT_EQ(t2[3].steps, 2u);
  EXPECT_EQ(explorer_mission::truncatePlanTranslates(plan, 0).size(), plan.size());
}

TEST(GridmapSplit, LocalFreeClearsGlobalFalseBlockage)
{
  auto global = makeGrid(40, 40, 0.05, 0.0, 0.0, 0);
  setCell(global, 1.0, 1.0, 100);   // false blockage the local map no longer sees
  setCell(global, 0.3, 0.3, 100);   // outside local window: must survive
  auto local = makeGrid(20, 20, 0.05, 0.6, 0.6, -1);
  setCell(local, 1.0, 1.0, 0);
  setCell(local, 1.2, 1.2, 100);    // newly seen obstacle
  const auto merged = explorer_mission::overlayLocalOnGlobal(global, local);
  EXPECT_EQ(getCell(merged, 1.0, 1.0), 0);
  EXPECT_EQ(getCell(merged, 1.2, 1.2), 100);
  EXPECT_EQ(getCell(merged, 0.3, 0.3), 100);
  // Local unknown does not erase global knowledge.
  EXPECT_EQ(getCell(merged, 0.9, 0.9), 0);
}

TEST(GridmapSplit, NearestOccupied)
{
  auto g = makeGrid(40, 40, 0.05, 0.0, 0.0, 0);
  setCell(g, 1.025, 1.025, 100);
  EXPECT_NEAR(explorer_mission::nearestOccupiedM(g, 1.025, 1.025, 0.5), 0.0, 1e-9);
  EXPECT_NEAR(explorer_mission::nearestOccupiedM(g, 1.325, 1.025, 0.5), 0.30, 1e-6);
  EXPECT_NEAR(explorer_mission::nearestOccupiedM(g, 0.2, 0.2, 0.3), 0.3, 1e-9);
}

TEST(GridmapSplit, SafeRetreatPrefersRecentClearPoses)
{
  auto g = makeGrid(100, 100, 0.05, 0.0, 0.0, 0);
  // Wall at x = 4.0.
  for (int r = 0; r < 100; ++r) {
    setCell(g, 4.0, r * 0.05 + 0.01, 100);
  }
  std::vector<std::pair<double, double>> hist{
    {1.0, 1.0},   // old, clear
    {2.0, 1.0},   // clear
    {3.9, 1.0},   // hugging the wall -> rejected
    {4.3, 1.0},   // current-ish (too close)
  };
  explorer_mission::SafeRetreatParams p;
  p.min_clearance_m = 0.35;
  p.min_dist_m = 0.75;
  const auto c = explorer_mission::pickSafeRetreatTargets(hist, g, XY{4.3, 1.0}, p);
  ASSERT_EQ(c.size(), 2u);
  EXPECT_NEAR(c[0].x, 2.0, 1e-9);
  EXPECT_NEAR(c[1].x, 1.0, 1e-9);
}

TEST(GridmapSplit, LocalPlanSucceedsWhereGlobalPrudentFootprintFails)
{
  // 0.5 m wide corridor: blocked for a 0.30 m footprint, open for 0.12 m.
  auto g = makeGrid(80, 40, 0.05, 0.0, 0.0, 0);
  for (int c = 0; c < 80; ++c) {
    setCell(g, c * 0.05 + 0.01, 0.725, 100);
    setCell(g, c * 0.05 + 0.01, 1.275, 100);
  }
  explorer_mission::DiscreteNavConfig cfg;
  cfg.goal_tol_m = 0.3;
  cfg.robot_radius_m = 0.30;
  EXPECT_FALSE(explorer_mission::planOnOccupancy(g, 0.5, 1.0, 0.0, 3.5, 1.0, 0.0, cfg).ok);
  cfg.robot_radius_m = 0.12;
  EXPECT_TRUE(explorer_mission::planOnOccupancy(g, 0.5, 1.0, 0.0, 3.5, 1.0, 0.0, cfg).ok);
}
