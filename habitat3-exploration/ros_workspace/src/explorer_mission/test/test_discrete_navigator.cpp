#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "explorer_mission/discrete_navigator.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace
{

nav_msgs::msg::OccupancyGrid makeEmptyGrid(
  int w, int h, double res = 0.05, double origin_x = -5.0, double origin_y = -5.0)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = static_cast<uint32_t>(w);
  grid.info.height = static_cast<uint32_t>(h);
  grid.info.resolution = res;
  grid.info.origin.position.x = origin_x;
  grid.info.origin.position.y = origin_y;
  grid.data.assign(static_cast<size_t>(w * h), 0);
  return grid;
}

void setOcc(nav_msgs::msg::OccupancyGrid & grid, int col, int row, int8_t v = 100)
{
  grid.data[static_cast<size_t>(row) * grid.info.width + static_cast<size_t>(col)] = v;
}

void paintWallVertical(
  nav_msgs::msg::OccupancyGrid & grid, int col, int row0, int row1)
{
  for (int r = row0; r <= row1; ++r) {
    setOcc(grid, col, r);
  }
}

}  // namespace

TEST(DiscreteNavigatorHarness, RunnerExecutesAssertions)
{
  EXPECT_EQ(1 + 1, 2);
}

TEST(DiscreteNavigatorHarness, IntentionalFailureIsDetectable_NegativeControl)
{
  EXPECT_FALSE(1 == 2);
}

TEST(DiscreteNavigator, PlanToPoseTurnsThenMoves)
{
  const auto plan = explorer_mission::planToPose(0.0, 0.0, 0.0, 1.0, 0.0, 0.0);
  ASSERT_FALSE(plan.empty());
  bool has_forward = false;
  for (const auto & step : plan) {
    if (step.direction == explorer_mission::DIR_FORWARD && step.steps > 0) {
      has_forward = true;
    }
  }
  EXPECT_TRUE(has_forward);
}

TEST(DiscreteNavigator, ShortestTurnWraps)
{
  const double turn = explorer_mission::shortestTurnDeg(170.0, -170.0);
  EXPECT_NEAR(turn, 20.0, 1e-6);
}

TEST(DiscreteNavigator, StepConstants)
{
  EXPECT_DOUBLE_EQ(explorer_mission::STEP_M, 0.25);
  EXPECT_DOUBLE_EQ(explorer_mission::TURN_DEG, 10.0);
}

TEST(DiscreteNavigator, CompactMergesRuns_Positive)
{
  const auto plan = explorer_mission::compactDiscreteActions(
    {explorer_mission::DIR_TURN_LEFT, explorer_mission::DIR_TURN_LEFT,
      explorer_mission::DIR_FORWARD, explorer_mission::DIR_FORWARD,
      explorer_mission::DIR_FORWARD});
  ASSERT_EQ(plan.size(), 2u);
  EXPECT_EQ(plan[0].direction, explorer_mission::DIR_TURN_LEFT);
  EXPECT_EQ(plan[0].steps, 2u);
  EXPECT_EQ(plan[1].direction, explorer_mission::DIR_FORWARD);
  EXPECT_EQ(plan[1].steps, 3u);
}

TEST(DiscreteNavigator, LatticeOpenMapReachesGoal_Positive)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.15;
  cfg.goal_tol_m = 0.35;
  const auto plan = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_TRUE(plan.ok);
  ASSERT_FALSE(plan.steps.empty());
  bool has_forward = false;
  for (const auto & s : plan.steps) {
    if (s.direction == explorer_mission::DIR_FORWARD) {
      has_forward = true;
    }
  }
  EXPECT_TRUE(has_forward);
}

TEST(DiscreteNavigator, LatticeGoesAroundWall_Positive)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  // Wall at x≈0.5m blocking straight line from (0,0) to (1.5,0).
  // col = floor((0.5 - (-5)) / 0.05) = floor(5.5/0.05) = 110
  paintWallVertical(grid, 110, 80, 120);
  paintWallVertical(grid, 111, 80, 120);
  paintWallVertical(grid, 112, 80, 120);

  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.15;
  cfg.goal_tol_m = 0.40;
  cfg.max_expansions = 400000;
  const auto plan = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_TRUE(plan.ok) << "expansions=" << plan.expansions;
  EXPECT_FALSE(plan.steps.empty());
}

TEST(DiscreteNavigator, LatticeBlockedCorridorUnreachable_Negative)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  // Seal a vertical wall across the whole map so goal is unreachable.
  for (int r = 0; r < 200; ++r) {
    setOcc(grid, 110, r);
    setOcc(grid, 111, r);
  }
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.15;
  cfg.goal_tol_m = 0.35;
  cfg.max_expansions = 100000;
  const auto plan = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_FALSE(plan.ok);
  EXPECT_TRUE(plan.steps.empty());
}

void paintDoor(
  nav_msgs::msg::OccupancyGrid & grid, int col0, int col1, int gap0, int gap1)
{
  const int h = static_cast<int>(grid.info.height);
  for (int c = col0; c <= col1; ++c) {
    for (int r = 0; r < h; ++r) {
      if (r >= gap0 && r <= gap1) {
        continue;
      }
      setOcc(grid, c, r);
    }
  }
}

TEST(DiscreteNavigator, OptimisticRadiusPassesNarrowGap_Positive)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  // 5-cell doorway (0.25 m). Footprint 0.22 m (5-cell inflate) does not fit;
  // 0.10 m (2-cell inflate) does. y=0 is row 100.
  paintDoor(grid, 109, 112, 98, 102);
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.22;
  cfg.goal_tol_m = 0.30;
  cfg.max_expansions = 250000;
  const auto blocked = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_FALSE(blocked.ok);

  explorer_mission::AntistuckPlanOptions opt;
  opt.use_optimistic = true;
  opt.optimistic_radius_m = 0.10;
  const auto plan = explorer_mission::planWithFallbacks(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, cfg, opt);
  EXPECT_TRUE(plan.ok) << "expansions=" << plan.expansions;
}

TEST(DiscreteNavigator, OptimisticDisabledStaysBlocked_Negative)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  paintDoor(grid, 109, 112, 98, 102);
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.22;
  cfg.goal_tol_m = 0.30;
  cfg.max_expansions = 120000;
  explorer_mission::AntistuckPlanOptions opt;
  const auto plan = explorer_mission::planWithFallbacks(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, cfg, opt);
  EXPECT_FALSE(plan.ok);
}

TEST(DiscreteNavigator, GoalRelaxationAcceptsNearbyFreeCell_Positive)
{
  auto grid = makeEmptyGrid(120, 80, 0.05, -1.0, -1.0);
  // Occupied from x=0.9 m out. Nearest standable cell is ~0.65 m from the goal,
  // outside 0.25 m and inside 0.75 m.
  const int wall_col = static_cast<int>(std::floor((0.9 - (-1.0)) / 0.05));
  for (int c = wall_col; c < 120; ++c) {
    for (int r = 0; r < 80; ++r) {
      setOcc(grid, c, r);
    }
  }
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.05;
  cfg.goal_tol_m = 0.25;
  cfg.max_expansions = 150000;
  const auto tight = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_FALSE(tight.ok);

  explorer_mission::AntistuckPlanOptions opt;
  opt.relax_goal = true;
  const auto relaxed = explorer_mission::planWithFallbacks(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, cfg, opt);
  EXPECT_TRUE(relaxed.ok);
}

TEST(DiscreteNavigator, TraversedCellStampedFree_Positive)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  for (int r = 0; r < 200; ++r) {
    setOcc(grid, 110, r);
    setOcc(grid, 111, r);
  }
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.15;
  cfg.goal_tol_m = 0.35;
  cfg.max_expansions = 80000;
  const auto blocked = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, 0.0, cfg);
  EXPECT_FALSE(blocked.ok);

  explorer_mission::AntistuckPlanOptions opt;
  opt.stamp_traversed_free = true;
  const double res = grid.info.resolution;
  const double origin_x = grid.info.origin.position.x;
  const double origin_y = grid.info.origin.position.y;
  for (int col : {110, 111}) {
    for (int row = 0; row < 200; ++row) {
      const double x = origin_x + (static_cast<double>(col) + 0.5) * res;
      const double y = origin_y + (static_cast<double>(row) + 0.5) * res;
      opt.traversed_xy.push_back({x, y});
    }
  }
  const auto cleared = explorer_mission::planWithFallbacks(
    grid, 0.0, 0.0, 0.0, 1.5, 0.0, cfg, opt);
  EXPECT_TRUE(cleared.ok);
}

TEST(DiscreteNavigator, UnknownPenaltyStillTraversable_Positive)
{
  auto grid = makeEmptyGrid(80, 80, 0.05, -1.0, -1.0);
  std::fill(grid.data.begin(), grid.data.end(), static_cast<int8_t>(-1));
  const int sc = static_cast<int>(std::floor((0.0 - (-1.0)) / 0.05));
  const int sr = static_cast<int>(std::floor((0.0 - (-1.0)) / 0.05));
  const int gc = static_cast<int>(std::floor((1.0 - (-1.0)) / 0.05));
  const int gr = sr;
  grid.data[static_cast<size_t>(sr) * grid.info.width + static_cast<size_t>(sc)] = 0;
  grid.data[static_cast<size_t>(gr) * grid.info.width + static_cast<size_t>(gc)] = 0;
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.05;
  cfg.goal_tol_m = 0.30;
  cfg.allow_unknown = true;
  cfg.unknown_step_cost = 4.0;
  const auto plan = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, cfg);
  EXPECT_TRUE(plan.ok);
}

TEST(DiscreteNavigator, UnknownAsObstacleFails_Negative)
{
  auto grid = makeEmptyGrid(80, 80, 0.05, -1.0, -1.0);
  std::fill(grid.data.begin(), grid.data.end(), static_cast<int8_t>(-1));
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.0;
  cfg.goal_tol_m = 0.30;
  cfg.allow_unknown = false;
  const auto plan = explorer_mission::planOnOccupancy(
    grid, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, cfg);
  EXPECT_FALSE(plan.ok);
}

TEST(DiscreteNavigator, PathExistsMatchesPlan_Positive)
{
  auto grid = makeEmptyGrid(200, 200, 0.05, -5.0, -5.0);
  explorer_mission::DiscreteNavConfig cfg;
  cfg.robot_radius_m = 0.15;
  EXPECT_TRUE(explorer_mission::discretePathExists(
    grid, 0.0, 0.0, 0.0, 1.0, 0.0, cfg));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
