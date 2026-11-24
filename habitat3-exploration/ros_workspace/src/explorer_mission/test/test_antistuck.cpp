#include <gtest/gtest.h>

#include <stdexcept>

#include "explorer_mission/antistuck.hpp"

using namespace explorer_mission;

TEST(AntistuckHarness, RunnerExecutesAssertions)
{
  EXPECT_EQ(1 + 1, 2);
}

TEST(AntistuckHarness, IntentionalFailureIsDetectable_NegativeControl)
{
  EXPECT_THROW(
    ([]() {throw std::runtime_error("intentional");})(),
    std::runtime_error);
}

TEST(TimedBlacklist, PermanentWhenReadmitDisabled_Positive)
{
  TimedBlacklistEntry entry;
  entry.id = 7;
  entry.x = 1.f;
  entry.y = 2.f;
  const auto ev = admitBlacklist(entry, 10, 99, BlacklistConfig{0, 3});
  ASSERT_TRUE(ev.has_value());
  EXPECT_TRUE(entry.permanent);
  EXPECT_TRUE(entry.active);
  EXPECT_EQ(ev->reason, BlacklistReasonCode::kBlacklist);
  EXPECT_FALSE(maybeReadmit(entry, 500, 100, BlacklistConfig{0, 3}).has_value());
}

TEST(TimedBlacklist, ReadmitAfterStepBudget_Positive)
{
  TimedBlacklistEntry entry;
  entry.id = 4;
  entry.x = -1.5f;
  entry.y = 0.25f;
  BlacklistConfig cfg;
  cfg.readmit_steps = 150;
  cfg.max_retries = 3;
  const auto blocked = admitBlacklist(entry, 20, 11, cfg);
  ASSERT_TRUE(blocked.has_value());
  EXPECT_FALSE(entry.permanent);
  EXPECT_FALSE(maybeReadmit(entry, 169, 11, cfg).has_value());
  const auto back = maybeReadmit(entry, 170, 11, cfg);
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->reason, BlacklistReasonCode::kReadmitSteps);
  EXPECT_EQ(back->id, 4u);
  EXPECT_NEAR(back->x, -1.5f, 1e-5f);
  EXPECT_EQ(back->retries, 1);
  EXPECT_FALSE(entry.active);
}

TEST(TimedBlacklist, ReadmitWhenLocalMapChanges_Positive)
{
  TimedBlacklistEntry entry;
  entry.id = 1;
  BlacklistConfig cfg{150, 3};
  admitBlacklist(entry, 0, 10, cfg);
  const auto ev = maybeReadmit(entry, 5, 11, cfg);
  ASSERT_TRUE(ev.has_value());
  EXPECT_EQ(ev->reason, BlacklistReasonCode::kReadmitMap);
}

TEST(TimedBlacklist, ZeroHashDoesNotCountAsMapChange_Negative)
{
  TimedBlacklistEntry entry;
  BlacklistConfig cfg{150, 3};
  admitBlacklist(entry, 0, 0, cfg);
  EXPECT_FALSE(maybeReadmit(entry, 5, 42, cfg).has_value());
}

TEST(TimedBlacklist, ThirdRetryBecomesPermanent_Negative)
{
  TimedBlacklistEntry entry;
  entry.id = 9;
  BlacklistConfig cfg{150, 3};
  entry.retries = 3;
  const auto ev = admitBlacklist(entry, 40, 5, cfg);
  ASSERT_TRUE(ev.has_value());
  EXPECT_EQ(ev->reason, BlacklistReasonCode::kPermanent);
  EXPECT_TRUE(entry.permanent);
  EXPECT_FALSE(maybeReadmit(entry, 1000, 99, cfg).has_value());
}

TEST(GreedyScore, WeightZeroIsEuclidean_Positive)
{
  GreedyScoreInput in;
  in.euclidean_m = 2.f;
  in.path_distance_m = 9.f;
  in.clearance_m = 0.4f;
  const auto score = scoreGreedyFrontier(in, 0.f, 0.f);
  ASSERT_TRUE(score.has_value());
  EXPECT_FLOAT_EQ(*score, 2.f);
}

TEST(GreedyScore, SubtractsWeightedClearance_Positive)
{
  GreedyScoreInput in;
  in.euclidean_m = 4.f;
  in.path_distance_m = 5.f;
  in.clearance_m = 0.5f;
  const auto score = scoreGreedyFrontier(in, 2.f, 0.2f);
  ASSERT_TRUE(score.has_value());
  EXPECT_FLOAT_EQ(*score, 4.f);
}

TEST(GreedyScore, SkipsTightFrontier_Negative)
{
  GreedyScoreInput in;
  in.euclidean_m = 1.f;
  in.clearance_m = 0.05f;
  EXPECT_FALSE(scoreGreedyFrontier(in, 1.f, 0.2f).has_value());
}

TEST(StubbornRecovery, AlternatesTurnAndForward_Positive)
{
  const auto first = stubbornRecoveryMotion(0);
  EXPECT_EQ(first.direction, kStubbornTurnLeft);
  EXPECT_EQ(first.steps, 3);
  EXPECT_FALSE(first.is_forward);
  const auto second = stubbornRecoveryMotion(1);
  EXPECT_TRUE(second.is_forward);
  EXPECT_EQ(second.steps, 1);
  const auto opposite = stubbornRecoveryMotion(2);
  EXPECT_EQ(opposite.direction, kStubbornTurnRight);
  EXPECT_EQ(opposite.steps, 3);
  const auto wide = stubbornRecoveryMotion(8);
  EXPECT_EQ(wide.direction, kStubbornTurnLeft);
  EXPECT_EQ(wide.steps, 9);
}

TEST(StubbornRecovery, TriggersAtTenFailedForwards_Positive)
{
  EXPECT_FALSE(shouldTriggerStubbornRecovery(9, 10));
  EXPECT_TRUE(shouldTriggerStubbornRecovery(10, 10));
}

TEST(StubbornRecovery, DisabledThresholdNeverTriggers_Negative)
{
  EXPECT_FALSE(shouldTriggerStubbornRecovery(100, 0));
}

TEST(TerminationRule, WaitsWhileBlacklistPending_Positive)
{
  EXPECT_TRUE(shouldDeferEmptyFrontierCompletion(2));
  EXPECT_FALSE(shouldDeferEmptyFrontierCompletion(0));
}

TEST(StepBudget, StopsAtFixedBudget_Positive)
{
  EXPECT_FALSE(stepBudgetReached(999, 1000));
  EXPECT_TRUE(stepBudgetReached(1000, 1000));
}

TEST(StepBudget, ZeroBudgetDoesNotStop_Negative)
{
  EXPECT_FALSE(stepBudgetReached(5000, 0));
}

TEST(GoalRelaxation, ScheduleWidensWhenEnabled_Positive)
{
  const auto tols = goalToleranceSchedule(true, 0.40);
  ASSERT_EQ(tols.size(), 3u);
  EXPECT_DOUBLE_EQ(tols[0], 0.25);
  EXPECT_DOUBLE_EQ(tols[1], 0.50);
  EXPECT_DOUBLE_EQ(tols[2], 0.75);
}

TEST(GoalRelaxation, DisabledKeepsBaseTolerance_Negative)
{
  const auto tols = goalToleranceSchedule(false, 0.40);
  ASSERT_EQ(tols.size(), 1u);
  EXPECT_DOUBLE_EQ(tols[0], 0.40);
}

TEST(GroundTruth, NavmeshPathIsFalseUnreachable_Positive)
{
  EXPECT_TRUE(isFalseUnreachable(true, true));
}

TEST(GroundTruth, TrulyUnreachableIsNotFalse_Negative)
{
  EXPECT_FALSE(isFalseUnreachable(true, false));
  EXPECT_FALSE(isFalseUnreachable(false, true));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
