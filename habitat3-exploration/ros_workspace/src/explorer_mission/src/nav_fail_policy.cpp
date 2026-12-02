#include "explorer_mission/nav_fail_policy.hpp"

#include <cmath>

namespace explorer_mission
{

bool isDefinitiveGoalUnreachable(uint16_t compute_path_error_code)
{
  switch (compute_path_error_code) {
    case kComputePathGoalOutsideMap:
    case kComputePathGoalOccupied:
    case kComputePathNoValidPath:
      return true;
    default:
      return false;
  }
}

bool isSubstantiveNavAttempt(double nav_attempt_s, double min_s)
{
  return std::isfinite(nav_attempt_s) && nav_attempt_s >= min_s;
}

bool isStartClearanceOk(double clearance_m, double min_clearance_m)
{
  if (std::isnan(clearance_m)) {
    return false;
  }
  // +inf (no occupied cells / empty map) counts as clear.
  if (!std::isfinite(clearance_m)) {
    return true;
  }
  return clearance_m >= min_clearance_m;
}

NewGoalFailClass classifyNewGoalNavFailure(
  bool prior_pose_known,
  bool prior_plan_ok,
  bool new_goal_plan_ok,
  bool new_goal_unreachability_definitive,
  bool start_clearance_ok,
  bool /*nav_attempt_substantive*/)
{
  if (!prior_pose_known || !prior_plan_ok || new_goal_plan_ok ||
    !new_goal_unreachability_definitive)
  {
    return NewGoalFailClass::kStuck;
  }
  // Goal is only "inaccessible" when the robot itself is clear enough that
  // NO_VALID_PATH is about the goal. Instant 208 while wedged used to take the
  // inaccessible path and wipe every remaining frontier in ~1s.
  if (start_clearance_ok) {
    return NewGoalFailClass::kInaccessible;
  }
  return NewGoalFailClass::kStuck;
}

const char * newGoalFailClassCStr(NewGoalFailClass c)
{
  switch (c) {
    case NewGoalFailClass::kInaccessible:
      return "inaccessible";
    case NewGoalFailClass::kStuck:
    default:
      return "stuck";
  }
}

bool shouldMarkDeadAfterStuckRecovery(bool start_clearance_ok_after)
{
  return start_clearance_ok_after;
}

bool shouldSoftSkipWedgedGoal(uint32_t keep_live_attempts_on_goal)
{
  return keep_live_attempts_on_goal >= kMaxWedgedKeepLivePerGoal;
}

bool shouldAcceptBrainComplete(bool start_clearance_ok)
{
  return start_clearance_ok;
}

DegenerateStartAction decideDegenerateStart(
  int steps, size_t kept, int retries_done, int max_retries)
{
  if (steps != 0 || kept != 0) {
    return DegenerateStartAction::kNotDegenerate;
  }
  if (retries_done < max_retries) {
    return DegenerateStartAction::kRetry;
  }
  return DegenerateStartAction::kExhausted;
}

double startOkClearanceThresholdM(
  bool split, double wedge_m, double global_radius_m, double cell_m)
{
  if (!split) {
    return wedge_m;
  }
  const double cell = (std::isfinite(cell_m) && cell_m > 0.0) ? cell_m : 0.05;
  const double radius = std::isfinite(global_radius_m) ? global_radius_m : 0.0;
  const double wedge = std::isfinite(wedge_m) ? wedge_m : 0.0;
  return std::max(wedge, radius + cell);
}

bool shouldDowngradeRepeatedInaccessible(
  int prior_same_pose_count,
  double distance_from_prior_m,
  double same_pose_m)
{
  if (!(same_pose_m >= 0.0) || !std::isfinite(same_pose_m)) {
    return false;
  }
  if (!std::isfinite(distance_from_prior_m) || !(distance_from_prior_m <= same_pose_m)) {
    return false;
  }
  return prior_same_pose_count >= 1;
}

bool shouldRedetectBeforeComplete(
  int kills_since_detect, int redetects_done, int max_redetects)
{
  return kills_since_detect > 0 && redetects_done < max_redetects;
}

TerminationReason classifyCompletion(
  int /*steps*/,
  size_t /*last_kept*/,
  int kills_since_arrival,
  bool degenerate_exhausted)
{
  if (degenerate_exhausted) {
    return TerminationReason::kDegenerateStart;
  }
  if (kills_since_arrival > 0) {
    return TerminationReason::kExhaustedAfterFailures;
  }
  return TerminationReason::kSuccess;
}

bool shouldTerminateAfterReturnToPriorFailed(bool /*have_alternate_sanctuary*/)
{
  return false;
}

const char * terminationReasonCStr(TerminationReason reason)
{
  switch (reason) {
    case TerminationReason::kSuccess:
      return "success";
    case TerminationReason::kStuck:
      return "stuck";
    case TerminationReason::kTimeout:
      return "timeout";
    case TerminationReason::kInterrupted:
      return "interrupted";
    case TerminationReason::kStepBudget:
      return "step_budget";
    case TerminationReason::kDegenerateStart:
      return "degenerate_start";
    case TerminationReason::kExhaustedAfterFailures:
      return "exhausted_after_failures";
    case TerminationReason::kUnknown:
    default:
      return "unknown";
  }
}

TerminationReason terminationReasonFromString(const std::string & s)
{
  if (s == "success") {
    return TerminationReason::kSuccess;
  }
  if (s == "stuck") {
    return TerminationReason::kStuck;
  }
  if (s == "timeout") {
    return TerminationReason::kTimeout;
  }
  if (s == "interrupted") {
    return TerminationReason::kInterrupted;
  }
  if (s == "step_budget") {
    return TerminationReason::kStepBudget;
  }
  if (s == "degenerate_start") {
    return TerminationReason::kDegenerateStart;
  }
  if (s == "exhausted_after_failures") {
    return TerminationReason::kExhaustedAfterFailures;
  }
  return TerminationReason::kUnknown;
}

Pose2d shortRetreatTarget(Pose2d stuck, Pose2d prior, double max_retreat_m)
{
  if (!(max_retreat_m > 0.0) || !std::isfinite(max_retreat_m)) {
    return stuck;
  }
  const double dx = prior.x - stuck.x;
  const double dy = prior.y - stuck.y;
  const double dist = std::hypot(dx, dy);
  if (!(dist > 0.0) || !std::isfinite(dist) || dist <= max_retreat_m) {
    return (dist > 0.0 && std::isfinite(dist)) ? prior : stuck;
  }
  const double scale = max_retreat_m / dist;
  return Pose2d{stuck.x + dx * scale, stuck.y + dy * scale};
}

}  // namespace explorer_mission
