#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace explorer_mission
{

/// After NavigateToPose to a NEW frontier fails, classify using theoretical
/// plan checks to both the NEW goal and the previously visited / scan pose.
enum class NewGoalFailClass : uint8_t
{
  /// Prior reachable, start OK, NEW definitively unplannable → mark dead, no thrash.
  kInaccessible = 0,
  /// Start wedged / prior bad / NEW still plannable / inconclusive → thrash recovery.
  kStuck = 1,
};

/// Nav2 ComputePathToPose error codes that mean the GOAL itself is unreachable
/// (not TF / start pose / timeout / planner-unavailable noise).
/// Values match nav2_msgs/action/ComputePathToPose.action.
constexpr uint16_t kComputePathNone = 0;
constexpr uint16_t kComputePathGoalOutsideMap = 204;
constexpr uint16_t kComputePathGoalOccupied = 206;
constexpr uint16_t kComputePathNoValidPath = 208;

/// Minimum NavigateToPose wall time used for logging / diagnostics only.
constexpr double kMinSubstantiveNavAttemptS = 1.5;

/// True when ComputePathToPose reported a goal/path failure we trust enough
/// to mark a frontier inaccessible (vs treating as stuck / retry).
bool isDefinitiveGoalUnreachable(uint16_t compute_path_error_code);

/// True when the failed NavigateToPose ran long enough to count as a real attempt.
bool isSubstantiveNavAttempt(double nav_attempt_s, double min_s = kMinSubstantiveNavAttemptS);

/// Clearance below this is a wedged start (death poses were ~0.05–0.10 m).
/// A pose at 0.16 m still completed a lattice retreat (ablation 20261006); the
/// old 0.25 m cutoff called that stuck and thrashed back and forth in place.
constexpr double kWedgeClearanceM = 0.12;

/// True when the robot has enough free-space clearance to treat NO_VALID_PATH as
/// a goal problem rather than a wedged start (mass-blacklist hazard).
bool isStartClearanceOk(double clearance_m, double min_clearance_m);

/// Inaccessible when:
/// - prior is known + reachable,
/// - NEW has no path with a definitive unreachable code,
/// - AND start clearance is OK (failure is about the goal, not the robot).
/// Instant NO_VALID_PATH while wedged must NOT be inaccessible — that mass-
/// blacklists every remaining frontier (ablation_run_20260920_172413).
/// Low clearance + definitive NO_VALID_PATH → stuck (recover).
/// `nav_attempt_substantive` is retained for call-site / log compatibility.
NewGoalFailClass classifyNewGoalNavFailure(
  bool prior_pose_known,
  bool prior_plan_ok,
  bool new_goal_plan_ok,
  bool new_goal_unreachability_definitive,
  bool start_clearance_ok,
  bool nav_attempt_substantive = true);

/// Stable string for NavFailEvent.fail_class / events.jsonl ("inaccessible"|"stuck").
const char * newGoalFailClassCStr(NewGoalFailClass c);

/// After stuck recovery + NEW retry still fails: mark dead only if start is
/// clear enough that the failure is about the NEW goal. Still-wedged mark_dead
/// falsely invalidates remaining frontiers (ablation_run_20260920_172413).
bool shouldMarkDeadAfterStuckRecovery(bool start_clearance_ok_after);

/// Cap on wedged_keep_live retries for the same goal before soft-skipping it
/// (drop from live_, not geographic dead_). Seed1 (215537): 317 retries / 31 min.
constexpr uint32_t kMaxWedgedKeepLivePerGoal = 1;

/// True once keep-live attempts on this goal reach the cap (soft-skip next).
bool shouldSoftSkipWedgedGoal(uint32_t keep_live_attempts_on_goal);

/// Brain "no live frontiers" is only a real success when the robot is not wedged.
/// Otherwise soft-skips emptied live_ and would fake-complete (seed1 hazard).
bool shouldAcceptBrainComplete(bool start_clearance_ok);

/// Zero-step completion on an empty detection is a degenerate start, not success.
/// Retry while `retries_done < max_retries`; give up once the budget is spent.
enum class DegenerateStartAction : uint8_t
{
  kNotDegenerate = 0,
  kRetry = 1,
  kExhausted = 2,
};

DegenerateStartAction decideDegenerateStart(
  int steps, size_t kept, int retries_done, int max_retries);

/// Nav-fail start_ok threshold. Split mode must clear the prudent footprint
/// (global radius + one cell), not merely the 0.12 m wedge. Non-split keeps
/// `wedge_m`. Non-positive cell size falls back to 0.05 m.
double startOkClearanceThresholdM(
  bool split, double wedge_m, double global_radius_m, double cell_m);

/// 2nd and later "inaccessible" verdicts from the same pose are stuck, not dead.
/// `prior_same_pose_count` is how many inaccessible verdicts were already
/// recorded within `same_pose_m` of this one (0 = first at this pose).
bool shouldDowngradeRepeatedInaccessible(
  int prior_same_pose_count,
  double distance_from_prior_m,
  double same_pose_m);

/// Re-run detection before accepting kComplete when frontiers were killed or
/// soft-skipped since the last detect, up to `max_redetects` times.
bool shouldRedetectBeforeComplete(
  int kills_since_detect, int redetects_done, int max_redetects);

/// When thrash + return-to-prior fails: never end the episode here — mark the
/// NEW frontier dead and continue. Alternate sanctuaries are best-effort only.
/// (Ablation seed0: nearPose short-circuit + terminate left 17 live frontiers.)
bool shouldTerminateAfterReturnToPriorFailed(bool have_alternate_sanctuary);

/// Map-frame XY used by stuck-recovery retreat targeting.
struct Pose2d
{
  double x{0.0};
  double y{0.0};
};

/// Default physical backtrack when a NEW frontier nav fails as stuck.
/// Long enough to leave a wedged pose; short enough to avoid crossing the room
/// back to the previous frontier.
constexpr double kDefaultStuckRetreatM = 1.0;

/// Point at most `max_retreat_m` from `stuck` toward `prior`.
/// If `prior` is already inside that budget, returns `prior`.
/// Non-positive or non-finite budget, or coincident poses, returns `stuck`.
Pose2d shortRetreatTarget(Pose2d stuck, Pose2d prior, double max_retreat_m);

/// How an exploration episode ended (logged + collected into run metrics).
enum class TerminationReason : uint8_t
{
  kSuccess = 0,
  kStuck = 1,
  kTimeout = 2,
  kInterrupted = 3,
  /// Fixed action-step budget (Habitat-style). Coverage is whatever was mapped.
  kStepBudget = 4,
  /// Brain completed before any navigation on an empty frontier set.
  kDegenerateStart = 5,
  /// kComplete only after frontiers were killed since the last arrival.
  kExhaustedAfterFailures = 6,
  kUnknown = 255,
};

/// Label an accepted brain completion. Wedge-guard terminations stay "stuck"
/// and do not go through this function.
/// `degenerate_exhausted` wins. Otherwise any kill since the last arrival is
/// "exhausted_after_failures"; a clean completion is "success".
TerminationReason classifyCompletion(
  int steps,
  size_t last_kept,
  int kills_since_arrival,
  bool degenerate_exhausted);

const char * terminationReasonCStr(TerminationReason reason);
TerminationReason terminationReasonFromString(const std::string & s);

}  // namespace explorer_mission
