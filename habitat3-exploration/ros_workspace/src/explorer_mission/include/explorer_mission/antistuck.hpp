#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace explorer_mission
{

/// Logged reason for a frontier blacklist transition.
enum class BlacklistReasonCode : uint8_t
{
  kBlacklist = 0,
  kReadmitSteps = 1,
  kReadmitMap = 2,
  kPermanent = 3,
};

struct TimedBlacklistEntry
{
  uint32_t id{0};
  float x{0.f};
  float y{0.f};
  int blacklisted_step{0};
  int retries{0};
  uint64_t map_hash{0};
  /// Still excluded from the live set.
  bool active{false};
  /// No further re-admission.
  bool permanent{false};
};

struct BlacklistConfig
{
  /// <= 0 keeps the historical permanent removal (no timed re-admission).
  int readmit_steps{0};
  int max_retries{3};
};

struct BlacklistEvent
{
  uint32_t id{0};
  float x{0.f};
  float y{0.f};
  BlacklistReasonCode reason{BlacklistReasonCode::kBlacklist};
  int step{0};
  int retries{0};
};

/// Record a blacklist. `retries` is the number of prior re-admissions.
/// Permanent when timed re-admission is off, or retries already hit the cap.
inline std::optional<BlacklistEvent> admitBlacklist(
  TimedBlacklistEntry & entry,
  int step,
  uint64_t map_hash,
  const BlacklistConfig & cfg)
{
  entry.active = true;
  entry.blacklisted_step = step;
  entry.map_hash = map_hash;
  const bool capped = cfg.readmit_steps > 0 && entry.retries >= std::max(0, cfg.max_retries);
  entry.permanent = cfg.readmit_steps <= 0 || capped;

  BlacklistEvent ev;
  ev.id = entry.id;
  ev.x = entry.x;
  ev.y = entry.y;
  ev.step = step;
  ev.retries = entry.retries;
  ev.reason = capped ? BlacklistReasonCode::kPermanent : BlacklistReasonCode::kBlacklist;
  return ev;
}

/// Re-admit an active, non-permanent entry after N steps or a local map change.
/// A map change wins when both triggers fire. Hash 0 means "unknown" and never
/// counts as a change. Increments `retries` (completed re-admissions).
inline std::optional<BlacklistEvent> maybeReadmit(
  TimedBlacklistEntry & entry,
  int step,
  uint64_t map_hash,
  const BlacklistConfig & cfg)
{
  if (!entry.active || entry.permanent || cfg.readmit_steps <= 0) {
    return std::nullopt;
  }
  const bool map_changed =
    map_hash != 0 && entry.map_hash != 0 && map_hash != entry.map_hash;
  const bool steps_elapsed = (step - entry.blacklisted_step) >= cfg.readmit_steps;
  if (!map_changed && !steps_elapsed) {
    return std::nullopt;
  }
  entry.active = false;
  entry.retries += 1;
  BlacklistEvent ev;
  ev.id = entry.id;
  ev.x = entry.x;
  ev.y = entry.y;
  ev.step = step;
  ev.retries = entry.retries;
  ev.reason = map_changed ?
    BlacklistReasonCode::kReadmitMap :
    BlacklistReasonCode::kReadmitSteps;
  return ev;
}

struct GreedyScoreInput
{
  float euclidean_m{0.f};
  /// < 0 when the lattice path length is unknown.
  float path_distance_m{-1.f};
  float clearance_m{0.f};
};

/// score = path_distance - w * clearance.
/// w == 0 keeps Euclidean nearest (current greedy), even if a path length is set.
/// Clearance below `min_clearance_m` (when that floor is > 0) is skipped.
inline std::optional<float> scoreGreedyFrontier(
  const GreedyScoreInput & in,
  float clearance_weight,
  float min_clearance_m)
{
  if (min_clearance_m > 0.f && in.clearance_m < min_clearance_m) {
    return std::nullopt;
  }
  if (!(clearance_weight > 0.f)) {
    return in.euclidean_m;
  }
  const float dist = in.path_distance_m >= 0.f ? in.path_distance_m : in.euclidean_m;
  return dist - clearance_weight * in.clearance_m;
}

/// DiscreteMove direction values. Match wall_unstick / explorer_msgs.
constexpr int kStubbornForward = 0;
constexpr int kStubbornTurnLeft = 2;
constexpr int kStubbornTurnRight = 3;

struct StubbornMotion
{
  int direction{kStubbornForward};
  int steps{1};
  bool is_forward{false};
};

/// Ten tries: +30, forward, -30, forward, +60, forward, -60, forward, +90, forward.
/// Turn steps are 10 degrees each.
inline StubbornMotion stubbornRecoveryMotion(int attempt_index)
{
  const int idx = std::max(0, attempt_index);
  StubbornMotion motion;
  if (idx % 2 == 1) {
    motion.direction = kStubbornForward;
    motion.steps = 1;
    motion.is_forward = true;
    return motion;
  }
  constexpr int kDegrees[5] = {30, -30, 60, -60, 90};
  const int deg = kDegrees[(idx / 2) % 5];
  motion.direction = deg >= 0 ? kStubbornTurnLeft : kStubbornTurnRight;
  motion.steps = std::abs(deg) / 10;
  motion.is_forward = false;
  return motion;
}

inline bool shouldTriggerStubbornRecovery(int consecutive_failed_forwards, int threshold)
{
  return threshold > 0 && consecutive_failed_forwards >= threshold;
}

inline bool shouldDeferEmptyFrontierCompletion(int pending_readmit)
{
  return pending_readmit > 0;
}

/// budget <= 0 disables the cap (episode ends only on the existing rules).
inline bool stepBudgetReached(int steps_taken, int step_budget)
{
  return step_budget > 0 && steps_taken >= step_budget;
}

/// Disabled: a single tolerance (today's discrete goal tolerance).
/// Enabled: widen 0.25 → 0.50 → 0.75 before failure.
inline std::vector<double> goalToleranceSchedule(bool relaxation_enabled, double base_tol_m)
{
  if (!relaxation_enabled) {
    return {base_tol_m};
  }
  return {0.25, 0.50, 0.75};
}

/// Planner said inaccessible, but the Habitat navmesh still has a path.
inline bool isFalseUnreachable(bool declared_inaccessible, bool navmesh_has_path)
{
  return declared_inaccessible && navmesh_has_path;
}

inline const char * blacklistReasonCStr(BlacklistReasonCode reason)
{
  switch (reason) {
    case BlacklistReasonCode::kBlacklist:
      return "blacklist";
    case BlacklistReasonCode::kReadmitSteps:
      return "readmit_steps";
    case BlacklistReasonCode::kReadmitMap:
      return "readmit_map";
    case BlacklistReasonCode::kPermanent:
      return "permanent";
  }
  return "blacklist";
}

}  // namespace explorer_mission
