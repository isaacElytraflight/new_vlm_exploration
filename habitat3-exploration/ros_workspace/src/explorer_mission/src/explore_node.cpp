#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <explorer_msgs/action/discrete_move.hpp>
#include <explorer_msgs/action/rotate360.hpp>
#include <explorer_msgs/msg/brain_decision_event.hpp>
#include <explorer_msgs/msg/brain_graph_edges.hpp>
#include <explorer_msgs/msg/exploration_status.hpp>
#include <explorer_msgs/msg/frontier_openness_scores.hpp>
#include <explorer_msgs/msg/frontier_tree.hpp>
#include <explorer_msgs/msg/frontier_views.hpp>
#include <explorer_msgs/msg/nav_fail_event.hpp>
#include <explorer_msgs/msg/vlm_choice_event.hpp>

#include "explorer_mission/antistuck.hpp"
#include "explorer_mission/discrete_navigator.hpp"
#include "explorer_mission/exploration_brain.hpp"
#include "explorer_mission/gt_navmesh_client.hpp"
#include "explorer_mission/frontier_detection.hpp"
#include "explorer_mission/gridmap_split.hpp"
#include "explorer_mission/nav_fail_policy.hpp"
#include "explorer_mission/nav2_navigator.hpp"
#include "explorer_mission/return_home_guard.hpp"
#include "explorer_mission/stuck_progress.hpp"
#include "explorer_mission/wall_unstick.hpp"

using DiscreteMove = explorer_msgs::action::DiscreteMove;
using Rotate360 = explorer_msgs::action::Rotate360;

using cv::Point2f;

class ExploreNode : public rclcpp::Node
{
public:
  ExploreNode()
  : Node("explore"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    navigation_mode_ = declare_parameter<std::string>("navigation_mode", "discrete");
    discrete_robot_radius_m_ = declare_parameter<double>("discrete_robot_radius_m", 0.20);
    discrete_allow_unknown_ = declare_parameter<bool>("discrete_allow_unknown", true);
    frontier_detection_radius_ = declare_parameter<double>("frontier_detection_radius", 50.0);
    frontier_exclusion_radius_ = declare_parameter<double>("frontier_exclusion_radius", 1.0);
    min_contour_pixels_ = declare_parameter<int>("min_contour_pixels", 15);
    vlm_scores_timeout_s_ = declare_parameter<double>("vlm_scores_timeout_s", 300.0);
    publish_debug_topics_ = declare_parameter<bool>("publish_debug_topics", false);
    brain_id_ = declare_parameter<std::string>("brain_id", "vlm_tree_dfs");
    dfs_prefer_highest_openness_ = declare_parameter<bool>("dfs_prefer_highest_openness", true);
    goal_accept_radius_m_ = declare_parameter<double>("goal_accept_radius_m", 1.0);
    discrete_goal_tol_m_ = declare_parameter<double>(
      "discrete_goal_tol_m", std::max(0.35, goal_accept_radius_m_ * 0.4));
    parent_to_nearest_node_ = declare_parameter<bool>("parent_to_nearest_node", true);
    early_nav_min_score_ = declare_parameter<int>("early_nav_min_score", 3);
    return_home_max_attempts_ = declare_parameter<int>("return_home_max_attempts", 20);
    unstick_min_clearance_m_ = declare_parameter<double>(
      "unstick_min_clearance_m", explorer_mission::kWedgeClearanceM);
    unstick_max_steps_ = declare_parameter<int>("unstick_max_steps", 8);
    unstick_max_attempts_ = declare_parameter<int>(
      "unstick_max_attempts", explorer_mission::kDefaultMaxUnstickAttempts);
    stuck_retreat_m_ = declare_parameter<double>(
      "stuck_retreat_m", explorer_mission::kDefaultStuckRetreatM);
    nav2_inflation_radius_m_ = declare_parameter<double>("nav2_inflation_radius_m", 0.22);
    mapper_inflation_m_ = declare_parameter<double>("mapper_inflation_m", mapper_inflation_m_);
    blacklist_readmit_steps_ = declare_parameter<int>("blacklist_readmit_steps", 0);
    blacklist_max_retries_ = declare_parameter<int>("blacklist_max_retries", 3);
    optimistic_plan_ = declare_parameter<bool>("optimistic_plan", false);
    optimistic_inflation_m_ = declare_parameter<double>("optimistic_inflation_m", 0.10);
    goal_relaxation_ = declare_parameter<bool>("goal_relaxation", false);
    unknown_step_cost_ = declare_parameter<double>("unknown_step_cost", 1.0);
    greedy_clearance_weight_ = declare_parameter<double>("greedy_clearance_weight", 0.0);
    greedy_min_clearance_m_ = declare_parameter<double>("greedy_min_clearance_m", 0.0);
    choice_blacklist_radius_m_ = declare_parameter<double>("choice_blacklist_radius_m", 0.15);
    choice_max_frontiers_ = declare_parameter<int>("choice_max_frontiers", 5);
    stubborn_recovery_ = declare_parameter<bool>("stubborn_recovery", false);
    stubborn_max_tries_ = declare_parameter<int>("stubborn_max_tries", 10);
    forward_fail_trigger_ = declare_parameter<int>("forward_fail_trigger", 10);
    step_budget_ = declare_parameter<int>("step_budget", 0);
    initial_scan_retries_ = declare_parameter<int>("initial_scan_retries", 3);
    degenerate_start_retries_ = declare_parameter<int>("degenerate_start_retries", 3);
    max_redetect_before_complete_ = declare_parameter<int>(
      "max_redetect_before_complete", 3);
    wait_for_start_signal_ = declare_parameter<bool>("wait_for_start_signal", false);
    start_signal_timeout_s_ = declare_parameter<double>("start_signal_timeout_s", 300.0);
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/exploration/start",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        bool already = false;
        {
          std::lock_guard<std::mutex> lock(start_mu_);
          already = start_signaled_.exchange(true);
        }
        start_cv_.notify_all();
        response->success = true;
        response->message = already ? "already started" : "started";
      });
    gt_navmesh_check_ = declare_parameter<bool>("gt_navmesh_check", false);
    gt_socket_path_ = declare_parameter<std::string>(
      "gt_navmesh_socket", "/tmp/habitat_engine.sock");
    // A summary left by a previous episode must not be collected for this one
    // (e.g. if this episode times out before writing its own).
    std::remove("/tmp/antistuck_summary.json");
    // Global / local grid-map split (docs/GLOBAL_LOCAL_GRIDMAP_DESIGN.md).
    // Off by default: a flag-free launch is exactly the previous behavior.
    gridmap_split_ = declare_parameter<bool>("gridmap_split", true);
    local_grid_topic_ = declare_parameter<std::string>("local_grid_topic", "/local_grid_map");
    split_global_radius_m_ = declare_parameter<double>("split_global_radius_m", -1.0);
    split_local_radius_m_ = declare_parameter<double>("split_local_radius_m", 0.12);
    split_waypoint_spacing_m_ = declare_parameter<double>("split_waypoint_spacing_m", 1.0);
    split_waypoint_tol_m_ = declare_parameter<double>("split_waypoint_tol_m", 0.30);
    split_replan_translate_steps_ =
      declare_parameter<int>("split_replan_translate_steps", 4);
    split_max_local_iters_ = declare_parameter<int>("split_max_local_iters", 40);
    split_recovery_radius_m_ = declare_parameter<double>("split_recovery_radius_m", 0.10);
    split_recovery_min_clearance_m_ =
      declare_parameter<double>("split_recovery_min_clearance_m", 0.35);
    split_recovery_min_dist_m_ = declare_parameter<double>("split_recovery_min_dist_m", 0.75);
    split_recovery_max_dist_m_ = declare_parameter<double>("split_recovery_max_dist_m", 6.0);
    // Optimistic global fallback: when the prudent global plan fails, plan the
    // waypoints on global+local overlay with the deflated footprint and let the
    // local planner try before the frontier can be judged inaccessible.
    split_optimistic_global_ = declare_parameter<bool>("split_optimistic_global", true);
    if (gridmap_split_) {
      RCLCPP_INFO(
        get_logger(),
        "Grid-map split ON: global r=%.2f (add-only /grid_map), local r=%.2f (%s), "
        "waypoints every %.2f m, replan every %d steps, recovery r=%.2f",
        globalRadiusM(), split_local_radius_m_, local_grid_topic_.c_str(),
        split_waypoint_spacing_m_, split_replan_translate_steps_, split_recovery_radius_m_);
    }

    brain_ = explorer_mission::createExplorationBrain(brain_id_, makeBrainConfig());

    param_callback_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        bool refresh_config = false;
        for (const auto & p : params) {
          if (p.get_name() == "dfs_prefer_highest_openness") {
            dfs_prefer_highest_openness_ = p.as_bool();
            refresh_config = true;
            RCLCPP_INFO(
              get_logger(), "dfs_prefer_highest_openness set to %s",
              dfs_prefer_highest_openness_ ? "true (highest first)" : "false (lowest first)");
          } else if (p.get_name() == "parent_to_nearest_node") {
            parent_to_nearest_node_ = p.as_bool();
            refresh_config = true;
            RCLCPP_INFO(
              get_logger(), "parent_to_nearest_node set to %s",
              parent_to_nearest_node_ ? "true" : "false");
          }
        }
        if (refresh_config && brain_) {
          brain_->setConfig(makeBrainConfig());
        }
        return result;
      });

    if (navigation_mode_ == "nav2") {
      nav2_navigator_ = std::make_unique<explorer_mission::Nav2Navigator>(this);
    }

    discrete_move_client_ = rclcpp_action::create_client<DiscreteMove>(
      this, "/movement/discrete_move");
    rotate_client_ = rclcpp_action::create_client<Rotate360>(this, "rotate_360");

    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/grid_map", rclcpp::QoS(1),
      std::bind(&ExploreNode::gridCb, this, std::placeholders::_1));
    if (gridmap_split_) {
      local_grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        local_grid_topic_, rclcpp::QoS(1),
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(grid_mutex_);
          latest_local_grid_ = *msg;
          have_local_grid_ = true;
        });
    }
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/global_costmap/costmap", rclcpp::QoS(1),
      std::bind(&ExploreNode::costmapCb, this, std::placeholders::_1));

    vlm_scores_sub_ = create_subscription<explorer_msgs::msg::FrontierOpennessScores>(
      "exploration/vlm/scores", rclcpp::QoS(1),
      std::bind(&ExploreNode::vlmScoresCb, this, std::placeholders::_1));

    const auto latched = rclcpp::QoS(1).transient_local();
    tree_pub_ = create_publisher<explorer_msgs::msg::FrontierTree>(
      "exploration/frontier_tree", latched);
    status_pub_ = create_publisher<explorer_msgs::msg::ExplorationStatus>(
      "exploration/status", latched);
    brain_decision_pub_ = create_publisher<explorer_msgs::msg::BrainDecisionEvent>(
      "exploration/brain/decision", latched);
    brain_graph_edges_pub_ = create_publisher<explorer_msgs::msg::BrainGraphEdges>(
      "exploration/brain/graph_edges", latched);
    vlm_choice_pub_ = create_publisher<explorer_msgs::msg::VlmChoiceEvent>(
      "exploration/vlm/choice", latched);
    nav_fail_pub_ = create_publisher<explorer_msgs::msg::NavFailEvent>(
      "exploration/nav_fail", latched);
    vlm_views_pub_ = create_publisher<explorer_msgs::msg::FrontierViews>(
      "exploration/vlm/views", rclcpp::QoS(1));

    if (publish_debug_topics_) {
      debug_events_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "exploration/debug/events", rclcpp::QoS(1));
      debug_vlm_batch_pub_ = create_publisher<explorer_msgs::msg::FrontierViews>(
        "exploration/debug/last_vlm_batch", rclcpp::QoS(1));
    }

    RCLCPP_INFO(
      get_logger(), "Explore node initializing (brain_id=%s)...", brain_id_.c_str());
  }

  bool waitForDependencies()
  {
    RCLCPP_INFO(get_logger(), "Waiting for required action servers...");

    if (navigation_mode_ == "nav2" && nav2_navigator_) {
      if (!nav2_navigator_->waitForServer(std::chrono::seconds(90))) {
        RCLCPP_ERROR(get_logger(), "navigate_to_pose action server not available");
        return false;
      }
    }
    if (!discrete_move_client_->wait_for_action_server(std::chrono::seconds(30))) {
      RCLCPP_ERROR(get_logger(), "discrete_move action server not available");
      return false;
    }
    if (!rotate_client_->wait_for_action_server(std::chrono::seconds(30))) {
      RCLCPP_ERROR(get_logger(), "rotate_360 action server not available");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Waiting for map (/grid_map + map TF)...");
    const auto start_wait = now();
    bool bootstrap_sent = false;
    int map_base_ok_streak = 0;
    while (rclcpp::ok() &&
      (now() - start_wait).seconds() < 90.0)
    {
      const bool tf_ok = updateRobotPoseFromTf();
      bool have_grid = false;
      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        have_grid = have_grid_;
      }
      // Two consecutive map->base_link lookups in this node's own buffer.
      // A single early TF message is not enough (unconnected trees at t≈0.5s).
      if (have_grid && tf_ok) {
        ++map_base_ok_streak;
        if (map_base_ok_streak >= 2) {
          break;
        }
      } else {
        map_base_ok_streak = 0;
      }
      if (!bootstrap_sent && (now() - start_wait).seconds() > 8.0) {
        bootstrap_sent = true;
        DiscreteMove::Goal goal;
        goal.direction = DiscreteMove::Goal::FORWARD;
        goal.steps = 2;
        auto future = discrete_move_client_->async_send_goal(goal);
        if (future.wait_for(std::chrono::seconds(30)) == std::future_status::ready) {
          auto handle = future.get();
          if (handle) {
            auto result_future = discrete_move_client_->async_get_result(handle);
            result_future.wait_for(std::chrono::seconds(60));
          }
        }
        RCLCPP_INFO(get_logger(), "Sent SLAM bootstrap forward move");
      }
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_ || !tf_received_ || map_base_ok_streak < 2) {
        RCLCPP_ERROR(
          get_logger(),
          "Timed out waiting for map (/grid_map=%s, map TF=%s, consecutive=%d)",
          have_grid_ ? "ok" : "missing",
          tf_received_ ? "ok" : "missing",
          map_base_ok_streak);
        return false;
      }
    }

    RCLCPP_INFO(get_logger(), "All dependencies are ready.");
    return true;
  }

  void startExploration()
  {
    waitForStartSignal();
    RCLCPP_INFO(get_logger(), "Exploration started (brain=%s)", brain_->id().c_str());
    episode_t0_ = std::chrono::steady_clock::now();
    updateRobotPoseFromTf();
    brain_->onEpisodeStart(current_pos_);
    scanned_detect_keys_.clear();
    scan_poses_.clear();
    greedy_visited_poses_.clear();
    greedy_detect_key_ = 0;

    // Initial 360° at episode start (root / spawn is still unvisited).
    publishPhase("scanning", 0, 0, false, "initial scan");
    bool initial_scan_ok = false;
    const int scan_tries = std::max(0, initial_scan_retries_) + 1;
    for (int attempt = 1; attempt <= scan_tries; ++attempt) {
      initial_scan_ok = performScanIfNeeded(/*force=*/true);
      if (initial_scan_ok) {
        break;
      }
      RCLCPP_WARN(
        get_logger(),
        "Initial 360 scan failed (attempt %d/%d)",
        attempt, scan_tries);
      if (attempt < scan_tries) {
        rclcpp::sleep_for(std::chrono::seconds(1));
      }
    }
    if (initial_scan_ok) {
      waitForGridUpdatedAfterScan(3.0);
    }
    // Mark spawn / root visited so return-home / backtrack does not re-scan.
    if (brain_->usesFrontierTree() && !brain_->isVisited(statusNodeId())) {
      brain_->onArrived(statusNodeId(), current_pos_);
    }
    publishTree();
    publishPhase("idle", statusNodeId(), 0, false, "episode start");

    while (rclcpp::ok()) {
      updateRobotPoseFromTf();
      if (explorer_mission::stepBudgetReached(episode_steps_, step_budget_)) {
        RCLCPP_WARN(
          get_logger(),
          "Step budget reached (%d/%d) — recording coverage and stopping",
          episode_steps_, step_budget_);
        publishPhase(
          "complete", statusNodeId(), 0, true,
          "step budget exhausted",
          explorer_mission::terminationReasonCStr(
            explorer_mission::TerminationReason::kStepBudget));
        break;
      }

      const uint32_t detect_key = detectKey();
      if (scanned_detect_keys_.count(detect_key) == 0) {
        if (!detectAndOfferToBrain()) {
          RCLCPP_WARN(get_logger(), "Frontier detection/VLM rating failed; retrying.");
          rclcpp::sleep_for(std::chrono::seconds(1));
          continue;
        }
        scanned_detect_keys_.insert(detect_key);
        scan_poses_[detect_key] = current_pos_;
      }

      explorer_mission::BrainDecision decision =
        brain_->selectNextGoal(explorer_mission::BrainContext{current_pos_});
      if (decision.action == explorer_mission::BrainAction::kWait) {
        // Detect path should have blocked on VLM; soft-fail leftover unrated.
        RCLCPP_WARN(get_logger(), "Brain waiting on scores; soft-failing unrated");
        brain_->softFailUnrated(1);
        publishTree();
        decision = brain_->selectNextGoal(explorer_mission::BrainContext{current_pos_});
      }

      publishBrainDecision(decision);
      publishPendingBrainTelemetry();

      if (decision.action == explorer_mission::BrainAction::kComplete) {
        if (blacklist_readmit_steps_ > 0 &&
          explorer_mission::shouldDeferEmptyFrontierCompletion(brain_->pendingReadmitCount()))
        {
          ++blacklist_wait_steps_;
          brain_->setEpisodeStep(episode_steps_ + blacklist_wait_steps_);
          scanned_detect_keys_.erase(detect_key);
          RCLCPP_INFO(
            get_logger(),
            "Live frontier set empty with %d blacklist entries pending re-admission "
            "(planner step %d) — re-detecting instead of ending",
            brain_->pendingReadmitCount(),
            episode_steps_ + blacklist_wait_steps_);
          publishPhase(
            "selecting", statusNodeId(), 0, false,
            "waiting for blacklisted frontier re-admission");
          rclcpp::sleep_for(std::chrono::milliseconds(200));
          continue;
        }
        const auto deg = explorer_mission::decideDegenerateStart(
          episode_steps_, last_kept_frontiers_,
          degenerate_retries_done_, degenerate_start_retries_);
        if (deg == explorer_mission::DegenerateStartAction::kRetry) {
          ++degenerate_retries_done_;
          RCLCPP_WARN(
            get_logger(),
            "Degenerate start: 0 steps and 0 frontiers (retry %d/%d) — rescanning",
            degenerate_retries_done_, degenerate_start_retries_);
          rclcpp::sleep_for(std::chrono::seconds(1));
          performScanIfNeeded(/*force=*/true);
          scanned_detect_keys_.erase(detect_key);
          continue;
        }
        if (deg == explorer_mission::DegenerateStartAction::kExhausted) {
          RCLCPP_ERROR(
            get_logger(),
            "Degenerate start persisted after %d retries — ending",
            degenerate_start_retries_);
          const auto reason = explorer_mission::classifyCompletion(
            episode_steps_, last_kept_frontiers_, kills_since_arrival_, true);
          publishPhase(
            "complete", statusNodeId(), 0, true,
            "degenerate start: no frontiers before any navigation",
            explorer_mission::terminationReasonCStr(reason));
          break;
        }
        if (explorer_mission::shouldRedetectBeforeComplete(
            kills_since_detect_, redetects_without_arrival_,
            max_redetect_before_complete_))
        {
          ++redetects_without_arrival_;
          RCLCPP_INFO(
            get_logger(),
            "Brain complete with %d frontier kills since detect — re-detecting "
            "(%d/%d) without a rescan",
            kills_since_detect_, redetects_without_arrival_,
            max_redetect_before_complete_);
          scanned_detect_keys_.erase(detect_key);
          continue;
        }
        updateRobotPoseFromTf();
        const bool start_ok = explorer_mission::isStartClearanceOk(
          currentClearanceM(), unstick_min_clearance_m_);
        if (!explorer_mission::shouldAcceptBrainComplete(start_ok)) {
          // Soft-skips emptied live_ while still wedged — not a real success.
          RCLCPP_ERROR(
            get_logger(),
            "Brain complete while wedged (clearance=%.3f) — terminating stuck "
            "(avoid fake success after soft-skips)",
            currentClearanceM());
          publishPhase(
            "complete", statusNodeId(), 0, true,
            "stuck: wedged with no reachable live frontiers",
            explorer_mission::terminationReasonCStr(
              explorer_mission::TerminationReason::kStuck));
          break;
        }
        const auto reason = explorer_mission::classifyCompletion(
          episode_steps_, last_kept_frontiers_, kills_since_arrival_, false);
        publishPhase(
          "complete", statusNodeId(), 0, true, decision.detail,
          explorer_mission::terminationReasonCStr(reason));
        break;
      }

      if (decision.action != explorer_mission::BrainAction::kNavigateTo) {
        RCLCPP_WARN(get_logger(), "Unexpected brain action; retrying.");
        rclcpp::sleep_for(std::chrono::milliseconds(200));
        continue;
      }

      const uint32_t from_id = detectKey();

      // Theoretical DFS / parent hops: adopt node without physical return.
      if (decision.theoretical) {
        publishPhase(
          "backtracking", from_id, decision.goal_id, false,
          decision.detail.empty() ? "theoretical backtrack" : decision.detail);
        brain_->onArrived(decision.goal_id, decision.goal);
        if (!brain_->usesFrontierTree()) {
          greedy_detect_key_ = decision.goal_id;
        }
        publishTree();
        continue;
      }

      publishPhase(
        "navigating", from_id, decision.goal_id, false, decision.detail);

      const auto nav = navigateNewGoalWithRecovery(
        decision.goal_id, decision.goal, decision.goal, from_id);
      if (nav.terminate_stuck) {
        publishPhase(
          "complete", statusNodeId(), decision.goal_id, true,
          "stuck: cannot return to previous node",
          explorer_mission::terminationReasonCStr(
            explorer_mission::TerminationReason::kStuck));
        break;
      }
      if (!nav.ok) {
        if (nav.mark_frontier_dead) {
          ++frontiers_killed_;
        } else {
          ++frontiers_soft_skipped_;
        }
        brain_->onNavFailed(decision.goal_id, nav.mark_frontier_dead);
        ++kills_since_detect_;
        ++kills_since_arrival_;
        publishTree();
        continue;
      }

      const bool already_visited = brain_->isVisited(decision.goal_id);
      brain_->onArrived(decision.goal_id, decision.goal);
      kills_since_detect_ = 0;
      kills_since_arrival_ = 0;
      redetects_without_arrival_ = 0;
      if (!brain_->usesFrontierTree()) {
        greedy_visited_poses_.push_back(decision.goal);
        greedy_detect_key_ = decision.goal_id;
      }
      publishTree();
      // 360° only on first visit; visited-but-alive (e.g. backtrack) skips rescan.
      if (explorer_mission::shouldPerformFrontierScan(already_visited)) {
        publishPhase("scanning", decision.goal_id, 0, false, "arrived at unvisited frontier");
        performScanIfNeeded(/*force=*/true);
      } else {
        publishPhase("idle", decision.goal_id, 0, false, "skip scan (visited alive)");
      }
    }

    RCLCPP_INFO(get_logger(), "Exploration completed");
  }

private:
  void gridCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    latest_grid_ = *msg;
    have_grid_ = true;
    grid_rx_seq_.fetch_add(1, std::memory_order_relaxed);
  }

  void costmapCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    latest_costmap_ = *msg;
    have_costmap_ = true;
  }

  void vlmScoresCb(const explorer_msgs::msg::FrontierOpennessScores::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(scores_mutex_);
    latest_scores_ = *msg;
    scores_received_ = true;
    std::unordered_map<uint32_t, uint8_t> batch;
    for (size_t i = 0; i < msg->frontier_ids.size() && i < msg->scores.size(); ++i) {
      const uint32_t id = msg->frontier_ids[i];
      accumulated_scores_[id] = msg->scores[i];
      batch[id] = msg->scores[i];
      if (i < msg->reasonings.size()) {
        accumulated_reasonings_[id] = msg->reasonings[i];
      }
    }
    if (brain_ && !batch.empty()) {
      brain_->onVlmScores(batch);
    }
    publishTree();
  }

  uint32_t detectKey() const
  {
    if (brain_ && brain_->usesFrontierTree() && brain_->frontierTree()) {
      return brain_->frontierTree()->currentNodeId();
    }
    return greedy_detect_key_;
  }

  uint32_t statusNodeId() const
  {
    return detectKey();
  }

  cv::Point2f scanPoseFor(uint32_t scan_id) const
  {
    const auto it = scan_poses_.find(scan_id);
    if (it != scan_poses_.end()) {
      return it->second;
    }
    return current_pos_;
  }

  void publishTree()
  {
    if (!tree_pub_) {
      return;
    }
    const rclcpp::Time stamp = now();
    const int64_t total_ns = stamp.nanoseconds();
    const int32_t sec = static_cast<int32_t>(total_ns / 1000000000LL);
    const uint32_t nsec = static_cast<uint32_t>(total_ns % 1000000000LL);

    const explorer_mission::FrontierTree * tree =
      brain_ ? brain_->frontierTree() : nullptr;
    if (tree) {
      tree_pub_->publish(tree->toMsg(map_frame_, sec, nsec));
      return;
    }
    if (!brain_) {
      return;
    }
    // Non-tree brains: publish a flat synthetic tree so maprender green dots work.
    const auto viz = brain_->vizNodes();
    explorer_msgs::msg::FrontierTree msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp.sec = sec;
    msg.header.stamp.nanosec = nsec;
    msg.current_node_id = brain_->vizCurrentNodeId();
    msg.nodes.reserve(viz.size());
    for (const auto & node : viz) {
      explorer_msgs::msg::FrontierTreeNode out;
      out.id = node.id;
      out.position.x = node.position.x;
      out.position.y = node.position.y;
      out.position.z = 0.0;
      out.parent_id = -1;
      out.openness_score = node.openness_score;
      out.fully_explored = node.dead;
      out.visited = node.visited;
      msg.nodes.push_back(out);
    }
    tree_pub_->publish(msg);
  }

  void publishPendingGraphEdges()
  {
    if (!brain_graph_edges_pub_ || !brain_) {
      return;
    }
    const auto edges = brain_->takePendingGraphEdges();
    if (edges.empty()) {
      return;
    }
    explorer_msgs::msg::BrainGraphEdges msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.brain_id = brain_->id();
    msg.from_ids.reserve(edges.size());
    msg.to_ids.reserve(edges.size());
    msg.costs.reserve(edges.size());
    for (const auto & e : edges) {
      msg.from_ids.push_back(e.from_id);
      msg.to_ids.push_back(e.to_id);
      msg.costs.push_back(e.cost);
    }
    brain_graph_edges_pub_->publish(msg);
  }

  void publishPendingVlmChoice()
  {
    if (!vlm_choice_pub_ || !brain_) {
      return;
    }
    const auto rec = brain_->takePendingVlmChoice();
    if (!rec.has_value()) {
      return;
    }
    explorer_msgs::msg::VlmChoiceEvent msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.brain_id = brain_->id();
    msg.prompt = rec->prompt;
    msg.response = rec->response;
    msg.selected_frontier_id = rec->selected_frontier_id;
    msg.candidate_ids = rec->candidate_ids;
    vlm_choice_pub_->publish(msg);
  }

  void publishPendingBrainTelemetry()
  {
    publishPendingGraphEdges();
    publishPendingVlmChoice();
  }

  void publishBrainDecision(const explorer_mission::BrainDecision & decision)
  {
    if (!brain_decision_pub_ || !brain_) {
      return;
    }
    updateRobotPoseFromTf();
    explorer_msgs::msg::BrainDecisionEvent msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.brain_id = brain_->id();
    switch (decision.action) {
      case explorer_mission::BrainAction::kNavigateTo:
        msg.action = "navigate";
        break;
      case explorer_mission::BrainAction::kWait:
        msg.action = "wait";
        break;
      case explorer_mission::BrainAction::kComplete:
      default:
        msg.action = "complete";
        break;
    }
    msg.goal_id = decision.goal_id;
    msg.goal_x = decision.goal.x;
    msg.goal_y = decision.goal.y;
    msg.detail = decision.detail;
    msg.visited_ids = brain_->visitedIds();
    msg.live_ids = brain_->liveFrontierIds();
    msg.robot_x = current_pos_.x;
    msg.robot_y = current_pos_.y;
    msg.goal_distance_m = static_cast<float>(
      explorer_mission::euclideanDist(current_pos_, decision.goal));
    brain_decision_pub_->publish(msg);
  }

  void publishNavFailEvent(
    const std::string & stage,
    const std::string & fail_class,
    const std::string & resolution,
    uint32_t goal_id,
    const cv::Point2f & goal_pos,
    uint32_t prior_id,
    double nav_dt_s,
    uint16_t nav_error_code,
    const std::string & nav_error,
    bool prior_pose_known,
    bool prior_plan_ok,
    bool new_goal_plan_ok,
    uint16_t new_plan_code,
    const std::string & new_plan_err,
    bool definitive_unreachable,
    double start_clearance_m,
    bool start_clearance_ok)
  {
    if (!nav_fail_pub_) {
      return;
    }
    updateRobotPoseFromTf();
    explorer_msgs::msg::NavFailEvent msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.stage = stage;
    msg.fail_class = fail_class;
    msg.resolution = resolution;
    msg.goal_id = goal_id;
    msg.goal_x = goal_pos.x;
    msg.goal_y = goal_pos.y;
    msg.prior_id = prior_id;
    msg.robot_x = current_pos_.x;
    msg.robot_y = current_pos_.y;
    msg.nav_dt_s = static_cast<float>(nav_dt_s);
    msg.nav_error_code = nav_error_code;
    msg.nav_error = nav_error;
    msg.prior_pose_known = prior_pose_known;
    msg.prior_plan_ok = prior_plan_ok;
    msg.new_goal_plan_ok = new_goal_plan_ok;
    msg.new_plan_code = new_plan_code;
    msg.new_plan_err = new_plan_err;
    msg.definitive_unreachable = definitive_unreachable;
    msg.start_clearance_m = static_cast<float>(start_clearance_m);
    msg.start_clearance_ok = start_clearance_ok;
    msg.grid_occ_at_robot = sampleLatestGridOcc(current_pos_.x, current_pos_.y);
    msg.grid_occ_at_goal = sampleLatestGridOcc(goal_pos.x, goal_pos.y);
    msg.costmap_at_robot = sampleLatestCostmap(current_pos_.x, current_pos_.y);
    msg.costmap_at_goal = sampleLatestCostmap(goal_pos.x, goal_pos.y);
    nav_fail_pub_->publish(msg);
  }

  int8_t sampleLatestGridOcc(double x_m, double y_m)
  {
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        return static_cast<int8_t>(-128);
      }
      grid = latest_grid_;
    }
    const auto v = explorer_mission::sampleGridAtWorld(grid, x_m, y_m);
    return v.has_value() ? *v : static_cast<int8_t>(-128);
  }

  int16_t sampleLatestCostmap(double x_m, double y_m)
  {
    nav_msgs::msg::OccupancyGrid costmap;
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      if (!have_costmap_) {
        return static_cast<int16_t>(-1);
      }
      costmap = latest_costmap_;
    }
    const auto v = explorer_mission::sampleGridAtWorld(costmap, x_m, y_m);
    return v.has_value() ? static_cast<int16_t>(*v) : static_cast<int16_t>(-1);
  }

  void publishPhase(
    const std::string & phase,
    uint32_t current_id,
    uint32_t target_id,
    bool complete,
    const std::string & detail,
    const std::string & termination_reason = "")
  {
    explorer_msgs::msg::ExplorationStatus status;
    const auto stamp = now();
    status.header.stamp = stamp;
    status.header.frame_id = map_frame_;
    status.phase = phase;
    status.current_node_id = current_id;
    status.target_node_id = target_id;
    status.exploration_complete = complete;
    status.detail = detail;
    status.termination_reason = termination_reason;
    // Write the summary BEFORE publishing the terminal status: the collector
    // reads /tmp/antistuck_summary.json as soon as it sees exploration_complete,
    // and writing after publish raced it (explore_summary was empty on 19/50
    // qwen3-vl runs, Nov 24).
    if (complete) {
      writeAntistuckSummary(termination_reason);
    }
    status_pub_->publish(status);

    if (publish_debug_topics_ && debug_events_pub_) {
      diagnostic_msgs::msg::DiagnosticArray arr;
      arr.header = status.header;
      diagnostic_msgs::msg::DiagnosticStatus diag;
      diag.name = "exploration";
      diag.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      diag.message = phase + ": " + detail;
      arr.status.push_back(diag);
      debug_events_pub_->publish(arr);
    }
  }

  bool detectAndOfferToBrain()
  {
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        RCLCPP_WARN(get_logger(), "No /grid_map yet; skipping detection.");
        return false;
      }
      grid = latest_grid_;
    }

    publishPhase("detecting", statusNodeId(), 0, false, "on-demand frontier detection");

    std::vector<cv::Point2f> exclusion_centers;
    if (brain_->usesFrontierTree() && brain_->frontierTree()) {
      exclusion_centers = brain_->frontierTree()->allNodePositions();
    } else {
      exclusion_centers = greedy_visited_poses_;
    }
    const cv::Mat mask = explorer_mission::buildExclusionMask(
      grid, exclusion_centers, frontier_exclusion_radius_);
    auto contours = explorer_mission::findFrontierContoursMasked(
      grid, mask, min_contour_pixels_);
    contours = explorer_mission::filterContoursNearRobot(
      contours, grid, current_pos_, frontier_detection_radius_);
    const size_t before_dedupe = contours.size();
    contours = explorer_mission::dedupeContoursByMidpoint(
      contours, grid, frontier_exclusion_radius_);
    RCLCPP_INFO(
      get_logger(),
      "Frontier detect: kept=%zu (deduped %zu→%zu) keep_r=%.1fm excl_r=%.1fm",
      contours.size(), before_dedupe, contours.size(),
      frontier_detection_radius_, frontier_exclusion_radius_);
    last_kept_frontiers_ = contours.size();
    kills_since_detect_ = 0;

    std::vector<explorer_mission::FrontierCandidate> candidates;
    candidates.reserve(contours.size());
    uint32_t greedy_id_base = greedy_detect_key_ + 1;
    double inset_sum_m = 0.0;
    size_t inset_moved = 0;
    for (size_t i = 0; i < contours.size(); ++i) {
      const cv::Point2f midpoint =
        explorer_mission::frontierMidpointWorld(contours[i], grid);
      // Pull goal off the free↔unknown edge so Nav2/footprint can plan & arrive.
      constexpr double kFrontierGoalInsetM = 0.35;
      const cv::Point2f goal = explorer_mission::insetFrontierGoalWorld(
        grid, midpoint, kFrontierGoalInsetM);
      const double inset_applied =
        explorer_mission::euclideanDist(midpoint, goal);
      inset_sum_m += inset_applied;
      if (inset_applied > 1e-4) {
        ++inset_moved;
      }
      explorer_mission::FrontierCandidate c;
      // Tree brain ignores id; greedy needs stable ids within this detect batch.
      c.id = brain_->usesFrontierTree() ? 0u : (greedy_id_base + static_cast<uint32_t>(i));
      c.position = goal;
      candidates.push_back(c);
    }
    RCLCPP_INFO(
      get_logger(),
      "Frontier goals: n=%zu inset_moved=%zu inset_mean_m=%.3f",
      candidates.size(), inset_moved,
      candidates.empty() ? 0.0 : inset_sum_m / static_cast<double>(candidates.size()));

    brain_->setEpisodeStep(episode_steps_ + blacklist_wait_steps_);
    if (blacklist_readmit_steps_ > 0) {
      const int blacklist_step = episode_steps_ + blacklist_wait_steps_;
      brain_->tickBlacklist(
        blacklist_step,
        [&](float x, float y) {
          return explorer_mission::localOccupancyHash(grid, x, y, 1.0);
        });
    }
    if (blacklist_readmit_steps_ > 0 || greedy_clearance_weight_ > 0.0 ||
      greedy_min_clearance_m_ > 0.0)
    {
      nav_msgs::msg::OccupancyGrid grid;
      bool have = false;
      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        if (have_grid_) {
          grid = latest_grid_;
          have = true;
        }
      }
      if (have) {
        for (auto & c : candidates) {
          c.local_map_hash = explorer_mission::localOccupancyHash(
            grid, c.position.x, c.position.y, 1.0);
          if (greedy_clearance_weight_ > 0.0 || greedy_min_clearance_m_ > 0.0) {
            const auto clearance = explorer_mission::clearanceToOccupiedM(
              grid, c.position.x, c.position.y);
            c.clearance_m = static_cast<float>(
              clearance.value_or(std::numeric_limits<double>::infinity()));
            const auto planned = planLattice(grid, c.position.x, c.position.y);
            if (planned.ok) {
              c.path_distance_m = static_cast<float>(
                explorer_mission::discretePlanLengthM(planned));
            }
          }
        }
      }
    }
    updateRobotPoseFromTf();
    brain_->setRobotPose(current_pos_);
    const std::vector<uint32_t> new_ids = brain_->onFrontiersDetected(candidates);
    for (const auto & ev : brain_->takeBlacklistEvents()) {
      RCLCPP_INFO(
        get_logger(),
        "frontier blacklist id=%u pose=(%.2f, %.2f) reason=%s step=%d retries=%d",
        ev.id, ev.x, ev.y, explorer_mission::blacklistReasonCStr(ev.reason),
        ev.step, ev.retries);
    }
    publishTree();
    publishPendingGraphEdges();

    if (new_ids.empty()) {
      publishPhase("selecting", statusNodeId(), 0, false, "no new frontiers detected");
      return true;
    }

    if (!brain_->wantsVlmScores()) {
      publishPhase("selecting", statusNodeId(), 0, false, "brain skips VLM");
      return true;
    }

    if (cached_images_.empty()) {
      RCLCPP_WARN(get_logger(), "No cached scan images; soft-failing new frontiers to score=1");
      brain_->softFailUnrated(1);
      publishTree();
      return true;
    }

    auto views = buildFrontierViews(new_ids);
    if (views.frontier_ids.empty()) {
      RCLCPP_WARN(get_logger(), "Failed to match images to frontiers; soft-fail score=1");
      brain_->softFailUnrated(1);
      publishTree();
      return true;
    }

    publishPhase(
      "awaiting_vlm", statusNodeId(), 0, false,
      "rating " + std::to_string(views.frontier_ids.size()) + " frontiers");
    if (!waitForVlmScores(views.frontier_ids)) {
      RCLCPP_WARN(
        get_logger(),
        "VLM scores timeout; soft-failing still-unrated children to score=1");
      applyLatestScoresToBrain();
      brain_->softFailUnrated(1);
      publishTree();
      return true;
    }

    applyLatestScoresToBrain();
    publishTree();
    publishPhase("selecting", statusNodeId(), 0, false, "VLM scores applied");
    return true;
  }

  explorer_msgs::msg::FrontierViews buildFrontierViews(
    const std::vector<uint32_t> & child_ids)
  {
    explorer_msgs::msg::FrontierViews msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now();

    if (cached_images_.empty() || cached_orientations_.empty()) {
      return msg;
    }

    const explorer_mission::FrontierTree * tree = brain_->frontierTree();
    if (!tree && !brain_->wantsMapImage()) {
      return msg;
    }

    updateRobotPoseFromTf();
    std::vector<cv::Point2f> labeled;
    for (uint32_t child_id : child_ids) {
      cv::Point2f fpos;
      if (tree) {
        const explorer_mission::TreeNode * node = tree->find(child_id);
        if (!node) {
          continue;
        }
        fpos = node->position;
      } else {
        const auto p = brain_->frontierPosition(child_id);
        if (!p) {
          continue;
        }
        fpos = *p;
      }
      labeled.push_back(fpos);
      const double dx = fpos.x - current_pos_.x;
      const double dy = fpos.y - current_pos_.y;
      double target_yaw_deg = std::atan2(dy, dx) * 180.0 / M_PI;
      while (target_yaw_deg < 0.0) {
        target_yaw_deg += 360.0;
      }
      while (target_yaw_deg >= 360.0) {
        target_yaw_deg -= 360.0;
      }

      size_t best_idx = 0;
      double best_diff = angularDifference(target_yaw_deg, cached_orientations_[0]);
      for (size_t i = 1; i < cached_orientations_.size(); ++i) {
        const double diff = angularDifference(target_yaw_deg, cached_orientations_[i]);
        if (diff < best_diff) {
          best_diff = diff;
          best_idx = i;
        }
      }

      msg.images.push_back(cached_images_[best_idx]);
      msg.frontier_ids.push_back(child_id);
    }
    if (brain_->wantsMapImage() && !msg.frontier_ids.empty()) {
      // Aitha 2025 Sec. 3.3: annotated top-down map, frontiers labeled 1..N
      // in the same order as the views.
      msg.images.push_back(renderChoiceMap(labeled));
      msg.frontier_ids.push_back(explorer_mission::kVlmMapImageId);
    }
    return msg;
  }

  sensor_msgs::msg::CompressedImage renderChoiceMap(const std::vector<cv::Point2f> & frontiers)
  {
    sensor_msgs::msg::CompressedImage out;
    out.format = "jpeg";
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        return out;
      }
      grid = latest_grid_;
    }
    const int W = static_cast<int>(grid.info.width);
    const int H = static_cast<int>(grid.info.height);
    const double res = grid.info.resolution;
    const double ox = grid.info.origin.position.x;
    const double oy = grid.info.origin.position.y;
    int x0 = W, y0 = H, x1 = -1, y1 = -1;
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        if (grid.data[static_cast<size_t>(y) * W + x] >= 0) {
          x0 = std::min(x0, x); x1 = std::max(x1, x);
          y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
      }
    }
    if (x1 < 0) {
      return out;
    }
    const int m = 10;
    x0 = std::max(0, x0 - m); y0 = std::max(0, y0 - m);
    x1 = std::min(W - 1, x1 + m); y1 = std::min(H - 1, y1 + m);
    const int w = x1 - x0 + 1;
    const int h = y1 - y0 + 1;
    cv::Mat img(h, w, CV_8UC3);
    for (int r = 0; r < h; ++r) {
      const int gy = y1 - r;  // flip: map +y is image up
      for (int c = 0; c < w; ++c) {
        const int8_t v = grid.data[static_cast<size_t>(gy) * W + (x0 + c)];
        cv::Vec3b col = v < 0 ? cv::Vec3b(128, 128, 128) :
          (v >= 50 ? cv::Vec3b(0, 0, 0) : cv::Vec3b(255, 255, 255));
        img.at<cv::Vec3b>(r, c) = col;
      }
    }
    const double s = 640.0 / static_cast<double>(std::max(w, h));
    cv::Mat big;
    cv::resize(img, big, cv::Size(), s, s, s >= 1.0 ? cv::INTER_NEAREST : cv::INTER_AREA);
    auto px = [&](const cv::Point2f & p) {
      const double gx = (p.x - ox) / res - x0;
      const double gy = (p.y - oy) / res - y0;
      return cv::Point(static_cast<int>(gx * s), static_cast<int>((h - 1 - gy) * s));
    };
    for (size_t i = 1; i < robot_path_.size(); ++i) {
      cv::line(big, px(robot_path_[i - 1]), px(robot_path_[i]), cv::Scalar(255, 0, 0), 2);
    }
    for (const auto & sp : scan_points_) {
      cv::circle(big, px(sp), 4, cv::Scalar(0, 200, 0), cv::FILLED);
    }
    for (size_t i = 0; i < frontiers.size(); ++i) {
      const cv::Point c = px(frontiers[i]);
      // Exactly one label per frontier (Aitha 2025 style): a numbered purple
      // marker at the frontier centroid. Earlier versions also drew a second,
      // offset purple copy of the number next to the marker, so every frontier
      // showed two numbers (ambiguous when frontiers are close together).
      const std::string label = std::to_string(i + 1);
      const int font = cv::FONT_HERSHEY_SIMPLEX;
      const double fs = 0.6;
      const int th = 2;
      int base = 0;
      const cv::Size ts = cv::getTextSize(label, font, fs, th, &base);
      const int r = std::max(12, ts.width / 2 + 6);
      cv::circle(big, c, r + 2, cv::Scalar(255, 255, 255), cv::FILLED, cv::LINE_AA);
      cv::circle(big, c, r, cv::Scalar(200, 0, 200), cv::FILLED, cv::LINE_AA);
      cv::putText(big, label, c + cv::Point(-ts.width / 2, ts.height / 2), font, fs,
        cv::Scalar(255, 255, 255), th, cv::LINE_AA);
    }
    const cv::Point rc = px(current_pos_);
    const double yaw = current_yaw_deg_ * M_PI / 180.0;
    cv::arrowedLine(big, rc, rc + cv::Point(static_cast<int>(22 * std::cos(yaw)),
      static_cast<int>(-22 * std::sin(yaw))), cv::Scalar(0, 165, 255), 3, cv::LINE_8, 0, 0.35);
    cv::circle(big, rc, 6, cv::Scalar(0, 0, 255), cv::FILLED);
    std::vector<uchar> buf;
    cv::imencode(".jpg", big, buf, {cv::IMWRITE_JPEG_QUALITY, 90});
    out.data.assign(buf.begin(), buf.end());
    return out;
  }

  bool waitForVlmScores(const std::vector<uint32_t> & expected_ids)
  {
    std::set<uint32_t> expected(expected_ids.begin(), expected_ids.end());
    {
      std::lock_guard<std::mutex> lock(scores_mutex_);
      scores_received_ = false;
      for (uint32_t id : expected_ids) {
        accumulated_scores_.erase(id);
        accumulated_reasonings_.erase(id);
      }
    }

    explorer_msgs::msg::FrontierViews views = buildFrontierViews(expected_ids);
    vlm_views_pub_->publish(views);
    if (publish_debug_topics_ && debug_vlm_batch_pub_) {
      debug_vlm_batch_pub_->publish(views);
    }

    const auto start = now();
    while (rclcpp::ok() && (now() - start).seconds() < vlm_scores_timeout_s_) {
      rclcpp::sleep_for(std::chrono::milliseconds(100));
      std::lock_guard<std::mutex> lock(scores_mutex_);
      if (!scores_received_ && accumulated_scores_.empty()) {
        continue;
      }
      size_t rated = 0;
      bool early = false;
      for (uint32_t id : expected) {
        const auto it = accumulated_scores_.find(id);
        if (it == accumulated_scores_.end()) {
          continue;
        }
        ++rated;
        if (static_cast<int>(it->second) >= early_nav_min_score_) {
          early = true;
        }
      }
      if (early) {
        RCLCPP_INFO(
          get_logger(),
          "Early nav: at least one frontier scored >= %d (%zu/%zu rated)",
          early_nav_min_score_, rated, expected.size());
        applyLatestScoresToBrainLocked();
        return true;
      }
      if (rated == expected.size() && !expected.empty()) {
        applyLatestScoresToBrainLocked();
        return true;
      }
    }
    return false;
  }

  void applyLatestScoresToBrain()
  {
    std::lock_guard<std::mutex> lock(scores_mutex_);
    applyLatestScoresToBrainLocked();
  }

  void applyLatestScoresToBrainLocked()
  {
    if (!brain_ || accumulated_scores_.empty()) {
      return;
    }
    std::unordered_map<uint32_t, uint8_t> batch;
    for (const auto & entry : accumulated_scores_) {
      batch[entry.first] = entry.second;
    }
    brain_->onVlmScores(batch);
  }

  static double angularDifference(double angle1, double angle2)
  {
    double diff = angle1 - angle2;
    if (diff > 180.0) {
      diff -= 360.0;
    } else if (diff < -180.0) {
      diff += 360.0;
    }
    return std::abs(diff);
  }

  bool updateRobotPoseFromTf()
  {
    try {
      const auto transform = tf_buffer_.lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));
      current_pos_ = Point2f(
        static_cast<float>(transform.transform.translation.x),
        static_cast<float>(transform.transform.translation.y));
      tf2::Quaternion q(
        transform.transform.rotation.x,
        transform.transform.rotation.y,
        transform.transform.rotation.z,
        transform.transform.rotation.w);
      tf2::Matrix3x3 m(q);
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      m.getRPY(roll, pitch, yaw);
      current_yaw_deg_ = yaw * 180.0 / M_PI;
      tf_received_ = true;
      if (robot_path_.empty() ||
        explorer_mission::euclideanDist(robot_path_.back(), current_pos_) > 0.05)
      {
        robot_path_.push_back(current_pos_);
      }
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "TF lookup failed: %s", ex.what());
      return false;
    }
  }

  void waitForStartSignal()
  {
    if (!wait_for_start_signal_) {
      return;
    }
    publishPhase(
      "waiting_for_start", 0, 0, false, "waiting for /exploration/start");
    RCLCPP_INFO(
      get_logger(), "Waiting for /exploration/start (timeout %.0fs)",
      start_signal_timeout_s_);
    std::unique_lock<std::mutex> lock(start_mu_);
    const double budget_s = start_signal_timeout_s_ > 0.0 ? start_signal_timeout_s_ : 0.0;
    const bool signaled = start_cv_.wait_for(
      lock, std::chrono::duration<double>(budget_s),
      [this]() {return start_signaled_.load();});
    if (!signaled) {
      start_signal_timeout_.store(true);
      start_signaled_.store(true);
      RCLCPP_ERROR(
        get_logger(),
        "Timed out waiting for /exploration/start after %.0fs — starting anyway",
        start_signal_timeout_s_);
    }
  }

  /// Block until /grid_map arrives with a sequence newer than the scan, or `bound_s`.
  void waitForGridUpdatedAfterScan(double bound_s)
  {
    const uint64_t seen = grid_rx_seq_.load(std::memory_order_relaxed);
    const auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
      if (grid_rx_seq_.load(std::memory_order_relaxed) > seen) {
        return;
      }
      const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (elapsed >= bound_s) {
        RCLCPP_WARN(
          get_logger(),
          "No /grid_map received after scan within %.1fs", bound_s);
        return;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
  }

  bool performScanIfNeeded(bool force = false)
  {
    rclcpp::sleep_for(std::chrono::milliseconds(100));

    bool should_scan = force;
    if (!should_scan) {
      // Legacy distance heuristic removed: callers pass force on unvisited arrivals.
      return true;
    }

    if (!rotate_client_->wait_for_action_server(std::chrono::seconds(5))) {
      return false;
    }

    const char * scan_why = (counter_ == 0)
      ? "rotate_360 first scan"
      : "rotate_360 (unvisited frontier)";
    publishPhase("scanning", statusNodeId(), 0, false, scan_why);

    auto goal = Rotate360::Goal();
    auto future = rotate_client_->async_send_goal(goal);
    if (future.wait_for(std::chrono::seconds(120)) != std::future_status::ready) {
      cached_images_.clear();
      cached_orientations_.clear();
      return false;
    }

    const auto goal_handle = future.get();
    if (!goal_handle) {
      return false;
    }

    auto result_future = rotate_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(120)) != std::future_status::ready) {
      rotate_client_->async_cancel_goal(goal_handle);
      cached_images_.clear();
      cached_orientations_.clear();
      return false;
    }

    const auto wrapped = result_future.get();
    bool rotate_ok = false;
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result->success) {
      cached_images_ = wrapped.result->cached_images;
      cached_orientations_ = wrapped.result->cached_orientations;
      rotate_ok = true;
    } else {
      cached_images_.clear();
      cached_orientations_.clear();
    }
    last_scan_position_ = current_pos_;
    scan_points_.push_back(current_pos_);
    ++counter_;
    publishPhase("scanning", statusNodeId(), 0, false, "rotate_360 done");
    return rotate_ok;
  }

  bool returnToScanPoseWithRetry(uint32_t scan_id, const cv::Point2f & scan_pose)
  {
    updateRobotPoseFromTf();
    const double dist_m = std::hypot(
      static_cast<double>(current_pos_.x - scan_pose.x),
      static_cast<double>(current_pos_.y - scan_pose.y));
    if (goal_accept_radius_m_ > 0.0 && dist_m <= goal_accept_radius_m_) {
      RCLCPP_INFO(
        get_logger(),
        "Already within %.2f m of scan node %u (dist=%.3f); skip return-home nav",
        goal_accept_radius_m_, scan_id, dist_m);
      return_home_guard_.onReturnHomeSucceeded();
      return true;
    }

    publishPhase(
      "backtracking", statusNodeId(), scan_id, false,
      "nav/plan failed — return to scan node before next frontier");

    for (int attempt = 1; attempt <= return_home_max_attempts_; ++attempt) {
      if (navigateWithUnstickRecovery(scan_pose, scan_pose).ok) {
        return_home_guard_.onReturnHomeSucceeded();
        return true;
      }

      updateRobotPoseFromTf();
      const double d = std::hypot(
        static_cast<double>(current_pos_.x - scan_pose.x),
        static_cast<double>(current_pos_.y - scan_pose.y));
      if (goal_accept_radius_m_ > 0.0 && d <= goal_accept_radius_m_) {
        return_home_guard_.onReturnHomeSucceeded();
        return true;
      }

      RCLCPP_WARN(
        get_logger(),
        "Return to scan node %u failed (attempt %d/%d); retrying.",
        scan_id, attempt, return_home_max_attempts_);
      rclcpp::sleep_for(std::chrono::seconds(1));
    }

    RCLCPP_ERROR(
      get_logger(),
      "Return to scan node %u abandoned after %d attempts; clearing return-home guard",
      scan_id, return_home_max_attempts_);
    return_home_guard_.onReturnHomeAbandoned();
    return false;
  }

  struct NavAttemptResult
  {
    bool ok{false};
    bool mark_frontier_dead{true};
    bool terminate_stuck{false};
  };

  bool nearPose(const cv::Point2f & pose) const
  {
    if (goal_accept_radius_m_ <= 0.0) {
      return false;
    }
    return std::hypot(
      static_cast<double>(current_pos_.x - pose.x),
      static_cast<double>(current_pos_.y - pose.y)) <= goal_accept_radius_m_;
  }

  bool hasAlternateScanPose(uint32_t exclude_id) const
  {
    for (const auto & entry : scan_poses_) {
      if (entry.first == exclude_id) {
        continue;
      }
      return true;
    }
    return false;
  }

  /// After return-to-prior fails, try other visited scan poses (nearest first).
  bool navigateToAlternateScanPose(uint32_t exclude_id)
  {
    updateRobotPoseFromTf();
    std::vector<std::pair<double, cv::Point2f>> candidates;
    candidates.reserve(scan_poses_.size());
    for (const auto & entry : scan_poses_) {
      if (entry.first == exclude_id) {
        continue;
      }
      const double d = std::hypot(
        static_cast<double>(current_pos_.x - entry.second.x),
        static_cast<double>(current_pos_.y - entry.second.y));
      candidates.emplace_back(d, entry.second);
    }
    std::sort(candidates.begin(), candidates.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    for (const auto & c : candidates) {
      RCLCPP_WARN(
        get_logger(),
        "Stuck recovery: trying alternate sanctuary at (%.2f, %.2f) dist=%.2f",
        c.second.x, c.second.y, c.first);
      if (navigateToPosition(c.second, c.second)) {
        return true;
      }
      if (nearPose(c.second)) {
        return true;
      }
    }
    return false;
  }

  bool theoreticalPlanTo(const cv::Point2f & pose)
  {
    updateRobotPoseFromTf();
    if (nearPose(pose)) {
      return true;
    }
    if (navigation_mode_ == "nav2" && nav2_navigator_) {
      return nav2_navigator_->computePathExists(
        pose.x, pose.y, 0.0, map_frame_, 15.0);
    }
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        // No map yet — cannot claim a discrete path exists.
        return false;
      }
      grid = latest_grid_;
    }
    return planLattice(grid, pose.x, pose.y).ok;
  }

  explorer_mission::DiscreteNavConfig makeDiscreteNavConfig() const
  {
    explorer_mission::DiscreteNavConfig cfg;
    cfg.robot_radius_m = discrete_robot_radius_m_;
    cfg.goal_tol_m = discrete_goal_tol_m_;
    cfg.allow_unknown = discrete_allow_unknown_;
    cfg.unknown_step_cost = unknown_step_cost_;
    return cfg;
  }

  explorer_mission::ExplorationBrainConfig makeBrainConfig() const
  {
    explorer_mission::ExplorationBrainConfig cfg;
    cfg.dfs_prefer_highest_openness = dfs_prefer_highest_openness_;
    cfg.parent_to_nearest_node = parent_to_nearest_node_;
    cfg.blacklist_readmit_steps = blacklist_readmit_steps_;
    cfg.blacklist_max_retries = blacklist_max_retries_;
    cfg.greedy_clearance_weight = static_cast<float>(greedy_clearance_weight_);
    cfg.greedy_min_clearance_m = static_cast<float>(greedy_min_clearance_m_);
    cfg.choice_blacklist_radius_m = static_cast<float>(choice_blacklist_radius_m_);
    cfg.choice_max_frontiers = choice_max_frontiers_;
    return cfg;
  }

  explorer_mission::AntistuckPlanOptions planOptions() const
  {
    explorer_mission::AntistuckPlanOptions opt;
    opt.use_optimistic = optimistic_plan_;
    opt.optimistic_radius_m = optimistic_inflation_m_;
    opt.relax_goal = goal_relaxation_;
    opt.stamp_traversed_free = optimistic_plan_ || goal_relaxation_;
    opt.force_free_patches = goal_relaxation_;
    opt.free_patch_radius_m = discrete_robot_radius_m_;
    opt.traversed_xy = traversed_xy_;
    return opt;
  }

  explorer_mission::DiscretePlanResult planLattice(
    const nav_msgs::msg::OccupancyGrid & grid, double goal_x, double goal_y) const
  {
    auto cfg = makeDiscreteNavConfig();
    if (gridmap_split_) {
      cfg.robot_radius_m = globalRadiusM();
    }
    return explorer_mission::planWithFallbacks(
      grid, current_pos_.x, current_pos_.y, current_yaw_deg_,
      goal_x, goal_y, cfg, planOptions());
  }

  /// Prudent lattice on /grid_map, then (split + optimistic) the deflated
  /// local-overlay plan. Shared by navigateSplit and the inaccessible check.
  explorer_mission::DiscretePlanResult planGlobalChain(
    const nav_msgs::msg::OccupancyGrid & grid,
    double goal_x, double goal_y, bool * optimistic_used)
  {
    if (optimistic_used != nullptr) {
      *optimistic_used = false;
    }
    auto gp = planLattice(grid, goal_x, goal_y);
    if (gp.ok || !(gridmap_split_ && split_optimistic_global_)) {
      return gp;
    }
    nav_msgs::msg::OccupancyGrid local;
    bool have_local = false;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (have_local_grid_) {
        local = latest_local_grid_;
        have_local = true;
      }
    }
    const auto merged = have_local
      ? explorer_mission::overlayLocalOnGlobal(grid, local) : grid;
    auto cfg = makeDiscreteNavConfig();
    cfg.robot_radius_m = split_recovery_radius_m_;
    auto opt = planOptions();
    opt.stamp_traversed_free = true;
    opt.traversed_xy = traversed_xy_;
    gp = explorer_mission::planWithFallbacks(
      merged, current_pos_.x, current_pos_.y, current_yaw_deg_,
      goal_x, goal_y, cfg, opt);
    if (gp.ok && optimistic_used != nullptr) {
      *optimistic_used = true;
    }
    return gp;
  }

  double globalRadiusM() const
  {
    return split_global_radius_m_ > 0.0 ? split_global_radius_m_ : discrete_robot_radius_m_;
  }

  /// Latest local grid (falls back to the global grid when none has arrived).
  bool copyLocalGrid(nav_msgs::msg::OccupancyGrid * out)
  {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (have_local_grid_) {
      *out = latest_local_grid_;
      return true;
    }
    if (have_grid_) {
      *out = latest_grid_;
      return true;
    }
    return false;
  }

  /// LOCAL planner: drive to `target` through the local (overwriting) map with
  /// the small footprint, replanning every few translate steps so fresh
  /// observations (including cleared false blockages) are used.
  bool localDriveTo(double tx, double ty, double tol_m, double radius_m)
  {
    int iters = 0;
    int exec_fails = 0;
    int plan_fails = 0;
    while (rclcpp::ok()) {
      updateRobotPoseFromTf();
      if (std::hypot(current_pos_.x - tx, current_pos_.y - ty) <= tol_m) {
        return true;
      }
      if (++iters > split_max_local_iters_) {
        RCLCPP_WARN(get_logger(), "Local planner: iteration cap toward (%.2f, %.2f)", tx, ty);
        return false;
      }
      nav_msgs::msg::OccupancyGrid local;
      if (!copyLocalGrid(&local)) {
        return false;
      }
      auto cfg = makeDiscreteNavConfig();
      cfg.robot_radius_m = radius_m;
      cfg.goal_tol_m = tol_m;
      const auto lp = explorer_mission::planOnOccupancy(
        local, current_pos_.x, current_pos_.y, current_yaw_deg_, tx, ty, 0.0, cfg);
      ++split_local_plans_;
      if (!lp.ok) {
        ++split_local_plan_fails_;
        // A fresh depth frame may still be integrating; retry once.
        if (++plan_fails >= 2) {
          return false;
        }
        rclcpp::sleep_for(std::chrono::milliseconds(400));
        continue;
      }
      plan_fails = 0;
      const auto chunk = explorer_mission::truncatePlanTranslates(
        lp.steps, split_replan_translate_steps_);
      if (chunk.empty()) {
        return true;
      }
      if (!executeDiscretePlan(chunk)) {
        if (++exec_fails >= 3) {
          return false;
        }
      }
      // Let the mapper integrate the new view before replanning.
      rclcpp::sleep_for(std::chrono::milliseconds(250));
    }
    return false;
  }

  /// Follow sparse global waypoints with the local planner. Intermediate
  /// waypoints the local planner cannot reach are skipped; the final one is
  /// required.
  bool followWaypoints(
    const std::vector<explorer_mission::XY> & wps,
    double gx, double gy, double final_tol_m, double local_radius_m)
  {
    for (std::size_t i = 0; i < wps.size(); ++i) {
      const bool last = (i + 1 == wps.size());
      const double tx = last ? gx : wps[i].x;
      const double ty = last ? gy : wps[i].y;
      const double tol = last ? final_tol_m : split_waypoint_tol_m_;
      if (!localDriveTo(tx, ty, tol, local_radius_m)) {
        if (!last) {
          ++split_waypoints_skipped_;
          continue;
        }
        return false;
      }
    }
    return true;
  }

  /// GLOBAL planner (prudent footprint, add-only map) -> sparse waypoints ->
  /// LOCAL planner.
  bool navigateSplit(double goal_x, double goal_y)
  {
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        return false;
      }
      grid = latest_grid_;
    }
    bool optimistic = false;
    auto gp = planGlobalChain(grid, goal_x, goal_y, &optimistic);
    if (optimistic) {
      ++split_optimistic_plans_;
      RCLCPP_WARN(
        get_logger(),
        "Split: prudent global plan failed; optimistic (r=%.2f, local overlay) plan ok "
        "-> (%.2f, %.2f)", split_recovery_radius_m_, goal_x, goal_y);
    }
    if (!gp.ok) {
      RCLCPP_WARN(
        get_logger(), "Split: global plan failed to (%.2f, %.2f) r=%.2f expansions=%zu",
        goal_x, goal_y, globalRadiusM(), gp.expansions);
      return false;
    }
    const auto poses = explorer_mission::latticePlanPoses(
      gp.steps, current_pos_.x, current_pos_.y, current_yaw_deg_);
    auto wps = explorer_mission::thinWaypoints(poses, split_waypoint_spacing_m_);
    if (wps.empty()) {
      wps.push_back(explorer_mission::XY{goal_x, goal_y});
    }
    ++split_global_plans_;
    split_waypoints_total_ += static_cast<int>(wps.size());
    RCLCPP_INFO(
      get_logger(), "Split: global plan %zu lattice poses -> %zu waypoints -> (%.2f, %.2f)",
      poses.size(), wps.size(), goal_x, goal_y);
    const bool ok =
      followWaypoints(wps, goal_x, goal_y, discrete_goal_tol_m_, split_local_radius_m_);
    if (ok && optimistic) {
      ++split_optimistic_success_;
    }
    return ok;
  }

  /// Stuck recovery for the split: deflate the global footprint, overlay the
  /// local map's current view on the add-only global map, and send the local
  /// planner waypoints back to a recently visited well-clear pose.
  bool splitRecovery()
  {
    ++split_recovery_attempts_;
    updateRobotPoseFromTf();
    nav_msgs::msg::OccupancyGrid global;
    nav_msgs::msg::OccupancyGrid local;
    bool have_local = false;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        return false;
      }
      global = latest_grid_;
      if (have_local_grid_) {
        local = latest_local_grid_;
        have_local = true;
      }
    }
    const auto merged = have_local
      ? explorer_mission::overlayLocalOnGlobal(global, local) : global;
    explorer_mission::SafeRetreatParams sp;
    sp.min_clearance_m = split_recovery_min_clearance_m_;
    sp.min_dist_m = split_recovery_min_dist_m_;
    sp.max_dist_m = split_recovery_max_dist_m_;
    const auto targets = explorer_mission::pickSafeRetreatTargets(
      traversed_xy_, merged,
      explorer_mission::XY{current_pos_.x, current_pos_.y}, sp);
    RCLCPP_WARN(
      get_logger(),
      "Split recovery: deflate global r %.2f -> %.2f, %zu safe targets (history=%zu)",
      globalRadiusM(), split_recovery_radius_m_, targets.size(), traversed_xy_.size());
    publishPhase(
      "unsticking", statusNodeId(), 0, false,
      "split recovery: deflated global plan to known-safe pose");
    for (const auto & t : targets) {
      auto cfg = makeDiscreteNavConfig();
      cfg.robot_radius_m = split_recovery_radius_m_;
      cfg.goal_tol_m = split_waypoint_tol_m_;
      auto opt = planOptions();
      opt.stamp_traversed_free = true;
      opt.traversed_xy = traversed_xy_;
      const auto gp = explorer_mission::planWithFallbacks(
        merged, current_pos_.x, current_pos_.y, current_yaw_deg_, t.x, t.y, cfg, opt);
      if (!gp.ok) {
        RCLCPP_WARN(
          get_logger(), "Split recovery: no deflated plan to (%.2f, %.2f)", t.x, t.y);
        continue;
      }
      auto wps = explorer_mission::thinWaypoints(
        explorer_mission::latticePlanPoses(
          gp.steps, current_pos_.x, current_pos_.y, current_yaw_deg_),
        split_waypoint_spacing_m_);
      if (wps.empty()) {
        wps.push_back(t);
      }
      const double local_r = std::min(split_local_radius_m_, split_recovery_radius_m_);
      if (followWaypoints(wps, t.x, t.y, split_waypoint_tol_m_, local_r)) {
        ++split_recovery_success_;
        RCLCPP_INFO(
          get_logger(), "Split recovery: reached safe pose (%.2f, %.2f); restoring r=%.2f",
          t.x, t.y, globalRadiusM());
        return true;
      }
    }
    return false;
  }

  /// NEW-frontier nav fail policy: inaccessible vs stuck recovery.
  NavAttemptResult navigateNewGoalWithRecovery(
    uint32_t goal_id,
    const cv::Point2f & goal_pos,
    const cv::Point2f & look_at,
    uint32_t prior_id)
  {
    const rclcpp::Time nav_start = now();
    if (navigateToPosition(goal_pos, look_at)) {
      return NavAttemptResult{true, false, false};
    }
    const double nav_dt_s = (now() - nav_start).seconds();
    const bool nav_substantive = explorer_mission::isSubstantiveNavAttempt(nav_dt_s);

    const uint16_t nav_error_code =
      (nav2_navigator_ != nullptr) ? nav2_navigator_->lastErrorCode() : 0;
    const std::string nav_error =
      (nav2_navigator_ != nullptr) ? nav2_navigator_->lastError() : std::string{};

    const bool prior_known = scan_poses_.count(prior_id) != 0;
    const cv::Point2f prior_pose = scanPoseFor(prior_id);
    const bool prior_plan_ok = prior_known && theoreticalPlanTo(prior_pose);

    // Explicit NEW-goal ComputePath check (captures error_code for logging /
    // definitive-unreachable gating). Do not treat TF/timeout/unknown as inaccessible.
    bool new_goal_plan_ok = false;
    uint16_t new_plan_code = 0;
    std::string new_plan_err;
    updateRobotPoseFromTf();
    if (nearPose(goal_pos)) {
      new_goal_plan_ok = true;
    } else if (navigation_mode_ == "nav2" && nav2_navigator_) {
      new_goal_plan_ok = nav2_navigator_->computePathExists(
        goal_pos.x, goal_pos.y, 0.0, map_frame_, 15.0);
      new_plan_code = nav2_navigator_->lastErrorCode();
      new_plan_err = nav2_navigator_->lastError();
    } else {
      nav_msgs::msg::OccupancyGrid grid;
      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        if (have_grid_) {
          grid = latest_grid_;
        }
      }
      if (!grid.data.empty()) {
        bool optimistic = false;
        new_goal_plan_ok = planGlobalChain(
          grid, goal_pos.x, goal_pos.y, &optimistic).ok;
      }
      if (!new_goal_plan_ok) {
        new_plan_code = explorer_mission::kComputePathNoValidPath;
        new_plan_err = grid.data.empty()
          ? "discrete: no occupancy grid"
          : "discrete: no lattice path";
      }
    }
    const bool new_unreachable_definitive =
      !new_goal_plan_ok &&
      explorer_mission::isDefinitiveGoalUnreachable(new_plan_code);

    const double start_clearance = currentClearanceM();
    double cell_m = 0.05;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (have_grid_ && latest_grid_.info.resolution > 0.0) {
        cell_m = latest_grid_.info.resolution;
      }
    }
    const double start_thresh = explorer_mission::startOkClearanceThresholdM(
      gridmap_split_, unstick_min_clearance_m_, globalRadiusM(), cell_m);
    const bool start_ok = explorer_mission::isStartClearanceOk(
      start_clearance, start_thresh);

    RCLCPP_WARN(
      get_logger(),
      "NEW frontier nav fail: nav_dt=%.3fs substantive=%d nav_err='%s' nav_code=%u "
      "new_plan_ok=%d new_plan_code=%u new_plan_err='%s' definitive=%d "
      "prior_plan_ok=%d prior=%u start_clearance=%.3f start_ok=%d",
      nav_dt_s, static_cast<int>(nav_substantive),
      nav_error.c_str(), static_cast<unsigned>(nav_error_code),
      static_cast<int>(new_goal_plan_ok), static_cast<unsigned>(new_plan_code),
      new_plan_err.c_str(), static_cast<int>(new_unreachable_definitive),
      static_cast<int>(prior_plan_ok), prior_id,
      start_clearance, static_cast<int>(start_ok));

    auto fail_class = explorer_mission::classifyNewGoalNavFailure(
      prior_known, prior_plan_ok, new_goal_plan_ok, new_unreachable_definitive,
      start_ok, nav_substantive);
    if (fail_class == explorer_mission::NewGoalFailClass::kInaccessible) {
      const double dist = have_inaccessible_pose_
        ? std::hypot(
            static_cast<double>(current_pos_.x - last_inaccessible_xy_.x),
            static_cast<double>(current_pos_.y - last_inaccessible_xy_.y))
        : std::numeric_limits<double>::infinity();
      const bool downgrade = explorer_mission::shouldDowngradeRepeatedInaccessible(
        inaccessible_same_pose_count_, dist, 0.10);
      if (!have_inaccessible_pose_ || !(dist <= 0.10)) {
        inaccessible_same_pose_count_ = 1;
        last_inaccessible_xy_ = current_pos_;
        have_inaccessible_pose_ = true;
      } else {
        ++inaccessible_same_pose_count_;
      }
      if (downgrade) {
        fail_class = explorer_mission::NewGoalFailClass::kStuck;
        RCLCPP_WARN(
          get_logger(),
          "Repeated inaccessible verdict %.3f m from the previous one — "
          "treating as stuck",
          dist);
      }
    } else {
      inaccessible_same_pose_count_ = 0;
      have_inaccessible_pose_ = false;
    }
    const std::string fail_class_s =
      explorer_mission::newGoalFailClassCStr(fail_class);

    publishNavFailEvent(
      "classified", fail_class_s, "",
      goal_id, goal_pos, prior_id,
      nav_dt_s, nav_error_code, nav_error,
      prior_known, prior_plan_ok, new_goal_plan_ok, new_plan_code, new_plan_err,
      new_unreachable_definitive, start_clearance, start_ok);

    if (fail_class == explorer_mission::NewGoalFailClass::kInaccessible) {
      RCLCPP_WARN(
        get_logger(),
        "NEW frontier definitively unplannable (code=%u) and prior %u reachable "
        "(nav_dt=%.2fs start_ok) — mark inaccessible (no thrash)",
        static_cast<unsigned>(new_plan_code), prior_id, nav_dt_s);
      publishNavFailEvent(
        "resolved", fail_class_s, "mark_dead",
        goal_id, goal_pos, prior_id,
        nav_dt_s, nav_error_code, nav_error,
        prior_known, prior_plan_ok, new_goal_plan_ok, new_plan_code, new_plan_err,
        new_unreachable_definitive, start_clearance, start_ok);
      noteInaccessibleVerdict(goal_pos);
      ++inaccessible_verdicts_;
      return NavAttemptResult{false, true, false};
    }

    // Stuck: wedged start, prior unreachable, NEW still plannable, or inconclusive.
    ++stuck_events_;
    RCLCPP_WARN(
      get_logger(),
      "NEW frontier nav fail not definitive inaccessible — treating as stuck "
      "(will thrash then short retreat)");

    bool split_back_ok = false;
    if (gridmap_split_) {
      split_back_ok = splitRecovery();
    }
    if (!split_back_ok) {
      publishPhase(
        "unsticking", statusNodeId(), prior_id, false,
        "stuck recovery: wall thrash");
      for (int i = 0; i < unstick_max_attempts_; ++i) {
        runWallUnstick(i);
      }
    }

    updateRobotPoseFromTf();
    const auto retreat = explorer_mission::shortRetreatTarget(
      explorer_mission::Pose2d{current_pos_.x, current_pos_.y},
      explorer_mission::Pose2d{prior_pose.x, prior_pose.y},
      stuck_retreat_m_);
    const cv::Point2f retreat_pose(
      static_cast<float>(retreat.x), static_cast<float>(retreat.y));
    const double prior_dist_m = std::hypot(
      static_cast<double>(current_pos_.x) - prior_pose.x,
      static_cast<double>(current_pos_.y) - prior_pose.y);
    const double retreat_dist_m = std::hypot(
      static_cast<double>(current_pos_.x) - retreat_pose.x,
      static_cast<double>(current_pos_.y) - retreat_pose.y);
    RCLCPP_WARN(
      get_logger(),
      "Stuck recovery retreat %.2f m toward prior %u (prior is %.2f m away) "
      "-> (%.2f, %.2f)",
      retreat_dist_m, prior_id, prior_dist_m, retreat_pose.x, retreat_pose.y);
    publishPhase(
      "backtracking", statusNodeId(), prior_id, false,
      "stuck recovery: short retreat, not full return to previous frontier");
    // goal_accept_radius defaults to 1 m, which would treat a 1 m retreat as
    // already arrived. Require the robot to actually reach the retreat pose.
    const double retreat_accept_m = std::min(discrete_goal_tol_m_, 0.40);
    bool back_ok = split_back_ok;
    if (!back_ok) {
      applyCostmapInflation(0.0, 0.0);
      back_ok = navigateToPosition(retreat_pose, retreat_pose, retreat_accept_m);
      if (!back_ok) {
        for (int i = 0; i < unstick_max_attempts_ && !back_ok; ++i) {
          runWallUnstick(i);
          back_ok = navigateToPosition(retreat_pose, retreat_pose, retreat_accept_m);
        }
      }
      // Prefer any other visited scan pose over ending the episode.
      if (!back_ok) {
        back_ok = navigateToAlternateScanPose(prior_id);
      }
      applyCostmapInflation(nav2_inflation_radius_m_, mapper_inflation_m_);
    }
    updateRobotPoseFromTf();
    // nearPose alone is not a successful return if still wedged — that short-circuit
    // caused seed0 to "return", retry the bad NEW goal, then terminate_stuck.
    if (!back_ok &&
      std::hypot(
        static_cast<double>(current_pos_.x - retreat_pose.x),
        static_cast<double>(current_pos_.y - retreat_pose.y)) <= retreat_accept_m &&
      explorer_mission::isStartClearanceOk(
        currentClearanceM(), unstick_min_clearance_m_))
    {
      back_ok = true;
    }
    if (!back_ok && stubborn_recovery_) {
      RCLCPP_WARN(
        get_logger(),
        "Short retreat failed — Stubborn recovery, up to %d turn/forward tries",
        stubborn_max_tries_);
      if (runStubbornSequence()) {
        back_ok = true;
      }
    }
    if (!back_ok) {
      // Never terminate here. Mark NEW dead only if start is clear; otherwise
      // soft-skip (onNavFailed mark_dead=false drops from live, not geographic dead_).
      (void)hasAlternateScanPose(prior_id);
      updateRobotPoseFromTf();
      const double clearance_after = currentClearanceM();
      const bool start_ok_after = explorer_mission::isStartClearanceOk(
        clearance_after, unstick_min_clearance_m_);
      const bool mark_dead =
        explorer_mission::shouldMarkDeadAfterStuckRecovery(start_ok_after);
      const char * resolution = mark_dead
        ? "recovery_failed_mark_dead"
        : "recovery_failed_soft_skip";
      RCLCPP_ERROR(
        get_logger(),
        "Stuck recovery failed: cannot return to prior %u; %s "
        "(start_ok=%d clearance=%.3f)",
        prior_id, resolution,
        static_cast<int>(start_ok_after), clearance_after);
      publishNavFailEvent(
        "resolved", fail_class_s, resolution,
        goal_id, goal_pos, prior_id,
        nav_dt_s, nav_error_code, nav_error,
        prior_known, prior_plan_ok, new_goal_plan_ok, new_plan_code, new_plan_err,
        new_unreachable_definitive, clearance_after, start_ok_after);
      return NavAttemptResult{false, mark_dead, false};
    }

    RCLCPP_INFO(
      get_logger(),
      "Short retreat done (%.2f m, prior %u was %.2f m away); "
      "retrying NEW frontier with normal inflation",
      retreat_dist_m, prior_id, prior_dist_m);
    if (navigateToPosition(goal_pos, look_at)) {
      ++recovery_success_;
      publishNavFailEvent(
        "resolved", fail_class_s, "recovered",
        goal_id, goal_pos, prior_id,
        nav_dt_s, nav_error_code, nav_error,
        prior_known, prior_plan_ok, new_goal_plan_ok, new_plan_code, new_plan_err,
        new_unreachable_definitive, currentClearanceM(),
        explorer_mission::isStartClearanceOk(
          currentClearanceM(), unstick_min_clearance_m_));
      return NavAttemptResult{true, false, false};
    }
    updateRobotPoseFromTf();
    const double clearance_after = currentClearanceM();
    const bool start_ok_after = explorer_mission::isStartClearanceOk(
      clearance_after, unstick_min_clearance_m_);
    const bool mark_dead =
      explorer_mission::shouldMarkDeadAfterStuckRecovery(start_ok_after);
    // Still wedged: soft-skip this goal (mark_dead=false → erase live only).
    // Cap is 1 attempt — never leave the same goal live (seed1 31 min loop).
    const char * resolution = mark_dead
      ? "retry_failed_mark_dead"
      : (explorer_mission::shouldSoftSkipWedgedGoal(1)
           ? "wedged_soft_skip"
           : "wedged_keep_live");
    RCLCPP_WARN(
      get_logger(),
      "NEW frontier still unreachable after unstuck (start_ok=%d clearance=%.3f) "
      "%s mark_dead=%d",
      static_cast<int>(start_ok_after), clearance_after, resolution,
      static_cast<int>(mark_dead));
    publishNavFailEvent(
      "resolved", fail_class_s, resolution,
      goal_id, goal_pos, prior_id,
      nav_dt_s, nav_error_code, nav_error,
      prior_known, prior_plan_ok, new_goal_plan_ok, new_plan_code, new_plan_err,
      new_unreachable_definitive, clearance_after, start_ok_after);
    return NavAttemptResult{false, mark_dead, false};
  }

  double currentClearanceM()
  {
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (gridmap_split_ && have_local_grid_) {
        // Split: wedge checks use the current (overwriting) local view so a
        // stale add-only blockage does not make the robot look wedged.
        grid = latest_local_grid_;
      } else if (!have_grid_) {
        return std::numeric_limits<double>::infinity();
      } else {
        grid = latest_grid_;
      }
    }
    const auto c = explorer_mission::clearanceToOccupiedM(
      grid, current_pos_.x, current_pos_.y);
    return c.value_or(std::numeric_limits<double>::infinity());
  }

  uint16_t lastNavErrorCode() const
  {
    if (navigation_mode_ == "nav2" && nav2_navigator_) {
      return nav2_navigator_->lastErrorCode();
    }
    return explorer_mission::kNavErrorNone;
  }

  bool sendOneDiscreteMove(int direction, int steps)
  {
    DiscreteMove::Goal goal;
    goal.direction = static_cast<uint8_t>(direction);
    goal.steps = static_cast<uint32_t>(steps);
    auto future = discrete_move_client_->async_send_goal(goal);
    if (future.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
      return false;
    }
    const auto goal_handle = future.get();
    if (!goal_handle) {
      return false;
    }
    auto result_future = discrete_move_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(60)) != std::future_status::ready) {
      discrete_move_client_->async_cancel_goal(goal_handle);
      return false;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result->success) {
      return false;
    }
    updateRobotPoseFromTf();
    return true;
  }

  void runWallUnstick(int escalation_level)
  {
    // Alternate BACKWARD / FORWARD with increasing step count so we can escape
    // whether the occlusion is in front of or behind the robot (no Nav2).
    const auto motion = explorer_mission::unstickThrashMotion(escalation_level);
    const char * dir_name =
      motion.direction == explorer_mission::kUnstickBackward ? "BACKWARD" : "FORWARD";
    RCLCPP_WARN(
      get_logger(),
      "Wall unstick attempt %d/%d: DiscreteMove %s x%d (thrash, no Nav2)",
      escalation_level + 1, unstick_max_attempts_, dir_name, motion.steps);
    const bool thrash_ok = sendOneDiscreteMove(motion.direction, motion.steps);
    noteDiscreteOutcome(
      static_cast<uint8_t>(motion.direction), motion.steps, thrash_ok);
    if (!thrash_ok) {
      RCLCPP_WARN(
        get_logger(), "Wall unstick: DiscreteMove %s x%d failed",
        dir_name, motion.steps);
    }
  }

  bool setRemoteDoubleParam(
    const std::string & remote_node,
    const std::string & param_name,
    double value)
  {
    auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, remote_node);
    if (!client->wait_for_service(std::chrono::seconds(2))) {
      RCLCPP_WARN(
        get_logger(), "Param service unavailable for %s (skip %s=%.3f)",
        remote_node.c_str(), param_name.c_str(), value);
      return false;
    }
    auto future = client->set_parameters({rclcpp::Parameter(param_name, value)});
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_WARN(
        get_logger(), "Timed out setting %s on %s",
        param_name.c_str(), remote_node.c_str());
      return false;
    }
    const auto results = future.get();
    for (const auto & r : results) {
      if (!r.successful) {
        RCLCPP_WARN(
          get_logger(), "Failed setting %s on %s: %s",
          param_name.c_str(), remote_node.c_str(), r.reason.c_str());
        return false;
      }
    }
    return true;
  }

  void applyCostmapInflation(double nav2_radius_m, double mapper_inflation_m)
  {
    setRemoteDoubleParam(
      "/global_costmap/global_costmap",
      "inflation_layer.inflation_radius", nav2_radius_m);
    setRemoteDoubleParam(
      "/local_costmap/local_costmap",
      "inflation_layer.inflation_radius", nav2_radius_m);
    // One of these mappers is active depending on launch; both are best-effort.
    setRemoteDoubleParam("known_pose_pc_mapper", "obstacle_inflation_m", mapper_inflation_m);
    setRemoteDoubleParam("known_pose_mapper", "obstacle_inflation_m", mapper_inflation_m);
    // Allow a costmap / grid republish before the next NavigateToPose.
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  NavAttemptResult navigateWithUnstickRecovery(
    const cv::Point2f & goal_pos, const cv::Point2f & look_at)
  {
    if (navigateToPosition(goal_pos, look_at)) {
      return NavAttemptResult{true, false, false};
    }

    int unstick_attempts = 0;
    bool zero_inflation_done = false;
    while (true) {
      const uint16_t code = lastNavErrorCode();
      const double clearance = currentClearanceM();
      auto decision = explorer_mission::decideNavFailureRecovery(
        code, clearance, unstick_min_clearance_m_, unstick_attempts, unstick_max_attempts_,
        zero_inflation_done);
      RCLCPP_WARN(
        get_logger(),
        "Nav failed (error_code=%u clearance=%.3f attempts=%d/%d): "
        "unstick=%d zero_infl=%d mark=%d — %s",
        static_cast<unsigned>(code), clearance,
        unstick_attempts, unstick_max_attempts_,
        static_cast<int>(decision.attempt_unstick),
        static_cast<int>(decision.attempt_zero_inflation),
        static_cast<int>(decision.mark_frontier_dead),
        navigation_mode_ == "nav2" && nav2_navigator_ ?
        nav2_navigator_->lastError().c_str() : "n/a");

      if (decision.attempt_unstick) {
        runWallUnstick(unstick_attempts);
        ++unstick_attempts;
        if (navigateToPosition(goal_pos, look_at)) {
          return NavAttemptResult{true, false, false};
        }
        continue;
      }

      if (decision.attempt_zero_inflation) {
        RCLCPP_WARN(
          get_logger(),
          "Last-ditch recovery: NavigateToPose with zero inflation "
          "(nav2 radius=0, mapper inflate=0)");
        applyCostmapInflation(0.0, 0.0);
        const bool ok = navigateToPosition(goal_pos, look_at);
        applyCostmapInflation(nav2_inflation_radius_m_, mapper_inflation_m_);
        zero_inflation_done = true;
        if (ok) {
          return NavAttemptResult{true, false, false};
        }
        continue;
      }

      return NavAttemptResult{false, decision.mark_frontier_dead, false};
    }
  }

  bool navigateToPosition(
    const cv::Point2f & goal_pos,
    const cv::Point2f & look_at,
    double accept_radius_m = -1.0)
  {
    const double dx = look_at.x - current_pos_.x;
    const double dy = look_at.y - current_pos_.y;
    const double goal_yaw_deg = std::atan2(dy, dx) * 180.0 / M_PI;
    return navigateToGoal(goal_pos.x, goal_pos.y, goal_yaw_deg, accept_radius_m);
  }

  bool navigateToGoal(
    double goal_x, double goal_y, double goal_yaw_deg, double accept_radius_m = -1.0)
  {
    updateRobotPoseFromTf();
    const double accept_m =
      accept_radius_m >= 0.0 ? accept_radius_m : goal_accept_radius_m_;
    // Short-circuit before calling Nav2: goals at/near current pose (esp. return-home
    // to the scan node we never left) otherwise send NavigateToPose to self and fail.
    if (accept_m > 0.0) {
      const double dist_m = std::hypot(
        static_cast<double>(current_pos_.x) - goal_x,
        static_cast<double>(current_pos_.y) - goal_y);
      if (dist_m <= accept_m) {
        return true;
      }
    }
    if (navigation_mode_ == "nav2" && nav2_navigator_) {
      const double goal_yaw_rad = goal_yaw_deg * M_PI / 180.0;
      const bool ok = nav2_navigator_->navigateToPose(
        goal_x, goal_y, goal_yaw_rad, map_frame_,
        explorer_mission::kNavTotalTimeoutS,
        explorer_mission::kNavStuckTimeoutS,
        explorer_mission::kNavStuckDistanceM,
        [this]() {
          updateRobotPoseFromTf();
          nav2_navigator_->noteProgress(
            current_pos_.x, current_pos_.y,
            explorer_mission::kNavStuckDistanceM,
            explorer_mission::kNavStuckTimeoutS);
          return true;
        },
        accept_m);
      if (!ok) {
        RCLCPP_WARN(
          get_logger(), "Nav2 navigation failed: %s",
          nav2_navigator_->lastError().c_str());
      }
      return ok;
    }

    if (gridmap_split_) {
      return navigateSplit(goal_x, goal_y);
    }
    // Discrete lattice navigation (hexapod-faithful): plan in DiscreteMove space.
    nav_msgs::msg::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      if (!have_grid_) {
        RCLCPP_WARN(get_logger(), "Discrete nav: no /grid_map yet");
        return false;
      }
      grid = latest_grid_;
    }
    const auto planned = planLattice(grid, goal_x, goal_y);
    if (!planned.ok) {
      RCLCPP_WARN(
        get_logger(),
        "Discrete lattice plan failed to (%.2f, %.2f) expansions=%zu",
        goal_x, goal_y, planned.expansions);
      return false;
    }
    RCLCPP_INFO(
      get_logger(),
      "Discrete lattice plan: %zu batches, %zu expansions -> (%.2f, %.2f)",
      planned.steps.size(), planned.expansions, goal_x, goal_y);
    return executeDiscretePlan(planned.steps);
  }

  bool executeDiscretePlan(const std::vector<explorer_mission::NavigationStep> & plan)
  {
    for (const auto & step : plan) {
      int attempts = 0;
      while (true) {
        const bool ok = sendDiscreteMoveTimed(
          step.direction, static_cast<int>(step.steps), 120);
        noteDiscreteOutcome(step.direction, static_cast<int>(step.steps), ok);
        if (ok) {
          break;
        }
        const bool retry_forward = stubborn_recovery_ &&
          step.direction == explorer_mission::DIR_FORWARD &&
          !explorer_mission::shouldTriggerStubbornRecovery(
            consecutive_forward_fails_, forward_fail_trigger_);
        if (!retry_forward || ++attempts >= std::max(1, forward_fail_trigger_)) {
          return false;
        }
      }
    }
    return true;
  }

  bool sendDiscreteMoveTimed(uint8_t direction, int steps, int timeout_s)
  {
    DiscreteMove::Goal goal;
    goal.direction = direction;
    goal.steps = static_cast<uint32_t>(std::max(0, steps));
    auto future = discrete_move_client_->async_send_goal(goal);
    if (future.wait_for(std::chrono::seconds(timeout_s)) != std::future_status::ready) {
      return false;
    }
    const auto goal_handle = future.get();
    if (!goal_handle) {
      return false;
    }
    auto result_future = discrete_move_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(timeout_s)) != std::future_status::ready) {
      discrete_move_client_->async_cancel_goal(goal_handle);
      return false;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result->success) {
      return false;
    }
    updateRobotPoseFromTf();
    return true;
  }

  bool runStubbornSequence()
  {
    const int tries = std::max(1, stubborn_max_tries_);
    for (int i = 0; i < tries; ++i) {
      const auto motion = explorer_mission::stubbornRecoveryMotion(i);
      const bool ok = sendOneDiscreteMove(motion.direction, motion.steps);
      noteDiscreteOutcome(
        static_cast<uint8_t>(motion.direction), motion.steps, ok);
      RCLCPP_WARN(
        get_logger(),
        "Stubborn try %d/%d dir=%d steps=%d ok=%d",
        i + 1, tries, motion.direction, motion.steps, static_cast<int>(ok));
      if (motion.is_forward && ok) {
        return true;
      }
    }
    return false;
  }

  void noteDiscreteOutcome(uint8_t direction, int steps, bool ok)
  {
    const int n = std::max(0, steps);
    episode_steps_ += n;
    if (ok) {
      updateRobotPoseFromTf();
      if (traversed_xy_.size() < 4000) {
        traversed_xy_.emplace_back(current_pos_.x, current_pos_.y);
      }
      if (direction == explorer_mission::DIR_FORWARD) {
        consecutive_forward_fails_ = 0;
      }
    } else if (direction == explorer_mission::DIR_FORWARD) {
      consecutive_forward_fails_ += std::max(1, n);
    }
    if (brain_) {
      brain_->setEpisodeStep(episode_steps_ + blacklist_wait_steps_);
    }
  }

  void noteInaccessibleVerdict(const cv::Point2f & goal_pos)
  {
    if (!gt_navmesh_check_) {
      return;
    }
    const auto query = explorer_mission::queryNavmeshOdom(
      gt_socket_path_, current_pos_.x, current_pos_.y, goal_pos.x, goal_pos.y);
    const bool false_unreachable = query.ok &&
      explorer_mission::isFalseUnreachable(true, query.reachable);
    if (false_unreachable) {
      ++false_unreachable_count_;
    }
    RCLCPP_WARN(
      get_logger(),
      "gt navmesh inaccessible check ok=%d reachable=%d geodesic=%.2f "
      "false_unreachable=%d err='%s'",
      static_cast<int>(query.ok), static_cast<int>(query.reachable),
      query.geodesic_m, static_cast<int>(false_unreachable), query.error.c_str());
  }

  void writeAntistuckSummary(const std::string & reason) const
  {
    // Write to a temp file and rename so a concurrent reader never sees a
    // partial JSON document.
    const std::string tmp_path = "/tmp/antistuck_summary.json.tmp";
    {
    std::ofstream out(tmp_path);
    if (!out) {
      return;
    }
    out << "{\n"
        << "  \"false_unreachable_count\": " << false_unreachable_count_ << ",\n"
        << "  \"stuck_events\": " << stuck_events_ << ",\n"
        << "  \"recovery_success\": " << recovery_success_ << ",\n"
        << "  \"episode_steps\": " << episode_steps_ << ",\n"
        << "  \"episode_wall_s\": " << std::chrono::duration<double>(std::chrono::steady_clock::now() - episode_t0_).count() << ",\n"
        << "  \"frontiers_killed\": " << frontiers_killed_ << ",\n"
        << "  \"frontiers_soft_skipped\": " << frontiers_soft_skipped_ << ",\n"
        << "  \"inaccessible_verdicts\": " << inaccessible_verdicts_ << ",\n"
        << "  \"gridmap_split\": " << (gridmap_split_ ? "true" : "false") << ",\n"
        << "  \"split_global_plans\": " << split_global_plans_ << ",\n"
        << "  \"split_waypoints_total\": " << split_waypoints_total_ << ",\n"
        << "  \"split_waypoints_skipped\": " << split_waypoints_skipped_ << ",\n"
        << "  \"split_local_plans\": " << split_local_plans_ << ",\n"
        << "  \"split_local_plan_fails\": " << split_local_plan_fails_ << ",\n"
        << "  \"split_optimistic_plans\": " << split_optimistic_plans_ << ",\n"
        << "  \"split_optimistic_success\": " << split_optimistic_success_ << ",\n"
        << "  \"split_recovery_attempts\": " << split_recovery_attempts_ << ",\n"
        << "  \"split_recovery_success\": " << split_recovery_success_ << ",\n"
        << "  \"start_signal_timeout\": "
        << (start_signal_timeout_.load() ? "true" : "false") << ",\n"
        << "  \"termination_reason\": \"" << reason << "\"\n"
        << "}\n";
    }
    std::rename(tmp_path.c_str(), "/tmp/antistuck_summary.json");
  }

  int counter_{0};
  Point2f last_scan_position_{-1000.0f, -1000.0f};
  std::vector<Point2f> robot_path_;
  std::vector<Point2f> scan_points_;
  Point2f current_pos_{0.0f, 0.0f};
  double current_yaw_deg_{0.0};
  bool tf_received_{false};

  std::string map_frame_;
  std::string base_frame_;
  std::string navigation_mode_{"discrete"};
  double discrete_robot_radius_m_{0.20};
  double discrete_goal_tol_m_{0.40};
  bool discrete_allow_unknown_{true};
  int blacklist_readmit_steps_{0};
  int blacklist_max_retries_{3};
  bool optimistic_plan_{false};
  double optimistic_inflation_m_{0.10};
  bool goal_relaxation_{false};
  double unknown_step_cost_{1.0};
  double greedy_clearance_weight_{0.0};
  double greedy_min_clearance_m_{0.0};
  double choice_blacklist_radius_m_{0.15};
  int choice_max_frontiers_{5};
  bool stubborn_recovery_{false};
  int stubborn_max_tries_{10};
  int forward_fail_trigger_{10};
  int step_budget_{0};
  int initial_scan_retries_{3};
  int degenerate_start_retries_{3};
  int degenerate_retries_done_{0};
  int max_redetect_before_complete_{3};
  int kills_since_detect_{0};
  int kills_since_arrival_{0};
  int redetects_without_arrival_{0};
  size_t last_kept_frontiers_{0};
  std::atomic<uint64_t> grid_rx_seq_{0};
  bool wait_for_start_signal_{false};
  double start_signal_timeout_s_{300.0};
  std::atomic<bool> start_signaled_{false};
  std::atomic<bool> start_signal_timeout_{false};
  std::mutex start_mu_;
  std::condition_variable start_cv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  bool gt_navmesh_check_{false};
  std::string gt_socket_path_{"/tmp/habitat_engine.sock"};
  int episode_steps_{0};
  int blacklist_wait_steps_{0};
  int consecutive_forward_fails_{0};
  int false_unreachable_count_{0};
  int stuck_events_{0};
  int recovery_success_{0};
  std::vector<std::pair<double, double>> traversed_xy_;
  bool gridmap_split_{false};
  int frontiers_killed_{0};
  int frontiers_soft_skipped_{0};
  int inaccessible_verdicts_{0};
  int inaccessible_same_pose_count_{0};
  bool have_inaccessible_pose_{false};
  cv::Point2f last_inaccessible_xy_{0.0f, 0.0f};
  std::chrono::steady_clock::time_point episode_t0_{std::chrono::steady_clock::now()};
  std::string local_grid_topic_{"/local_grid_map"};
  double split_global_radius_m_{-1.0};
  double split_local_radius_m_{0.12};
  double split_waypoint_spacing_m_{1.0};
  double split_waypoint_tol_m_{0.30};
  int split_replan_translate_steps_{4};
  int split_max_local_iters_{40};
  double split_recovery_radius_m_{0.10};
  double split_recovery_min_clearance_m_{0.35};
  double split_recovery_min_dist_m_{0.75};
  double split_recovery_max_dist_m_{6.0};
  int split_global_plans_{0};
  int split_waypoints_total_{0};
  int split_waypoints_skipped_{0};
  int split_local_plans_{0};
  int split_local_plan_fails_{0};
  int split_recovery_attempts_{0};
  int split_recovery_success_{0};
  bool split_optimistic_global_{false};
  int split_optimistic_plans_{0};
  int split_optimistic_success_{0};
  double frontier_detection_radius_{50.0};
  double frontier_exclusion_radius_{1.0};
  int min_contour_pixels_{15};
  double vlm_scores_timeout_s_{120.0};
  bool publish_debug_topics_{false};
  std::string brain_id_{"vlm_tree_dfs"};
  bool dfs_prefer_highest_openness_{true};
  double goal_accept_radius_m_{1.0};
  bool parent_to_nearest_node_{true};
  int early_nav_min_score_{3};
  int return_home_max_attempts_{20};
  double unstick_min_clearance_m_{explorer_mission::kWedgeClearanceM};
  double stuck_retreat_m_{explorer_mission::kDefaultStuckRetreatM};
  int unstick_max_steps_{8};
  int unstick_max_attempts_{explorer_mission::kDefaultMaxUnstickAttempts};
  /// Nominal inflation restored after last-ditch zero-inflation retry.
  double nav2_inflation_radius_m_{0.22};
  double mapper_inflation_m_{0.05};

  explorer_mission::ReturnHomeGuard return_home_guard_;

  std::unique_ptr<explorer_mission::Nav2Navigator> nav2_navigator_;
  std::unique_ptr<explorer_mission::ExplorationBrain> brain_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  std::unordered_set<uint32_t> scanned_detect_keys_;
  std::map<uint32_t, cv::Point2f> scan_poses_;
  std::vector<cv::Point2f> greedy_visited_poses_;
  uint32_t greedy_detect_key_{0};
  std::map<uint32_t, uint8_t> accumulated_scores_;
  std::map<uint32_t, std::string> accumulated_reasonings_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp_action::Client<DiscreteMove>::SharedPtr discrete_move_client_;
  rclcpp_action::Client<Rotate360>::SharedPtr rotate_client_;

  std::mutex grid_mutex_;
  nav_msgs::msg::OccupancyGrid latest_grid_;
  bool have_grid_{false};
  nav_msgs::msg::OccupancyGrid latest_local_grid_;
  bool have_local_grid_{false};

  std::mutex costmap_mutex_;
  nav_msgs::msg::OccupancyGrid latest_costmap_;
  bool have_costmap_{false};

  std::mutex scores_mutex_;
  explorer_msgs::msg::FrontierOpennessScores latest_scores_;
  bool scores_received_{false};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<explorer_msgs::msg::FrontierOpennessScores>::SharedPtr vlm_scores_sub_;

  rclcpp::Publisher<explorer_msgs::msg::FrontierTree>::SharedPtr tree_pub_;
  rclcpp::Publisher<explorer_msgs::msg::ExplorationStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<explorer_msgs::msg::BrainDecisionEvent>::SharedPtr brain_decision_pub_;
  rclcpp::Publisher<explorer_msgs::msg::BrainGraphEdges>::SharedPtr brain_graph_edges_pub_;
  rclcpp::Publisher<explorer_msgs::msg::VlmChoiceEvent>::SharedPtr vlm_choice_pub_;
  rclcpp::Publisher<explorer_msgs::msg::NavFailEvent>::SharedPtr nav_fail_pub_;
  rclcpp::Publisher<explorer_msgs::msg::FrontierViews>::SharedPtr vlm_views_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr debug_events_pub_;
  rclcpp::Publisher<explorer_msgs::msg::FrontierViews>::SharedPtr debug_vlm_batch_pub_;

  std::vector<sensor_msgs::msg::CompressedImage> cached_images_;
  std::vector<double> cached_orientations_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ExploreNode>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  int rc = 0;
  if (!node->waitForDependencies()) {
    RCLCPP_ERROR(rclcpp::get_logger("explore"), "Failed to initialize dependencies.");
    rc = 1;
  } else {
    node->startExploration();
    // Linger so the latched exploration/status ("complete" + termination
    // reason) stays available to late subscribers (experiment collector).
    // On native Linux an episode can finish before the collector starts.
    // stop_sim.sh / Ctrl-C ends the process.
    while (rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
  }

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return rc;
}
