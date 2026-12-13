// BehaviorTree.CPP v4 action/condition nodes for "sort the objects into bins by colour".
//
// All nodes are synchronous (they block on MoveIt / the gripper / the detector). Shared
// task data lives in one TaskState object that every node gets a pointer to, while the
// tree XML (behavior_trees/sort_objects.xml) owns the control flow: loop, retries,
// fallback-to-recovery. Each failing node writes the first failing stage into the
// current attempt record, which is how the failure taxonomy is produced.
#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <memory>
#include <string>
#include <vector>

#include "pnp_task/bin_assignment.hpp"
#include "pnp_task/grasp_planner.hpp"
#include "pnp_task/task_interface.hpp"

namespace pnp_task
{

struct AttemptRecord
{
  Detection target;
  std::string bin;
  bool success{false};
  std::string failure_stage;
  double planning_time_s{0.0};
  int planning_attempts{0};
  double perception_time_s{0.0};
  double start_time{0.0};          // interface clock (sim time)
  double start_wall{0.0};          // steady clock
  double cycle_time_s{0.0};
  double cycle_wall_time_s{0.0};
  int grasp_candidates{0};
  int feasible_grasps{0};
  int grasps_tried{0};
  double expected_grasp_width_m{0.0};
  double measured_grasp_width_m{0.0};
  int escapes{0};                  // escapeUp() calls (start state was in collision)
};

struct TaskConfig
{
  bool use_ground_truth{false};
  int max_picks{0};                 // 0 = until no pickable object remains
  int max_total_attempts{8};        // hard stop for one run
  double attempt_timeout_s{120.0};  // per pick-and-place cycle (interface clock)
  int planning_attempts{3};         // planner retries per goal
  int max_grasps_to_try{4};         // candidates sent to the planner per attempt
  double lift_height{0.15};         // Cartesian retreat after grasping [m]
  double preplace_height{0.13};     // pre-place pose above the place pose [m]
  double empty_width{0.006};        // closed opening below this = nothing grasped [m]
  double width_tolerance{0.015};    // |measured - expected| allowed [m]
  bool use_sim_attach{true};        // weld the grasped object to the hand in Gazebo
  GraspParams grasp;
  SelectionParams selection;
};

struct TaskState
{
  TaskConfig config;
  BinAssigner bins;
  std::vector<Detection> detections;
  double last_detect_start{0.0};
  double last_detect_start_wall{0.0};
  double last_perception_time{0.0};
  int detect_failures_in_row{0};   // consecutive failed DetectObjects ticks
  std::string abort_reason;        // why the run ended with FAILURE (empty on SUCCESS)
  Detection target;
  std::vector<GraspCandidate> grasps;
  GraspCandidate grasp;
  Eigen::Isometry3d place_pose{Eigen::Isometry3d::Identity()};
  bool in_attempt{false};
  bool scene_attached{false};
  bool sim_attached{false};
  AttemptRecord current;
  std::vector<AttemptRecord> attempts;
  std::vector<FailedAttempt> failures;

  void resetRun()
  {
    bins.reset();
    detections.clear();
    detect_failures_in_row = 0;
    abort_reason.clear();
    grasps.clear();
    in_attempt = scene_attached = sim_attached = false;
    current = AttemptRecord{};
    attempts.clear();
    failures.clear();
  }
};

/// Register every node type with ``factory``; ``iface`` and ``state`` must outlive the tree.
void registerNodes(BT::BehaviorTreeFactory & factory, TaskInterface * iface, TaskState * state);

/// Build the tree from XML text, tick it to completion and return the final status.
BT::NodeStatus runTree(
  const std::string & xml_text, TaskInterface * iface, TaskState * state);

}  // namespace pnp_task
