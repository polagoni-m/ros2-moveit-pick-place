// Abstract robot/perception interface used by the behaviour-tree nodes.
// The real implementation (MoveItTaskInterface) wraps MoveIt 2, the gripper controller
// and the detection service; unit tests use a scripted mock, so the tree logic can be
// tested without ROS, Gazebo or MoveIt.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "pnp_task/types.hpp"

namespace pnp_task
{

struct MotionResult
{
  bool success{false};
  double planning_time_s{0.0};  // summed planner time over all attempts
  int planning_attempts{0};
  std::string message;
};

class TaskInterface
{
public:
  virtual ~TaskInterface() = default;

  /// Run detection (perception or ground-truth oracle). nullopt = the service failed.
  virtual std::optional<std::vector<Detection>> detect(bool use_ground_truth) = 0;

  /// Replace the movable collision objects with ``detections``; ``target_id`` is included.
  virtual void syncPlanningScene(const std::vector<Detection> & detections) = 0;
  /// Remove one object from the collision world (before the fingers approach it).
  virtual void removeCollisionObject(const std::string & id) = 0;

  /// Joint-space move to a named SRDF state ("observe", "ready").
  virtual MotionResult moveToNamed(const std::string & name) = 0;
  /// Collision-free planned move (OMPL) of panda_tcp to ``pose``, with retries.
  virtual MotionResult moveToPose(const Eigen::Isometry3d & pose, int attempts) = 0;
  /// Straight-line Cartesian move of panda_tcp to ``pose``.
  virtual MotionResult moveCartesian(const Eigen::Isometry3d & pose) = 0;
  /// Straight up by ``dz`` WITHOUT collision checking. Only for backing out of a contact
  /// state (start state in collision, e.g. an open finger touching a bin wall) along the
  /// line the hand came down on; regular motions always check collisions.
  virtual MotionResult escapeUp(double dz) = 0;
  /// Current panda_tcp pose in the world frame.
  virtual Eigen::Isometry3d currentTcpPose() = 0;

  /// Open the fingers to a total opening [m].
  virtual bool openGripper(double width) = 0;
  /// Close the fingers; returns the measured total opening after closing [m].
  virtual double closeGripper() = 0;

  /// Attach / detach the target as a collision object to the hand in the planning scene.
  virtual void attachInScene(const Detection & target) = 0;
  virtual void detachInScene(const std::string & id, bool remove) = 0;

  /// Simulation grasp stabilisation (Gazebo fixed joint). Returns false if nothing to attach.
  virtual bool simAttach(bool attach) = 0;

  /// Seconds since an arbitrary epoch (sim time when running against Gazebo).
  virtual double now() = 0;
};

}  // namespace pnp_task
