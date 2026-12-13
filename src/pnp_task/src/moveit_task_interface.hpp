// TaskInterface implementation on top of MoveIt 2 (move_group), the gripper's
// joint_trajectory_controller, the detection service and the sim_attach helper.
#pragma once

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "pnp_interfaces/srv/detect_objects.hpp"
#include "pnp_interfaces/srv/sim_attach.hpp"
#include "pnp_task/task_interface.hpp"

namespace pnp_task
{

class MoveItTaskInterface : public TaskInterface
{
public:
  explicit MoveItTaskInterface(const rclcpp::Node::SharedPtr & node, std::vector<Bin> bins);

  std::optional<std::vector<Detection>> detect(bool use_ground_truth) override;
  void syncPlanningScene(const std::vector<Detection> & detections) override;
  void removeCollisionObject(const std::string & id) override;
  MotionResult moveToNamed(const std::string & name) override;
  MotionResult moveToPose(const Eigen::Isometry3d & pose, int attempts) override;
  MotionResult moveCartesian(const Eigen::Isometry3d & pose) override;
  MotionResult escapeUp(double dz) override;
  Eigen::Isometry3d currentTcpPose() override;
  bool openGripper(double width) override;
  double closeGripper() override;
  void attachInScene(const Detection & target) override;
  void detachInScene(const std::string & id, bool remove) override;
  bool simAttach(bool attach) override;
  double now() override;

  /// Table and bins as static collision objects (idempotent).
  bool addStaticScene();

private:
  using FJT = control_msgs::action::FollowJointTrajectory;

  bool applyScene(const moveit_msgs::msg::PlanningScene & scene);
  void ensureWithinBounds();
  MotionResult cartesian(const Eigen::Isometry3d & pose, bool avoid_collisions);
  bool seededIk(const Eigen::Isometry3d & pose, double noise, std::vector<double> & joints);
  bool commandFingers(double each, double duration_s);
  static std::string sceneId(const std::string & detection_id) {return "obj_" + detection_id;}

  rclcpp::Node::SharedPtr node_;
  std::vector<Bin> bins_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr scene_client_;
  rclcpp::Client<pnp_interfaces::srv::DetectObjects>::SharedPtr detect_client_;
  rclcpp::Client<pnp_interfaces::srv::SimAttach>::SharedPtr attach_client_;
  rclcpp_action::Client<FJT>::SharedPtr hand_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;

  std::mutex js_mutex_;
  std::map<std::string, double> joint_pos_;
  std::set<std::string> scene_objects_;

  std::string tcp_link_{"panda_tcp"};
  std::string world_frame_{"world"};
  double velocity_scaling_{0.5};
  double acceleration_scaling_{0.5};
  double cartesian_velocity_scaling_{0.15};
  double cartesian_acceleration_scaling_{0.3};
  double planning_time_{2.0};
  double max_cartesian_joint_step_{0.15};  // rad between consecutive 5 mm waypoints
  int bounds_recoveries_{0};
};

}  // namespace pnp_task
