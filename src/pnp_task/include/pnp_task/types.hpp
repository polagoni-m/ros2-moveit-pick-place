// Plain data types shared by the grasp planner, bin logic, behaviour tree and ROS glue.
#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <string>
#include <vector>

namespace pnp_task
{

/// One object estimate in the world frame (from perception or from the oracle).
struct Detection
{
  std::string id;      // e.g. "red_0"
  std::string color;   // "red" | "green" | "blue"
  std::string shape;   // "box" | "cylinder"
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  // geometric centre
  double yaw{0.0};                                     // major-axis direction [rad]
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};      // length (major), width, height
  int num_points{0};
  double confidence{1.0};

  double bottom() const {return position.z() - size.z() / 2.0;}
  double top() const {return position.z() + size.z() / 2.0;}
};

/// A top-down parallel-jaw grasp for the Panda hand.
struct GraspCandidate
{
  Eigen::Isometry3d tcp_pose{Eigen::Isometry3d::Identity()};  // panda_tcp in world at grasp
  double hand_yaw{0.0};      // rotation of the hand about world z [rad]
  double width{0.0};         // object extent across the fingers [m]
  double open_width{0.0};    // finger opening for the approach [m]
  double score{0.0};         // higher is better
};

/// Colour-coded place bin on the table.
struct Bin
{
  std::string color;
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double inner_size{0.16};   // square inner opening [m]
  double wall_height{0.05};  // [m]
  double floor_height{0.01}; // top of the bin floor above the table [m]
};

/// Top-down TCP orientation: hand z axis pointing at the table, rotated by yaw about world z.
inline Eigen::Isometry3d topDownPose(const Eigen::Vector3d & p, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() = p;
  return T;
}

/// Wrap an angle into [-pi, pi).
inline double wrapPi(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) {a += 2.0 * M_PI;}
  return a - M_PI;
}

}  // namespace pnp_task
