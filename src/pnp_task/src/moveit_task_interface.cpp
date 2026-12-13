#include "moveit_task_interface.hpp"

#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <thread>

using namespace std::chrono_literals;

namespace pnp_task
{

namespace
{
double wall()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<typename FutureT>
bool waitFor(FutureT & f, double seconds)
{
  return f.wait_for(std::chrono::duration<double>(seconds)) == std::future_status::ready;
}

geometry_msgs::msg::Pose poseMsg(const Eigen::Isometry3d & T) {return tf2::toMsg(T);}

shape_msgs::msg::SolidPrimitive primitiveFor(const Detection & d, double height)
{
  shape_msgs::msg::SolidPrimitive p;
  if (d.shape == "cylinder") {
    p.type = p.CYLINDER;
    p.dimensions = {height, d.size.x() / 2.0};
  } else {
    p.type = p.BOX;
    p.dimensions = {d.size.x(), d.size.y(), height};
  }
  return p;
}

moveit_msgs::msg::CollisionObject boxObject(
  const std::string & id, const std::string & frame,
  const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> & boxes)  // (centre, size)
{
  moveit_msgs::msg::CollisionObject o;
  o.id = id;
  o.header.frame_id = frame;
  o.pose.orientation.w = 1.0;
  for (const auto & [c, s] : boxes) {
    shape_msgs::msg::SolidPrimitive p;
    p.type = p.BOX;
    p.dimensions = {s.x(), s.y(), s.z()};
    geometry_msgs::msg::Pose pose;
    pose.position.x = c.x();
    pose.position.y = c.y();
    pose.position.z = c.z();
    pose.orientation.w = 1.0;
    o.primitives.push_back(p);
    o.primitive_poses.push_back(pose);
  }
  o.operation = o.ADD;
  return o;
}
}  // namespace

MoveItTaskInterface::MoveItTaskInterface(const rclcpp::Node::SharedPtr & node, std::vector<Bin> bins)
: node_(node), bins_(std::move(bins))
{
  auto get = [&](const std::string & name, double def) {
      return node_->has_parameter(name) ? node_->get_parameter(name).as_double() : def;
    };
  velocity_scaling_ = get("velocity_scaling", velocity_scaling_);
  acceleration_scaling_ = get("acceleration_scaling", acceleration_scaling_);
  cartesian_velocity_scaling_ = get("cartesian_velocity_scaling", cartesian_velocity_scaling_);
  cartesian_acceleration_scaling_ =
    get("cartesian_acceleration_scaling", cartesian_acceleration_scaling_);
  planning_time_ = get("planning_time", planning_time_);

  cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, true);

  scene_client_ = node_->create_client<moveit_msgs::srv::ApplyPlanningScene>(
    "/apply_planning_scene", rclcpp::ServicesQoS(), cb_group_);
  detect_client_ = node_->create_client<pnp_interfaces::srv::DetectObjects>(
    "/pnp/detect_objects", rclcpp::ServicesQoS(), cb_group_);
  attach_client_ = node_->create_client<pnp_interfaces::srv::SimAttach>(
    "/pnp/sim/attach", rclcpp::ServicesQoS(), cb_group_);
  hand_client_ = rclcpp_action::create_client<FJT>(
    node_, "/panda_hand_controller/follow_joint_trajectory", cb_group_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  js_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 20, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lk(js_mutex_);
      for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
        joint_pos_[msg->name[i]] = msg->position[i];
      }
    }, sub_opts);

  arm_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "panda_arm");
  arm_->setPoseReferenceFrame(world_frame_);
  arm_->setEndEffectorLink(tcp_link_);
  arm_->setPlanningPipelineId("ompl");
  arm_->setPlannerId("RRTConnectkConfigDefault");
  arm_->setPlanningTime(planning_time_);
  arm_->setNumPlanningAttempts(1);
  arm_->setMaxVelocityScalingFactor(velocity_scaling_);
  arm_->setMaxAccelerationScalingFactor(acceleration_scaling_);
  arm_->setGoalPositionTolerance(0.002);
  arm_->setGoalOrientationTolerance(0.01);

  scene_client_->wait_for_service(30s);
  hand_client_->wait_for_action_server(30s);
}

double MoveItTaskInterface::now() {return node_->now().seconds();}

std::optional<std::vector<Detection>> MoveItTaskInterface::detect(bool use_ground_truth)
{
  if (!detect_client_->wait_for_service(5s)) {
    RCLCPP_ERROR(node_->get_logger(), "detect service unavailable");
    return std::nullopt;
  }
  auto req = std::make_shared<pnp_interfaces::srv::DetectObjects::Request>();
  req->use_ground_truth = use_ground_truth;
  auto fut = detect_client_->async_send_request(req);
  if (!waitFor(fut, 15.0)) {
    RCLCPP_ERROR(node_->get_logger(), "detect service timed out");
    return std::nullopt;
  }
  const auto res = fut.get();
  if (!res->success) {
    RCLCPP_WARN(node_->get_logger(), "detection failed: %s", res->message.c_str());
    return std::nullopt;
  }
  std::vector<Detection> out;
  for (const auto & o : res->detections.objects) {
    Detection d;
    d.id = o.id;
    d.color = o.color;
    d.shape = o.shape;
    d.position = {o.pose.position.x, o.pose.position.y, o.pose.position.z};
    const auto & q = o.pose.orientation;
    d.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    d.size = {o.dimensions.x, o.dimensions.y, o.dimensions.z};
    d.num_points = o.num_points;
    d.confidence = o.confidence;
    out.push_back(d);
  }
  RCLCPP_INFO(node_->get_logger(), "detected %zu objects (%s)", out.size(), res->message.c_str());
  return out;
}

bool MoveItTaskInterface::applyScene(const moveit_msgs::msg::PlanningScene & scene)
{
  auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  req->scene = scene;
  req->scene.is_diff = true;
  auto fut = scene_client_->async_send_request(req);
  if (!waitFor(fut, 5.0)) {
    RCLCPP_ERROR(node_->get_logger(), "apply_planning_scene timed out");
    return false;
  }
  return fut.get()->success;
}

bool MoveItTaskInterface::addStaticScene()
{
  moveit_msgs::msg::PlanningScene scene;
  // Table top 3 mm below z = 0 so the robot base (which sits on it) is not in contact.
  scene.world.collision_objects.push_back(
    boxObject("table", world_frame_, {{{0.25, 0.0, -0.023}, {1.2, 1.4, 0.04}}}));
  for (const auto & b : bins_) {
    const double s = b.inner_size + 0.02, h = b.wall_height, t = 0.01;
    const Eigen::Vector3d c(b.center.x(), b.center.y(), 0.0);
    const double off = b.inner_size / 2.0 + t / 2.0;
    scene.world.collision_objects.push_back(boxObject("bin_" + b.color, world_frame_, {
        {c + Eigen::Vector3d(0, 0, 0.005), {s, s, 0.01}},
        {c + Eigen::Vector3d(off, 0, h / 2), {t, s, h}},
        {c + Eigen::Vector3d(-off, 0, h / 2), {t, s, h}},
        {c + Eigen::Vector3d(0, off, h / 2), {s, t, h}},
        {c + Eigen::Vector3d(0, -off, h / 2), {s, t, h}}}));
  }
  return applyScene(scene);
}

void MoveItTaskInterface::syncPlanningScene(const std::vector<Detection> & detections)
{
  moveit_msgs::msg::PlanningScene scene;
  for (const auto & id : scene_objects_) {
    moveit_msgs::msg::CollisionObject rm;
    rm.id = id;
    rm.header.frame_id = world_frame_;
    rm.operation = rm.REMOVE;
    scene.world.collision_objects.push_back(rm);
  }
  scene_objects_.clear();
  for (const auto & d : detections) {
    moveit_msgs::msg::CollisionObject o;
    o.id = sceneId(d.id);
    o.header.frame_id = world_frame_;
    o.pose = poseMsg(Eigen::Translation3d(d.position) *
        Eigen::AngleAxisd(d.yaw, Eigen::Vector3d::UnitZ()));
    o.primitives.push_back(primitiveFor(d, d.size.z()));
    o.primitive_poses.emplace_back();
    o.primitive_poses.back().orientation.w = 1.0;
    o.operation = o.ADD;
    scene.world.collision_objects.push_back(o);
    scene_objects_.insert(o.id);
  }
  applyScene(scene);
}

void MoveItTaskInterface::removeCollisionObject(const std::string & id)
{
  moveit_msgs::msg::PlanningScene scene;
  moveit_msgs::msg::CollisionObject rm;
  rm.id = sceneId(id);
  rm.header.frame_id = world_frame_;
  rm.operation = rm.REMOVE;
  scene.world.collision_objects.push_back(rm);
  scene_objects_.erase(rm.id);
  applyScene(scene);
}

void MoveItTaskInterface::attachInScene(const Detection & target)
{
  // The attached shape starts 8 mm above the detected bottom so that an object resting on
  // the table (or a small height error) does not put the start state in collision.
  const double lift = 0.008;
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = "panda_hand";
  aco.object.id = sceneId(target.id);
  aco.object.header.frame_id = world_frame_;
  Eigen::Vector3d c = target.position;
  c.z() += lift / 2.0;
  aco.object.pose = poseMsg(Eigen::Translation3d(c) *
      Eigen::AngleAxisd(target.yaw, Eigen::Vector3d::UnitZ()));
  aco.object.primitives.push_back(primitiveFor(target, target.size.z() - lift));
  aco.object.primitive_poses.emplace_back();
  aco.object.primitive_poses.back().orientation.w = 1.0;
  aco.object.operation = aco.object.ADD;
  aco.touch_links = {"panda_hand", "panda_leftfinger", "panda_rightfinger", "panda_link7"};
  moveit_msgs::msg::PlanningScene scene;
  scene.robot_state.is_diff = true;
  scene.robot_state.attached_collision_objects.push_back(aco);
  applyScene(scene);
}

void MoveItTaskInterface::detachInScene(const std::string & id, bool remove)
{
  moveit_msgs::msg::PlanningScene scene;
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = "panda_hand";
  aco.object.id = sceneId(id);
  aco.object.operation = aco.object.REMOVE;
  scene.robot_state.is_diff = true;
  scene.robot_state.attached_collision_objects.push_back(aco);
  if (remove) {
    moveit_msgs::msg::CollisionObject rm;
    rm.id = sceneId(id);
    rm.header.frame_id = world_frame_;
    rm.operation = rm.REMOVE;
    scene.world.collision_objects.push_back(rm);
  }
  applyScene(scene);
}

MotionResult MoveItTaskInterface::moveToNamed(const std::string & name)
{
  MotionResult r;
  ensureWithinBounds();
  arm_->setStartStateToCurrentState();
  if (!arm_->setNamedTarget(name)) {
    r.message = "unknown named target " + name;
    return r;
  }
  for (int a = 0; a < 3 && !r.success; ++a) {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const double t0 = wall();
    const bool ok = arm_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    r.planning_time_s += wall() - t0;
    ++r.planning_attempts;
    if (ok) {
      r.success = arm_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    }
  }
  return r;
}

void MoveItTaskInterface::ensureWithinBounds()
{
  // Gazebo's position control can overshoot a joint limit by a hair after a motion that
  // ends near it. MoveIt then rejects every request ("start state out of bounds"), so
  // nudge the arm back inside the limits with a short direct trajectory first.
  auto state = arm_->getCurrentState(2.0);
  if (!state) {
    return;
  }
  const auto * jmg = state->getJointModelGroup("panda_arm");
  if (state->satisfiesBounds(jmg, 0.0)) {
    return;
  }
  moveit_msgs::msg::RobotTrajectory traj;
  traj.joint_trajectory.joint_names = jmg->getVariableNames();
  trajectory_msgs::msg::JointTrajectoryPoint p0, p1;
  state->copyJointGroupPositions(jmg, p0.positions);
  p1.positions = p0.positions;
  for (size_t i = 0; i < jmg->getVariableNames().size(); ++i) {
    const auto & b = state->getRobotModel()->getVariableBounds(jmg->getVariableNames()[i]);
    p1.positions[i] = std::clamp(p0.positions[i], b.min_position_ + 0.03, b.max_position_ - 0.03);
  }
  p0.time_from_start = rclcpp::Duration::from_seconds(0.0);
  p1.time_from_start = rclcpp::Duration::from_seconds(1.0);
  traj.joint_trajectory.points = {p0, p1};
  RCLCPP_WARN(node_->get_logger(), "arm slightly outside its joint limits; moving back inside");
  arm_->execute(traj);
  ++bounds_recoveries_;
}

bool MoveItTaskInterface::seededIk(
  const Eigen::Isometry3d & pose, double noise, std::vector<double> & joints)
{
  // KDL converges to the IK branch closest to its seed. Seeding from the "ready" posture
  // turned towards the target (and with the wrist pre-rotated to the requested hand yaw)
  // keeps the arm elbow-up instead of in one of the folded-back branches that random
  // seeds sometimes produce.
  auto state = arm_->getCurrentState(2.0);
  if (!state) {
    return false;
  }
  const auto * jmg = state->getJointModelGroup("panda_arm");
  const double base_yaw = std::atan2(pose.translation().y(), pose.translation().x());
  const double hand_yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  double j7 = 0.785 + base_yaw - hand_yaw;
  while (j7 > 2.9) {j7 -= 2.0 * M_PI;}
  while (j7 < -2.9) {j7 += 2.0 * M_PI;}
  std::vector<double> seed = {base_yaw, -0.4, 0.0, -2.2, 0.0, 1.9, j7};
  for (size_t i = 1; i < 6 && noise > 0.0; ++i) {
    seed[i] += noise * (2.0 * (static_cast<double>(std::rand()) / RAND_MAX) - 1.0);
  }
  state->setJointGroupPositions(jmg, seed);
  state->enforceBounds(jmg);
  if (!state->setFromIK(jmg, pose, tcp_link_, 0.1)) {
    return false;
  }
  if (!state->satisfiesBounds(jmg, 0.05)) {
    return false;   // stay away from the limits (see ensureWithinBounds)
  }
  state->copyJointGroupPositions(jmg, joints);
  return true;
}

MotionResult MoveItTaskInterface::moveToPose(const Eigen::Isometry3d & pose, int attempts)
{
  MotionResult r;
  ensureWithinBounds();
  for (int a = 0; a < attempts && !r.success; ++a) {
    arm_->setStartStateToCurrentState();
    std::vector<double> goal;
    if (seededIk(pose, 0.35 * a, goal)) {
      arm_->setJointValueTarget(goal);
    } else {
      arm_->setPoseTarget(poseMsg(pose), tcp_link_);   // fall back to goal sampling
    }
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const double t0 = wall();
    const bool ok = arm_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    r.planning_time_s += wall() - t0;
    ++r.planning_attempts;
    if (!ok) {
      continue;
    }
    r.success = arm_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    if (!r.success) {
      RCLCPP_WARN(node_->get_logger(), "execution failed, re-planning from current state");
    }
  }
  arm_->clearPoseTargets();
  return r;
}

MotionResult MoveItTaskInterface::moveCartesian(const Eigen::Isometry3d & pose)
{
  return cartesian(pose, true);
}

MotionResult MoveItTaskInterface::escapeUp(double dz)
{
  Eigen::Isometry3d T = currentTcpPose();
  T.translation().z() += dz;
  RCLCPP_WARN(node_->get_logger(), "escape: %.0f mm straight up without collision checking",
    dz * 1000.0);
  return cartesian(T, false);
}

MotionResult MoveItTaskInterface::cartesian(const Eigen::Isometry3d & pose, bool avoid_collisions)
{
  MotionResult r;
  ensureWithinBounds();
  moveit_msgs::msg::RobotTrajectory traj;
  arm_->setStartStateToCurrentState();
  const double t0 = wall();
  const double fraction = arm_->computeCartesianPath(
    std::vector<geometry_msgs::msg::Pose>{poseMsg(pose)}, 0.005, traj, avoid_collisions);
  r.planning_time_s = wall() - t0;
  r.planning_attempts = 1;
  if (fraction < 0.99) {
    r.message = "cartesian path fraction " + std::to_string(fraction);
    RCLCPP_WARN(node_->get_logger(), "%s", r.message.c_str());
    return r;
  }
  // MoveIt 2.12 no longer applies a jump threshold here, so reject paths in which IK
  // switched branches between two 5 mm waypoints (that shows up as a large joint step).
  const auto & pts = traj.joint_trajectory.points;
  double max_step = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    for (size_t j = 0; j < pts[i].positions.size(); ++j) {
      max_step = std::max(max_step, std::abs(pts[i].positions[j] - pts[i - 1].positions[j]));
    }
  }
  if (max_step > max_cartesian_joint_step_) {
    r.message = "cartesian path joint jump " + std::to_string(max_step) + " rad";
    RCLCPP_WARN(node_->get_logger(), "%s", r.message.c_str());
    return r;
  }
  // Re-time the straight-line path with conservative Cartesian-phase scaling.
  auto state = arm_->getCurrentState(2.0);
  if (!state) {
    r.message = "no current state";
    return r;
  }
  robot_trajectory::RobotTrajectory rt(arm_->getRobotModel(), "panda_arm");
  rt.setRobotTrajectoryMsg(*state, traj);
  trajectory_processing::TimeOptimalTrajectoryGeneration totg;
  totg.computeTimeStamps(rt, cartesian_velocity_scaling_, cartesian_acceleration_scaling_);
  rt.getRobotTrajectoryMsg(traj);
  r.success = arm_->execute(traj) == moveit::core::MoveItErrorCode::SUCCESS;
  return r;
}

Eigen::Isometry3d MoveItTaskInterface::currentTcpPose()
{
  try {
    const auto t = tf_buffer_->lookupTransform(world_frame_, tcp_link_, tf2::TimePointZero, 1s);
    return tf2::transformToEigen(t);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN(node_->get_logger(), "TF %s", e.what());
    return Eigen::Isometry3d::Identity();
  }
}

bool MoveItTaskInterface::commandFingers(double each, double duration_s)
{
  FJT::Goal goal;
  goal.trajectory.joint_names = {"panda_finger_joint1", "panda_finger_joint2"};
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions = {each, each};
  pt.time_from_start = rclcpp::Duration::from_seconds(duration_s);
  goal.trajectory.points.push_back(pt);
  auto gh_fut = hand_client_->async_send_goal(goal);
  if (!waitFor(gh_fut, 5.0) || !gh_fut.get()) {
    RCLCPP_ERROR(node_->get_logger(), "gripper goal rejected");
    return false;
  }
  auto res_fut = hand_client_->async_get_result(gh_fut.get());
  if (!waitFor(res_fut, duration_s * 3.0 + 5.0)) {
    RCLCPP_ERROR(node_->get_logger(), "gripper goal timed out");
    return false;
  }
  return true;
}

bool MoveItTaskInterface::openGripper(double width)
{
  return commandFingers(std::clamp(width, 0.0, 0.08) / 2.0, 0.6);
}

double MoveItTaskInterface::closeGripper()
{
  commandFingers(0.0, 1.0);
  std::this_thread::sleep_for(400ms);   // let the contact settle
  std::lock_guard<std::mutex> lk(js_mutex_);
  return joint_pos_["panda_finger_joint1"] + joint_pos_["panda_finger_joint2"];
}

bool MoveItTaskInterface::simAttach(bool attach)
{
  const char * what = attach ? "attach" : "detach";
  // A detach must not be lost: an object left welded to the hand ruins every later pick.
  const int tries = attach ? 1 : 3;
  for (int i = 0; i < tries; ++i) {
    if (!attach_client_->wait_for_service(2s)) {
      RCLCPP_ERROR(node_->get_logger(), "sim %s: service unavailable (try %d/%d)", what,
        i + 1, tries);
      continue;
    }
    auto req = std::make_shared<pnp_interfaces::srv::SimAttach::Request>();
    req->attach = attach;
    const Eigen::Vector3d tcp = currentTcpPose().translation();
    req->tcp.x = tcp.x();
    req->tcp.y = tcp.y();
    req->tcp.z = tcp.z();
    auto fut = attach_client_->async_send_request(req);
    if (!waitFor(fut, 5.0)) {
      attach_client_->remove_pending_request(fut);
      RCLCPP_ERROR(node_->get_logger(), "sim %s: no answer within 5 s (try %d/%d)", what,
        i + 1, tries);
      continue;
    }
    const auto res = fut.get();
    RCLCPP_INFO(node_->get_logger(), "sim %s: %s (%s)", what, res->model.c_str(),
      res->message.c_str());
    return res->success;
  }
  return false;
}

}  // namespace pnp_task
