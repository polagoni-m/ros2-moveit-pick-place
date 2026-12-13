#include "pnp_task/grasp_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace pnp_task
{

namespace
{
std::array<Eigen::Vector2d, 4> corners(const Rect2 & r)
{
  const Eigen::Vector2d ax(std::cos(r.yaw), std::sin(r.yaw));
  const Eigen::Vector2d ay(-std::sin(r.yaw), std::cos(r.yaw));
  return {r.center + ax * r.half_x + ay * r.half_y, r.center - ax * r.half_x + ay * r.half_y,
    r.center - ax * r.half_x - ay * r.half_y, r.center + ax * r.half_x - ay * r.half_y};
}

bool separatedAlong(
  const Eigen::Vector2d & axis, const std::array<Eigen::Vector2d, 4> & a,
  const std::array<Eigen::Vector2d, 4> & b)
{
  double amin = 1e9, amax = -1e9, bmin = 1e9, bmax = -1e9;
  for (const auto & c : a) {
    amin = std::min(amin, axis.dot(c));
    amax = std::max(amax, axis.dot(c));
  }
  for (const auto & c : b) {
    bmin = std::min(bmin, axis.dot(c));
    bmax = std::max(bmax, axis.dot(c));
  }
  return amax < bmin || bmax < amin;
}
}  // namespace

bool rectsOverlap(const Rect2 & a, const Rect2 & b)
{
  const auto ca = corners(a);
  const auto cb = corners(b);
  for (double yaw : {a.yaw, b.yaw}) {
    const Eigen::Vector2d ax(std::cos(yaw), std::sin(yaw));
    const Eigen::Vector2d ay(-std::sin(yaw), std::cos(yaw));
    if (separatedAlong(ax, ca, cb) || separatedAlong(ay, ca, cb)) {
      return false;
    }
  }
  return true;
}

Rect2 footprint(const Detection & d, double inflate)
{
  return Rect2{d.position.head<2>(), d.shape == "cylinder" ? 0.0 : d.yaw,
    d.size.x() / 2.0 + inflate, d.size.y() / 2.0 + inflate};
}

double preferredHandYaw(const Eigen::Vector3d & position)
{
  return std::atan2(position.y(), position.x());
}

std::vector<GraspCandidate> generateCandidates(const Detection & target, const GraspParams & p)
{
  // (hand yaw, width across the fingers). With hand yaw == object yaw the fingers close
  // across the object's width (perpendicular to its major axis); +pi/2 closes across
  // its length. Each yaw also has a 180-degree twin (same grasp, other wrist rotation).
  std::vector<std::pair<double, double>> options;
  if (target.shape == "cylinder") {
    const double base = preferredHandYaw(target.position);
    for (int k = 0; k < p.cylinder_yaw_samples; ++k) {
      options.emplace_back(base + 2.0 * M_PI * k / p.cylinder_yaw_samples, target.size.y());
    }
  } else {
    for (double twin : {0.0, M_PI}) {
      options.emplace_back(target.yaw + twin, target.size.y());
      options.emplace_back(target.yaw + M_PI / 2.0 + twin, target.size.x());
    }
  }

  const double tcp_z =
    std::max(target.top() - p.grasp_depth, std::max(p.min_tcp_height, target.bottom() + 0.008));
  std::vector<GraspCandidate> out;
  for (const auto & [yaw, width] : options) {
    if (width > p.max_opening - p.width_margin || width <= 0.0) {
      continue;
    }
    GraspCandidate g;
    g.hand_yaw = wrapPi(yaw);
    g.width = width;
    g.open_width = std::min(p.max_opening, width + p.approach_clearance);
    g.tcp_pose = topDownPose({target.position.x(), target.position.y(), tcp_z}, g.hand_yaw);
    out.push_back(g);
  }
  return out;
}

bool fingersClear(
  const GraspCandidate & g, const std::vector<Detection> & others, const GraspParams & p)
{
  // Finger footprints in the world x-y plane at full approach opening. The finger closing
  // axis is the hand y axis = Rz(yaw) * (0, -1); fingers sit at +-(open/2 + thickness/2).
  const Eigen::Vector2d c = g.tcp_pose.translation().head<2>();
  const Eigen::Vector2d closing(std::sin(g.hand_yaw), -std::cos(g.hand_yaw));
  const double offset = g.open_width / 2.0 + p.finger_thickness / 2.0;
  const double finger_bottom = g.tcp_pose.translation().z() - p.tcp_to_finger_tip;
  for (double side : {-1.0, 1.0}) {
    const Rect2 finger{c + side * offset * closing, g.hand_yaw, p.finger_depth / 2.0,
      p.finger_thickness / 2.0};
    for (const auto & o : others) {
      if (o.top() + p.collision_margin < finger_bottom) {
        continue;  // neighbour is lower than the finger tips
      }
      if (rectsOverlap(finger, footprint(o, p.collision_margin))) {
        return false;
      }
    }
  }
  return true;
}

std::vector<GraspCandidate> planGrasps(
  const Detection & target, const std::vector<Detection> & others, const GraspParams & p,
  int * n_generated)
{
  auto cands = generateCandidates(target, p);
  if (n_generated) {
    *n_generated = static_cast<int>(cands.size());
  }
  const double pref = preferredHandYaw(target.position);
  std::vector<GraspCandidate> out;
  for (auto & g : cands) {
    if (!fingersClear(g, others, p)) {
      continue;
    }
    // Prefer small wrist rotation away from the neutral radial yaw, then narrow grasps
    // (more stroke margin), then clearance is implicit (all survivors are clear).
    const double dyaw = std::abs(wrapPi(g.hand_yaw - pref));
    g.score = 1.0 - dyaw / M_PI - 2.0 * g.width;
    out.push_back(g);
  }
  std::stable_sort(out.begin(), out.end(), [](const auto & a, const auto & b) {
      return a.score > b.score;
    });
  return out;
}

Eigen::Isometry3d pregraspPose(const GraspCandidate & g, double offset)
{
  Eigen::Isometry3d T = g.tcp_pose;
  T.translation().z() += offset;
  return T;
}

}  // namespace pnp_task
