// Analytic top-down grasp candidates for a parallel-jaw gripper.
#pragma once

#include <vector>

#include "pnp_task/types.hpp"

namespace pnp_task
{

struct GraspParams
{
  double max_opening{0.08};        // Panda hand stroke [m]
  double width_margin{0.012};      // object must be this much narrower than the stroke
  double approach_clearance{0.03}; // extra opening beyond the object width on approach [m]
  double release_clearance{0.012}; // extra opening beyond the object width on release [m]
  double grasp_depth{0.022};       // TCP (finger-pad centre) below the object top [m]
  double min_tcp_height{0.018};    // keep finger tips off the table [m]
  double pregrasp_offset{0.10};    // pre-grasp is this far above the grasp [m]
  double finger_thickness{0.020};  // finger extent along the closing axis [m]
  double finger_depth{0.022};      // finger extent perpendicular to the closing axis [m]
  double finger_length{0.054};     // finger length below the hand [m]
  double tcp_to_finger_tip{0.010}; // finger tip is this far below the TCP [m]
  double collision_margin{0.006};  // required clearance to neighbouring objects [m]
  int cylinder_yaw_samples{8};
};

/// 2-D oriented rectangle used for footprint overlap tests.
struct Rect2
{
  Eigen::Vector2d center;
  double yaw;
  double half_x;
  double half_y;
};

/// Separating-axis test for two oriented rectangles (touching counts as overlap).
bool rectsOverlap(const Rect2 & a, const Rect2 & b);

/// Conservative footprint of a detection (cylinders -> square of the diameter).
Rect2 footprint(const Detection & d, double inflate = 0.0);

/// Hand yaw that keeps the wrist near its neutral pose for an object at (x, y):
/// the hand x axis points radially away from the robot base.
double preferredHandYaw(const Eigen::Vector3d & position);

/// All geometrically valid top-down grasps (width check only), unsorted.
std::vector<GraspCandidate> generateCandidates(const Detection & target, const GraspParams & p);

/// True if the open fingers of ``g`` stay clear of every object in ``others``.
bool fingersClear(
  const GraspCandidate & g, const std::vector<Detection> & others, const GraspParams & p);

/// Generate, filter by finger clearance, score and sort (best first).
/// ``n_generated`` receives the number of candidates before filtering.
std::vector<GraspCandidate> planGrasps(
  const Detection & target, const std::vector<Detection> & others, const GraspParams & p,
  int * n_generated = nullptr);

/// Pre-grasp pose: the grasp pose moved straight up by ``offset``.
Eigen::Isometry3d pregraspPose(const GraspCandidate & g, double offset);

}  // namespace pnp_task
