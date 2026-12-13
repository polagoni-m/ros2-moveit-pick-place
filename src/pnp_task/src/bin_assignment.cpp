#include "pnp_task/bin_assignment.hpp"

#include <cmath>
#include <limits>

namespace pnp_task
{

BinAssigner::BinAssigner(std::vector<Bin> bins, double slot_offset)
: bins_(std::move(bins)), slot_offset_(slot_offset) {}

std::optional<Bin> BinAssigner::binFor(const std::string & color) const
{
  for (const auto & b : bins_) {
    if (b.color == color) {
      return b;
    }
  }
  return std::nullopt;
}

std::optional<Eigen::Vector2d> BinAssigner::nextSlot(const std::string & color) const
{
  const auto bin = binFor(color);
  if (!bin) {
    return std::nullopt;
  }
  // Opposite corners first: two objects in one bin end up ~8.5 cm apart (centre + corner
  // let a box land on the cylinder already standing in the centre). Objects already in a
  // bin are not in the planning scene, so the slots themselves must keep them apart.
  static const Eigen::Vector2d kSlots[4] = {
    {-1.0, -1.0}, {1.0, 1.0}, {1.0, -1.0}, {-1.0, 1.0}};
  const int k = placedCount(color) % 4;
  return bin->center + slot_offset_ * kSlots[k];
}

void BinAssigner::markPlaced(const std::string & color) {++placed_[color];}

int BinAssigner::placedCount(const std::string & color) const
{
  const auto it = placed_.find(color);
  return it == placed_.end() ? 0 : it->second;
}

Eigen::Isometry3d BinAssigner::placePose(
  const Bin & bin, const Eigen::Vector2d & slot, double grasp_tcp_z, double object_bottom,
  double hand_yaw, double release_gap)
{
  const double tcp_above_bottom = grasp_tcp_z - object_bottom;
  const double z = bin.floor_height + release_gap + tcp_above_bottom;
  return topDownPose({slot.x(), slot.y(), z}, hand_yaw);
}

std::optional<size_t> selectTarget(
  const std::vector<Detection> & detections, const BinAssigner & bins,
  const std::vector<FailedAttempt> & history, const SelectionParams & p)
{
  std::optional<size_t> best;
  double best_iso = -1.0, best_dist = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < detections.size(); ++i) {
    const auto & d = detections[i];
    if (!bins.binFor(d.color)) {
      continue;
    }
    int failures = 0;
    for (const auto & h : history) {
      if (h.color == d.color && (h.position - d.position.head<2>()).norm() < p.same_object_radius) {
        ++failures;
      }
    }
    if (failures >= p.max_failures_per_object) {
      continue;
    }
    double iso = std::numeric_limits<double>::infinity();
    for (size_t j = 0; j < detections.size(); ++j) {
      if (j != i) {
        iso = std::min(iso, (detections[j].position.head<2>() - d.position.head<2>()).norm());
      }
    }
    const double dist = d.position.head<2>().norm();
    const bool better = iso > best_iso + 1e-6 ||
      (std::abs(iso - best_iso) <= 1e-6 && dist < best_dist);
    if (!best || better) {
      best = i;
      best_iso = iso;
      best_dist = dist;
    }
  }
  return best;
}

}  // namespace pnp_task
