// Colour -> bin assignment, place-slot bookkeeping and target selection.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "pnp_task/types.hpp"

namespace pnp_task
{

class BinAssigner
{
public:
  explicit BinAssigner(std::vector<Bin> bins = {}, double slot_offset = 0.03);

  /// Bin for a colour class, if one exists.
  std::optional<Bin> binFor(const std::string & color) const;

  /// x-y position for the next object of this colour: one of the four corner slots
  /// (offset by slot_offset along x and y), opposite corners first, cyclic.
  std::optional<Eigen::Vector2d> nextSlot(const std::string & color) const;

  /// Record a completed place in the colour's bin.
  void markPlaced(const std::string & color);

  int placedCount(const std::string & color) const;
  void reset() {placed_.clear();}
  const std::vector<Bin> & bins() const {return bins_;}

  /// TCP pose for releasing an object held at ``grasp_tcp_z`` (its bottom at
  /// ``object_bottom``) so that the object bottom ends ``release_gap`` above the bin floor.
  static Eigen::Isometry3d placePose(
    const Bin & bin, const Eigen::Vector2d & slot, double grasp_tcp_z, double object_bottom,
    double hand_yaw, double release_gap = 0.012);

private:
  std::vector<Bin> bins_;
  double slot_offset_;
  std::map<std::string, int> placed_;
};

/// History entry for target selection: where an attempt on an object failed.
struct FailedAttempt
{
  std::string color;
  Eigen::Vector2d position;
};

struct SelectionParams
{
  int max_failures_per_object{2};
  double same_object_radius{0.04};  // failures within this radius count for an object [m]
};

/// Choose the next object to pick: skip colours without a bin and objects that already
/// failed too often; among the rest prefer the most isolated object (largest distance to
/// its nearest neighbour), ties broken by distance to the robot base.
std::optional<size_t> selectTarget(
  const std::vector<Detection> & detections, const BinAssigner & bins,
  const std::vector<FailedAttempt> & history, const SelectionParams & p = {});

}  // namespace pnp_task
