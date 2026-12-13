#include <gtest/gtest.h>

#include "pnp_task/bin_assignment.hpp"

using pnp_task::Bin;
using pnp_task::BinAssigner;
using pnp_task::Detection;

namespace
{
std::vector<Bin> cellBins()
{
  Bin r{"red", {0.15, -0.45}};
  Bin g{"green", {0.42, -0.45}};
  Bin b{"blue", {0.30, 0.45}};
  return {r, g, b};
}

Detection det(const std::string & color, double x, double y)
{
  Detection d;
  d.id = color;
  d.color = color;
  d.shape = "box";
  d.position = {x, y, 0.025};
  d.size = {0.05, 0.05, 0.05};
  return d;
}
}  // namespace

TEST(BinAssignment, ColourMapsToItsBin)
{
  BinAssigner a(cellBins());
  ASSERT_TRUE(a.binFor("green"));
  EXPECT_TRUE(a.binFor("green")->center.isApprox(Eigen::Vector2d(0.42, -0.45)));
  EXPECT_FALSE(a.binFor("yellow"));
  EXPECT_FALSE(a.nextSlot("yellow"));
}

TEST(BinAssignment, SlotsAreDistinctAndInsideTheBin)
{
  BinAssigner a(cellBins(), 0.035);
  std::vector<Eigen::Vector2d> slots;
  for (int i = 0; i < 5; ++i) {
    slots.push_back(*a.nextSlot("red"));
    a.markPlaced("red");
  }
  EXPECT_TRUE(slots[0].isApprox(Eigen::Vector2d(0.15, -0.45)));
  for (size_t i = 0; i < slots.size(); ++i) {
    EXPECT_LE((slots[i] - Eigen::Vector2d(0.15, -0.45)).cwiseAbs().maxCoeff(), 0.035 + 1e-12);
    for (size_t j = i + 1; j < slots.size(); ++j) {
      EXPECT_GT((slots[i] - slots[j]).norm(), 0.03);
    }
  }
  EXPECT_EQ(a.placedCount("red"), 5);
  EXPECT_EQ(a.placedCount("blue"), 0);   // counts are per colour
  a.reset();
  EXPECT_EQ(a.placedCount("red"), 0);
}

TEST(BinAssignment, PlacePoseKeepsGraspOffset)
{
  const Bin bin{"red", {0.15, -0.45}};
  // object bottom at 0 grasped with the TCP 3 cm up -> release with the bottom 1.2 cm above
  // the 1 cm floor -> TCP at 0.01 + 0.012 + 0.03
  const auto T = BinAssigner::placePose(bin, bin.center, 0.03, 0.0, 0.5, 0.012);
  EXPECT_NEAR(T.translation().z(), 0.052, 1e-12);
  EXPECT_NEAR(T.linear().col(2).z(), -1.0, 1e-12);
}

TEST(TargetSelection, PrefersIsolatedObject)
{
  BinAssigner a(cellBins());
  // two red objects close together and an isolated blue one
  const std::vector<Detection> d = {det("red", 0.45, 0.0), det("red", 0.45, 0.12),
    det("blue", 0.60, -0.18)};
  const auto i = pnp_task::selectTarget(d, a, {});
  ASSERT_TRUE(i);
  EXPECT_EQ(d[*i].color, "blue");
}

TEST(TargetSelection, SkipsColoursWithoutBinAndRepeatedFailures)
{
  BinAssigner a(cellBins());
  const std::vector<Detection> d = {det("yellow", 0.5, 0.2), det("green", 0.5, -0.1)};
  std::vector<pnp_task::FailedAttempt> hist;
  EXPECT_EQ(*pnp_task::selectTarget(d, a, hist), 1u);
  hist.push_back({"green", {0.51, -0.1}});
  EXPECT_EQ(*pnp_task::selectTarget(d, a, hist), 1u);   // one failure: still allowed
  hist.push_back({"green", {0.49, -0.11}});
  EXPECT_FALSE(pnp_task::selectTarget(d, a, hist));     // two failures nearby: give up
}

TEST(TargetSelection, EmptySceneSelectsNothing)
{
  EXPECT_FALSE(pnp_task::selectTarget({}, BinAssigner(cellBins()), {}));
}
