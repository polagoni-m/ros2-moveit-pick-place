#include <gtest/gtest.h>

#include <cmath>

#include "pnp_task/grasp_planner.hpp"

using pnp_task::Detection;
using pnp_task::GraspParams;

namespace
{
Detection box(double x, double y, double yaw, double l, double w, double h, std::string id = "b")
{
  Detection d;
  d.id = id;
  d.color = "red";
  d.shape = "box";
  d.position = {x, y, h / 2.0};
  d.yaw = yaw;
  d.size = {l, w, h};
  return d;
}

Detection cylinder(double x, double y, double dia, double h, std::string id = "c")
{
  Detection d = box(x, y, 0.0, dia, dia, h, id);
  d.shape = "cylinder";
  return d;
}

// World direction along which the fingers close (hand y axis).
Eigen::Vector3d closingAxis(const Eigen::Isometry3d & T) {return T.linear().col(1);}
}  // namespace

TEST(GraspPlanner, TopDownPoseLooksDown)
{
  const auto T = pnp_task::topDownPose({0.5, 0.1, 0.03}, 0.7);
  EXPECT_NEAR(T.linear().col(2).z(), -1.0, 1e-12);       // hand z points at the table
  EXPECT_NEAR(std::atan2(T.linear().col(0).y(), T.linear().col(0).x()), 0.7, 1e-12);
}

TEST(GraspPlanner, BoxClosesAcrossItsWidth)
{
  GraspParams p;
  const auto d = box(0.5, 0.0, 0.4, 0.07, 0.045, 0.05);
  const auto c = pnp_task::generateCandidates(d, p);
  // length 0.07 > 0.08 - 0.012 margin, so only the two width grasps (yaw, yaw + pi) remain
  ASSERT_EQ(c.size(), 2u);
  const Eigen::Vector3d major(std::cos(d.yaw), std::sin(d.yaw), 0.0);
  for (const auto & g : c) {
    EXPECT_NEAR(g.width, 0.045, 1e-12);
    EXPECT_NEAR(std::abs(closingAxis(g.tcp_pose).dot(major)), 0.0, 1e-9);
    EXPECT_NEAR(g.open_width, 0.075, 1e-12);
  }
}

TEST(GraspPlanner, CubeHasFourGrasps)
{
  const auto c = pnp_task::generateCandidates(box(0.5, 0.0, 0.2, 0.045, 0.045, 0.045), {});
  EXPECT_EQ(c.size(), 4u);
}

TEST(GraspPlanner, TooWideObjectHasNoGrasp)
{
  EXPECT_TRUE(pnp_task::generateCandidates(box(0.5, 0, 0, 0.12, 0.075, 0.05), {}).empty());
}

TEST(GraspPlanner, GraspHeightBelowTopAndAboveTable)
{
  GraspParams p;
  const auto tall = pnp_task::generateCandidates(cylinder(0.5, 0, 0.05, 0.07), p);
  ASSERT_FALSE(tall.empty());
  EXPECT_NEAR(tall[0].tcp_pose.translation().z(), 0.07 - p.grasp_depth, 1e-12);
  const auto flat = pnp_task::generateCandidates(box(0.5, 0, 0, 0.05, 0.04, 0.02), p);
  ASSERT_FALSE(flat.empty());
  EXPECT_GE(flat[0].tcp_pose.translation().z(), p.min_tcp_height);
}

TEST(GraspPlanner, CylinderSamplesAroundPreferredYaw)
{
  GraspParams p;
  const auto c = pnp_task::generateCandidates(cylinder(0.4, 0.2, 0.044, 0.065), p);
  EXPECT_EQ(static_cast<int>(c.size()), p.cylinder_yaw_samples);
  const auto ranked = pnp_task::planGrasps(cylinder(0.4, 0.2, 0.044, 0.065), {}, p);
  ASSERT_FALSE(ranked.empty());
  EXPECT_NEAR(ranked[0].hand_yaw, std::atan2(0.2, 0.4), 1e-9);  // best = radial
}

TEST(GraspPlanner, RectOverlapSeparatingAxis)
{
  using pnp_task::Rect2;
  const Rect2 a{{0, 0}, 0.0, 0.05, 0.02};
  EXPECT_TRUE(pnp_task::rectsOverlap(a, Rect2{{0.06, 0}, 0.0, 0.02, 0.02}));
  EXPECT_FALSE(pnp_task::rectsOverlap(a, Rect2{{0.08, 0}, 0.0, 0.02, 0.02}));
  // rotated 45 deg: corner reaches 0.0283 from centre
  EXPECT_FALSE(pnp_task::rectsOverlap(Rect2{{0, 0.05}, M_PI / 4, 0.02, 0.02}, a));
  EXPECT_TRUE(pnp_task::rectsOverlap(Rect2{{0, 0.045}, M_PI / 4, 0.02, 0.02}, a));
}

TEST(GraspPlanner, NeighbourBlocksFingersOnOneAxis)
{
  GraspParams p;
  // cube at the origin of the work area; neighbour 6.5 cm away along +y
  const auto target = box(0.5, 0.0, 0.0, 0.045, 0.045, 0.045, "t");
  const auto other = box(0.5, 0.065, 0.0, 0.045, 0.045, 0.045, "o");
  int n = 0;
  const auto ranked = pnp_task::planGrasps(target, {other}, p, &n);
  EXPECT_EQ(n, 4);
  ASSERT_EQ(ranked.size(), 2u);   // only grasps whose fingers close along x survive
  for (const auto & g : ranked) {
    EXPECT_NEAR(std::abs(closingAxis(g.tcp_pose).x()), 1.0, 1e-9);
  }
}

TEST(GraspPlanner, LowNeighbourDoesNotBlock)
{
  GraspParams p;
  const auto target = box(0.5, 0.0, 0.0, 0.045, 0.045, 0.07, "t");
  auto flat = box(0.5, 0.065, 0.0, 0.045, 0.045, 0.004, "o");   // 4 mm tall
  EXPECT_EQ(pnp_task::planGrasps(target, {flat}, p).size(), 4u);
}

TEST(GraspPlanner, RankingPrefersSmallWristRotation)
{
  const auto d = box(0.5, 0.0, 0.0, 0.07, 0.045, 0.05);
  const auto ranked = pnp_task::planGrasps(d, {}, {});
  ASSERT_EQ(ranked.size(), 2u);
  EXPECT_NEAR(ranked[0].hand_yaw, 0.0, 1e-9);
  EXPECT_GT(ranked[0].score, ranked[1].score);
}

TEST(GraspPlanner, PregraspIsStraightAbove)
{
  const auto g = pnp_task::generateCandidates(box(0.5, 0, 0.3, 0.07, 0.045, 0.05), {})[0];
  const auto pre = pnp_task::pregraspPose(g, 0.1);
  EXPECT_TRUE(pre.linear().isApprox(g.tcp_pose.linear()));
  EXPECT_NEAR((pre.translation() - g.tcp_pose.translation()).z(), 0.1, 1e-12);
}
