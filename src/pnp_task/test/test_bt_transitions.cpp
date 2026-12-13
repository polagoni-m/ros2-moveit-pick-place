// Behaviour-tree transition tests: the real XML tree is ticked against a scripted mock
// TaskInterface, so loop termination, retries, fallback-to-recovery and the failure
// bookkeeping are checked without ROS, MoveIt or Gazebo.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <map>
#include <sstream>

#include "pnp_task/bt_nodes.hpp"

using namespace pnp_task;

namespace
{
std::string loadXml()
{
  const char * path = std::getenv("BT_XML");
  std::ifstream f(path ? path : "behavior_trees/sort_objects.xml");
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

Detection det(const std::string & id, const std::string & color, double x, double y)
{
  Detection d;
  d.id = id;
  d.color = color;
  d.shape = "box";
  d.position = {x, y, 0.0225};
  d.yaw = 0.0;
  d.size = {0.045, 0.045, 0.045};
  return d;
}

/// Simulated world: objects disappear from detection once "placed".
class MockInterface : public TaskInterface
{
public:
  std::vector<Detection> table;
  std::deque<bool> pregrasp_results;   // scripted planner outcomes (default success)
  std::deque<double> grasp_widths;     // scripted closed widths (default: object width)
  bool detect_fails{false};
  int detect_ok_calls{-1};             // >= 0: detection fails after this many successes
  int detect_fail_first{0};            // the first N detection requests fail
  int lift_cartesian_failures{0};      // fail this many Cartesian lifts while holding
  int empty_retreat_failures{0};       // fail this many upward moves with an empty hand
  std::vector<double> openings;        // every openGripper() width
  int detach_failures{0};              // fail this many sim detach requests
  int detach_calls{0};
  std::vector<std::string> log;
  double clock{0.0};
  std::string held;
  std::string grasping;
  std::map<std::string, int> placed;

  std::optional<std::vector<Detection>> detect(bool) override
  {
    log.push_back("detect");
    if (detect_fail_first > 0) {
      --detect_fail_first;
      return std::nullopt;
    }
    if (detect_fails || detect_ok_calls == 0) {return std::nullopt;}
    if (detect_ok_calls > 0) {--detect_ok_calls;}
    return table;
  }
  void syncPlanningScene(const std::vector<Detection> &) override {log.push_back("scene");}
  void removeCollisionObject(const std::string &) override {}
  MotionResult moveToNamed(const std::string & n) override
  {
    log.push_back("named:" + n);
    return {true, 0.1, 1, ""};
  }
  MotionResult moveToPose(const Eigen::Isometry3d & pose, int) override
  {
    clock += 2.0;
    const Eigen::Isometry3d before = tcp;
    tcp = pose;
    if (pose.translation().z() > 0.1 && held.empty()) {   // pre-grasp
      log.push_back("pregrasp");
      bool ok = true;
      if (!pregrasp_results.empty()) {
        ok = pregrasp_results.front();
        pregrasp_results.pop_front();
      }
      return {ok, 0.5, 1, ""};
    }
    log.push_back(pose.translation().z() > before.translation().z() + 0.1 &&
      std::abs(pose.translation().x() - before.translation().x()) < 1e-9 ?
      "lift_planned" : "preplace");
    return {true, 0.4, 1, ""};
  }
  MotionResult moveCartesian(const Eigen::Isometry3d & pose) override
  {
    clock += 1.0;
    if (!held.empty() && pose.translation().z() > tcp.translation().z() + 0.1 &&
      lift_cartesian_failures > 0)
    {
      --lift_cartesian_failures;
      log.push_back("lift_cartesian_failed");
      return {false, 0.05, 1, ""};
    }
    if (held.empty() && pose.translation().z() > tcp.translation().z() + 0.05 &&
      empty_retreat_failures > 0)
    {
      --empty_retreat_failures;
      log.push_back("retreat_blocked");
      return {false, 0.05, 1, ""};
    }
    tcp = pose;
    return {true, 0.05, 1, ""};
  }
  MotionResult escapeUp(double dz) override
  {
    log.push_back("escape");
    tcp.translation().z() += dz;
    return {true, 0.05, 1, ""};
  }
  Eigen::Isometry3d currentTcpPose() override {return tcp;}
  bool openGripper(double w) override
  {
    openings.push_back(w);
    if (!held.empty()) {   // released over a bin
      ++placed[held];
      table.erase(std::remove_if(table.begin(), table.end(),
        [&](const Detection & d) {return d.id == held;}), table.end());
      held.clear();
    }
    return true;
  }
  double closeGripper() override
  {
    log.push_back("close");
    if (!grasp_widths.empty()) {
      const double w = grasp_widths.front();
      grasp_widths.pop_front();
      return w;
    }
    return 0.045;
  }
  void attachInScene(const Detection & t) override {held = t.id;}
  void detachInScene(const std::string &, bool) override {}
  bool simAttach(bool attach) override
  {
    if (attach) {return true;}
    ++detach_calls;
    if (detach_failures > 0) {
      --detach_failures;
      log.push_back("detach_failed");
      return false;
    }
    return true;
  }
  double now() override {return clock;}

  Eigen::Isometry3d tcp{Eigen::Isometry3d::Identity()};
};

struct Fixture : ::testing::Test
{
  MockInterface mock;
  TaskState state;
  std::string xml = loadXml();

  void SetUp() override
  {
    ASSERT_FALSE(xml.empty());
    state.bins = BinAssigner({Bin{"red", {0.15, -0.45}}, Bin{"blue", {0.30, 0.45}}});
    state.resetRun();
  }
  BT::NodeStatus run() {return runTree(xml, &mock, &state);}
};
}  // namespace

TEST_F(Fixture, SortsAllObjectsThenStops)
{
  mock.table = {det("red_0", "red", 0.45, 0.10), det("blue_0", "blue", 0.55, -0.10)};
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(state.attempts.size(), 2u);
  for (const auto & a : state.attempts) {
    EXPECT_TRUE(a.success);
    EXPECT_TRUE(a.failure_stage.empty());
    EXPECT_GT(a.cycle_time_s, 0.0);
    EXPECT_GT(a.planning_time_s, 0.0);
    EXPECT_EQ(a.grasp_candidates, 4);
  }
  EXPECT_EQ(state.bins.placedCount("red"), 1);
  EXPECT_EQ(state.bins.placedCount("blue"), 1);
  EXPECT_TRUE(mock.table.empty());
  // the run ends with a detection that finds nothing left
  EXPECT_EQ(mock.log.back(), "detect");
}

TEST_F(Fixture, EmptyGraspFallsBackToRecoveryAndRetries)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.grasp_widths = {0.0};   // first close: fingers shut on nothing
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(state.attempts.size(), 2u);
  EXPECT_FALSE(state.attempts[0].success);
  EXPECT_EQ(state.attempts[0].failure_stage, "grasp_empty");
  EXPECT_TRUE(state.attempts[1].success);
  EXPECT_EQ(state.failures.size(), 1u);
}

TEST_F(Fixture, WrongWidthIsAGraspFailure)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.grasp_widths = {0.020};   // closed on something 2.5 cm narrower than expected
  run();
  ASSERT_GE(state.attempts.size(), 1u);
  EXPECT_EQ(state.attempts[0].failure_stage, "grasp_width");
}

TEST_F(Fixture, PlannerTriesNextCandidateBeforeFailing)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.pregrasp_results = {false, false, true};   // third candidate is reachable
  run();
  ASSERT_EQ(state.attempts.size(), 1u);
  EXPECT_TRUE(state.attempts[0].success);
  EXPECT_EQ(state.attempts[0].grasps_tried, 3);
}

TEST_F(Fixture, UnreachableObjectIsAbandonedAfterTwoFailures)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.pregrasp_results = std::deque<bool>(100, false);
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(state.attempts.size(), 2u);   // max_failures_per_object = 2
  for (const auto & a : state.attempts) {
    EXPECT_EQ(a.failure_stage, "plan_pregrasp");
    EXPECT_EQ(a.grasps_tried, 4);          // all four cube grasps were tried
  }
  EXPECT_EQ(mock.table.size(), 1u);
}

TEST_F(Fixture, ObjectWithoutBinIsIgnored)
{
  mock.table = {det("green_0", "green", 0.45, 0.10)};   // no green bin in this fixture
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(state.attempts.empty());
}

TEST_F(Fixture, MaxPicksLimitsTheRun)
{
  mock.table = {det("red_0", "red", 0.45, 0.10), det("blue_0", "blue", 0.55, -0.10)};
  state.config.max_picks = 1;
  run();
  EXPECT_EQ(state.attempts.size(), 1u);
  EXPECT_EQ(mock.table.size(), 1u);
}

TEST_F(Fixture, DetectionServiceFailureEndsRunWithoutAttempts)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.detect_fails = true;
  EXPECT_EQ(run(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(state.attempts.empty());
  EXPECT_EQ(std::count(mock.log.begin(), mock.log.end(), "detect"), 3);  // RetryUntilSuccessful
  EXPECT_EQ(state.abort_reason, "detection failed 3 times in a row");
}

TEST_F(Fixture, DetectionLostMidRunIsAFailureNotACompletedTask)
{
  // One object is sorted, then the camera dies: the remaining object is still on the
  // table, so the run must end with FAILURE instead of "nothing left to pick".
  mock.table = {det("red_0", "red", 0.45, 0.10), det("blue_0", "blue", 0.55, -0.10)};
  mock.detect_ok_calls = 1;
  EXPECT_EQ(run(), BT::NodeStatus::FAILURE);
  ASSERT_EQ(state.attempts.size(), 1u);
  EXPECT_TRUE(state.attempts[0].success);
  EXPECT_EQ(mock.table.size(), 1u);
  EXPECT_EQ(std::count(mock.log.begin(), mock.log.end(), "detect"), 4);
  EXPECT_EQ(state.abort_reason, "detection failed 3 times in a row");
}

TEST_F(Fixture, TwoFailedDetectionsThenRecoveryStillSucceeds)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.detect_fail_first = 2;   // the third try inside RetryUntilSuccessful succeeds
  EXPECT_EQ(run(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(state.attempts.size(), 1u);
  EXPECT_TRUE(state.attempts[0].success);
  EXPECT_TRUE(state.abort_reason.empty());
  EXPECT_EQ(state.detect_failures_in_row, 0);
}

TEST_F(Fixture, TimeoutIsRecorded)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  state.config.attempt_timeout_s = 1.5;           // each mock plan advances the clock by 2 s
  state.config.max_total_attempts = 1;
  run();
  ASSERT_EQ(state.attempts.size(), 1u);
  EXPECT_EQ(state.attempts[0].failure_stage, "timeout");
}

TEST_F(Fixture, FailedCartesianLiftFallsBackToPlannedLift)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  mock.lift_cartesian_failures = 1;
  run();
  ASSERT_EQ(state.attempts.size(), 1u);
  EXPECT_TRUE(state.attempts[0].success);
  EXPECT_TRUE(state.attempts[0].failure_stage.empty());
  const auto it = std::find(mock.log.begin(), mock.log.end(), "lift_cartesian_failed");
  ASSERT_NE(it, mock.log.end());
  EXPECT_EQ(*(it + 1), "lift_planned");
}

TEST_F(Fixture, BlockedRetreatAfterReleaseEscapesStraightUp)
{
  // After letting go inside a bin the open fingers may touch the bin wall in the planning
  // scene; the collision-checked retreat then fails and the tree must back out anyway
  // instead of leaving the arm wedged for every later run.
  mock.table = {det("red_0", "red", 0.45, 0.10), det("blue_0", "blue", 0.50, -0.10)};
  mock.empty_retreat_failures = 1;
  run();
  ASSERT_EQ(state.attempts.size(), 2u);
  EXPECT_TRUE(state.attempts[0].success);
  EXPECT_TRUE(state.attempts[1].success);
  EXPECT_EQ(state.attempts[0].escapes, 1);
  EXPECT_EQ(state.attempts[1].escapes, 0);
  const auto it = std::find(mock.log.begin(), mock.log.end(), "retreat_blocked");
  ASSERT_NE(it, mock.log.end());
  EXPECT_EQ(*(it + 1), "escape");
}

TEST_F(Fixture, ReleaseOpensOnlySlightlyWiderThanTheObject)
{
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  run();
  ASSERT_EQ(state.attempts.size(), 1u);
  ASSERT_TRUE(state.attempts[0].success);
  // openings: initial full open, approach opening, release opening
  ASSERT_GE(mock.openings.size(), 3u);
  const double approach = mock.openings[mock.openings.size() - 2];
  const double release = mock.openings.back();
  EXPECT_LT(approach, 0.08);
  EXPECT_LT(release, approach);
  EXPECT_NEAR(release, 0.045 + GraspParams{}.release_clearance, 1e-9);
}

TEST_F(Fixture, LostSimDetachFailsTheAttemptAndIsRetriedByRecovery)
{
  // If Gazebo never confirms the release, the object may still be welded to the hand:
  // the attempt must not be reported as a success, and recovery must try the detach again.
  mock.table = {det("red_0", "red", 0.45, 0.10)};
  state.config.use_sim_attach = true;
  mock.detach_failures = 1;
  run();
  ASSERT_GE(state.attempts.size(), 1u);
  EXPECT_FALSE(state.attempts[0].success);
  EXPECT_EQ(state.attempts[0].failure_stage, "release");
  EXPECT_EQ(mock.detach_calls, 2);   // ReleaseObject + RecoverAttempt
}
