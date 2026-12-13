#include "pnp_task/bt_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace pnp_task
{

namespace
{
double wallNow()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

/// Opening used to let go of an object: the object width plus a small release clearance,
/// never more than the approach opening of the grasp (which was checked against neighbours)
/// and never the full stroke unless no grasp has been selected yet. A fully open finger can
/// reach the bin wall when the object is placed in an off-centre slot.
double releaseOpening(const TaskState & st)
{
  const auto & g = st.config.grasp;
  if (st.grasp.width <= 0.0) {
    return g.max_opening;
  }
  const double w = std::min(st.grasp.open_width, st.grasp.width + g.release_clearance);
  return std::min(g.max_opening, w);
}

/// Common base: access to the interface/state and failure bookkeeping.
class TaskNode : public BT::SyncActionNode
{
public:
  TaskNode(const std::string & name, const BT::NodeConfig & cfg, TaskInterface * i, TaskState * s)
  : BT::SyncActionNode(name, cfg), iface_(i), st_(s) {}

  static BT::PortsList providedPorts() {return {};}

protected:
  BT::NodeStatus fail(const std::string & stage)
  {
    if (st_->in_attempt && st_->current.failure_stage.empty()) {
      st_->current.failure_stage = stage;
    }
    return BT::NodeStatus::FAILURE;
  }

  bool timedOut() const
  {
    return st_->in_attempt &&
           iface_->now() - st_->current.start_time > st_->config.attempt_timeout_s;
  }

  void account(const MotionResult & r)
  {
    if (st_->in_attempt) {
      st_->current.planning_time_s += r.planning_time_s;
      st_->current.planning_attempts += r.planning_attempts;
    }
  }

  /// Guard used by every motion node.
  bool checkTimeout(BT::NodeStatus * out)
  {
    if (timedOut()) {
      *out = fail("timeout");
      return true;
    }
    return false;
  }

  TaskInterface * iface_;
  TaskState * st_;
};

class MoveToNamed : public TaskNode
{
public:
  using TaskNode::TaskNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("pose")};}
  BT::NodeStatus tick() override
  {
    const auto pose = getInput<std::string>("pose");
    if (!pose) {
      throw BT::RuntimeError("MoveToNamed: missing port 'pose'");
    }
    const auto r = iface_->moveToNamed(pose.value());
    account(r);
    return r.success ? BT::NodeStatus::SUCCESS : fail("move_named");
  }
};

class OpenGripper : public TaskNode
{
public:
  using TaskNode::TaskNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("width", 0.08, "")};}
  BT::NodeStatus tick() override
  {
    const double w = getInput<double>("width").value_or(0.08);
    return iface_->openGripper(w) ? BT::NodeStatus::SUCCESS : fail("gripper");
  }
};

class DetectObjects : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    st_->last_detect_start = iface_->now();
    st_->last_detect_start_wall = wallNow();
    auto dets = iface_->detect(st_->config.use_ground_truth);
    st_->last_perception_time = wallNow() - st_->last_detect_start_wall;
    if (!dets) {
      ++st_->detect_failures_in_row;
      return BT::NodeStatus::FAILURE;
    }
    st_->detect_failures_in_row = 0;
    st_->detections = std::move(dets.value());
    return BT::NodeStatus::SUCCESS;
  }
};

/// After the sorting loop: the loop ends either because SelectTarget found nothing (more)
/// to pick, after a successful detection, or because DetectObjects kept failing. The
/// second case must not be reported as a finished task: objects may still be on the table.
class DetectionHealthy : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    if (st_->detect_failures_in_row == 0) {
      return BT::NodeStatus::SUCCESS;
    }
    st_->abort_reason = "detection failed " + std::to_string(st_->detect_failures_in_row) +
      " times in a row";
    return BT::NodeStatus::FAILURE;
  }
};

class SelectTarget : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    const auto & c = st_->config;
    const int done = static_cast<int>(st_->attempts.size());
    if ((c.max_picks > 0 && done >= c.max_picks) || done >= c.max_total_attempts) {
      return BT::NodeStatus::FAILURE;   // ends the sorting loop
    }
    const auto idx = selectTarget(st_->detections, st_->bins, st_->failures, c.selection);
    if (!idx) {
      return BT::NodeStatus::FAILURE;   // nothing (pickable) left: done
    }
    st_->target = st_->detections[*idx];
    st_->current = AttemptRecord{};
    st_->current.target = st_->target;
    st_->current.bin = st_->target.color;
    st_->current.start_time = st_->last_detect_start;
    st_->current.start_wall = st_->last_detect_start_wall;
    st_->current.perception_time_s = st_->last_perception_time;
    st_->in_attempt = true;
    return BT::NodeStatus::SUCCESS;
  }
};

class UpdatePlanningScene : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    iface_->syncPlanningScene(st_->detections);
    return BT::NodeStatus::SUCCESS;
  }
};

class ComputeGrasps : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    std::vector<Detection> others;
    for (const auto & d : st_->detections) {
      if (d.id != st_->target.id) {
        others.push_back(d);
      }
    }
    int generated = 0;
    st_->grasps = planGrasps(st_->target, others, st_->config.grasp, &generated);
    st_->current.grasp_candidates = generated;
    st_->current.feasible_grasps = static_cast<int>(st_->grasps.size());
    return st_->grasps.empty() ? fail("grasp_generation") : BT::NodeStatus::SUCCESS;
  }
};

class MoveToPregrasp : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    const auto & c = st_->config;
    const size_t n = std::min<size_t>(st_->grasps.size(), static_cast<size_t>(c.max_grasps_to_try));
    for (size_t i = 0; i < n; ++i) {
      BT::NodeStatus s;
      if (checkTimeout(&s)) {
        return s;
      }
      const auto & g = st_->grasps[i];
      ++st_->current.grasps_tried;
      const auto r = iface_->moveToPose(pregraspPose(g, c.grasp.pregrasp_offset),
          c.planning_attempts);
      account(r);
      if (r.success) {
        st_->grasp = g;
        st_->current.expected_grasp_width_m = g.width;
        return BT::NodeStatus::SUCCESS;
      }
    }
    return fail("plan_pregrasp");
  }
};

class ApproachGrasp : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    BT::NodeStatus s;
    if (checkTimeout(&s)) {
      return s;
    }
    if (!iface_->openGripper(st_->grasp.open_width)) {
      return fail("gripper");
    }
    // The fingers are about to surround the target: stop treating it as an obstacle.
    iface_->removeCollisionObject(st_->target.id);
    const auto r = iface_->moveCartesian(st_->grasp.tcp_pose);
    account(r);
    return r.success ? BT::NodeStatus::SUCCESS : fail("approach");
  }
};

class CloseGripper : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    st_->current.measured_grasp_width_m = iface_->closeGripper();
    return BT::NodeStatus::SUCCESS;
  }
};

class CheckGrasp : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    const double w = st_->current.measured_grasp_width_m;
    if (w < st_->config.empty_width) {
      return fail("grasp_empty");
    }
    if (std::abs(w - st_->current.expected_grasp_width_m) > st_->config.width_tolerance) {
      return fail("grasp_width");
    }
    return BT::NodeStatus::SUCCESS;
  }
};

class AttachObject : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    if (st_->config.use_sim_attach) {
      if (!iface_->simAttach(true)) {
        return fail("attach");
      }
      st_->sim_attached = true;
    }
    iface_->attachInScene(st_->target);
    st_->scene_attached = true;
    return BT::NodeStatus::SUCCESS;
  }
};

class Retreat : public TaskNode
{
public:
  using TaskNode::TaskNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("height", 0.15, ""),
      BT::InputPort<bool>("required", true, ""),
      BT::InputPort<bool>("planned", false, "use the sampling planner instead of a line"),
      BT::InputPort<bool>("record_failure", true, "false when a fallback follows"),
      BT::InputPort<bool>("escape", false,
        "if the line is blocked, back out straight up without collision checking")};
  }
  BT::NodeStatus tick() override
  {
    const double h = getInput<double>("height").value_or(0.15);
    const bool required = getInput<bool>("required").value_or(true);
    BT::NodeStatus s;
    if (required && checkTimeout(&s)) {
      return s;
    }
    const bool planned = getInput<bool>("planned").value_or(false);
    Eigen::Isometry3d T = iface_->currentTcpPose();
    T.translation().z() += h;
    auto r = planned ? iface_->moveToPose(T, st_->config.planning_attempts) :
      iface_->moveCartesian(T);
    if (!r.success && !planned && getInput<bool>("escape").value_or(false)) {
      // Typical case: the opened fingers touch a bin wall in the planning scene, so the
      // start state is in collision and every collision-checked motion is rejected.
      ++st_->current.escapes;
      r = iface_->escapeUp(h);
    }
    account(r);
    if (r.success || !required) {
      return BT::NodeStatus::SUCCESS;
    }
    if (!getInput<bool>("record_failure").value_or(true)) {
      return BT::NodeStatus::FAILURE;
    }
    return fail("retreat");
  }
};

class MoveToPlace : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    const auto & c = st_->config;
    const auto bin = st_->bins.binFor(st_->target.color);
    const auto slot = st_->bins.nextSlot(st_->target.color);
    if (!bin || !slot) {
      return fail("plan_place");
    }
    // Hand yaw at the slot: the fingers close along (hand yaw + 90 deg). Closing them
    // perpendicular to the slot's diagonal (yaw = direction of the slot offset) keeps the
    // open fingers away from the bin wall and from the object in the opposite corner; the
    // held object turns with the hand, so any yaw is valid. Of the two equivalent wrist
    // rotations, try the one closer to the grasp's wrist rotation first, then fall back to
    // the radial-based yaws used before.
    const double rel = wrapPi(st_->grasp.hand_yaw - preferredHandYaw(st_->target.position));
    const double radial = std::atan2(slot->y(), slot->x());
    const Eigen::Vector2d d = *slot - bin->center;
    std::vector<double> yaws;
    if (d.norm() > 1e-6) {
      const double diag = std::atan2(d.y(), d.x());
      const double near = std::abs(wrapPi(diag - (radial + rel))) <= M_PI / 2.0 ? diag :
        diag + M_PI;
      yaws = {near, near + M_PI};
    }
    for (double extra : {0.0, M_PI / 2.0, -M_PI / 2.0}) {
      yaws.push_back(radial + rel + extra);
    }
    for (double y : yaws) {
      BT::NodeStatus s;
      if (checkTimeout(&s)) {
        return s;
      }
      const double yaw = wrapPi(y);
      const auto place = BinAssigner::placePose(*bin, *slot,
          st_->grasp.tcp_pose.translation().z(), st_->target.bottom(), yaw);
      Eigen::Isometry3d pre = place;
      pre.translation().z() += c.preplace_height;
      const auto r = iface_->moveToPose(pre, c.planning_attempts);
      account(r);
      if (r.success) {
        st_->place_pose = place;
        return BT::NodeStatus::SUCCESS;
      }
    }
    return fail("plan_place");
  }
};

class LowerToPlace : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    BT::NodeStatus s;
    if (checkTimeout(&s)) {
      return s;
    }
    const auto r = iface_->moveCartesian(st_->place_pose);
    account(r);
    return r.success ? BT::NodeStatus::SUCCESS : fail("place_lower");
  }
};

class ReleaseObject : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    // Open just enough to let go (see releaseOpening), not the full stroke.
    const bool opened = iface_->openGripper(releaseOpening(*st_));
    bool released = true;
    if (st_->sim_attached) {
      // Only forget the weld once Gazebo confirmed it; RecoverAttempt retries otherwise.
      released = iface_->simAttach(false);
      st_->sim_attached = !released;
    }
    if (st_->scene_attached) {
      iface_->detachInScene(st_->target.id, true);
      st_->scene_attached = false;
    }
    if (!released) {
      return fail("release");
    }
    return opened ? BT::NodeStatus::SUCCESS : fail("gripper");
  }
};

class FinishAttempt : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    auto & cur = st_->current;
    cur.success = true;
    cur.failure_stage.clear();
    cur.cycle_time_s = iface_->now() - cur.start_time;
    cur.cycle_wall_time_s = wallNow() - cur.start_wall;
    st_->bins.markPlaced(st_->target.color);
    st_->attempts.push_back(cur);
    st_->in_attempt = false;
    return BT::NodeStatus::SUCCESS;
  }
};

/// Fallback branch after a failed PickAndPlace: close the record, make the robot safe.
class RecoverAttempt : public TaskNode
{
public:
  using TaskNode::TaskNode;
  BT::NodeStatus tick() override
  {
    if (st_->in_attempt) {
      auto & cur = st_->current;
      cur.success = false;
      if (cur.failure_stage.empty()) {
        cur.failure_stage = "unknown";
      }
      cur.cycle_time_s = iface_->now() - cur.start_time;
      cur.cycle_wall_time_s = wallNow() - cur.start_wall;
      st_->attempts.push_back(cur);
      st_->failures.push_back({st_->target.color, st_->target.position.head<2>()});
      st_->in_attempt = false;
    }
    iface_->openGripper(releaseOpening(*st_));
    if (st_->sim_attached) {
      // false here leaves the object welded; the evaluator then sees it 'held' and
      // treats the scene as an infrastructure fault.
      iface_->simAttach(false);
      st_->sim_attached = false;
    }
    if (st_->scene_attached) {
      iface_->detachInScene(st_->target.id, true);
      st_->scene_attached = false;
    }
    // Back off upwards if we are low over the table or a bin; the main loop then returns
    // to the observe pose before detecting again. If even that is blocked (start state in
    // collision), leave along the vertical line without collision checking.
    Eigen::Isometry3d T = iface_->currentTcpPose();
    if (T.translation().z() < 0.20) {
      T.translation().z() += 0.10;
      if (!iface_->moveCartesian(T).success) {
        iface_->escapeUp(0.10);
        if (!st_->attempts.empty()) {
          ++st_->attempts.back().escapes;
        }
      }
    }
    return BT::NodeStatus::SUCCESS;
  }
};

template<typename T>
void reg(BT::BehaviorTreeFactory & f, const char * id, TaskInterface * i, TaskState * s)
{
  f.registerNodeType<T>(id, i, s);
}
}  // namespace

void registerNodes(BT::BehaviorTreeFactory & f, TaskInterface * i, TaskState * s)
{
  reg<MoveToNamed>(f, "MoveToNamed", i, s);
  reg<OpenGripper>(f, "OpenGripper", i, s);
  reg<DetectObjects>(f, "DetectObjects", i, s);
  reg<DetectionHealthy>(f, "DetectionHealthy", i, s);
  reg<SelectTarget>(f, "SelectTarget", i, s);
  reg<UpdatePlanningScene>(f, "UpdatePlanningScene", i, s);
  reg<ComputeGrasps>(f, "ComputeGrasps", i, s);
  reg<MoveToPregrasp>(f, "MoveToPregrasp", i, s);
  reg<ApproachGrasp>(f, "ApproachGrasp", i, s);
  reg<CloseGripper>(f, "CloseGripper", i, s);
  reg<CheckGrasp>(f, "CheckGrasp", i, s);
  reg<AttachObject>(f, "AttachObject", i, s);
  reg<Retreat>(f, "Retreat", i, s);
  reg<MoveToPlace>(f, "MoveToPlace", i, s);
  reg<LowerToPlace>(f, "LowerToPlace", i, s);
  reg<ReleaseObject>(f, "ReleaseObject", i, s);
  reg<FinishAttempt>(f, "FinishAttempt", i, s);
  reg<RecoverAttempt>(f, "RecoverAttempt", i, s);
}

BT::NodeStatus runTree(const std::string & xml_text, TaskInterface * iface, TaskState * state)
{
  BT::BehaviorTreeFactory factory;
  registerNodes(factory, iface, state);
  factory.registerBehaviorTreeFromText(xml_text);
  auto tree = factory.createTree("SortObjects");
  return tree.tickWhileRunning(std::chrono::milliseconds(1));
}

}  // namespace pnp_task
