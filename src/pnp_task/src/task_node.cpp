// pnp_task node: exposes /pnp/run_task, which runs the sorting behaviour tree once on the
// current scene and returns one PickAttempt per pick-and-place cycle.
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>
#include <thread>

#include "moveit_task_interface.hpp"
#include "pnp_interfaces/msg/pick_attempt.hpp"
#include "pnp_interfaces/srv/run_task.hpp"
#include "pnp_task/bt_nodes.hpp"

namespace pnp_task
{

std::vector<Bin> loadBins(const std::string & path)
{
  std::vector<Bin> bins;
  const YAML::Node root = YAML::LoadFile(path);
  for (const auto & kv : root["bins"]) {
    Bin b;
    b.color = kv.first.as<std::string>();
    const auto c = kv.second["center"];
    b.center = {c[0].as<double>(), c[1].as<double>()};
    b.inner_size = kv.second["inner_size"].as<double>();
    b.wall_height = kv.second["wall_height"].as<double>();
    bins.push_back(b);
  }
  return bins;
}

pnp_interfaces::msg::PickAttempt toMsg(const AttemptRecord & a)
{
  pnp_interfaces::msg::PickAttempt m;
  m.target_id = a.target.id;
  m.target_color = a.target.color;
  m.bin = a.bin;
  m.success = a.success;
  m.failure_stage = a.failure_stage;
  m.planning_time_s = a.planning_time_s;
  m.planning_attempts = a.planning_attempts;
  m.perception_time_s = a.perception_time_s;
  m.cycle_time_s = a.cycle_time_s;
  m.cycle_wall_time_s = a.cycle_wall_time_s;
  m.grasp_candidates = a.grasp_candidates;
  m.feasible_grasps = a.feasible_grasps;
  m.grasps_tried = a.grasps_tried;
  m.expected_grasp_width_m = a.expected_grasp_width_m;
  m.measured_grasp_width_m = a.measured_grasp_width_m;
  m.escapes = a.escapes;
  auto & t = m.target;
  t.id = a.target.id;
  t.color = a.target.color;
  t.shape = a.target.shape;
  t.pose.position.x = a.target.position.x();
  t.pose.position.y = a.target.position.y();
  t.pose.position.z = a.target.position.z();
  t.pose.orientation.z = std::sin(a.target.yaw / 2.0);
  t.pose.orientation.w = std::cos(a.target.yaw / 2.0);
  t.dimensions.x = a.target.size.x();
  t.dimensions.y = a.target.size.y();
  t.dimensions.z = a.target.size.z();
  t.num_points = a.target.num_points;
  t.confidence = static_cast<float>(a.target.confidence);
  return m;
}

class TaskServer
{
public:
  explicit TaskServer(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    const auto share = ament_index_cpp::get_package_share_directory("pnp_task");
    const auto xml_path = param<std::string>("bt_xml", share + "/behavior_trees/sort_objects.xml");
    std::ifstream f(xml_path);
    std::stringstream ss;
    ss << f.rdbuf();
    xml_ = ss.str();
    if (xml_.empty()) {
      throw std::runtime_error("cannot read behaviour tree " + xml_path);
    }
    const auto objects_file = param<std::string>("objects_file", "");
    bins_ = loadBins(objects_file);

    iface_ = std::make_shared<MoveItTaskInterface>(node_, bins_);
    iface_->addStaticScene();

    attempt_pub_ = node_->create_publisher<pnp_interfaces::msg::PickAttempt>("/pnp/pick_attempts", 20);
    srv_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_ = node_->create_service<pnp_interfaces::srv::RunTask>(
      "/pnp/run_task",
      [this](const std::shared_ptr<pnp_interfaces::srv::RunTask::Request> req,
      std::shared_ptr<pnp_interfaces::srv::RunTask::Response> res) {onRun(*req, *res);},
      rclcpp::ServicesQoS(), srv_group_);
    RCLCPP_INFO(node_->get_logger(), "pnp_task ready (%zu bins)", bins_.size());
  }

private:
  template<typename T>
  T param(const std::string & name, const T & def)
  {
    if (!node_->has_parameter(name)) {
      return def;
    }
    return node_->get_parameter(name).get_value<T>();
  }

  void onRun(const pnp_interfaces::srv::RunTask::Request & req,
    pnp_interfaces::srv::RunTask::Response & res)
  {
    TaskState state;
    state.bins = BinAssigner(bins_);
    auto & c = state.config;
    c.use_ground_truth = req.use_ground_truth;
    c.max_picks = req.max_picks;
    c.max_total_attempts = static_cast<int>(param<int64_t>("max_total_attempts", 8));
    c.attempt_timeout_s = param<double>("attempt_timeout_s", 120.0);
    c.planning_attempts = static_cast<int>(param<int64_t>("planning_attempts", 3));
    c.max_grasps_to_try = static_cast<int>(param<int64_t>("max_grasps_to_try", 4));
    c.use_sim_attach = param<bool>("use_sim_attach", true);
    state.resetRun();

    iface_->addStaticScene();
    RCLCPP_INFO(node_->get_logger(), "run_task: %s detections, sim grasp attach %s, max_picks %d",
      c.use_ground_truth ? "ground-truth" : "perception", c.use_sim_attach ? "ON" : "OFF",
      c.max_picks);
    const double t0 = iface_->now();
    BT::NodeStatus status = BT::NodeStatus::FAILURE;
    try {
      status = runTree(xml_, iface_.get(), &state);
      res.message = BT::toStr(status);
      if (!state.abort_reason.empty()) {
        res.message += ": " + state.abort_reason;
      }
    } catch (const std::exception & e) {
      res.message = std::string("behaviour tree exception: ") + e.what();
      RCLCPP_ERROR(node_->get_logger(), "%s", res.message.c_str());
    }
    res.success = status == BT::NodeStatus::SUCCESS;
    res.total_time_s = iface_->now() - t0;
    for (const auto & a : state.attempts) {
      res.attempts.push_back(toMsg(a));
      attempt_pub_->publish(res.attempts.back());
    }
    int ok = 0;
    for (const auto & a : state.attempts) {ok += a.success ? 1 : 0;}
    if (res.success) {
      RCLCPP_INFO(node_->get_logger(), "run finished: %s, %d/%zu attempts succeeded, %.1f s",
        res.message.c_str(), ok, state.attempts.size(), res.total_time_s);
    } else {
      RCLCPP_ERROR(node_->get_logger(), "run failed: %s, %d/%zu attempts succeeded, %.1f s",
        res.message.c_str(), ok, state.attempts.size(), res.total_time_s);
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string xml_;
  std::vector<Bin> bins_;
  std::shared_ptr<MoveItTaskInterface> iface_;
  rclcpp::Publisher<pnp_interfaces::msg::PickAttempt>::SharedPtr attempt_pub_;
  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::Service<pnp_interfaces::srv::RunTask>::SharedPtr srv_;
};

}  // namespace pnp_task

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("pnp_task", opts);
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});
  std::unique_ptr<pnp_task::TaskServer> server;
  try {
    server = std::make_unique<pnp_task::TaskServer>(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "startup failed: %s", e.what());
    rclcpp::shutdown();
    spinner.join();
    return 1;
  }
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
