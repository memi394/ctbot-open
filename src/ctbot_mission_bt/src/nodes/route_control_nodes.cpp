#include "ctbot_mission_bt/route_mission_nodes.hpp"

#include <cmath>

namespace ctbot_mission_bt
{

geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose.pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

double yawTowards(
  const geometry_msgs::msg::Point & from,
  const geometry_msgs::msg::Point & to)
{
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return std::atan2(dy, dx);
}

void orientPath(nav_msgs::msg::Path & path)
{
  const size_t n = path.poses.size();
  if (n < 2) {
    return;
  }
  for (size_t i = 0; i < n; ++i) {
    double dx = 0.0;
    double dy = 0.0;
    if (i + 1 < n) {
      dx = path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x;
      dy = path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y;
    } else {
      dx = path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x;
      dy = path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y;
    }
    if (std::abs(dx) + std::abs(dy) < 1e-6) {
      continue;
    }
    const double yaw = std::atan2(dy, dx);
    path.poses[i].pose.orientation.x = 0.0;
    path.poses[i].pose.orientation.y = 0.0;
    path.poses[i].pose.orientation.z = std::sin(yaw / 2.0);
    path.poses[i].pose.orientation.w = std::cos(yaw / 2.0);
  }
}

std::shared_ptr<rclcpp::Node> nodeFromBlackboard(const BT::NodeConfig & config)
{
  return config.blackboard->get<std::shared_ptr<rclcpp::Node>>("node");
}

// ---------------------------------------------------------------- RouteLoop
BT::PortsList RouteLoop::providedPorts()
{
  return {
    BT::InputPort<unsigned int>("start_id", "İlk turun başlangıç düğümü"),
    BT::InputPort<unsigned int>("goal_id", "İlk turun hedef düğümü"),
    BT::InputPort<int>("loop", 1, "Tur sayısı; 0 = sonsuz"),
  };
}

void RouteLoop::setLoopIndex(int index)
{
  config().blackboard->set("loop_index", static_cast<int>(index));
}

void RouteLoop::applyTrip(unsigned int from, unsigned int to)
{
  config().blackboard->set("current_start_id", from);
  config().blackboard->set("goal_id", to);
}

BT::NodeStatus RouteLoop::tick()
{
  if (!initialized_) {
    int loop = 1;
    if (!getInput("start_id", start_id_) ||
      !getInput("goal_id", goal_id_) ||
      !getInput("loop", loop))
    {
      config().blackboard->set(
        "error_message", std::string("RouteLoop: start_id/goal_id/loop okunamadı"));
      return BT::NodeStatus::FAILURE;
    }
    loop_ = loop;
    phase_ = 0;
    cycles_ = 0;
    initialized_ = true;
    applyTrip(start_id_, goal_id_);
    setLoopIndex(1);
  }

  const BT::NodeStatus child_status = children().front()->executeTick();
  if (child_status == BT::NodeStatus::RUNNING) {
    return BT::NodeStatus::RUNNING;
  }
  if (child_status == BT::NodeStatus::FAILURE) {
    return BT::NodeStatus::FAILURE;
  }

  // Tur başarıyla bitti: gidiş ise dönüşe geç.
  if (phase_ == 0) {
    phase_ = 1;
    applyTrip(goal_id_, start_id_);
    return BT::NodeStatus::RUNNING;
  }

  // Dönüş de bitti: döngü sayacını ilerlet.
  ++cycles_;
  if (loop_ != 0 && cycles_ >= loop_) {
    config().blackboard->set("state", std::string("done"));
    return BT::NodeStatus::SUCCESS;
  }
  phase_ = 0;
  applyTrip(start_id_, goal_id_);
  setLoopIndex(cycles_ + 1);
  return BT::NodeStatus::RUNNING;
}

void RouteLoop::halt()
{
  initialized_ = false;
  phase_ = 0;
  cycles_ = 0;
  BT::ControlNode::halt();
}

// ---------------------------------------------------------------- SetState
BT::PortsList SetState::providedPorts()
{
  return {
    BT::InputPort<std::string>("value", "Blackboard state etiketi"),
    BT::InputPort<bool>("clear_route", false, "route/path önbelleğini temizle"),
  };
}

BT::NodeStatus SetState::tick()
{
  std::string value;
  if (!getInput("value", value)) {
    return BT::NodeStatus::FAILURE;
  }
  bool clear_route = false;
  getInput("clear_route", clear_route);
  if (clear_route) {
    config().blackboard->set("route", nav2_msgs::msg::Route());
    config().blackboard->set("path", nav_msgs::msg::Path());
  }
  config().blackboard->set("state", value);
  return BT::NodeStatus::SUCCESS;
}

// ---------------------------------------------------------------- GoalReached
BT::PortsList GoalReached::providedPorts()
{
  return {
    BT::InputPort<unsigned int>("current_id", "Şu anki rota başlangıcı"),
    BT::InputPort<unsigned int>("goal_id", "Tur hedefi"),
  };
}

BT::NodeStatus GoalReached::tick()
{
  unsigned int current = 0;
  unsigned int goal = 0;
  if (!getInput("current_id", current) || !getInput("goal_id", goal)) {
    return BT::NodeStatus::FAILURE;
  }
  return current == goal ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace ctbot_mission_bt
