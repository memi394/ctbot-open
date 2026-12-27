#include "ctbot_mission_bt/route_mission_nodes.hpp"

namespace ctbot_mission_bt
{

NavigateToStart::NavigateToStart(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);
  client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node_, "navigate_to_pose");
}

BT::PortsList NavigateToStart::providedPorts()
{
  return {
    BT::InputPort<nav2_msgs::msg::Route>("route", "ComputeRoute çıktısı"),
    BT::InputPort<bool>(
      "navigate", true,
      "İlk turda başlangıç düğümüne git; başarınca false'a çekilir"),
  };
}

BT::NodeStatus NavigateToStart::onStart()
{
  goal_handle_.reset();
  stage_ = Stage::WAIT_SERVER;
  wait_start_ = std::chrono::steady_clock::now();

  bool navigate = true;
  getInput("navigate", navigate);
  if (!navigate) {
    return BT::NodeStatus::SUCCESS;
  }

  nav2_msgs::msg::Route route;
  if (!getInput("route", route) || route.nodes.size() < 2) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto & start = route.nodes.front().position;
  const auto & next = route.nodes[1].position;
  goal_pose_ = makePose(start.x, start.y, yawTowards(start, next));
  goal_pose_.header.stamp = node_->now();

  return onRunning();
}

void NavigateToStart::sendGoal()
{
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose = goal_pose_;
  goal_future_ = client_->async_send_goal(goal);
  stage_ = Stage::WAIT_GOAL;
}

BT::NodeStatus NavigateToStart::onRunning()
{
  switch (stage_) {
    case Stage::WAIT_SERVER: {
        if (client_->action_server_is_ready()) {
          sendGoal();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          config().blackboard->set(
            "error_message", std::string("navigate_to_pose sunucusu yok"));
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_GOAL: {
        if (goal_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        goal_handle_ = goal_future_.get();
        if (!goal_handle_) {
          config().blackboard->set(
            "error_message", std::string("NavigateToPose hedefi reddedildi"));
          return BT::NodeStatus::FAILURE;
        }
        result_future_ = client_->async_get_result(goal_handle_);
        stage_ = Stage::WAIT_RESULT;
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_RESULT: {
        if (result_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        const auto result = result_future_.get();
        goal_handle_.reset();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          config().blackboard->set(
            "error_message", std::string("başlangıç düğümüne varılamadı"));
          return BT::NodeStatus::FAILURE;
        }
        config().blackboard->set("navigate_to_start", false);
        RCLCPP_INFO(node_->get_logger(), "Başlangıç düğümüne varıldı");
        return BT::NodeStatus::SUCCESS;
      }
  }
  return BT::NodeStatus::FAILURE;
}

void NavigateToStart::onHalted()
{
  if (goal_handle_) {
    client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

}  // namespace ctbot_mission_bt
