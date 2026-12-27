#include "ctbot_mission_bt/route_mission_nodes.hpp"

namespace ctbot_mission_bt
{

FollowRoutePath::FollowRoutePath(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);
  client_ = rclcpp_action::create_client<nav2_msgs::action::FollowPath>(
    node_, "follow_path");

  rclcpp::QoS qos(1);
  qos.transient_local().reliable();
  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("/route/path", qos);
}

BT::PortsList FollowRoutePath::providedPorts()
{
  BT::RegisterJsonDefinition<nav_msgs::msg::Path>();
  return {
    BT::InputPort<nav_msgs::msg::Path>("path", "Takip edilecek birleşik yol"),
    BT::InputPort<std::string>("controller_id", "FollowPath", "Kontrolcü plugin ID"),
    BT::InputPort<std::string>(
      "goal_checker_id", "general_goal_checker", "Goal checker ID"),
    BT::InputPort<std::string>(
      "progress_checker_id", "progress_checker", "Progress checker ID"),
    BT::OutputPort<uint16_t>("error_code", "FollowPath hata kodu"),
  };
}

BT::NodeStatus FollowRoutePath::onStart()
{
  goal_handle_.reset();
  wait_start_ = std::chrono::steady_clock::now();

  if (!getInput("path", path_) || path_.poses.size() < 2) {
    fail("FollowRoutePath: yol boş");
    return BT::NodeStatus::FAILURE;
  }

  orientPath(path_);
  path_.header.frame_id = "map";
  path_.header.stamp = node_->now();
  for (auto & pose : path_.poses) {
    pose.header = path_.header;
  }
  config().blackboard->set("path", path_);
  path_pub_->publish(path_);

  stage_ = Stage::WAIT_SERVER;
  return onRunning();
}

void FollowRoutePath::sendGoal()
{
  nav2_msgs::action::FollowPath::Goal goal;
  goal.path = path_;
  getInput("controller_id", goal.controller_id);
  getInput("goal_checker_id", goal.goal_checker_id);
  getInput("progress_checker_id", goal.progress_checker_id);

  auto options = rclcpp_action::Client<nav2_msgs::action::FollowPath>::SendGoalOptions();
  options.feedback_callback =
    [this](
    rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr,
    const std::shared_ptr<const nav2_msgs::action::FollowPath::Feedback> feedback)
    {
      if (!feedback) {
        return;
      }
      config().blackboard->set(
        "remaining_distance", static_cast<double>(feedback->distance_to_goal));
      config().blackboard->set("speed", static_cast<double>(feedback->speed));
    };

  goal_future_ = client_->async_send_goal(goal, options);
  stage_ = Stage::WAIT_GOAL;
}

void FollowRoutePath::fail(const std::string & message)
{
  config().blackboard->set("error_message", message);
  RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
}

BT::NodeStatus FollowRoutePath::onRunning()
{
  switch (stage_) {
    case Stage::WAIT_SERVER: {
        if (client_->action_server_is_ready()) {
          sendGoal();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          fail("follow_path sunucusu yok");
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
          fail("FollowPath hedefi reddedildi");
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
        const auto wrapped = result_future_.get();
        goal_handle_.reset();

        uint16_t code = 0;
        std::string message;
        if (wrapped.result) {
          code = wrapped.result->error_code;
          message = wrapped.result->error_msg;
        }
        setOutput("error_code", code);
        config().blackboard->set("follow_error_code", code);

        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(node_->get_logger(), "FollowPath tamamlandı");
          config().blackboard->set("remaining_distance", 0.0);
          return BT::NodeStatus::SUCCESS;
        }

        fail(
          "FollowPath başarısız (kod " + std::to_string(code) + "): " + message);
        return BT::NodeStatus::FAILURE;
      }

  }
  return BT::NodeStatus::FAILURE;
}

void FollowRoutePath::onHalted()
{
  if (goal_handle_) {
    client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

}  // namespace ctbot_mission_bt
