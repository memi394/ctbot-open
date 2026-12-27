#include "ctbot_mission_bt/route_mission_nodes.hpp"

namespace ctbot_mission_bt
{

BuildRoutePath::BuildRoutePath(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);
  client_ = rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
    node_, "compute_path_to_pose");
}

BT::PortsList BuildRoutePath::providedPorts()
{
  BT::RegisterJsonDefinition<nav_msgs::msg::Path>();
  return {
    BT::InputPort<nav2_msgs::msg::Route>("route", "ComputeRoute çıktısı"),
    BT::InputPort<std::string>("planner_id", "GridBased", "Planner plugin ID"),
    BT::OutputPort<nav_msgs::msg::Path>(
      "path", "Düğümler arası yolların birleşik, kesintisiz hali"),
  };
}

BT::NodeStatus BuildRoutePath::onStart()
{
  goal_handle_.reset();
  combined_ = nav_msgs::msg::Path();
  combined_.header.frame_id = "map";
  leg_ = 0;

  if (!getInput("route", route_) || route_.nodes.size() < 2) {
    fail("BuildRoutePath: rota en az 2 düğüm içermeli");
    return BT::NodeStatus::FAILURE;
  }

  stage_ = Stage::WAIT_SERVER;
  wait_start_ = std::chrono::steady_clock::now();
  return onRunning();
}

void BuildRoutePath::fail(const std::string & message)
{
  config().blackboard->set("error_message", message);
  RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
}

void BuildRoutePath::sendPlan()
{
  const auto & from = route_.nodes[leg_].position;
  const auto & to = route_.nodes[leg_ + 1].position;

  nav2_msgs::action::ComputePathToPose::Goal goal;
  goal.start = makePose(from.x, from.y, yawTowards(from, to));
  goal.goal = makePose(to.x, to.y, yawTowards(from, to));
  goal.use_start = true;

  std::string planner_id;
  if (!getInput("planner_id", planner_id)) {
    planner_id = "GridBased";
  }
  goal.planner_id = planner_id;

  const auto stamp = node_->now();
  goal.start.header.stamp = stamp;
  goal.goal.header.stamp = stamp;

  goal_future_ = client_->async_send_goal(goal);
  stage_ = Stage::WAIT_GOAL;
}

BT::NodeStatus BuildRoutePath::onRunning()
{
  switch (stage_) {
    case Stage::WAIT_SERVER: {
        if (client_->action_server_is_ready()) {
          sendPlan();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          fail("compute_path_to_pose sunucusu yok");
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
          fail("ComputePathToPose hedefi reddedildi");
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
        if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
          !wrapped.result || wrapped.result->error_code != 0 ||
          wrapped.result->path.poses.size() < 2)
        {
          fail(
            "planlayıcı bacak başarısız: " + std::to_string(leg_) + "->" +
            std::to_string(leg_ + 1));
          return BT::NodeStatus::FAILURE;
        }

        auto & leg_path = wrapped.result->path;
        RCLCPP_INFO(
          node_->get_logger(), "plan %u->%u: %zu nokta",
          route_.nodes[leg_].nodeid, route_.nodes[leg_ + 1].nodeid,
          leg_path.poses.size());

        if (combined_.poses.empty()) {
          combined_ = leg_path;
        } else {
          combined_.poses.insert(
            combined_.poses.end(), leg_path.poses.begin() + 1, leg_path.poses.end());
        }

        ++leg_;
        if (leg_ + 1 < route_.nodes.size()) {
          sendPlan();
          return BT::NodeStatus::RUNNING;
        }

        combined_.header.frame_id = "map";
        combined_.header.stamp = node_->now();
        for (auto & pose : combined_.poses) {
          pose.header = combined_.header;
        }

        setOutput("path", combined_);
        config().blackboard->set("path", combined_);
        config().blackboard->set(
          "current_node", static_cast<unsigned int>(route_.nodes.front().nodeid));
        config().blackboard->set(
          "next_node", static_cast<unsigned int>(route_.nodes.back().nodeid));
        config().blackboard->set(
          "route_node_count", static_cast<int>(route_.nodes.size()));
        RCLCPP_INFO(
          node_->get_logger(),
          "Birleşik rota yolu hazır: %zu düğüm, %zu nokta",
          route_.nodes.size(), combined_.poses.size());
        return BT::NodeStatus::SUCCESS;
      }
  }
  return BT::NodeStatus::FAILURE;
}

void BuildRoutePath::onHalted()
{
  if (goal_handle_) {
    client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

}  // namespace ctbot_mission_bt
