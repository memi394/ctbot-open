#include "ctbot_mission_bt/route_mission_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tf2/exceptions.h"
#include "tf2/time.h"

namespace ctbot_mission_bt
{

RecoverToNextNode::RecoverToNextNode(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);

  plan_client_ = rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
    node_, "compute_path_to_pose");
  smooth_client_ = rclcpp_action::create_client<nav2_msgs::action::SmoothPath>(
    node_, "smooth_path");
  follow_client_ = rclcpp_action::create_client<nav2_msgs::action::FollowPath>(
    node_, "follow_path");
  nav_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node_, "navigate_to_pose");

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  rclcpp::QoS qos(1);
  qos.transient_local().reliable();
  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("/route/path", qos);
}

BT::PortsList RecoverToNextNode::providedPorts()
{
  return {
    BT::InputPort<nav2_msgs::msg::Route>("route", "ComputeRoute çıktısı"),
  };
}

BT::NodeStatus RecoverToNextNode::onStart()
{
  cancelIfActive<nav2_msgs::action::ComputePathToPose>(plan_client_, plan_handle_);
  cancelIfActive<nav2_msgs::action::SmoothPath>(smooth_client_, smooth_handle_);
  cancelIfActive<nav2_msgs::action::FollowPath>(follow_client_, follow_handle_);
  cancelIfActive<nav2_msgs::action::NavigateToPose>(nav_client_, nav_handle_);

  if (!getInput("route", route_) || route_.nodes.empty()) {
    // ComputeRoute geçici olarak başarısız olmuş olabilir; RecoveryNode'ın ana
    // dalı yeniden denemesine izin ver.
    RCLCPP_WARN(
      node_->get_logger(), "recovery: rota yok; ana dal yeniden denenecek");
    return BT::NodeStatus::SUCCESS;
  }
  if (route_.nodes.size() < 2) {
    // Tek düğümlü rota: başlangıç zaten hedef.
    unsigned int goal_id = 0;
    if (!config().blackboard->get("goal_id", goal_id)) {
      config().blackboard->set(
        "error_message", std::string("recovery: goal_id okunamadı"));
      return BT::NodeStatus::FAILURE;
    }
    resume(goal_id);
    return BT::NodeStatus::SUCCESS;
  }

  attempts_ = 0;
  stage_ = Stage::GET_POSE;
  wait_start_ = std::chrono::steady_clock::now();
  return onRunning();
}

bool RecoverToNextNode::lookupPose(double & x, double & y)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(
      "map", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.1));
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

void RecoverToNextNode::sendPlan()
{
  const auto & target = route_.nodes[target_index_].position;

  double yaw = 0.0;
  if (target_index_ + 1 < route_.nodes.size()) {
    yaw = yawTowards(target, route_.nodes[target_index_ + 1].position);
  } else if (target_index_ > 0) {
    yaw = yawTowards(route_.nodes[target_index_ - 1].position, target);
  }

  nav2_msgs::action::ComputePathToPose::Goal goal;
  goal.start = makePose(start_x_, start_y_, yaw);
  goal.goal = makePose(target.x, target.y, yaw);
  goal.use_start = true;
  goal.planner_id = "GridBased";
  goal.start.header.stamp = node_->now();
  goal.goal.header.stamp = node_->now();

  RCLCPP_WARN(
    node_->get_logger(),
    "recovery %d/3: (%.2f, %.2f) -> düğüm %u (%.2f, %.2f)",
    attempts_, start_x_, start_y_, target_id_, target.x, target.y);

  plan_goal_future_ = plan_client_->async_send_goal(goal);
  stage_ = Stage::WAIT_PLAN_GOAL;
}

void RecoverToNextNode::sendSmooth()
{
  orientPath(path_);
  publishPath();

  if (!smooth_client_->action_server_is_ready()) {
    RCLCPP_WARN(node_->get_logger(), "recovery: smoother yok, ham yol");
    sendFollow();
    return;
  }

  nav2_msgs::action::SmoothPath::Goal goal;
  goal.path = path_;
  goal.smoother_id = "simple_smoother";
  goal.max_smoothing_duration = rclcpp::Duration(2, 0);
  goal.check_for_collisions = true;

  smooth_goal_future_ = smooth_client_->async_send_goal(goal);
  stage_ = Stage::WAIT_SMOOTH_GOAL;
}

void RecoverToNextNode::sendFollow()
{
  if (path_.poses.size() < 2) {
    retryOrFallback();
    return;
  }
  orientPath(path_);
  publishPath();

  if (!follow_client_->action_server_is_ready()) {
    stage_ = Stage::WAIT_FOLLOW_SERVER;
    wait_start_ = std::chrono::steady_clock::now();
    return;
  }

  nav2_msgs::action::FollowPath::Goal goal;
  goal.path = path_;
  goal.controller_id = "FollowPath";
  goal.goal_checker_id = "general_goal_checker";
  goal.progress_checker_id = "progress_checker";
  follow_goal_future_ = follow_client_->async_send_goal(goal);
  stage_ = Stage::WAIT_FOLLOW_GOAL;
}

void RecoverToNextNode::sendNav()
{
  const auto & target = route_.nodes[target_index_].position;
  double yaw = 0.0;
  if (target_index_ + 1 < route_.nodes.size()) {
    yaw = yawTowards(target, route_.nodes[target_index_ + 1].position);
  } else if (target_index_ > 0) {
    yaw = yawTowards(route_.nodes[target_index_ - 1].position, target);
  }

  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose = makePose(target.x, target.y, yaw);
  goal.pose.header.stamp = node_->now();

  RCLCPP_WARN(
    node_->get_logger(),
    "recovery: planner/follow başarısız; NavigateToPose (BT) düğüm %u",
    target_id_);

  if (!nav_client_->action_server_is_ready()) {
    stage_ = Stage::WAIT_NAV_SERVER;
    wait_start_ = std::chrono::steady_clock::now();
    return;
  }

  nav_goal_future_ = nav_client_->async_send_goal(goal);
  stage_ = Stage::WAIT_NAV_GOAL;
}

void RecoverToNextNode::retryOrFallback()
{
  if (attempts_ < 3) {
    stage_ = Stage::GET_POSE;
    wait_start_ = std::chrono::steady_clock::now();
    return;
  }
  sendNav();
}

void RecoverToNextNode::resume(unsigned int node_id)
{
  config().blackboard->set("current_start_id", node_id);
  config().blackboard->set("next_node", node_id);
  RCLCPP_INFO(
    node_->get_logger(), "recovery: düğüm %u üzerinden rotaya dönülüyor", node_id);
}

void RecoverToNextNode::publishPath()
{
  if (path_.poses.empty()) {
    return;
  }
  path_.header.frame_id = "map";
  path_.header.stamp = node_->now();
  for (auto & pose : path_.poses) {
    pose.header = path_.header;
  }
  config().blackboard->set("path", path_);
  path_pub_->publish(path_);
}

BT::NodeStatus RecoverToNextNode::onRunning()
{
  switch (stage_) {
    case Stage::GET_POSE: {
        double x = 0.0;
        double y = 0.0;
        if (!lookupPose(x, y)) {
          if (std::chrono::steady_clock::now() - wait_start_ > 2s) {
            config().blackboard->set(
              "error_message", std::string("recovery: robot pozu (TF) yok"));
            return BT::NodeStatus::FAILURE;
          }
          return BT::NodeStatus::RUNNING;
        }
        start_x_ = x;
        start_y_ = y;

        size_t nearest = 0;
        double best = std::numeric_limits<double>::max();
        for (size_t i = 0; i < route_.nodes.size(); ++i) {
          const auto & p = route_.nodes[i].position;
          const double d = std::hypot(p.x - x, p.y - y);
          if (d < best) {
            best = d;
            nearest = i;
          }
        }

        if (nearest >= route_.nodes.size() - 1) {
          // Zaten hedef düğümdeyiz: turu tamamla.
          resume(route_.nodes.back().nodeid);
          return BT::NodeStatus::SUCCESS;
        }

        target_index_ = std::min(nearest + 1, route_.nodes.size() - 1);
        target_id_ = route_.nodes[target_index_].nodeid;

        if (!plan_client_->action_server_is_ready()) {
          RCLCPP_WARN(node_->get_logger(), "recovery: planner yok");
          sendNav();
          return BT::NodeStatus::RUNNING;
        }

        ++attempts_;
        sendPlan();
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_PLAN_GOAL: {
        if (plan_goal_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        plan_handle_ = plan_goal_future_.get();
        if (!plan_handle_) {
          retryOrFallback();
          return BT::NodeStatus::RUNNING;
        }
        plan_result_future_ = plan_client_->async_get_result(plan_handle_);
        stage_ = Stage::WAIT_PLAN_RESULT;
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_PLAN_RESULT: {
        if (plan_result_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        const auto wrapped = plan_result_future_.get();
        plan_handle_.reset();
        if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
          !wrapped.result || wrapped.result->error_code != 0 ||
          wrapped.result->path.poses.size() < 2)
        {
          RCLCPP_WARN(node_->get_logger(), "recovery: planner yol bulamadı");
          retryOrFallback();
          return BT::NodeStatus::RUNNING;
        }
        path_ = wrapped.result->path;
        sendSmooth();
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_SMOOTH_GOAL: {
        if (smooth_goal_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        smooth_handle_ = smooth_goal_future_.get();
        if (!smooth_handle_) {
          RCLCPP_WARN(node_->get_logger(), "recovery: smooth reddedildi");
          sendFollow();
          return BT::NodeStatus::RUNNING;
        }
        smooth_result_future_ = smooth_client_->async_get_result(smooth_handle_);
        stage_ = Stage::WAIT_SMOOTH_RESULT;
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_SMOOTH_RESULT: {
        if (smooth_result_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        const auto wrapped = smooth_result_future_.get();
        smooth_handle_.reset();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
          wrapped.result && wrapped.result->error_code == 0 &&
          wrapped.result->was_completed && wrapped.result->path.poses.size() > 1)
        {
          path_ = wrapped.result->path;
        } else {
          RCLCPP_WARN(node_->get_logger(), "recovery: smooth başarısız, ham yol");
        }
        sendFollow();
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_FOLLOW_SERVER: {
        if (follow_client_->action_server_is_ready()) {
          sendFollow();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 5s) {
          retryOrFallback();
          return BT::NodeStatus::RUNNING;
        }
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_FOLLOW_GOAL: {
        if (follow_goal_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        follow_handle_ = follow_goal_future_.get();
        if (!follow_handle_) {
          retryOrFallback();
          return BT::NodeStatus::RUNNING;
        }
        follow_result_future_ = follow_client_->async_get_result(follow_handle_);
        stage_ = Stage::WAIT_FOLLOW_RESULT;
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_FOLLOW_RESULT: {
        if (follow_result_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        const auto wrapped = follow_result_future_.get();
        follow_handle_.reset();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          resume(target_id_);
          return BT::NodeStatus::SUCCESS;
        }
        RCLCPP_WARN(node_->get_logger(), "recovery: FollowPath başarısız");
        retryOrFallback();
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_NAV_SERVER: {
        if (nav_client_->action_server_is_ready()) {
          sendNav();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          config().blackboard->set(
            "error_message", std::string("recovery: navigate_to_pose yok"));
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_NAV_GOAL: {
        if (nav_goal_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        nav_handle_ = nav_goal_future_.get();
        if (!nav_handle_) {
          config().blackboard->set(
            "error_message", std::string("recovery: NavigateToPose reddedildi"));
          return BT::NodeStatus::FAILURE;
        }
        nav_result_future_ = nav_client_->async_get_result(nav_handle_);
        stage_ = Stage::WAIT_NAV_RESULT;
        return BT::NodeStatus::RUNNING;
      }

    case Stage::WAIT_NAV_RESULT: {
        if (nav_result_future_.wait_for(0s) != std::future_status::ready) {
          return BT::NodeStatus::RUNNING;
        }
        const auto wrapped = nav_result_future_.get();
        nav_handle_.reset();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          resume(target_id_);
          return BT::NodeStatus::SUCCESS;
        }
        config().blackboard->set(
          "error_message", std::string("recovery: NavigateToPose başarısız"));
        return BT::NodeStatus::FAILURE;
      }
  }
  return BT::NodeStatus::FAILURE;
}

void RecoverToNextNode::onHalted()
{
  cancelIfActive<nav2_msgs::action::ComputePathToPose>(plan_client_, plan_handle_);
  cancelIfActive<nav2_msgs::action::SmoothPath>(smooth_client_, smooth_handle_);
  cancelIfActive<nav2_msgs::action::FollowPath>(follow_client_, follow_handle_);
  cancelIfActive<nav2_msgs::action::NavigateToPose>(nav_client_, nav_handle_);
}

template<typename ActionT>
void RecoverToNextNode::cancelIfActive(
  typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle)
{
  if (handle) {
    client->async_cancel_goal(handle);
    handle.reset();
  }
}

}  // namespace ctbot_mission_bt
