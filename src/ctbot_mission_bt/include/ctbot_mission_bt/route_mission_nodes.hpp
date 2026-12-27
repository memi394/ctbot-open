// CTBOT mission BT — rota görevi için özel BehaviorTree.CPP düğümleri.
//
// Ağaç, Nav2 action sunucularını yaprak olarak kullanır; Nav2 sunucuları
// değiştirilmez. Rota sırası Route Server'dan (ComputeRoute) gelir, düğümler
// arası yollar planner ile üretilip tek bir Path'te birleştirilir.
#ifndef CTBOT_MISSION_BT__ROUTE_MISSION_NODES_HPP_
#define CTBOT_MISSION_BT__ROUTE_MISSION_NODES_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "behaviortree_cpp/control_node.h"
#include "behaviortree_cpp/json_export.h"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/smooth_path.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_behavior_tree/json_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// Groot2 / BTick canlı izlemede Route mesajı da JSON'a çevrilebilsin.
namespace nav2_msgs::msg
{

BT_JSON_CONVERTER(nav2_msgs::msg::RouteNode, msg)
{
  add_field("nodeid", &msg.nodeid);
  add_field("position", &msg.position);
}

BT_JSON_CONVERTER(nav2_msgs::msg::RouteEdge, msg)
{
  add_field("edgeid", &msg.edgeid);
  add_field("start", &msg.start);
  add_field("end", &msg.end);
}

BT_JSON_CONVERTER(nav2_msgs::msg::Route, msg)
{
  add_field("header", &msg.header);
  add_field("route_cost", &msg.route_cost);
  add_field("nodes", &msg.nodes);
  add_field("edges", &msg.edges);
}

}  // namespace nav2_msgs::msg

namespace ctbot_mission_bt
{

using namespace std::chrono_literals;  // NOLINT

geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw = 0.0);

double yawTowards(
  const geometry_msgs::msg::Point & from,
  const geometry_msgs::msg::Point & to);

/// Yol pozlarının yönünü güzergâh teğetine çevir (yaw=0 sıçraması olmasın).
void orientPath(nav_msgs::msg::Path & path);

std::shared_ptr<rclcpp::Node> nodeFromBlackboard(const BT::NodeConfig & config);

/**
 * @brief Rotayı start→goal→start olarak döndüren kontrol düğümü.
 *
 * `loop=0` sonsuz, `loop=N` N gidiş-dönüş. Her turda `current_start_id` ve
 * `goal_id` blackboard değerlerini günceller; alt ağaç tek bir turu yürütür.
 */
class RouteLoop : public BT::ControlNode
{
public:
  RouteLoop(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

private:
  void applyTrip(unsigned int from, unsigned int to);
  void setLoopIndex(int index);

  bool initialized_{false};
  int phase_{0};  // 0 = gidiş, 1 = dönüş
  int cycles_{0};
  int loop_{1};
  unsigned int start_id_{0};
  unsigned int goal_id_{0};
};

/// Blackboard'a `state` yazar; isteğe bağlı olarak rota/yol önbelleğini temizler.
class SetState : public BT::SyncActionNode
{
public:
  SetState(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// current_id == goal_id ise SUCCESS (recovery hedefe ulaştığında tur biter).
class GoalReached : public BT::ConditionNode
{
public:
  GoalReached(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// İlk turda başlangıç düğümüne NavigateToPose (bt_navigator) ile gider.
class NavigateToStart : public BT::StatefulActionNode
{
public:
  NavigateToStart(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Stage {WAIT_SERVER, WAIT_GOAL, WAIT_RESULT};
  void sendGoal();

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr client_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::NavigateToPose>::SharedPtr> goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::NavigateToPose>::WrappedResult> result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr
    goal_handle_;
  geometry_msgs::msg::PoseStamped goal_pose_;
  Stage stage_{Stage::WAIT_SERVER};
  std::chrono::steady_clock::time_point wait_start_;
};

/**
 * @brief Route düğümlerinin arasını ComputePathToPose ile planlar ve tek Path'te
 * birleştirir. Ara düğümlerde durma yoktur; tek FollowPath için hazırlar.
 */
class BuildRoutePath : public BT::StatefulActionNode
{
public:
  BuildRoutePath(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Stage {WAIT_SERVER, WAIT_GOAL, WAIT_RESULT};
  void sendPlan();
  void fail(const std::string & message);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr client_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::ComputePathToPose>::SharedPtr> goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::ComputePathToPose>::WrappedResult> result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::SharedPtr
    goal_handle_;

  nav2_msgs::msg::Route route_;
  nav_msgs::msg::Path combined_;
  size_t leg_{0};
  Stage stage_{Stage::WAIT_SERVER};
  std::chrono::steady_clock::time_point wait_start_;
};

/// Birleşik yolu (teğet yönelimli) tek FollowPath ile takip eder ve yayınlar.
class FollowRoutePath : public BT::StatefulActionNode
{
public:
  FollowRoutePath(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Stage {WAIT_SERVER, WAIT_GOAL, WAIT_RESULT};
  void sendGoal();
  void fail(const std::string & message);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::FollowPath>::SharedPtr client_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::FollowPath>::SharedPtr> goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::FollowPath>::WrappedResult> result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr
    goal_handle_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  nav_msgs::msg::Path path_;
  Stage stage_{Stage::WAIT_SERVER};
  std::chrono::steady_clock::time_point wait_start_;
};

/**
 * @brief FollowPath abort edince mevcut pozdan rotanın sıradaki düğümüne
 * yeniden planlar; 3 denemede olmazsa NavigateToPose (Nav2 BT) dener.
 */
class RecoverToNextNode : public BT::StatefulActionNode
{
public:
  RecoverToNextNode(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Stage {
    GET_POSE, WAIT_PLAN_SERVER, WAIT_PLAN_GOAL, WAIT_PLAN_RESULT,
    WAIT_SMOOTH_GOAL, WAIT_SMOOTH_RESULT,
    WAIT_FOLLOW_SERVER, WAIT_FOLLOW_GOAL, WAIT_FOLLOW_RESULT,
    WAIT_NAV_SERVER, WAIT_NAV_GOAL, WAIT_NAV_RESULT};

  void sendPlan();
  void sendSmooth();
  void sendFollow();
  void sendNav();
  void retryOrFallback();
  void resume(unsigned int node_id);
  bool lookupPose(double & x, double & y);
  void publishPath();

  template<typename ActionT>
  void cancelIfActive(
    typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr
    plan_client_;
  rclcpp_action::Client<nav2_msgs::action::SmoothPath>::SharedPtr smooth_client_;
  rclcpp_action::Client<nav2_msgs::action::FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_;

  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::ComputePathToPose>::SharedPtr> plan_goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::ComputePathToPose>::WrappedResult> plan_result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::SharedPtr
    plan_handle_;

  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::SmoothPath>::SharedPtr> smooth_goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::SmoothPath>::WrappedResult> smooth_result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::SmoothPath>::SharedPtr
    smooth_handle_;

  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::FollowPath>::SharedPtr> follow_goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::FollowPath>::WrappedResult> follow_result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr
    follow_handle_;

  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::NavigateToPose>::SharedPtr> nav_goal_future_;
  std::shared_future<rclcpp_action::ClientGoalHandle<
      nav2_msgs::action::NavigateToPose>::WrappedResult> nav_result_future_;
  rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr
    nav_handle_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  nav2_msgs::msg::Route route_;
  nav_msgs::msg::Path path_;
  size_t target_index_{0};
  unsigned int target_id_{0};
  double start_x_{0.0};
  double start_y_{0.0};
  int attempts_{0};
  Stage stage_{Stage::GET_POSE};
  std::chrono::steady_clock::time_point wait_start_;
};

}  // namespace ctbot_mission_bt

#endif  // CTBOT_MISSION_BT__ROUTE_MISSION_NODES_HPP_
