// CTBOT waypoint senaryosu için BehaviorTree.CPP düğümleri.
//
// Senaryo bir YAML dosyasından okunur; her waypoint için sırayla
// NavigateToPose (Nav2) çalıştırılır, ardından isteğe bağlı dwell ve
// waypoint aksiyonları (wait / publish / service) yürütülür.
#ifndef CTBOT_MISSION_BT__WAYPOINT_NODES_HPP_
#define CTBOT_MISSION_BT__WAYPOINT_NODES_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/control_node.h"
#include "behaviortree_cpp/json_export.h"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"

namespace ctbot_mission_bt
{

/// Bir waypoint'te çalıştırılacak tek bir aksiyon.
struct WaypointAction
{
  std::string type;          // wait | publish | service
  double seconds{0.0};       // wait
  std::string topic;         // publish
  std::string message_type;  // bool | string | int32
  std::string data;          // publish değeri (metin)
  std::string service_name;  // service
  std::string service_type;  // trigger
};

/// Sıralı görevdeki tek bir nokta.
struct Waypoint
{
  std::string name;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool has_yaw{false};
  double dwell{0.0};
  int index{0};
  std::vector<WaypointAction> actions;
};

// BTick/Groot2 blackboard görünümü için JSON dönüşümleri.
BT_JSON_CONVERTER(WaypointAction, a)
{
  add_field("type", &a.type);
  add_field("seconds", &a.seconds);
  add_field("topic", &a.topic);
  add_field("message_type", &a.message_type);
  add_field("data", &a.data);
  add_field("service_name", &a.service_name);
  add_field("service_type", &a.service_type);
}

BT_JSON_CONVERTER(Waypoint, w)
{
  add_field("name", &w.name);
  add_field("x", &w.x);
  add_field("y", &w.y);
  add_field("yaw", &w.yaw);
  add_field("has_yaw", &w.has_yaw);
  add_field("dwell", &w.dwell);
  add_field("index", &w.index);
  add_field("actions", &w.actions);
}

/// YAML dosyasını okuyup `waypoints` / `waypoint_count` blackboard
/// değerlerini doldurur.
class LoadWaypoints : public BT::SyncActionNode
{
public:
  LoadWaypoints(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

/// Waypoint listesini sırayla ve `loop` kadar döndürerek yürütür.
/// Alt ağaç tek bir waypoint'i ziyaret eder.
class WaypointLoop : public BT::ControlNode
{
public:
  WaypointLoop(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
  void halt() override;

private:
  void setCurrent();
  BT::NodeStatus advance();
  BT::NodeStatus handleFailure();

  rclcpp::Node::SharedPtr node_;
  std::vector<Waypoint> waypoints_;
  bool initialized_{false};
  int index_{0};
  int start_index_{0};
  int goal_index_{-1};
  int loop_{1};
  int loop_index_{0};
  int max_retries_{2};
  int retries_{0};
  std::string on_failure_{"retry"};
};

/// current_waypoint'e Nav2 NavigateToPose ile gider.
class NavigateToWaypoint : public BT::StatefulActionNode
{
public:
  NavigateToWaypoint(const std::string & name, const BT::NodeConfig & config);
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

/// current_waypoint.dwell saniye bekler (0 ise hemen geçer).
class Dwell : public BT::StatefulActionNode
{
public:
  Dwell(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  double dwell_{0.0};
  rclcpp::Time start_;
};

/// current_waypoint.actions listesini sırayla yürütür.
class RunWaypointActions : public BT::StatefulActionNode
{
public:
  RunWaypointActions(
    const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void publishAction(const WaypointAction & action);

  rclcpp::Node::SharedPtr node_;
  std::vector<WaypointAction> actions_;
  size_t index_{0};
  bool waiting_{false};
  rclcpp::Time wait_until_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr>
    bool_pubs_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr>
    string_pubs_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr>
    int_pubs_;
};

/// return_home true ise listesinin ilk noktasına döner.
class ReturnHome : public BT::StatefulActionNode
{
public:
  ReturnHome(const std::string & name, const BT::NodeConfig & config);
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

}  // namespace ctbot_mission_bt

#endif  // CTBOT_MISSION_BT__WAYPOINT_NODES_HPP_
