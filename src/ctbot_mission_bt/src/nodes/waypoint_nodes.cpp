#include "ctbot_mission_bt/waypoint_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "ctbot_mission_bt/route_mission_nodes.hpp"
#include "yaml-cpp/yaml.h"

namespace ctbot_mission_bt
{

namespace
{

using namespace std::chrono_literals;  // NOLINT

struct ParsedWaypoints
{
  std::vector<Waypoint> waypoints;
  std::string frame_id{"map"};
  bool has_return_home{false};
  bool return_home{false};
  bool has_on_failure{false};
  std::string on_failure{"retry"};
  bool has_max_retries{false};
  int max_retries{2};
};

ParsedWaypoints parseWaypoints(const std::string & file)
{
  YAML::Node root = YAML::LoadFile(file);
  ParsedWaypoints out;

  if (root["frame_id"]) {
    out.frame_id = root["frame_id"].as<std::string>();
  }
  if (root["return_home"]) {
    out.has_return_home = true;
    out.return_home = root["return_home"].as<bool>();
  }
  if (root["on_failure"]) {
    out.has_on_failure = true;
    out.on_failure = root["on_failure"].as<std::string>();
  }
  if (root["max_retries"]) {
    out.has_max_retries = true;
    out.max_retries = root["max_retries"].as<int>();
  }

  const auto list = root["waypoints"];
  if (!list || !list.IsSequence()) {
    throw std::runtime_error("YAML: 'waypoints' listesi yok");
  }

  int index = 0;
  for (const auto & item : list) {
    Waypoint w;
    w.index = index++;
    w.name = item["name"] ? item["name"].as<std::string>()
                          : "wp" + std::to_string(w.index);
    if (!item["x"] || !item["y"]) {
      throw std::runtime_error(
              "YAML: waypoint '" + w.name + "' için x/y eksik");
    }
    w.x = item["x"].as<double>();
    w.y = item["y"].as<double>();
    if (item["yaw"]) {
      w.yaw = item["yaw"].as<double>();
      w.has_yaw = true;
    }
    if (item["dwell"]) {
      w.dwell = item["dwell"].as<double>();
    }
    if (item["actions"] && item["actions"].IsSequence()) {
      for (const auto & a : item["actions"]) {
        if (!a["type"]) {
          throw std::runtime_error(
                  "YAML: waypoint '" + w.name + "' aksiyonunda 'type' yok");
        }
        WaypointAction act;
        act.type = a["type"].as<std::string>();
        if (a["seconds"]) {
          act.seconds = a["seconds"].as<double>();
        }
        if (a["topic"]) {
          act.topic = a["topic"].as<std::string>();
        }
        if (a["message_type"]) {
          act.message_type = a["message_type"].as<std::string>();
        }
        if (a["data"] && a["data"].IsScalar()) {
          act.data = a["data"].Scalar();
        }
        if (a["service_type"]) {
          act.service_type = a["service_type"].as<std::string>();
        }
        if (a["service_name"]) {
          act.service_name = a["service_name"].as<std::string>();
        } else if (a["name"]) {
          act.service_name = a["name"].as<std::string>();
        }
        w.actions.push_back(act);
      }
    }
    out.waypoints.push_back(w);
  }

  if (out.waypoints.empty()) {
    throw std::runtime_error("YAML: waypoint listesi boş");
  }

  // Yaw verilmemişse bir sonraki noktaya (son noktada bir öncekine) bakar.
  for (size_t i = 0; i < out.waypoints.size(); ++i) {
    if (out.waypoints[i].has_yaw) {
      continue;
    }
    const size_t j = (i + 1 < out.waypoints.size()) ? i + 1 : (i > 0 ? i - 1 : i);
    if (j == i) {
      continue;
    }
    out.waypoints[i].yaw = std::atan2(
      out.waypoints[j].y - out.waypoints[i].y,
      out.waypoints[j].x - out.waypoints[i].x);
  }

  return out;
}

void setError(const BT::NodeConfig & config, const std::string & message)
{
  config.blackboard->set("error_message", message);
}

}  // namespace

// ---------------------------------------------------------------- LoadWaypoints
BT::PortsList LoadWaypoints::providedPorts()
{
  return {
    BT::InputPort<std::string>("file", "Waypoint YAML dosyası"),
  };
}

BT::NodeStatus LoadWaypoints::tick()
{
  std::string file;
  if (!getInput("file", file) || file.empty()) {
    try {
      file = config().blackboard->get<std::string>("waypoints_file");
    } catch (...) {
    }
  }
  if (file.empty()) {
    setError(config(), "LoadWaypoints: dosya yolu boş");
    return BT::NodeStatus::FAILURE;
  }

  try {
    const auto parsed = parseWaypoints(file);
    config().blackboard->set("waypoints", parsed.waypoints);
    config().blackboard->set(
      "waypoint_count", static_cast<int>(parsed.waypoints.size()));
    config().blackboard->set("frame_id", parsed.frame_id);
    if (parsed.has_return_home) {
      config().blackboard->set("return_home", parsed.return_home);
    }
    if (parsed.has_on_failure) {
      config().blackboard->set("on_failure", parsed.on_failure);
    }
    if (parsed.has_max_retries) {
      config().blackboard->set("max_retries", parsed.max_retries);
    }
    RCLCPP_INFO(
      nodeFromBlackboard(config())->get_logger(),
      "Waypoint dosyası yüklendi: %s (%zu nokta)",
      file.c_str(), parsed.waypoints.size());
    return BT::NodeStatus::SUCCESS;
  } catch (const std::exception & ex) {
    setError(config(), std::string("LoadWaypoints: ") + ex.what());
    RCLCPP_ERROR(
      nodeFromBlackboard(config())->get_logger(), "LoadWaypoints: %s", ex.what());
    return BT::NodeStatus::FAILURE;
  }
}

// ---------------------------------------------------------------- WaypointLoop
BT::PortsList WaypointLoop::providedPorts()
{
  return {
    BT::InputPort<int>("loop", 1, "Toplam tur; 0 = sonsuz"),
    BT::InputPort<int>("max_retries", 2, "Waypoint başına deneme sayısı"),
    BT::InputPort<std::string>("on_failure", "retry", "retry | skip | abort"),
    BT::InputPort<int>("start_index", 0, "İlk waypoint indeksi"),
    BT::InputPort<int>("goal_index", -1, "Son waypoint indeksi; -1 = hepsi"),
  };
}

void WaypointLoop::setCurrent()
{
  const auto & wp = waypoints_[index_];
  config().blackboard->set("current_waypoint", wp);
  config().blackboard->set("current_index", index_);
  config().blackboard->set("waypoint_total", static_cast<int>(waypoints_.size()));
  config().blackboard->set("loop_index", loop_index_);
  config().blackboard->set("state", std::string("navigate"));
  if (node_) {
    RCLCPP_INFO(
      node_->get_logger(), "Waypoint %d/%d: %s (%.2f, %.2f)",
      index_ + 1, static_cast<int>(waypoints_.size()),
      wp.name.c_str(), wp.x, wp.y);
  }
}

BT::NodeStatus WaypointLoop::advance()
{
  if (index_ < goal_index_) {
    ++index_;
    retries_ = 0;
    setCurrent();
    return BT::NodeStatus::RUNNING;
  }

  ++loop_index_;
  config().blackboard->set("loop_index", loop_index_);
  if (loop_ != 0 && loop_index_ >= loop_) {
    config().blackboard->set("state", std::string("done"));
    if (node_) {
      RCLCPP_INFO(node_->get_logger(), "Waypoint senaryosu tamamlandı");
    }
    return BT::NodeStatus::SUCCESS;
  }

  index_ = start_index_;
  retries_ = 0;
  setCurrent();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaypointLoop::handleFailure()
{
  const std::string waypoint_name =
    index_ < static_cast<int>(waypoints_.size()) ? waypoints_[index_].name : "?";
  if (on_failure_ == "retry" && retries_ < max_retries_) {
    ++retries_;
    config().blackboard->set("state", std::string("retry"));
    if (node_) {
      RCLCPP_WARN(
        node_->get_logger(), "Waypoint '%s' başarısız; tekrar %d/%d",
        waypoint_name.c_str(), retries_, max_retries_);
    }
    return BT::NodeStatus::RUNNING;
  }
  if (on_failure_ == "skip") {
    if (node_) {
      RCLCPP_WARN(
        node_->get_logger(), "Waypoint '%s' atlanıyor", waypoint_name.c_str());
    }
    retries_ = 0;
    return advance();
  }

  setError(
    config(), "WaypointLoop: '" + waypoint_name + "' noktasına ulaşılamadı");
  if (node_) {
    RCLCPP_ERROR(node_->get_logger(), "%s", "Waypoint başarısız; görev durduruldu");
  }
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus WaypointLoop::tick()
{
  if (!initialized_) {
    node_ = nodeFromBlackboard(config());
    if (!getInput("loop", loop_)) {
      loop_ = 1;
    }
    if (!getInput("max_retries", max_retries_)) {
      max_retries_ = 2;
    }
    if (!getInput("on_failure", on_failure_)) {
      on_failure_ = "retry";
    }
    if (!getInput("start_index", start_index_)) {
      start_index_ = 0;
    }
    if (!getInput("goal_index", goal_index_)) {
      goal_index_ = -1;
    }
    try {
      waypoints_ = config().blackboard->get<std::vector<Waypoint>>("waypoints");
    } catch (...) {
      setError(config(), "WaypointLoop: waypoint listesi yok");
      return BT::NodeStatus::FAILURE;
    }
    if (waypoints_.empty()) {
      setError(config(), "WaypointLoop: waypoint listesi boş");
      return BT::NodeStatus::FAILURE;
    }
    if (goal_index_ < 0 || goal_index_ >= static_cast<int>(waypoints_.size())) {
      goal_index_ = static_cast<int>(waypoints_.size()) - 1;
    }
    if (start_index_ < 0) {
      start_index_ = 0;
    }
    if (start_index_ > goal_index_) {
      setError(config(), "WaypointLoop: start_index > goal_index");
      return BT::NodeStatus::FAILURE;
    }
    index_ = start_index_;
    loop_index_ = 0;
    retries_ = 0;
    initialized_ = true;
    setCurrent();
  }

  if (children().empty()) {
    setError(config(), "WaypointLoop: alt düğüm yok");
    return BT::NodeStatus::FAILURE;
  }

  const BT::NodeStatus child_status = children().front()->executeTick();
  if (child_status == BT::NodeStatus::RUNNING) {
    return BT::NodeStatus::RUNNING;
  }
  if (child_status == BT::NodeStatus::FAILURE) {
    return handleFailure();
  }
  retries_ = 0;
  return advance();
}

void WaypointLoop::halt()
{
  initialized_ = false;
  index_ = 0;
  loop_index_ = 0;
  retries_ = 0;
  BT::ControlNode::halt();
}

// ---------------------------------------------------------------- NavigateToWaypoint
NavigateToWaypoint::NavigateToWaypoint(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);
  client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node_, "navigate_to_pose");
}

BT::PortsList NavigateToWaypoint::providedPorts()
{
  return {
    BT::InputPort<bool>("navigate", true, "false ise navigasyon atlanır"),
  };
}

BT::NodeStatus NavigateToWaypoint::onStart()
{
  goal_handle_.reset();
  stage_ = Stage::WAIT_SERVER;
  wait_start_ = std::chrono::steady_clock::now();

  bool navigate = true;
  getInput("navigate", navigate);
  if (!navigate) {
    return BT::NodeStatus::SUCCESS;
  }

  Waypoint waypoint;
  try {
    waypoint = config().blackboard->get<Waypoint>("current_waypoint");
  } catch (...) {
    setError(config(), "NavigateToWaypoint: current_waypoint yok");
    return BT::NodeStatus::FAILURE;
  }

  goal_pose_ = makePose(waypoint.x, waypoint.y, waypoint.yaw);
  try {
    goal_pose_.header.frame_id =
      config().blackboard->get<std::string>("frame_id");
  } catch (...) {
  }
  goal_pose_.header.stamp = node_->now();
  return onRunning();
}

void NavigateToWaypoint::sendGoal()
{
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose = goal_pose_;
  goal_future_ = client_->async_send_goal(goal);
  stage_ = Stage::WAIT_GOAL;
}

BT::NodeStatus NavigateToWaypoint::onRunning()
{
  switch (stage_) {
    case Stage::WAIT_SERVER: {
        if (client_->action_server_is_ready()) {
          sendGoal();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          setError(config(), "navigate_to_pose sunucusu yok");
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
          setError(config(), "NavigateToWaypoint: hedef reddedildi");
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
          setError(config(), "NavigateToWaypoint: waypoint'e ulaşılamadı");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
      }
  }
  return BT::NodeStatus::FAILURE;
}

void NavigateToWaypoint::onHalted()
{
  if (goal_handle_) {
    client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

// ---------------------------------------------------------------- Dwell
BT::PortsList Dwell::providedPorts()
{
  return {};
}

BT::NodeStatus Dwell::onStart()
{
  node_ = nodeFromBlackboard(config());
  double seconds = 0.0;
  try {
    seconds = config().blackboard->get<Waypoint>("current_waypoint").dwell;
  } catch (...) {
  }
  if (seconds <= 0.0) {
    try {
      seconds = config().blackboard->get<double>("default_dwell");
    } catch (...) {
    }
  }
  if (seconds <= 0.0) {
    return BT::NodeStatus::SUCCESS;
  }
  dwell_ = seconds;
  start_ = node_->now();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Dwell::onRunning()
{
  if ((node_->now() - start_).seconds() >= dwell_) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void Dwell::onHalted() {}

// ---------------------------------------------------------------- RunWaypointActions
BT::PortsList RunWaypointActions::providedPorts()
{
  return {};
}

void RunWaypointActions::publishAction(const WaypointAction & action)
{
  if (action.topic.empty()) {
    RCLCPP_WARN(
      node_->get_logger(), "publish aksiyonunda topic boş; atlandı");
    return;
  }
  try {
    if (action.message_type == "bool") {
      auto & pub = bool_pubs_[action.topic];
      if (!pub) {
        pub = node_->create_publisher<std_msgs::msg::Bool>(action.topic, 10);
      }
      std_msgs::msg::Bool msg;
      msg.data = (action.data == "true" || action.data == "True" ||
        action.data == "1");
      pub->publish(msg);
    } else if (action.message_type == "string") {
      auto & pub = string_pubs_[action.topic];
      if (!pub) {
        pub = node_->create_publisher<std_msgs::msg::String>(action.topic, 10);
      }
      std_msgs::msg::String msg;
      msg.data = action.data;
      pub->publish(msg);
    } else if (action.message_type == "int32" || action.message_type == "int") {
      auto & pub = int_pubs_[action.topic];
      if (!pub) {
        pub = node_->create_publisher<std_msgs::msg::Int32>(action.topic, 10);
      }
      std_msgs::msg::Int32 msg;
      msg.data = std::stoi(action.data);
      pub->publish(msg);
    } else {
      RCLCPP_WARN(
        node_->get_logger(),
        "publish aksiyonunda desteklenmeyen message_type '%s'; atlandı",
        action.message_type.c_str());
    }
  } catch (const std::exception & ex) {
    RCLCPP_WARN(
      node_->get_logger(), "publish aksiyonu hatası: %s", ex.what());
  }
}

BT::NodeStatus RunWaypointActions::onStart()
{
  node_ = nodeFromBlackboard(config());
  actions_.clear();
  index_ = 0;
  waiting_ = false;
  try {
    actions_ = config().blackboard->get<Waypoint>("current_waypoint").actions;
  } catch (...) {
  }
  return onRunning();
}

BT::NodeStatus RunWaypointActions::onRunning()
{
  while (index_ < actions_.size()) {
    const auto & action = actions_[index_];
    if (action.type == "wait") {
      if (action.seconds <= 0.0) {
        ++index_;
        waiting_ = false;
        continue;
      }
      if (!waiting_) {
        wait_until_ = node_->now() + rclcpp::Duration::from_seconds(action.seconds);
        waiting_ = true;
      }
      if (node_->now() < wait_until_) {
        return BT::NodeStatus::RUNNING;
      }
      ++index_;
      waiting_ = false;
      continue;
    }
    if (action.type == "publish") {
      publishAction(action);
      ++index_;
      continue;
    }
    if (action.type == "service") {
      RCLCPP_WARN(
        node_->get_logger(),
        "service aksiyonu henüz desteklenmiyor (%s); atlandı",
        action.service_name.c_str());
      ++index_;
      continue;
    }
    RCLCPP_WARN(
      node_->get_logger(), "bilinmeyen aksiyon tipi '%s'; atlandı",
      action.type.c_str());
    ++index_;
  }
  return BT::NodeStatus::SUCCESS;
}

void RunWaypointActions::onHalted()
{
  actions_.clear();
  index_ = 0;
  waiting_ = false;
}

// ---------------------------------------------------------------- ReturnHome
ReturnHome::ReturnHome(
  const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = nodeFromBlackboard(config);
  client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node_, "navigate_to_pose");
}

BT::PortsList ReturnHome::providedPorts()
{
  return {};
}

BT::NodeStatus ReturnHome::onStart()
{
  goal_handle_.reset();
  stage_ = Stage::WAIT_SERVER;
  wait_start_ = std::chrono::steady_clock::now();

  bool return_home = false;
  try {
    return_home = config().blackboard->get<bool>("return_home");
  } catch (...) {
  }
  if (!return_home) {
    return BT::NodeStatus::SUCCESS;
  }

  std::vector<Waypoint> waypoints;
  try {
    waypoints = config().blackboard->get<std::vector<Waypoint>>("waypoints");
  } catch (...) {
  }
  if (waypoints.empty()) {
    return BT::NodeStatus::SUCCESS;
  }

  const auto & home = waypoints.front();
  goal_pose_ = makePose(home.x, home.y, home.yaw);
  try {
    goal_pose_.header.frame_id =
      config().blackboard->get<std::string>("frame_id");
  } catch (...) {
  }
  goal_pose_.header.stamp = node_->now();
  return onRunning();
}

void ReturnHome::sendGoal()
{
  nav2_msgs::action::NavigateToPose::Goal goal;
  goal.pose = goal_pose_;
  goal_future_ = client_->async_send_goal(goal);
  stage_ = Stage::WAIT_GOAL;
}

BT::NodeStatus ReturnHome::onRunning()
{
  switch (stage_) {
    case Stage::WAIT_SERVER: {
        if (client_->action_server_is_ready()) {
          sendGoal();
          return BT::NodeStatus::RUNNING;
        }
        if (std::chrono::steady_clock::now() - wait_start_ > 10s) {
          setError(config(), "ReturnHome: navigate_to_pose sunucusu yok");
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
          setError(config(), "ReturnHome: hedef reddedildi");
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
          setError(config(), "ReturnHome: başlangıca dönülemedi");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
      }
  }
  return BT::NodeStatus::FAILURE;
}

void ReturnHome::onHalted()
{
  if (goal_handle_) {
    client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

}  // namespace ctbot_mission_bt
