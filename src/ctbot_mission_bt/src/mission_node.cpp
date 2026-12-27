// CTBOT mission BT — Nav2 action sunucularının üzerinde görev/orkestrasyon katmanı.
//
// Nav2 sunucuları (planner, controller, smoother, route, behavior, bt_navigator)
// olduğu gibi kalır. Bu düğüm yalnızca rota görevinin sırasını, döngüsünü ve
// engel sonrası davranışını BehaviorTree.CPP v4 ağacıyla yönetir.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "ctbot_interfaces/action/start_route.hpp"
#include "ctbot_mission_bt/route_mission_nodes.hpp"
#include "ctbot_mission_bt/waypoint_nodes.hpp"
#include "nav2_behavior_tree/behavior_tree_engine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/time.h"

namespace ctbot_mission_bt
{

using StartRoute = ctbot_interfaces::action::StartRoute;
using GoalHandleStartRoute = rclcpp_action::ServerGoalHandle<StartRoute>;

class MissionBtEngine : public nav2_behavior_tree::BehaviorTreeEngine
{
public:
  MissionBtEngine(
    const std::vector<std::string> & plugin_libraries,
    rclcpp::Node::SharedPtr node)
  : BehaviorTreeEngine(plugin_libraries, node)
  {
    factory_.registerNodeType<RouteLoop>("RouteLoop");
    factory_.registerNodeType<SetState>("SetState");
    factory_.registerNodeType<GoalReached>("GoalReached");
    factory_.registerNodeType<NavigateToStart>("NavigateToStart");
    factory_.registerNodeType<BuildRoutePath>("BuildRoutePath");
    factory_.registerNodeType<FollowRoutePath>("FollowRoutePath");
    factory_.registerNodeType<RecoverToNextNode>("RecoverToNextNode");
    factory_.registerNodeType<LoadWaypoints>("LoadWaypoints");
    factory_.registerNodeType<WaypointLoop>("WaypointLoop");
    factory_.registerNodeType<NavigateToWaypoint>("NavigateToWaypoint");
    factory_.registerNodeType<Dwell>("Dwell");
    factory_.registerNodeType<RunWaypointActions>("RunWaypointActions");
    factory_.registerNodeType<ReturnHome>("ReturnHome");
  }
};

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : rclcpp::Node("ctbot_mission_bt")
  {
    if (!has_parameter("use_sim_time")) {
      declare_parameter("use_sim_time", false);
    }

    bt_xml_ = declare_parameter<std::string>(
      "bt_xml",
      ament_index_cpp::get_package_share_directory("ctbot_mission_bt") +
      "/behavior_trees/waypoint_mission.xml");
    waypoints_file_ = declare_parameter<std::string>(
      "waypoints_file",
      ament_index_cpp::get_package_share_directory("ctbot_mission_bt") +
      "/config/waypoints.yaml");
    return_home_ = declare_parameter<bool>("return_home", false);
    on_failure_ = declare_parameter<std::string>("on_failure", "retry");
    max_retries_ = declare_parameter<int>("max_retries", 2);
    bt_loop_duration_ = declare_parameter<int>("bt_loop_duration", 10);
    server_timeout_ = declare_parameter<int>("server_timeout", 500);
    cancel_timeout_ = declare_parameter<int>("cancel_timeout", 500);
    wait_for_service_timeout_ = declare_parameter<int>("wait_for_service_timeout", 5000);
    enable_groot_ = declare_parameter<bool>("enable_groot_monitoring", true);
    groot_port_ = declare_parameter<int>("groot_server_port", 1667);
    validate_on_start_ = declare_parameter<bool>("validate_on_start", true);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    action_server_ = rclcpp_action::create_server<StartRoute>(
      this, "start_route",
      std::bind(
        &MissionNode::handleGoal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(
        &MissionNode::handleCancel, this,
        std::placeholders::_1),
      std::bind(
        &MissionNode::handleAccepted, this,
        std::placeholders::_1));

    // Groot2/BTick blackboard görünümü için Route ve Waypoint JSON dönüşümleri.
    BT::RegisterJsonDefinition<nav2_msgs::msg::RouteNode>();
    BT::RegisterJsonDefinition<nav2_msgs::msg::RouteEdge>();
    BT::RegisterJsonDefinition<nav2_msgs::msg::Route>();
    BT::RegisterJsonDefinition<ctbot_mission_bt::WaypointAction>();
    BT::RegisterJsonDefinition<ctbot_mission_bt::Waypoint>();

    plugin_libs_ = {
      "nav2_clear_costmap_service_bt_node",
      "nav2_recovery_node_bt_node",
    };

    validation_nav_ =
      rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose");

    RCLCPP_INFO(
      get_logger(), "Mission BT hazır: %s (Groot portu: %d)",
      bt_xml_.c_str(), groot_port_);

    if (validate_on_start_) {
      validation_timer_ = create_wall_timer(
        std::chrono::milliseconds(500),
        [this]() {
          validation_timer_->cancel();
          validateTree();
        });
    }
  }

  ~MissionNode() override
  {
    cancel_requested_ = true;
    if (mission_thread_.joinable()) {
      mission_thread_.join();
    }
  }

private:
  // ---------------------------------------------------------------- params
  std::string bt_xml_;
  std::string waypoints_file_;
  bool return_home_{false};
  std::string on_failure_{"retry"};
  int max_retries_{2};
  int bt_loop_duration_{10};
  int server_timeout_{500};
  int cancel_timeout_{500};
  int wait_for_service_timeout_{5000};
  bool enable_groot_{true};
  int groot_port_{1667};
  bool validate_on_start_{true};

  std::vector<std::string> plugin_libs_;
  std::unique_ptr<MissionBtEngine> engine_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  int validation_attempts_{0};
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr
    validation_nav_;
  rclcpp_action::Server<StartRoute>::SharedPtr action_server_;
  std::atomic_bool mission_active_{false};
  std::atomic_bool cancel_requested_{false};
  std::thread mission_thread_;
  rclcpp::TimerBase::SharedPtr validation_timer_;

  std::chrono::steady_clock::time_point last_feedback_{};

  // ---------------------------------------------------------------- engine
  void ensureEngine()
  {
    if (!engine_) {
      engine_ = std::make_unique<MissionBtEngine>(
        plugin_libs_, std::static_pointer_cast<rclcpp::Node>(shared_from_this()));
    }
  }

  rclcpp::Node::SharedPtr self()
  {
    return std::static_pointer_cast<rclcpp::Node>(shared_from_this());
  }

  // ---------------------------------------------------------------- blackboard
  BT::Blackboard::Ptr makeBlackboard(
    uint16_t start_id, uint16_t goal_id, int loop, double pause,
    bool navigate_to_start, const std::string & waypoints_file)
  {
    auto bb = BT::Blackboard::create();
    bb->set("node", self());
    bb->set("server_timeout", std::chrono::milliseconds(server_timeout_));
    bb->set("cancel_timeout", std::chrono::milliseconds(cancel_timeout_));
    bb->set("bt_loop_duration", std::chrono::milliseconds(bt_loop_duration_));
    bb->set(
      "wait_for_service_timeout",
      std::chrono::milliseconds(wait_for_service_timeout_));

    bb->set("start_id", static_cast<unsigned int>(start_id));
    bb->set("goal_id", static_cast<unsigned int>(goal_id));
    bb->set("current_start_id", static_cast<unsigned int>(start_id));
    bb->set("loop", loop);
    bb->set("loop_index", 0);
    bb->set("navigate_to_start", navigate_to_start);

    // Waypoint senaryosu.
    bb->set(
      "waypoints_file",
      waypoints_file.empty() ? waypoints_file_ : waypoints_file);
    bb->set("return_home", return_home_);
    bb->set("on_failure", on_failure_);
    bb->set("max_retries", max_retries_);
    // 0..0 veya ters aralık = tüm liste; aksi halde [start_id, goal_id].
    const bool full_range = goal_id <= start_id;
    bb->set("start_index", full_range ? 0 : static_cast<int>(start_id));
    bb->set("goal_index", full_range ? -1 : static_cast<int>(goal_id));    bb->set("default_dwell", std::max(0.0, pause));
    bb->set("frame_id", std::string("map"));
    bb->set("current_index", 0);
    bb->set("waypoint_total", 0);
    bb->set("current_waypoint", Waypoint());

    bb->set("state", std::string("starting"));
    bb->set("error_message", std::string(""));
    return bb;
  }

  static void applyTimeoutsToSubtrees(
    BT::Tree & tree,
    const std::chrono::milliseconds & server_timeout,
    const std::chrono::milliseconds & cancel_timeout,
    const std::chrono::milliseconds & bt_loop_duration,
    const std::chrono::milliseconds & wait_for_service_timeout)
  {
    for (auto & subtree : tree.subtrees) {
      auto & blackboard = subtree->blackboard;
      blackboard->set("server_timeout", server_timeout);
      blackboard->set("cancel_timeout", cancel_timeout);
      blackboard->set("bt_loop_duration", bt_loop_duration);
      blackboard->set("wait_for_service_timeout", wait_for_service_timeout);
    }
  }

  // ---------------------------------------------------------------- validate
  void scheduleValidation(const std::string & reason)
  {
    ++validation_attempts_;
    if (validation_attempts_ > 10) {
      RCLCPP_WARN(
        get_logger(),
        "BT doğrulaması atlandı (Nav2 action sunucuları bulunamadı): %s",
        reason.c_str());
      return;
    }
    RCLCPP_WARN(
      get_logger(), "BT doğrulaması %d/10 ertelendi: %s",
      validation_attempts_, reason.c_str());
    validation_timer_ = create_wall_timer(
      std::chrono::seconds(2),
      [this]() {
        validation_timer_->cancel();
        validateTree();
      });
  }

  void validateTree()
  {
    if (!validation_nav_->action_server_is_ready()) {
      scheduleValidation("Nav2 action sunucuları bekleniyor");
      return;
    }
    try {
      // Ana engine ile paylaşılmayan ayrı bir factory kullan: görev gelirse
      // aynı factory'de eşzamanlı ağaç kurulmasın.
      MissionBtEngine validator(plugin_libs_, self());
      auto bb = makeBlackboard(0, 1, 1, 0.0, false, waypoints_file_);
      // Doğrulama aşamasında Nav2 sunucuları henüz aktif olmayabilir; kısa
      // timeout ile dene, olmazsa birkaç kez ertele.
      bb->set("wait_for_service_timeout", std::chrono::milliseconds(1000));
      auto tree = validator.createTreeFromFile(bt_xml_, bb);
      RCLCPP_INFO(
        get_logger(), "BT doğrulandı: kök=%s, %zu alt ağaç",
        tree.rootNode()->name().c_str(), tree.subtrees.size());
      validator.haltAllActions(tree);
    } catch (const std::exception & ex) {
      scheduleValidation(ex.what());
    }
  }

  // ---------------------------------------------------------------- action
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const StartRoute::Goal> goal)
  {
    if (mission_active_) {
      RCLCPP_WARN(get_logger(), "Mission BT meşgul; yeni hedef reddedildi");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleStartRoute>)
  {
    cancel_requested_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleStartRoute> goal_handle)
  {
    if (mission_thread_.joinable()) {
      mission_thread_.join();
    }
    mission_active_ = true;
    cancel_requested_ = false;
    mission_thread_ = std::thread([this, goal_handle]() { execute(goal_handle); });
  }

  // ---------------------------------------------------------------- feedback
  void publishFeedback(
    const BT::Blackboard::Ptr & bb,
    const std::shared_ptr<GoalHandleStartRoute> & goal_handle)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_feedback_ < std::chrono::milliseconds(200)) {
      return;
    }
    last_feedback_ = now;

    if (!goal_handle || !goal_handle->is_active()) {
      return;
    }

    auto feedback = std::make_shared<StartRoute::Feedback>();

    try {
      feedback->state = bb->get<std::string>("state");
    } catch (...) {
      feedback->state = "unknown";
    }

    try {
      const int loop_index = bb->get<int>("loop_index");
      feedback->loop_index = static_cast<uint16_t>(std::max(0, loop_index));
    } catch (...) {
      feedback->loop_index = 0;
    }

    int current_index = 0;
    try {
      current_index = bb->get<int>("current_index");
    } catch (...) {
    }
    int total = 0;
    try {
      total = bb->get<int>("waypoint_total");
    } catch (...) {
    }

    feedback->current_node = static_cast<uint16_t>(std::max(0, current_index));
    feedback->next_node = static_cast<uint16_t>(
      std::min(std::max(0, current_index + 1), std::max(0, total - 1)));
    if (total > 0) {
      feedback->progress = static_cast<float>(
        std::min(
          1.0, static_cast<double>(current_index + 1) /
          static_cast<double>(total)));
    } else {
      feedback->progress = 0.0f;
    }

    goal_handle->publish_feedback(feedback);
  }

  // ---------------------------------------------------------------- execute
  void execute(const std::shared_ptr<GoalHandleStartRoute> goal_handle)
  {
    const auto start_time = std::chrono::steady_clock::now();
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<StartRoute::Result>();

    RCLCPP_INFO(
      get_logger(), "Waypoint görevi başladı: %u -> %u (loop=%u, pause=%.2f, dosya=%s)",
      goal->start_id, goal->goal_id, goal->loop, goal->pause,
      goal->waypoints_file.empty() ? "<varsayılan>" : goal->waypoints_file.c_str());

    try {
      ensureEngine();

      auto bb = makeBlackboard(
        goal->start_id, goal->goal_id, goal->loop, goal->pause,
        goal->navigate_to_start, goal->waypoints_file);

      auto tree = engine_->createTreeFromFile(bt_xml_, bb);
      applyTimeoutsToSubtrees(
        tree,
        std::chrono::milliseconds(server_timeout_),
        std::chrono::milliseconds(cancel_timeout_),
        std::chrono::milliseconds(bt_loop_duration_),
        std::chrono::milliseconds(wait_for_service_timeout_));

      if (enable_groot_) {
        try {
          engine_->addGrootMonitoring(
            &tree, static_cast<uint16_t>(groot_port_));
          RCLCPP_INFO(
            get_logger(), "Groot2/BTick izleme portu: %d", groot_port_);
        } catch (const std::exception & ex) {
          RCLCPP_WARN(
            get_logger(), "Groot izleme başlatılamadı (port %d): %s",
            groot_port_, ex.what());
        }
      }

      last_feedback_ = std::chrono::steady_clock::now();
      const auto status = engine_->run(
        &tree,
        [this, bb, goal_handle]() {publishFeedback(bb, goal_handle);},
        [this]() {return cancel_requested_.load();},
        std::chrono::milliseconds(bt_loop_duration_));

      engine_->resetGrootMonitor();
      engine_->haltAllActions(tree);

      const double seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_time).count();

      if (status == nav2_behavior_tree::BtStatus::SUCCEEDED) {
        result->error_code = 0;
        result->message = "waypoint senaryosu tamamlandı";
        RCLCPP_INFO(get_logger(), "Görev tamamlandı (%.1f s)", seconds);
        goal_handle->succeed(result);
      } else if (status == nav2_behavior_tree::BtStatus::CANCELED) {
        result->error_code = 2;
        result->message = "görev iptal edildi";
        RCLCPP_WARN(get_logger(), "Görev iptal edildi");
        goal_handle->canceled(result);
      } else {
        result->error_code = 1;
        try {
          result->message = bb->get<std::string>("error_message");
        } catch (...) {
        }
        if (result->message.empty()) {
          result->message = "waypoint senaryosu başarısız";
        }
        RCLCPP_ERROR(
          get_logger(), "Görev başarısız (%.1f s): %s",
          seconds, result->message.c_str());
        goal_handle->abort(result);
      }
    } catch (const std::exception & ex) {
      result->error_code = 1;
      result->message = std::string("mission BT hatası: ") + ex.what();
      RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
      try {
        goal_handle->abort(result);
      } catch (...) {
      }
    }

    mission_active_ = false;
  }
};

}  // namespace ctbot_mission_bt

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ctbot_mission_bt::MissionNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
