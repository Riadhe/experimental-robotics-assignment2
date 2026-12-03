// move_to action performer: (move_to ?r ?from ?to)
//
// Sends the waypoint of ?to (from locations.yaml of the treasure_hunt package) to the
// Nav2 action server navigate_to_pose, reports the progress to the PlanSys2 executor and
// finishes when Nav2 answers.
//
// Parameters:
//   locations_file   path of locations.yaml (default: treasure_hunt/config/locations.yaml)

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "yaml-cpp/yaml.h"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using CallbackReturnT = plansys2::CallbackReturnT;

class MoveToAction : public plansys2::ActionExecutorClient
{
public:
  MoveToAction()
  : plansys2::ActionExecutorClient("move_to_action")
  {
    const auto default_file =
      ament_index_cpp::get_package_share_directory("treasure_hunt") + "/config/locations.yaml";
    const auto file = declare_parameter<std::string>("locations_file", default_file);
    load_locations(file);

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
  }

  // Called by the executor when the action starts: reset the state of the previous run
  CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override
  {
    goal_sent_ = false;
    result_ready_ = false;
    goal_handle_.reset();
    start_distance_ = -1.0;
    progress_ = 0.0;
    return ActionExecutorClient::on_activate(state);
  }

  // Called when the action is cancelled (or finished): stop Nav2 if it is still moving
  CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    if (goal_handle_ && !result_ready_) {
      nav_client_->async_cancel_goal(goal_handle_);
    }
    return ActionExecutorClient::on_deactivate(state);
  }

private:
  // Called periodically while the action is active
  void do_work() override
  {
    if (!goal_sent_) {
      send_goal();
      return;
    }

    if (result_ready_) {
      const bool ok = (result_code_ == rclcpp_action::ResultCode::SUCCEEDED);
      RCLCPP_INFO(get_logger(), "move_to %s: %s", target_.c_str(), ok ? "reached" : "failed");
      finish(ok, ok ? 1.0 : progress_, ok ? "reached " + target_ : "navigation failed");
      goal_sent_ = false;  // do_work may be called once more before deactivation
      result_ready_ = false;
      return;
    }

    send_feedback(progress_, "navigating to " + target_);
  }

  void send_goal()
  {
    // Arguments of (move_to ?r ?from ?to)
    const auto & args = get_arguments();
    if (args.size() < 3) {
      finish(false, 0.0, "wrong number of arguments");
      return;
    }
    target_ = args[2];

    auto it = locations_.find(target_);
    if (it == locations_.end()) {
      RCLCPP_ERROR(get_logger(), "Unknown location '%s'", target_.c_str());
      finish(false, 0.0, "unknown location " + target_);
      return;
    }

    if (!nav_client_->wait_for_action_server(std::chrono::seconds(0))) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for navigate_to_pose...");
      return;  // try again at the next do_work
    }

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = it->second.first;
    goal.pose.pose.position.y = it->second.second;
    goal.pose.pose.orientation.w = 1.0;  // any heading: search_marker rotates anyway

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandleNav::SharedPtr handle) {
        if (!handle) {
          RCLCPP_ERROR(get_logger(), "Nav2 rejected the goal");
          result_code_ = rclcpp_action::ResultCode::ABORTED;
          result_ready_ = true;
        }
        goal_handle_ = handle;
      };
    options.feedback_callback = [this](GoalHandleNav::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        const double remaining = feedback->distance_remaining;
        if (start_distance_ < 0.0 && remaining > 0.0) {
          start_distance_ = remaining;
        }
        if (start_distance_ > 0.0) {
          progress_ = std::clamp(1.0 - remaining / start_distance_, 0.0, 1.0);
        }
      };
    options.result_callback = [this](const GoalHandleNav::WrappedResult & result) {
        result_code_ = result.code;
        result_ready_ = true;
      };

    RCLCPP_INFO(get_logger(), "move_to %s (%.1f, %.1f)", target_.c_str(),
      it->second.first, it->second.second);
    nav_client_->async_send_goal(goal, options);
    goal_sent_ = true;
  }

  void load_locations(const std::string & file)
  {
    // locations.yaml:  a: {x: -6.0, y: -6.0}
    const YAML::Node root = YAML::LoadFile(file);
    for (const auto & entry : root) {
      const auto name = entry.first.as<std::string>();
      locations_[name] = {entry.second["x"].as<double>(), entry.second["y"].as<double>()};
      RCLCPP_INFO(get_logger(), "Location %s: (%.1f, %.1f)", name.c_str(),
        locations_[name].first, locations_[name].second);
    }
  }

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr goal_handle_;
  std::map<std::string, std::pair<double, double>> locations_;
  std::string target_;
  bool goal_sent_{false};
  bool result_ready_{false};
  rclcpp_action::ResultCode result_code_{rclcpp_action::ResultCode::UNKNOWN};
  double start_distance_{-1.0};
  double progress_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveToAction>();
  node->set_parameter(rclcpp::Parameter("action_name", "move_to"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}