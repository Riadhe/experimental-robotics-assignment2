// pick_key / claim_treasure action performer: (pick_key ?r ?l), (claim_treasure ?r ?l)
//
// The same executable runs twice, once per action (parameter action_name). The action only
// checks with the oracle that the robot really is at the right marker:
//   pick_key        ->  key_here must be true
//   claim_treasure  ->  treasure_here must be true
// The PDDL effects ((has_key ?r), (treasure_found)) are then applied by the executor.

#include <algorithm>
#include <cctype>
#include <memory>
#include <string>

#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using GetClue = treasure_hunt_interfaces::srv::GetClue;
using CallbackReturnT = plansys2::CallbackReturnT;

class OracleCheckAction : public plansys2::ActionExecutorClient
{
public:
  OracleCheckAction()
  : plansys2::ActionExecutorClient("oracle_check_action")
  {
    marker_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/hunt/marker_id", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::Int32::SharedPtr msg) {marker_id_ = msg->data;});
    oracle_ = create_client<GetClue>("/get_clue");
  }

  CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override
  {
    request_sent_ = false;
    done_ = false;
    get_parameter("action_name", action_);
    return ActionExecutorClient::on_activate(state);
  }

private:
  void do_work() override
  {
    if (done_) {
      return;
    }

    if (!request_sent_) {
      const auto & args = get_arguments();  // (pick_key ?r ?l) / (claim_treasure ?r ?l)
      if (args.size() < 2 || marker_id_ < 0) {
        end(false, "no marker detected");
        return;
      }
      location_ = args[1];
      std::transform(location_.begin(), location_.end(), location_.begin(), ::toupper);
      if (!oracle_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Oracle not available");
        return;
      }
      auto request = std::make_shared<GetClue::Request>();
      request->marker_id = marker_id_;
      future_ = oracle_->async_send_request(request).future.share();
      request_sent_ = true;
      return;
    }

    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      send_feedback(0.5, "asking the oracle");
      return;
    }

    const auto answer = future_.get();
    const bool here = (action_ == "pick_key") ? answer->key_here : answer->treasure_here;
    if (answer->valid && answer->location == location_ && here) {
      end(true, action_ == "pick_key" ? "key taken in " + location_ :
        "TREASURE FOUND in " + location_ + "!");
    } else {
      end(false, "the oracle says it is not here");
    }
  }

  void end(bool ok, const std::string & msg)
  {
    if (ok) {
      RCLCPP_INFO(get_logger(), "%s: %s", action_.c_str(), msg.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "%s failed: %s", action_.c_str(), msg.c_str());
    }
    finish(ok, ok ? 1.0 : 0.0, msg);
    done_ = true;
  }

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr marker_sub_;
  rclcpp::Client<GetClue>::SharedPtr oracle_;
  std::shared_future<GetClue::Response::SharedPtr> future_;
  std::string action_;
  std::string location_;
  int marker_id_{-1};
  bool request_sent_{false};
  bool done_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OracleCheckAction>();
  // action_name ("pick_key" or "claim_treasure") comes from the launch file
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}