// read_clue action performer: (read_clue ?r ?l)
//
// Asks the oracle for the clue of the marker found by search_marker (/hunt/marker_id) and
// translates the answer into new facts in the PlanSys2 knowledge base (Problem Expert):
//   clue_locations = [C]   ->  (target c)
//   key_location = B       ->  (key_at b) (target b)
//   treasure_location = D  ->  (treasure_at d) (target d)
// Locations are lower case in PDDL. (clue_read ?l) is added by the executor itself, as the
// "at end" effect of the action.

#include <algorithm>
#include <cctype>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using GetClue = treasure_hunt_interfaces::srv::GetClue;
using CallbackReturnT = plansys2::CallbackReturnT;

class ReadClueAction : public plansys2::ActionExecutorClient
{
public:
  ReadClueAction()
  : plansys2::ActionExecutorClient("read_clue_action")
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
    return ActionExecutorClient::on_activate(state);
  }

private:
  void do_work() override
  {
    if (done_) {
      return;
    }

    // The client of the knowledge base, created once (it needs shared_from_this)
    if (!problem_expert_) {
      problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    }

    if (!request_sent_) {
      const auto & args = get_arguments();  // (read_clue ?r ?l)
      if (args.size() < 2 || marker_id_ < 0) {
        fail("no marker detected");
        return;
      }
      location_ = upper(args[1]);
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

    const auto clue = future_.get();
    if (!clue->valid || clue->location != location_) {
      fail("marker " + std::to_string(marker_id_) + " is not the marker of " + location_);
      return;
    }
    RCLCPP_INFO(get_logger(), "Clue of %s: \"%s\"", location_.c_str(), clue->description.c_str());

    // New facts. clue_locations may also contain "B,C" in a single string
    for (const auto & entry : clue->clue_locations) {
      for (const auto & l : split(entry)) {
        add_fact("(target " + l + ")");
      }
    }
    for (const auto & l : split(clue->key_location)) {
      add_fact("(key_at " + l + ")");
      add_fact("(target " + l + ")");
    }
    for (const auto & l : split(clue->treasure_location)) {
      add_fact("(treasure_at " + l + ")");
      add_fact("(target " + l + ")");
    }

    finish(true, 1.0, clue->description);
    done_ = true;
  }

  void add_fact(const std::string & fact)
  {
    if (problem_expert_->addPredicate(plansys2::Predicate(fact))) {
      RCLCPP_INFO(get_logger(), "  + %s", fact.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "  could not add %s", fact.c_str());
    }
  }

  void fail(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "read_clue failed: %s", why.c_str());
    finish(false, 0.0, why);
    done_ = true;
  }

  // "B, c" -> {"b", "c"}: comma separated, trimmed, lower case (PDDL objects)
  static std::vector<std::string> split(const std::string & text)
  {
    std::vector<std::string> out;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ',')) {
      item.erase(std::remove_if(item.begin(), item.end(), ::isspace), item.end());
      if (!item.empty()) {
        std::transform(item.begin(), item.end(), item.begin(), ::tolower);
        out.push_back(item);
      }
    }
    return out;
  }

  static std::string upper(std::string s)
  {
    std::transform(s.begin(), s.end(), s.begin(), ::toupper);
    return s;
  }

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr marker_sub_;
  rclcpp::Client<GetClue>::SharedPtr oracle_;
  std::shared_future<GetClue::Response::SharedPtr> future_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  int marker_id_{-1};
  std::string location_;
  bool request_sent_{false};
  bool done_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ReadClueAction>();
  node->set_parameter(rclcpp::Parameter("action_name", "read_clue"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}