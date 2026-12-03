// search_marker action performer: (search_marker ?r ?l)
//
// Rotates in place until the marker of location ?l is in the middle of the image.
// Which marker belongs to ?l is not hard-coded: when a new marker is seen, the oracle is
// asked where that marker is (field "location" of GetClue). If it is the marker of ?l, the
// robot centers it and stops; otherwise the marker is ignored and the search goes on.
// The ID of the found marker is published on /hunt/marker_id for read_clue and the
// oracle checks (pick_key, claim_treasure).
//
// Parameters:
//   detections_topic   detections of the aruco_detector (default /aruco/detections)
//   cmd_vel_topic      default /cmd_vel
//   search_speed       angular speed while searching [rad/s] (default 0.4)
//   max_omega          max angular speed while centering [rad/s] (default 0.4)
//   k_align            gain of the centering controller (default 1.0)
//   center_tolerance   |u - cx| / cx below which the marker is centered (default 0.08)
//   timeout            give up after this time [s] (default 60)

#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <set>
#include <string>

#include "erl1_interfaces/msg/marker_detection_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "treasure_hunt_interfaces/srv/get_clue.hpp"

using Detections = erl1_interfaces::msg::MarkerDetectionArray;
using GetClue = treasure_hunt_interfaces::srv::GetClue;
using CallbackReturnT = plansys2::CallbackReturnT;

class SearchMarkerAction : public plansys2::ActionExecutorClient
{
public:
  SearchMarkerAction()
  : plansys2::ActionExecutorClient("search_marker_action")
  {
    const auto det_topic = declare_parameter<std::string>("detections_topic", "/aruco/detections");
    const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    search_speed_ = declare_parameter<double>("search_speed", 0.4);
    max_omega_ = declare_parameter<double>("max_omega", 0.4);
    k_align_ = declare_parameter<double>("k_align", 1.0);
    tolerance_ = declare_parameter<double>("center_tolerance", 0.08);
    timeout_ = declare_parameter<double>("timeout", 60.0);

    // Plain rclcpp publishers (not lifecycle ones): always active
    cmd_pub_ = rclcpp::create_publisher<geometry_msgs::msg::Twist>(*this, cmd_topic, 10);
    // transient_local: read_clue receives the last ID even if it subscribes later
    marker_pub_ = rclcpp::create_publisher<std_msgs::msg::Int32>(
      *this, "/hunt/marker_id", rclcpp::QoS(1).transient_local());
    // The aruco_detector draws the marker on /marker_image when it gets this ID
    reached_pub_ = rclcpp::create_publisher<std_msgs::msg::Int32>(*this, "/hunt/reached", 10);

    det_sub_ = create_subscription<Detections>(det_topic, 10,
        [this](Detections::SharedPtr msg) {
          last_det_ = msg;
          last_det_time_ = now();
        });

    oracle_ = create_client<GetClue>("/get_clue");
  }

  CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override
  {
    started_ = false;
    state_ = State::SEARCH;
    wrong_markers_.clear();
    return ActionExecutorClient::on_activate(state);
  }

  CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    stop();
    return ActionExecutorClient::on_deactivate(state);
  }

private:
  enum class State { SEARCH, CHECK, ALIGN, DONE };

  void do_work() override
  {
    if (state_ == State::DONE) {
      return;
    }

    if (!started_) {
      const auto & args = get_arguments();  // (search_marker ?r ?l)
      if (args.size() < 2) {
        finish(false, 0.0, "wrong number of arguments");
        state_ = State::DONE;
        return;
      }
      location_ = args[1];
      std::transform(location_.begin(), location_.end(), location_.begin(), ::toupper);
      search_start_ = now();
      started_ = true;
      RCLCPP_INFO(get_logger(), "Searching the marker of %s", location_.c_str());
    }

    const double elapsed = (now() - search_start_).seconds();
    if (elapsed > timeout_) {
      RCLCPP_ERROR(get_logger(), "Marker of %s not found in %.0f s", location_.c_str(), timeout_);
      stop();
      finish(false, 0.0, "marker not found");
      state_ = State::DONE;
      return;
    }

    switch (state_) {
      case State::SEARCH: search(); break;
      case State::CHECK: check(); break;
      case State::ALIGN: align(); break;
      case State::DONE: break;
    }
    send_feedback(std::min(elapsed / timeout_, 0.99), "searching " + location_);
  }

  // Rotate until a marker not yet rejected appears, then ask the oracle where it is
  void search()
  {
    if (fresh_detections()) {
      for (const auto & m : last_det_->markers) {
        if (wrong_markers_.count(m.id) == 0) {
          stop();
          candidate_ = m.id;
          auto request = std::make_shared<GetClue::Request>();
          request->marker_id = candidate_;
          if (!oracle_->service_is_ready()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Oracle not available");
            return;
          }
          future_ = oracle_->async_send_request(request).future.share();
          state_ = State::CHECK;
          return;
        }
      }
    }
    publish_omega(search_speed_);
  }

  // Wait for the oracle: is the candidate the marker of this location?
  void check()
  {
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    const auto response = future_.get();
    if (response->valid && response->location == location_) {
      RCLCPP_INFO(get_logger(), "Marker %d is the marker of %s: centering", candidate_,
        location_.c_str());
      state_ = State::ALIGN;
      lost_since_ = now();
    } else {
      RCLCPP_INFO(get_logger(), "Marker %d is not in %s: ignored", candidate_, location_.c_str());
      wrong_markers_.insert(candidate_);
      state_ = State::SEARCH;
    }
  }

  // Turn until the marker is in the middle of the image: omega = -k * (u - cx) / cx
  void align()
  {
    const erl1_interfaces::msg::MarkerDetection * marker = nullptr;
    if (fresh_detections()) {
      for (const auto & m : last_det_->markers) {
        if (m.id == candidate_) {
          marker = &m;
        }
      }
    }

    if (marker == nullptr) {
      // Lost for more than 2 s: search again (the oracle already knows this marker is ok)
      if ((now() - lost_since_).seconds() > 2.0) {
        state_ = State::SEARCH;
      } else {
        stop();
      }
      return;
    }
    lost_since_ = now();

    const double cx = last_det_->image_width / 2.0;
    const double error = (marker->u - cx) / cx;  // -1 .. 1
    if (std::abs(error) < tolerance_) {
      stop();
      std_msgs::msg::Int32 id;
      id.data = candidate_;
      marker_pub_->publish(id);
      reached_pub_->publish(id);
      RCLCPP_INFO(get_logger(), "Marker %d of %s in view", candidate_, location_.c_str());
      finish(true, 1.0, "marker " + std::to_string(candidate_) + " in view");
      state_ = State::DONE;
      return;
    }
    publish_omega(std::clamp(-k_align_ * error, -max_omega_, max_omega_));
  }

  bool fresh_detections() const
  {
    return last_det_ && (now() - last_det_time_).seconds() < 0.5;
  }

  void publish_omega(double omega)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = omega;
    cmd_pub_->publish(cmd);
  }

  void stop() {publish_omega(0.0);}

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr reached_pub_;
  rclcpp::Subscription<Detections>::SharedPtr det_sub_;
  rclcpp::Client<GetClue>::SharedPtr oracle_;
  std::shared_future<GetClue::Response::SharedPtr> future_;

  Detections::SharedPtr last_det_;
  rclcpp::Time last_det_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time search_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time lost_since_{0, 0, RCL_ROS_TIME};

  State state_{State::SEARCH};
  bool started_{false};
  std::string location_;
  int candidate_{-1};
  std::set<int> wrong_markers_;

  double search_speed_, max_omega_, k_align_, tolerance_, timeout_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SearchMarkerAction>();
  node->set_parameter(rclcpp::Parameter("action_name", "search_marker"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}