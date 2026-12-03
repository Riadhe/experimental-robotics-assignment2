// Mission controller of the planned treasure hunt.
//
// 1. Fills the knowledge base with the initial state:
//      instances: the robot + every location of locations.yaml
//      facts:     (robot_at rosbot start) (robot_free rosbot) (target a)
// 2. Loop:
//      if a plan for (treasure_found) exists -> execute it -> done
//      else: unread = { l | (target l) and not (clue_read l) }
//            if unread is empty -> the hunt cannot be completed
//            else plan and execute (and (clue_read l) ...) for every unread l
//      (read_clue adds the new facts to the knowledge base, so the next try knows more)
//
// Parameters:
//   robot            PDDL name of the robot (default rosbot)
//   start_location   where the robot starts (default start)
//   first_target     location of the first clue (default a)
//   locations_file   locations.yaml (default: treasure_hunt/config/locations.yaml)
//   max_failures     plans that may fail before giving up (default 3)

#include <chrono>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_msgs/action/execute_plan.hpp"
#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_planner/PlannerClient.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;
using ExecutePlan = plansys2_msgs::action::ExecutePlan;

class MissionController : public rclcpp::Node
{
public:
  MissionController()
  : rclcpp::Node("mission_controller")
  {
    robot_ = declare_parameter<std::string>("robot", "rosbot");
    start_ = declare_parameter<std::string>("start_location", "start");
    first_target_ = declare_parameter<std::string>("first_target", "a");
    max_failures_ = declare_parameter<int>("max_failures", 3);
    const auto default_file =
      ament_index_cpp::get_package_share_directory("treasure_hunt") + "/config/locations.yaml";
    locations_file_ = declare_parameter<std::string>("locations_file", default_file);
  }

  // The clients need shared_from_this(): created here, not in the constructor
  void init()
  {
    domain_expert_ = std::make_shared<plansys2::DomainExpertClient>(shared_from_this());
    problem_expert_ = std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());
    planner_ = std::make_shared<plansys2::PlannerClient>(shared_from_this());
    executor_ = std::make_shared<plansys2::ExecutorClient>(shared_from_this());
  }

  void run()
  {
    init_knowledge();

    int failures = 0;
    int step = 1;
    while (rclcpp::ok()) {
      // 1. Is the real goal reachable with what we know?
      auto plan = plan_for("(and (treasure_found))");
      if (plan) {
        RCLCPP_INFO(get_logger(), "[step %d] The treasure can be reached: final plan", step);
        if (execute(*plan)) {
          RCLCPP_INFO(get_logger(), "*** MISSION COMPLETED: treasure found! ***");
          return;
        }
      } else {
        // 2. Not yet: read every known clue that has not been read
        const auto unread = unread_targets();
        if (unread.empty()) {
          RCLCPP_ERROR(get_logger(), "No plan for the treasure and no clue left to read: "
            "the hunt cannot be completed");
          return;
        }
        std::string goal = "(and";
        for (const auto & l : unread) {
          goal += " (clue_read " + l + ")";
        }
        goal += ")";
        RCLCPP_INFO(get_logger(), "[step %d] Not enough knowledge: exploring %s", step,
          goal.c_str());

        plan = plan_for(goal);
        if (!plan) {
          RCLCPP_ERROR(get_logger(), "No plan for the exploration goal");
        } else if (execute(*plan)) {
          ++step;
          continue;
        }
      }

      // Something failed: repair the state and try again from the current knowledge
      if (++failures > max_failures_) {
        RCLCPP_ERROR(get_logger(), "Too many failures (%d): mission aborted", failures);
        return;
      }
      RCLCPP_WARN(get_logger(), "Failure %d/%d: replanning", failures, max_failures_);
      repair_knowledge();
      std::this_thread::sleep_for(2s);
    }
  }

private:
  // Instances and initial facts. The locations come from locations.yaml: nothing hard-coded
  void init_knowledge()
  {
    // Wait for PlanSys2 to be up
    while (rclcpp::ok() && !problem_expert_->addInstance(plansys2::Instance(robot_, "robot"))) {
      RCLCPP_INFO(get_logger(), "Waiting for PlanSys2...");
      std::this_thread::sleep_for(1s);
    }

    const YAML::Node root = YAML::LoadFile(locations_file_);
    for (const auto & entry : root) {
      problem_expert_->addInstance(plansys2::Instance(entry.first.as<std::string>(), "location"));
    }

    add("(robot_at " + robot_ + " " + start_ + ")");
    add("(robot_free " + robot_ + ")");
    add("(target " + first_target_ + ")");
    last_location_ = start_;
    RCLCPP_INFO(get_logger(), "Knowledge base initialized: %zu locations, first clue in %s",
      root.size(), first_target_.c_str());
  }

  // Set the goal and ask the planner. std::nullopt if there is no plan
  std::optional<plansys2_msgs::msg::Plan> plan_for(const std::string & goal)
  {
    problem_expert_->setGoal(plansys2::Goal(goal));
    auto plan = planner_->getPlan(domain_expert_->getDomain(), problem_expert_->getProblem());
    if (plan && !plan->items.empty()) {
      for (const auto & item : plan->items) {
        RCLCPP_INFO(get_logger(), "    %6.2f: %s", item.time, item.action.c_str());
      }
      return plan;
    }
    return std::nullopt;
  }

  // Run the plan until the executor gives the result
  bool execute(const plansys2_msgs::msg::Plan & plan)
  {
    remember_location();
    if (!executor_->start_plan_execution(plan)) {
      RCLCPP_ERROR(get_logger(), "The executor refused the plan");
      return false;
    }
    while (rclcpp::ok() && executor_->execute_and_check_plan()) {
      std::this_thread::sleep_for(200ms);  // the client serves itself while checking
    }
    const auto result = executor_->getResult();
    const bool ok = result && result->result == ExecutePlan::Result::SUCCESS;
    remember_location();
    RCLCPP_INFO(get_logger(), "Plan %s", ok ? "succeeded" : "FAILED");
    return ok;
  }

  // (target l) and not (clue_read l)
  std::vector<std::string> unread_targets()
  {
    std::set<std::string> targets, read;
    for (const auto & p : problem_expert_->getPredicates()) {
      if (p.parameters.empty()) {
        continue;
      }
      if (p.name == "target") {
        targets.insert(p.parameters[0].name);
      } else if (p.name == "clue_read") {
        read.insert(p.parameters[0].name);
      }
    }
    std::vector<std::string> unread;
    for (const auto & t : targets) {
      if (read.count(t) == 0) {
        unread.push_back(t);
      }
    }
    return unread;
  }

  // Last location where the knowledge base had the robot
  void remember_location()
  {
    for (const auto & p : problem_expert_->getPredicates()) {
      if (p.name == "robot_at" && p.parameters.size() == 2) {
        last_location_ = p.parameters[1].name;
      }
    }
  }

  // A failed action leaves its "at start" effects without the "at end" ones: the robot is
  // no longer free and maybe nowhere. Put it back where it was last known to be (move_to
  // works from any pose, so the name of the start location is only a label)
  void repair_knowledge()
  {
    add("(robot_free " + robot_ + ")");
    bool somewhere = false;
    for (const auto & p : problem_expert_->getPredicates()) {
      if (p.name == "robot_at") {
        somewhere = true;
      }
    }
    if (!somewhere) {
      add("(robot_at " + robot_ + " " + last_location_ + ")");
    }
  }

  void add(const std::string & fact)
  {
    if (!problem_expert_->existPredicate(plansys2::Predicate(fact))) {
      problem_expert_->addPredicate(plansys2::Predicate(fact));
    }
  }

  std::shared_ptr<plansys2::DomainExpertClient> domain_expert_;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  std::shared_ptr<plansys2::PlannerClient> planner_;
  std::shared_ptr<plansys2::ExecutorClient> executor_;

  std::string robot_, start_, first_target_, locations_file_, last_location_;
  int max_failures_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionController>();
  node->init();
  node->run();
  rclcpp::shutdown();
  return 0;
}