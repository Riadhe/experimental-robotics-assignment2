cmake_minimum_required(VERSION 3.8)
project(erl2_treasure_hunt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_pddl_parser REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(erl1_interfaces REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
  rclcpp rclcpp_action rclcpp_lifecycle lifecycle_msgs ament_index_cpp
  plansys2_msgs plansys2_executor plansys2_domain_expert plansys2_problem_expert
  plansys2_planner plansys2_pddl_parser
  nav2_msgs geometry_msgs std_msgs erl1_interfaces treasure_hunt_interfaces
)

# One executable per action performer (more added in the next steps)
set(executables
  move_to_action
  search_marker_action
  read_clue_action
  oracle_check_action
  mission_controller
)

foreach(exe ${executables})
  add_executable(${exe} src/${exe}.cpp)
  target_compile_features(${exe} PUBLIC cxx_std_17)
  ament_target_dependencies(${exe} ${dependencies})
  target_link_libraries(${exe} yaml-cpp)
  install(TARGETS ${exe} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})

ament_package()