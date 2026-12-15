cmake_minimum_required(VERSION 3.8)
project(tiago_bin_picking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_swiss_knife_msgs REQUIRED)
find_package(bin_picking_interfaces REQUIRED)

set(THIS_PACKAGE_DEPS
    behaviortree_ros2::behaviortree_ros2
    rclcpp_action::rclcpp_action
    ${btcpp_ros2_interfaces_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${gazebo_msgs_TARGETS}
    ${nav2_msgs_TARGETS}
    ${robot_swiss_knife_msgs_TARGETS}
    ${bin_picking_interfaces_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
)

include_directories(include)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Object.msg"
  DEPENDENCIES
    geometry_msgs
    vision_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Every behaviour is a plugin library loaded by the tree executor:
# <library name>:<source files>
set(BEHAVIOUR_PLUGINS
  # World perception and exploration (Assignments 3 and 4)
  "model_states_sub_plugin:src/behaviours/model_states_sub_behaviour.cpp"
  "bbox_sub_plugin:src/behaviours/bbox_sub_behaviour.cpp"
  "check_object_nearby_plugin:src/behaviours/check_object_nearby_behaviour.cpp"
  "calculate_symbol_values_plugin:src/behaviours/calculate_symbol_values_behaviour.cpp,src/symbol_library.cpp"
  "update_kb_plugin:src/behaviours/update_kb_behaviour.cpp"
  "store_object_poses_plugin:src/behaviours/store_object_poses_behaviour.cpp"
  "check_exploration_done_plugin:src/behaviours/check_exploration_done_behaviour.cpp"
  # Navigation
  "next_waypoint_plugin:src/behaviours/next_waypoint_behaviour.cpp"
  "navigate_to_pose_plugin:src/behaviours/navigate_to_pose_behaviour.cpp"
  "spin_plugin:src/behaviours/spin_behaviour.cpp"
  "back_up_plugin:src/behaviours/back_up_behaviour.cpp"
  "approach_pose_plugin:src/behaviours/approach_pose_behaviour.cpp"
  "dock_to_object_plugin:src/behaviours/dock_to_object_behaviour.cpp"
  # Bin picking: perception, reasoning and manipulation
  "inspect_bin_plugin:src/behaviours/inspect_bin_behaviour.cpp"
  "reason_plugin:src/behaviours/reason_behaviour.cpp"
  "query_fluent_plugin:src/behaviours/query_fluent_behaviour.cpp"
  "select_part_plugin:src/behaviours/select_part_behaviour.cpp"
  "move_arm_plugin:src/behaviours/move_arm_behaviour.cpp"
  "pick_part_plugin:src/behaviours/pick_part_behaviour.cpp"
  "place_part_plugin:src/behaviours/place_part_behaviour.cpp"
)

set(PLUGIN_TARGETS "")
foreach(PLUGIN ${BEHAVIOUR_PLUGINS})
  string(REPLACE ":" ";" PLUGIN_PARTS ${PLUGIN})
  list(GET PLUGIN_PARTS 0 PLUGIN_NAME)
  list(GET PLUGIN_PARTS 1 PLUGIN_SOURCES)
  string(REPLACE "," ";" PLUGIN_SOURCES ${PLUGIN_SOURCES})
  add_library(${PLUGIN_NAME} SHARED ${PLUGIN_SOURCES})
  target_compile_definitions(${PLUGIN_NAME} PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(${PLUGIN_NAME} ${THIS_PACKAGE_DEPS} "${cpp_typesupport_target}")
  list(APPEND PLUGIN_TARGETS ${PLUGIN_NAME})
endforeach()

##################
# Behaviour trees
##################
add_executable(tree_executor src/tree_executor.cpp)
target_link_libraries(tree_executor ${THIS_PACKAGE_DEPS})

install(TARGETS
  ${PLUGIN_TARGETS}
  tree_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  ${PLUGIN_TARGETS}
  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
)

install(PROGRAMS
  scripts/bt_viewer.py
  scripts/spawn_parts.py
  scripts/start_tree.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  worlds
  models
  behaviour_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
