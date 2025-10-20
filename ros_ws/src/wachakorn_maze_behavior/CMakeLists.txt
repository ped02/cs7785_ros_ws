cmake_minimum_required(VERSION 3.8)
project(wachakorn_maze_behavior)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)
find_package(robot_interfaces REQUIRED)

set(PACKAGE_DEPS
    behaviortree_ros2
    std_msgs
    btcpp_ros2_interfaces
    robot_interfaces
    )

## Tree Executor
add_executable(bt_executor src/bt_executor.cpp)
ament_target_dependencies(bt_executor ${PACKAGE_DEPS})

target_include_directories(bt_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

## Wall In Front Condition Plugin
add_library(wall_in_front_condition_plugin SHARED src/wall_in_front_condition.cpp)
target_compile_definitions(wall_in_front_condition_plugin PRIVATE BT_PLUGIN_EXPORT )

ament_target_dependencies(
  wall_in_front_condition_plugin ${PACKAGE_DEPS}
)

target_include_directories(wall_in_front_condition_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

## Read Sign Service Plugin
add_library(read_sign_service_plugin SHARED src/read_sign_service.cpp)
target_compile_definitions(read_sign_service_plugin PRIVATE BT_PLUGIN_EXPORT )

ament_target_dependencies(
  read_sign_service_plugin ${PACKAGE_DEPS}
)

target_include_directories(read_sign_service_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

## Go Straight Action Plugin
add_library(go_straight_action_plugin SHARED src/go_straight_action.cpp)
target_compile_definitions(go_straight_action_plugin PRIVATE BT_PLUGIN_EXPORT )

ament_target_dependencies(
  go_straight_action_plugin ${PACKAGE_DEPS}
)

target_include_directories(go_straight_action_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

## Go Straight Action Plugin
add_library(rotate_action_plugin SHARED src/rotate_action.cpp)
target_compile_definitions(rotate_action_plugin PRIVATE BT_PLUGIN_EXPORT )

ament_target_dependencies(
  rotate_action_plugin ${PACKAGE_DEPS}
)

target_include_directories(rotate_action_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Installs
install(TARGETS
  bt_executor
  wall_in_front_condition_plugin
  go_straight_action_plugin
  rotate_action_plugin
  read_sign_service_plugin
  DESTINATION lib/${PROJECT_NAME}
  )

# Install Export Plugin
install(TARGETS

  wall_in_front_condition_plugin
  go_straight_action_plugin
  rotate_action_plugin
  read_sign_service_plugin

  LIBRARY DESTINATION share/${PROJECT_NAME}/bt_plugins
  ARCHIVE DESTINATION share/${PROJECT_NAME}/bt_plugins
  RUNTIME DESTINATION share/${PROJECT_NAME}/bt_plugins
  )

# Install Configs
install(DIRECTORY
    behavior_trees
    config
    launch
    DESTINATION share/${PROJECT_NAME}/
    )

ament_export_dependencies(behaviortree_ros2 btcpp_ros2_interfaces)

# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   # the following line skips the linter which checks for copyrights
#   # comment the line when a copyright and license is added to all source files
#   set(ament_cmake_copyright_FOUND TRUE)
#   # the following line skips cpplint (only works in a git repo)
#   # comment the line when this package is in a git repo and when
#   # a copyright and license is added to all source files
#   set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()

ament_package()
