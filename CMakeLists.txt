cmake_minimum_required(VERSION 3.5)
project(ur_description)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 COMPONENTS Widgets REQUIRED)

install(
  DIRECTORY config launch meshes rviz urdf test
  DESTINATION share/${PROJECT_NAME}
)
install(FILES rviz_plugins.xml DESTINATION share/${PROJECT_NAME})

add_executable(pick_place_demo src/pick_place_demo.cpp)
target_include_directories(pick_place_demo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(pick_place_demo
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  shape_msgs
)

add_executable(pick_place_demo_interactive src/pick_place_demo_interactive.cpp)
target_include_directories(pick_place_demo_interactive PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(pick_place_demo_interactive
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  shape_msgs
  std_srvs
)

install(TARGETS
  pick_place_demo
  pick_place_demo_interactive
  DESTINATION lib/${PROJECT_NAME}
)

set(CMAKE_AUTOMOC ON)
add_library(ur_description_gui SHARED
  src/gui/demo_panel.cpp
  include/ur_description/demo_panel.hpp
)
target_include_directories(ur_description_gui PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ur_description_gui
  Qt5::Widgets
)
ament_target_dependencies(ur_description_gui
  rclcpp
  rviz_common
  pluginlib
  std_srvs
)
pluginlib_export_plugin_description_file(rviz_common rviz_plugins.xml)

install(TARGETS
  ur_description_gui
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(ur_urdf_xacro test/test_ur_urdf_xacro.py)
  ament_add_pytest_test(view_ur_launch test/test_view_ur_launch.py)
endif()

ament_package()
