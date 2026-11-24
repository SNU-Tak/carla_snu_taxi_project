cmake_minimum_required(VERSION 3.8)
project(snu_taxi_rviz_panels)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(carla_msgs REQUIRED)
find_package(snu_taxi_control_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

add_library(${PROJECT_NAME} SHARED
  src/control_plots_panel.cpp
  src/control_plots_panel.hpp)
target_include_directories(${PROJECT_NAME} PRIVATE src)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME} rclcpp rviz_common pluginlib std_msgs
  nav_msgs carla_msgs snu_taxi_control_msgs)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_control_plots_math test/test_control_plots_math.cpp)
  target_include_directories(test_control_plots_math PRIVATE src)
  target_link_libraries(test_control_plots_math ${PROJECT_NAME})
  ament_target_dependencies(test_control_plots_math rclcpp rviz_common std_msgs
    nav_msgs carla_msgs snu_taxi_control_msgs)
endif()

ament_export_libraries(${PROJECT_NAME})
ament_package()
