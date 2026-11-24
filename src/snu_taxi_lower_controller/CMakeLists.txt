cmake_minimum_required(VERSION 3.16)
project(snu_taxi_lower_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(carla_msgs REQUIRED)
find_package(snu_taxi_control_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Mapping + adapter core (no ROS), shared by the nodes and the test-only bindings.
add_library(lower_controller_core STATIC src/lower_mapping.cpp src/carla_adapter.cpp)
target_include_directories(lower_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(lower_controller_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
# float32 step by step (no FMA contraction on -march builds)
target_compile_options(lower_controller_core PRIVATE -ffp-contract=off)

# ros2-runnable nodes
#   lower_legacy: launch lower_controller:=legacy (name lower_controller)
#   carla_control_adapter: always started by the launch (name carla_control_adapter)
add_executable(lower_legacy src/lower_legacy_node.cpp)
target_link_libraries(lower_legacy lower_controller_core)
ament_target_dependencies(lower_legacy rclcpp snu_taxi_control_msgs nav_msgs)

add_executable(carla_control_adapter src/carla_control_adapter_node.cpp)
target_link_libraries(carla_control_adapter lower_controller_core)
ament_target_dependencies(carla_control_adapter rclcpp carla_msgs snu_taxi_control_msgs nav_msgs)

install(TARGETS lower_legacy carla_control_adapter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
  find_package(pybind11 REQUIRED)
  # Python bindings of the C++ core for the offline tests only (built here,
  # never installed).
  pybind11_add_module(lower_mapping_py tests/lower_mapping_py.cpp)
  set_target_properties(lower_mapping_py PROPERTIES OUTPUT_NAME lower_mapping)
  target_link_libraries(lower_mapping_py PRIVATE lower_controller_core)
  pybind11_add_module(carla_adapter_py tests/carla_adapter_py.cpp)
  set_target_properties(carla_adapter_py PROPERTIES OUTPUT_NAME carla_control_adapter)
  target_link_libraries(carla_adapter_py PRIVATE lower_controller_core)
  # Offline (no ROS graph, no CARLA): the pedal map mapping; the adapter
  # mapping, watchdog, speed safety and node state machine.
  ament_add_pytest_test(test_lower_mapping tests/test_lower_mapping.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR})
  ament_add_pytest_test(test_carla_control_adapter tests/test_carla_control_adapter.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR})
endif()

ament_package()
