cmake_minimum_required(VERSION 3.16)
project(snu_taxi_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
    DESTINATION share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
    scripts/cleanup_scenario_actors.py
    scripts/follow_ego_spectator.py
    scripts/spawn_parked_vehicles.py
    scripts/spawn_traffic.py
    scripts/viz_all_vehicles_gt.py
    scripts/viz_object_velocities.py
    DESTINATION share/${PROJECT_NAME}/scripts
)

# ros2-runnable node scripts (launch Node executable=...) go to libexec,
# unlike the ExecuteProcess helpers above.
install(PROGRAMS
    scripts/drive_waypoints.py
    scripts/point_goal_adapter.py
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_launch_logic test/test_launch_logic.py)
    ament_add_pytest_test(test_profile_consistency test/test_profile_consistency.py)
endif()

ament_package()
