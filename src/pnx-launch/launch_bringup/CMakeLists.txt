cmake_minimum_required(VERSION 3.8)
project(launch_bringup)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(launch_bringup_logging)
install(PROGRAMS scripts/navigation_monitor DESTINATION lib/${PROJECT_NAME})
install(FILES NAVIGATION_LOGS.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()

  ament_add_pytest_test(test_navigation_launch
    test/test_navigation_launch.py
    TIMEOUT 30
  )
  ament_add_pytest_test(test_navigation_logging test/test_navigation_logging.py TIMEOUT 30)
  ament_add_pytest_test(test_rmul2027_maps test/test_rmul2027_maps.py TIMEOUT 30)
  ament_add_pytest_test(test_simulation_collision_footprint
    test/test_simulation_collision_footprint.py TIMEOUT 30)
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  map
  pcd
  config
  behavior_trees
  rviz
)
