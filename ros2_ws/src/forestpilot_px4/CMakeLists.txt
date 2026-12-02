cmake_minimum_required(VERSION 3.16)
project(forestpilot_px4)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(forestpilot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)

add_library(forestpilot_px4_trajectory STATIC src/trajectory.cpp)
target_compile_features(forestpilot_px4_trajectory PUBLIC cxx_std_17)
target_include_directories(forestpilot_px4_trajectory PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
ament_target_dependencies(forestpilot_px4_trajectory
  builtin_interfaces forestpilot_interfaces geometry_msgs nav_msgs px4_msgs)

add_executable(px4_sitl_offboard src/offboard.cpp)
target_link_libraries(px4_sitl_offboard forestpilot_px4_trajectory)
ament_target_dependencies(px4_sitl_offboard diagnostic_msgs rclcpp std_srvs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(forestpilot_px4_trajectory PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(px4_sitl_offboard PRIVATE -Wall -Wextra -Wpedantic)
endif()

ament_python_install_package(${PROJECT_NAME}
  SETUP_CFG "${CMAKE_CURRENT_SOURCE_DIR}/setup.cfg"
  SCRIPTS_DESTINATION lib/${PROJECT_NAME})
install(TARGETS px4_sitl_offboard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_trajectory test/test_trajectory.cpp)
  target_link_libraries(test_trajectory forestpilot_px4_trajectory)
  ament_add_pytest_test(test_px4 test/test_px4.py
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_package()
