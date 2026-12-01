cmake_minimum_required(VERSION 3.16)
project(forestpilot_simulation)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
