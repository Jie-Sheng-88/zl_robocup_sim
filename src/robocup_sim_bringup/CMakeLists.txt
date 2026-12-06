cmake_minimum_required(VERSION 3.16)
project(robocup_sim_bringup NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# The top-level configs/ is the single source of truth; a copy is installed into this package's share for direct ros2 launch use.
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../configs/"
        DESTINATION share/${PROJECT_NAME}/configs)

ament_package()
