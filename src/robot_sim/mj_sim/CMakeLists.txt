cmake_minimum_required(VERSION 3.16)
project(mj_sim VERSION 0.1.0)

# For ROS2, at least CMake 3.16 is usually required
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)

find_package(Python3 REQUIRED)

# Set default compile options
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
  set(CMAKE_CXX_FLAGS_RELEASE -Ofast)
  set(CMAKE_CXX_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")
endif()

# Model assets live in the separate robot_assets repo (sibling of robot_sim, see src/robot_assets).
# Looked up by relative path by default; if the asset repo is cloned elsewhere, use
#   colcon build ... --cmake-args -DROBOT_ASSETS_DIR=/path/to/robot_assets
# to override.
set(ROBOT_ASSETS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../robot_assets"
    CACHE PATH "zl_robot_assets 模型资产仓库路径")
if(NOT EXISTS "${ROBOT_ASSETS_DIR}")
  message(FATAL_ERROR
    "robot_assets not found at ${ROBOT_ASSETS_DIR}. "
    "请单独 clone zl_robot_assets 仓库到 src/robot_assets，"
    "或通过 -DROBOT_ASSETS_DIR=<path> 指定其位置。")
endif()

# Set paths
set(SCRIPT_DIR ${ROBOT_ASSETS_DIR}/utils)
set(XML_DESCRIPTION_DIR ${ROBOT_ASSETS_DIR})
set(HEADER_OUTPUT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include/robot_header)

# Make sure the output directory exists
file(MAKE_DIRECTORY ${HEADER_OUTPUT_DIR})

# Find all XML files
file(GLOB XML_FILES 
     "${XML_DESCRIPTION_DIR}/*/xml/*.xml"
)

# Create a generation rule for each XML file
foreach(XML_FILE ${XML_FILES})
  # Get the file name (without extension)
  get_filename_component(BASE_NAME ${XML_FILE} NAME_WE)

  # Set the output header path
  set(HEADER_FILE ${HEADER_OUTPUT_DIR}/${BASE_NAME}.h)

  # Add a custom command to generate the header
  add_custom_command(
    OUTPUT ${HEADER_FILE}
    COMMAND ${Python3_EXECUTABLE}
    ${SCRIPT_DIR}/header_generator.py
    ${XML_FILE}
    -o ${HEADER_FILE}
    --namespace ${BASE_NAME}
    DEPENDS ${XML_FILE} ${SCRIPT_DIR}/header_generator.py
    COMMENT "Generating header: ${BASE_NAME}.h"
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    VERBATIM
  )

  # Collect all generated headers
  list(APPEND GENERATED_HEADERS ${HEADER_FILE})
endforeach()

add_custom_target(generate_robot_headers ALL
  DEPENDS ${GENERATED_HEADERS}
  COMMENT "All robot header files generated"
)

# Centralized third-party paths
set(THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty")
set(MUJOCO_INCLUDE_DIR "${THIRD_PARTY_DIR}/mujoco")
set(GLFW_INCLUDE_DIR "${THIRD_PARTY_DIR}/glfw")
set(EIGEN_DIR "${THIRD_PARTY_DIR}/eigen3")

# Use target_include_directories instead of include_directories
# Add include directories to the library target

# Detect the architecture automatically and set the library path
if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64" OR ${CMAKE_CXX_COMPILER} MATCHES "aarch64")
  message(STATUS "Target architecture: ARM64")
  set(ARCH_SUFFIX "_lin_arm64")
  set(MUJOCO_LIB_PATH "${THIRD_PARTY_DIR}/mujoco/lin_arm64")
  list(APPEND EXTRA_LIBS dl) # ARM-specific link library
else()
  message(STATUS "Target architecture: x86_64")
  set(ARCH_SUFFIX "_lin_x64")
  set(MUJOCO_LIB_PATH "${THIRD_PARTY_DIR}/mujoco/lin_x64")
endif()

# Find libraries dynamically
find_package(Threads REQUIRED)

find_library(GLFW3_LIB NAMES glfw3${ARCH_SUFFIX} glfw3 PATHS ${GLFW_INCLUDE_DIR})
if(NOT GLFW3_LIB)
  message(FATAL_ERROR "Could not find Glfw library")
endif()

# Find the Mujoco library
find_library(MUJOCO_LIB
  NAMES mujoco libmujoco.so libmujoco.so.3.1.1
  PATHS ${MUJOCO_LIB_PATH}
  NO_DEFAULT_PATH
)

if(NOT MUJOCO_LIB)
  message(FATAL_ERROR "Could not find Mujoco library")
endif()

# Create imported targets to propagate dependencies better
add_library(mujoco_imported SHARED IMPORTED)
set_target_properties(mujoco_imported PROPERTIES
  IMPORTED_LOCATION ${MUJOCO_LIB}
  INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_INCLUDE_DIR}
)

add_library(glfw_imported SHARED IMPORTED)
set_target_properties(glfw_imported PROPERTIES
  IMPORTED_LOCATION ${GLFW3_LIB}
  INTERFACE_INCLUDE_DIRECTORIES ${GLFW_INCLUDE_DIR}
)

# Add the library
aux_source_directory(./src/simulate SIMULATE_SRCS)

add_library(mj_sim
  src/mj_sim/MujocoSimBase.cpp
  ${SIMULATE_SRCS})

# Add dependencies
add_dependencies(mj_sim generate_robot_headers)

# Set include directories - using target_include_directories
target_include_directories(mj_sim PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/simulate>
  $<BUILD_INTERFACE:${HEADER_OUTPUT_DIR}>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(mj_sim PUBLIC
  $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>
  $<BUILD_INTERFACE:${GLFW_INCLUDE_DIR}>
  $<BUILD_INTERFACE:${EIGEN_DIR}>
)

# Set link libraries
target_link_libraries(mj_sim
  mujoco_imported
  glfw_imported
  Threads::Threads
  dl
  ${EXTRA_LIBS}
)

# Add ament dependencies
ament_target_dependencies(mj_sim
)

# Install targets
install(TARGETS
  mj_sim
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

# Install the generated robot headers
install(DIRECTORY ${HEADER_OUTPUT_DIR}/
  DESTINATION include/${PROJECT_NAME}/robot_header
  FILES_MATCHING PATTERN "*.h"
)

# Install XML scene files (from the separate asset repo, excluding its .git directory)
install(
  DIRECTORY ${ROBOT_ASSETS_DIR}/
  DESTINATION share/${PROJECT_NAME}/description
  FILES_MATCHING PATTERN "*"
  PATTERN ".git" EXCLUDE
)

# Install mujoco library files (if needed)
install(FILES ${MUJOCO_LIB_PATH}/libmujoco.so.3.1.1
  DESTINATION lib
)

# Install Eigen
install(
  DIRECTORY ${EIGEN_DIR}/Eigen
  DESTINATION include/${PROJECT_NAME}/thirdparty/eigen3
)
install(
  DIRECTORY ${EIGEN_DIR}/unsupported
  DESTINATION include/${PROJECT_NAME}/thirdparty/eigen3
)

# Install mujoco headers
install(
  DIRECTORY ${MUJOCO_INCLUDE_DIR}/mujoco/
  DESTINATION include/${PROJECT_NAME}/thirdparty/mujoco
)

# Install glfw headers
install(
  DIRECTORY ${GLFW_INCLUDE_DIR}/GLFW/
  DESTINATION include/${PROJECT_NAME}/thirdparty/glfw
)

# Export library info
ament_export_include_directories(
  include
  include/${PROJECT_NAME}/thirdparty/eigen3
  include/${PROJECT_NAME}/thirdparty
  include/${PROJECT_NAME}/
)
ament_export_libraries(mj_sim
  mujoco_imported
  glfw_imported
)


# Must be placed last
ament_package()
