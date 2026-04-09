cmake_minimum_required(VERSION 3.8)
project(px4nmpc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
if(DEFINED ENV{ACADOS_SOURCE_DIR} AND EXISTS "$ENV{ACADOS_SOURCE_DIR}/cmake/acadosConfig.cmake")
  list(APPEND CMAKE_PREFIX_PATH "$ENV{ACADOS_SOURCE_DIR}")
endif()
find_package(acados REQUIRED)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ReferencePoint.msg"
  "msg/ReferenceTrajectory.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

set(GENERATED_SOLVER_DIR ${CMAKE_CURRENT_SOURCE_DIR}/generated/acados_solver)
set(GENERATED_SOLVER_HEADER ${GENERATED_SOLVER_DIR}/acados_solver_quad_x_nmpc.h)

if(NOT EXISTS ${GENERATED_SOLVER_HEADER})
  message(FATAL_ERROR
    "Missing generated ACADOS solver header: ${GENERATED_SOLVER_HEADER}\n"
    "Run `python3 scripts/generate_solver.py` inside src/px4nmpc before building.")
endif()

file(GLOB_RECURSE GENERATED_SOLVER_SOURCES
  ${GENERATED_SOLVER_DIR}/*.c
)

list(FILTER GENERATED_SOLVER_SOURCES EXCLUDE REGEX ".*/main_.*\\.c$")

add_library(px4nmpc_generated_solver STATIC
  ${GENERATED_SOLVER_SOURCES}
)

target_include_directories(px4nmpc_generated_solver PUBLIC
  ${GENERATED_SOLVER_DIR}
  ${GENERATED_SOLVER_DIR}/quad_x_nmpc_model
  ${GENERATED_SOLVER_DIR}/quad_x_nmpc_cost
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(px4nmpc_generated_solver PUBLIC acados)

add_executable(px4nmpc_node
  src/main.cpp
  src/nmpc_node.cpp
  src/nmpc_solver.cpp
)

target_include_directories(px4nmpc_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${GENERATED_SOLVER_DIR}
  ${GENERATED_SOLVER_DIR}/quad_x_nmpc_model
  ${GENERATED_SOLVER_DIR}/quad_x_nmpc_cost
)

ament_target_dependencies(px4nmpc_node
  builtin_interfaces
  geometry_msgs
  px4_msgs
  rclcpp
  std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(px4nmpc_node
  Eigen3::Eigen
  px4nmpc_generated_solver
  "${cpp_typesupport_target}"
)

install(TARGETS
  px4nmpc_node
  px4nmpc_generated_solver
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  generated
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS
  scripts/generate_solver.py
  scripts/quad_x_model.py
  scripts/trajectory_library.py
  scripts/reference_dynamics.py
  scripts/trajectory_planner_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
