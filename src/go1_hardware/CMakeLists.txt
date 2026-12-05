cmake_minimum_required(VERSION 3.16)
project(go1_hardware)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unitree_go REQUIRED)

add_executable(go1_telemetry src/telemetry_node.cpp src/low_state_wire.cpp)
target_compile_features(go1_telemetry PRIVATE cxx_std_17)
target_compile_options(go1_telemetry PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(go1_telemetry rcl_interfaces rclcpp unitree_go)

set(t3_dir "${CMAKE_CURRENT_SOURCE_DIR}/../go1_locomotion")
set(checkpoint "${t3_dir}/policy/t3_weights.json")
set(checkpoint_header "${CMAKE_CURRENT_BINARY_DIR}/t3_checkpoint.hpp")
set(checkpoint_generator "${CMAKE_CURRENT_SOURCE_DIR}/tools/generate_t3_checkpoint.py")
add_subdirectory("${t3_dir}/cpp" go1_t3_policy)
add_custom_command(
  OUTPUT "${checkpoint_header}"
  COMMAND "${Python3_EXECUTABLE}" -B "${checkpoint_generator}" "${t3_dir}" "${checkpoint_header}"
  DEPENDS "${checkpoint_generator}" "${checkpoint}" "${t3_dir}/go1_locomotion/policy.py"
  VERBATIM
)
add_executable(go1_t3_preview src/t3_preview_node.cpp "${checkpoint_header}")
target_compile_options(go1_t3_preview PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(go1_t3_preview PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(go1_t3_preview go1_t3_policy)
ament_target_dependencies(go1_t3_preview geometry_msgs rcl_interfaces rclcpp sensor_msgs std_msgs unitree_go)

install(TARGETS go1_telemetry go1_t3_preview DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE.freedog DESTINATION share/${PROJECT_NAME})

ament_package()
