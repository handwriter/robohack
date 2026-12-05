cmake_minimum_required(VERSION 3.16)
project(go1_hardware)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(unitree_go REQUIRED)

set(warnings -Wall -Wextra -Wpedantic)

# Кодирование пакетов FreeDog и логика драйверов без ROS: собираются и тестируются отдельно.
add_library(go1_freedog_core STATIC
  src/freedog_wire.cpp src/highlevel_governor.cpp src/lowlevel_session.cpp src/task1_scenario.cpp)
target_compile_features(go1_freedog_core PUBLIC cxx_std_17)
target_compile_options(go1_freedog_core PRIVATE ${warnings})
target_include_directories(go1_freedog_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
set_target_properties(go1_freedog_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

foreach(test_name freedog_wire_test highlevel_governor_test lowlevel_session_test task1_scenario_test)
  add_executable(${test_name} test/${test_name}.cpp)
  target_include_directories(${test_name} PRIVATE test)
  target_link_libraries(${test_name} go1_freedog_core)
  install(TARGETS ${test_name} DESTINATION lib/${PROJECT_NAME})
endforeach()

add_executable(go1_telemetry src/telemetry_node.cpp src/low_state_wire.cpp)
target_compile_features(go1_telemetry PRIVATE cxx_std_17)
target_compile_options(go1_telemetry PRIVATE ${warnings})
ament_target_dependencies(go1_telemetry rcl_interfaces rclcpp unitree_go)

add_executable(go1_highlevel_driver src/highlevel_driver_node.cpp)
target_compile_options(go1_highlevel_driver PRIVATE ${warnings})
target_link_libraries(go1_highlevel_driver go1_freedog_core)
ament_target_dependencies(go1_highlevel_driver
  geometry_msgs nav_msgs rcl_interfaces rclcpp sensor_msgs std_msgs std_srvs tf2_ros)

# Имитатор контроллера для стенда на 127.0.0.1, без ROS.
add_executable(go1_fake_controller src/fake_controller_main.cpp)
target_compile_options(go1_fake_controller PRIVATE ${warnings})
target_link_libraries(go1_fake_controller go1_freedog_core)

add_executable(go1_task1_scenario src/task1_scenario_node.cpp)
target_compile_options(go1_task1_scenario PRIVATE ${warnings})
target_link_libraries(go1_task1_scenario go1_freedog_core)
ament_target_dependencies(go1_task1_scenario geometry_msgs rclcpp std_msgs std_srvs)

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
target_compile_options(go1_t3_preview PRIVATE ${warnings})
target_include_directories(go1_t3_preview PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(go1_t3_preview go1_t3_policy)
ament_target_dependencies(go1_t3_preview geometry_msgs rcl_interfaces rclcpp sensor_msgs std_msgs unitree_go)

set(installed_targets go1_telemetry go1_highlevel_driver go1_t3_preview go1_task1_scenario go1_fake_controller)

# Низкоуровневый драйвер вызывает штатную защиту Unitree (Safety::PositionLimit и PowerProtect)
# из unitree_legged_sdk, ветка go1, коммит 4539a6c — того же, что использует форк FreeDog.
set(GO1_UNITREE_SDK_DIR "" CACHE PATH "Checkout of unitree_legged_sdk at 4539a6c")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(unitree_arch arm64)
else()
  set(unitree_arch amd64)
endif()
set(unitree_library "${GO1_UNITREE_SDK_DIR}/lib/cpp/${unitree_arch}/libunitree_legged_sdk.a")
if(GO1_UNITREE_SDK_DIR AND EXISTS "${unitree_library}")
  add_executable(go1_lowlevel_driver src/lowlevel_driver_node.cpp src/low_state_wire.cpp)
  target_compile_options(go1_lowlevel_driver PRIVATE ${warnings})
  target_include_directories(go1_lowlevel_driver SYSTEM PRIVATE "${GO1_UNITREE_SDK_DIR}/include")
  target_link_libraries(go1_lowlevel_driver go1_freedog_core "${unitree_library}" pthread rt m)
  ament_target_dependencies(go1_lowlevel_driver rcl_interfaces rclcpp std_msgs std_srvs unitree_go)
  list(APPEND installed_targets go1_lowlevel_driver)
  install(FILES "${GO1_UNITREE_SDK_DIR}/LICENSE" DESTINATION share/${PROJECT_NAME} RENAME LICENSE.unitree)
else()
  message(WARNING "GO1_UNITREE_SDK_DIR is not set: go1_lowlevel_driver is not built")
endif()

install(TARGETS ${installed_targets} DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE.freedog DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
