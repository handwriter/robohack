cmake_minimum_required(VERSION 3.16)
project(go1_t3_policy LANGUAGES CXX)

add_library(go1_t3_policy STATIC walking_policy.cpp)
target_include_directories(go1_t3_policy PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(go1_t3_policy PUBLIC cxx_std_17)
target_compile_options(go1_t3_policy PRIVATE -Wall -Wextra -Wpedantic)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  include(CTest)
  if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_executable(go1_t3_replay test/replay.cpp)
    target_link_libraries(go1_t3_replay PRIVATE go1_t3_policy)
    add_test(
      NAME go1_t3_cpp_python_parity
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/parity.py"
              "$<TARGET_FILE:go1_t3_replay>"
    )
  endif()
endif()
