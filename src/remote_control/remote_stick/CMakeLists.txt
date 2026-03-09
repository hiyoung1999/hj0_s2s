cmake_minimum_required(VERSION 3.8)
project(remote_stick LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

include_directories(include)

# joy_drive: low-level xbox input (header-only logic + impl in joy_reader)
# joy_reader: JoyReader class, depends on joy_drive
add_library(joy_reader src/joy_reader.cpp)
target_include_directories(joy_reader PUBLIC include)

# remote_control: RemoteControl class, depends on joy_reader
add_library(remote_control src/remote_control.cpp)
target_link_libraries(remote_control PUBLIC joy_reader)
target_include_directories(remote_control PUBLIC include)

# Example executable (no ROS2)
add_executable(example_remote_control src/example_remote_control.cpp)
target_link_libraries(example_remote_control PRIVATE remote_control)

# Unit test executable
find_package(GTest QUIET)
if(GTest_FOUND)
  enable_testing()
  add_executable(remote_stick_test test/remote_stick_test.cpp)
  target_link_libraries(remote_stick_test PRIVATE remote_control GTest::gtest GTest::gtest_main)
  target_include_directories(remote_stick_test PRIVATE include)
  add_test(NAME remote_stick_test COMMAND remote_stick_test)
endif()

install(TARGETS joy_reader remote_control example_remote_control
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib)

install(DIRECTORY include/
  DESTINATION include/remote_stick
  FILES_MATCHING PATTERN "*.h")
