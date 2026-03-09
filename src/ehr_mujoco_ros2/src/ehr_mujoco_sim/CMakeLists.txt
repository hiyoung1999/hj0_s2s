
cmake_minimum_required(VERSION 3.16)
project(ehr_mujoco_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -g -ffast-math -funroll-loops -fstrict-aliasing")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -g -fPIC -ffast-math -funroll-loops -fstrict-aliasing")

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()

# MuJoCo path: override with -DMUJOCO_DIR=/path at configure time
if(NOT DEFINED MUJOCO_DIR)
  set(MUJOCO_DIR "/eir/lib/ehr_third_party/mujoco337" CACHE PATH "MuJoCo installation directory")
endif()

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(glfw REQUIRED glfw3)
pkg_check_modules(glew REQUIRED glew)

set(LIB_SOURCES
  simulate/lib/lodepng/lodepng.cpp
  simulate/src/glfw_adapter.cc
  simulate/src/glfw_dispatch.cc
  simulate/src/platform_ui_adapter.cc
  simulate/src/mj_bridge.cpp
  simulate/src/mj_simulate.cpp
  interface/ehr_mujoco_interface.cpp
)

add_library(
  ${PROJECT_NAME} STATIC
  simulate/src/mj_loop.cpp
  ${LIB_SOURCES}
)

add_executable(
  ${PROJECT_NAME}_test
  simulate/src/mj_main.cpp
)

add_executable(
  ehr_mujoco_interface_example
  test/interface_example.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/mujoco
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/simulate/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/interface>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/low_level_api>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/simulate/lib/lodepng
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    Threads::Threads
    Eigen3::Eigen
  PRIVATE
    ${glfw_LIBRARIES}
    ${glew_LIBRARIES}
    ${MUJOCO_DIR}/lib/libmujoco.so
)

target_include_directories(${PROJECT_NAME} PRIVATE ${glfw_INCLUDE_DIRS} ${glew_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME}_test PUBLIC ${PROJECT_NAME})
target_link_libraries(ehr_mujoco_interface_example PUBLIC ${PROJECT_NAME})

# Optional: GTest for unit tests
option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
  find_package(GTest QUIET)
  if(GTest_FOUND)
    enable_testing()
    add_executable(ehr_mujoco_interface_test test/interface_test.cpp)
    target_link_libraries(ehr_mujoco_interface_test PRIVATE
      ${PROJECT_NAME} Threads::Threads GTest::gtest GTest::gtest_main)
    target_include_directories(ehr_mujoco_interface_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/simulate/include
      ${CMAKE_CURRENT_SOURCE_DIR}/interface
      ${CMAKE_CURRENT_SOURCE_DIR}/low_level_api)
    add_test(NAME ehr_mujoco_interface_test COMMAND ehr_mujoco_interface_test)
  endif()
endif()

# Install
install(
  DIRECTORY simulate/include/ simulate/lib interface/ low_level_api/
  DESTINATION include/${PROJECT_NAME}
)

if(EXISTS "${MUJOCO_DIR}/lib/libmujoco.so")
  install(FILES ${MUJOCO_DIR}/lib/libmujoco.so DESTINATION lib)
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(TARGETS ehr_mujoco_interface_example
  RUNTIME DESTINATION bin
)
