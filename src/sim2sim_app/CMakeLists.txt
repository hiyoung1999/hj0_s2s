cmake_minimum_required(VERSION 3.16)
project(sim2sim_app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)

# Paths relative to s2s_cxx_ws/src
set(SIM2SIM_HJ0_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../sim2sim_hj0")
set(EHR_MUJOCO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../ehr_mujoco_ros2/src/ehr_mujoco_sim")
set(REMOTE_STICK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../remote_control/remote_stick")

add_executable(sim2sim_app src/main.cpp)

target_include_directories(sim2sim_app PRIVATE
  ${SIM2SIM_HJ0_DIR}/include
  ${EHR_MUJOCO_DIR}
  ${EHR_MUJOCO_DIR}/interface
  ${EHR_MUJOCO_DIR}/simulate/include
  ${EHR_MUJOCO_DIR}/low_level_api
  ${REMOTE_STICK_DIR}/include
)

target_link_libraries(sim2sim_app PRIVATE
  sim2sim_hj0
  ehr_mujoco_sim
  remote_control
  ${MUJOCO_DIR}/lib/libmujoco.so
)

# Unit test executable
find_package(GTest QUIET)
if(GTest_FOUND)
  enable_testing()
  add_executable(sim2sim_app_test test/sim2sim_app_test.cpp)
  target_include_directories(sim2sim_app_test PRIVATE
    ${SIM2SIM_HJ0_DIR}/include
    ${EHR_MUJOCO_DIR}
    ${EHR_MUJOCO_DIR}/interface
    ${EHR_MUJOCO_DIR}/simulate/include
    ${EHR_MUJOCO_DIR}/low_level_api
    ${REMOTE_STICK_DIR}/include)
  target_link_libraries(sim2sim_app_test PRIVATE
    sim2sim_hj0
    ehr_mujoco_sim
    GTest::gtest GTest::gtest_main
    ${MUJOCO_DIR}/lib/libmujoco.so)
  add_test(NAME sim2sim_app_test COMMAND sim2sim_app_test
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/../..)
endif()

install(TARGETS sim2sim_app RUNTIME DESTINATION bin)
