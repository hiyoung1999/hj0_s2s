cmake_minimum_required(VERSION 3.16)
project(sim2sim_hj0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

if(NOT DEFINED TORCH_DIR)
  set(TORCH_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../lib/libtorch" CACHE PATH "Path to LibTorch")
endif()
list(PREPEND CMAKE_PREFIX_PATH ${TORCH_DIR})
find_package(Torch REQUIRED)

# ehr_mujoco_sim provides DataTypes.h via low_level_api
set(EHR_MUJOCO_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../ehr_mujoco_ros2/src/ehr_mujoco_sim" CACHE PATH "Path to ehr_mujoco_sim")

add_library(sim2sim_hj0 STATIC
  src/sim_state_provider.cpp
  src/quad_rl_config.cpp
  src/quad_rl_loco.cpp
  src/BaseController.cpp
)

target_include_directories(sim2sim_hj0
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  PRIVATE
    ${EHR_MUJOCO_INCLUDE}
    ${EHR_MUJOCO_INCLUDE}/low_level_api
)

target_link_libraries(sim2sim_hj0
  PUBLIC
    Eigen3::Eigen
    yaml-cpp
    ${TORCH_LIBRARIES}
)

target_compile_definitions(sim2sim_hj0 PRIVATE _GLIBCXX_USE_CXX11_ABI=0)

# Unit test executable
find_package(GTest QUIET)
if(GTest_FOUND)
  enable_testing()
  add_executable(sim2sim_hj0_test test/sim2sim_hj0_test.cpp)
  target_link_libraries(sim2sim_hj0_test PRIVATE sim2sim_hj0 GTest::gtest GTest::gtest_main)
  target_include_directories(sim2sim_hj0_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EHR_MUJOCO_INCLUDE}
    ${EHR_MUJOCO_INCLUDE}/low_level_api)
  target_compile_definitions(sim2sim_hj0_test PRIVATE _GLIBCXX_USE_CXX11_ABI=0)
  add_test(NAME sim2sim_hj0_test COMMAND sim2sim_hj0_test
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/../..)
endif()

install(TARGETS sim2sim_hj0 ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include FILES_MATCHING PATTERN "*.h")
