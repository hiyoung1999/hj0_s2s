cmake_minimum_required(VERSION 3.16)
project(s2s_cxx_ws LANGUAGES CXX)

enable_testing()

# Put all executables in build root for easier running
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

# MuJoCo path
set(MUJOCO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/lib/mujoco337" CACHE PATH "MuJoCo installation directory")

# LibTorch path (for sim2sim_hj0)
set(TORCH_DIR "${CMAKE_CURRENT_SOURCE_DIR}/lib/libtorch" CACHE PATH "LibTorch path")

# Load Torch early so torch/torch_cpu targets exist for all subdirs
list(PREPEND CMAKE_PREFIX_PATH ${TORCH_DIR})
find_package(Torch REQUIRED)

add_subdirectory(src/remote_control/remote_stick)
add_subdirectory(src/ehr_mujoco_ros2/src/ehr_mujoco_sim)
add_subdirectory(src/sim2sim_hj0)
add_subdirectory(src/sim2sim_app)
