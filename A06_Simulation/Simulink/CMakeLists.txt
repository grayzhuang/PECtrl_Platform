# SPDX-License-Identifier: Apache-2.0
# 独立的仿真宿主构建。公开平台本身及 PC 回归不依赖 MATLAB。
cmake_minimum_required(VERSION 3.20)
project(PeDriveSimulation LANGUAGES C)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(PE_BUILD_PC ON CACHE BOOL "")
set(BUILD_TESTING OFF CACHE BOOL "")
set(PE_PARAMETER_DIR "${CMAKE_BINARY_DIR}/Parameters" CACHE PATH "Motor snapshots")
add_subdirectory(../.. platform EXCLUDE_FROM_ALL)

# pe_replay 带入全部分层静态库。C Caller 的端口适配器由模型的仿真目标编译。
add_custom_target(pe_sim_host DEPENDS pe_replay pe_snapshots)
