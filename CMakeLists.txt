# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
project(PECtrl_Platform LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4 /utf-8)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(pe_control STATIC A03_ControlLib/pe_pi.c)
target_include_directories(pe_control PUBLIC A03_ControlLib)
if(UNIX)
    target_link_libraries(pe_control PUBLIC m)
endif()

add_library(pe_interface INTERFACE)
target_include_directories(pe_interface INTERFACE A04_Interface)

add_library(pe_asw STATIC A02_ASW/pe_loop.c)
target_include_directories(pe_asw PUBLIC A02_ASW)
target_link_libraries(pe_asw PUBLIC pe_interface PRIVATE pe_control)

add_library(pe_rte STATIC A05_RTE/pe_rte.c)
target_include_directories(pe_rte PUBLIC A05_RTE)
target_link_libraries(pe_rte PUBLIC pe_asw pe_interface)

# 硬件实现由最终产品选择，控制库和应用层没有 PC 依赖。
option(PE_BUILD_PC "Build the PC examples and tests" ON)
if(PE_BUILD_PC)
    add_library(pe_board_pc STATIC A01_BSW/PC/pe_pc.c)
    target_include_directories(pe_board_pc PUBLIC A01_BSW/PC)
    target_link_libraries(pe_board_pc PUBLIC pe_interface)

    add_executable(pe_demo A00_Products/PC/pe_demo.c A06_Simulation/PC/pe_plant.c)
    target_include_directories(pe_demo PRIVATE A06_Simulation/PC)
    target_link_libraries(pe_demo PRIVATE pe_rte pe_board_pc)

    include(CTest)
    if(BUILD_TESTING)
        add_executable(pe_tests A07_Tests/test_pe.c)
        target_link_libraries(pe_tests PRIVATE pe_rte pe_board_pc pe_control)
        foreach(case IN ITEMS pi invalid lifecycle independent)
            add_test(NAME ${case} COMMAND pe_tests ${case})
        endforeach()
        foreach(plant IN ITEMS winding buck)
            add_test(NAME ${plant} COMMAND pe_demo ${plant})
        endforeach()
    endif()
endif()
