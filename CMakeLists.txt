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

add_library(pe_control STATIC
    A03_ControlLib/Common/Regulator/PI_Reg.c
    A03_ControlLib/Common/Diagnostic/Flt_Diag.c
    A03_ControlLib/Common/Signal/Sig_Proc.c
    A03_ControlLib/Common/Filter/LPF.c
    A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c
    A03_ControlLib/DTP/DTP_PWM_Mod.c
    A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.c)
target_include_directories(pe_control PUBLIC A03_ControlLib)
if(MSVC)
    target_compile_options(pe_control PRIVATE /fp:strict)
elseif(CMAKE_C_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(pe_control PRIVATE -ffp-contract=off)
endif()
if(UNIX)
    target_link_libraries(pe_control PUBLIC m)
endif()

add_library(pe_interface INTERFACE)
target_include_directories(pe_interface INTERFACE A04_Interface A03_ControlLib)

add_library(pe_asw STATIC A02_ASW/Loop_Ctrl.c)
target_include_directories(pe_asw PUBLIC A02_ASW)
target_link_libraries(pe_asw PUBLIC pe_interface PRIVATE pe_control)

add_library(pe_rte STATIC A05_RTE/Loop_RTE.c)
target_include_directories(pe_rte PUBLIC A05_RTE)
target_link_libraries(pe_rte PUBLIC pe_asw pe_interface)

add_library(pe_dtp_config STATIC A00_Products/DTP/Mtr_Param.c A00_Products/DTP/Product_Cfg.c)
target_include_directories(pe_dtp_config PUBLIC A00_Products/DTP)
target_link_libraries(pe_dtp_config PUBLIC pe_control)

add_library(pe_services STATIC A01_BSW/BSW_Service.c)
target_include_directories(pe_services PUBLIC A01_BSW)
target_link_libraries(pe_services PUBLIC pe_control pe_interface)

add_library(pe_drive STATIC A02_ASW/Drive_Ctrl.c A02_ASW/Motion_Fbk.c A02_ASW/Mtr_Ctrl.c)
target_include_directories(pe_drive PUBLIC A02_ASW)
target_link_libraries(pe_drive PUBLIC pe_dtp_config pe_interface)

add_library(pe_drive_rte STATIC A05_RTE/Drive_RTE.c A05_RTE/Param_Calib.c)
target_include_directories(pe_drive_rte PUBLIC A05_RTE)
target_link_libraries(pe_drive_rte PUBLIC pe_drive pe_services)

# 硬件实现由最终产品选择，控制库和应用层没有 PC 依赖。
option(PE_BUILD_PC "Build the PC libraries and enable PC targets" ON)
if(PE_BUILD_PC)
    add_library(pe_drive_pc STATIC A06_Simulation/PC/Drive_PC.c A06_Simulation/PC/Drive_Replay.c
        A06_Simulation/PC/PC_PWM_ISR.c A00_Products/DTP/F28335/F28335_Target.c
        A00_Products/DTP/F28335/DTP_Com.c)
    target_include_directories(pe_drive_pc PUBLIC A06_Simulation/PC A00_Products/DTP/F28335)
    target_compile_definitions(pe_drive_pc PRIVATE PE_VIRTUAL_IO=1)
    target_link_libraries(pe_drive_pc PUBLIC pe_drive_rte)
    # 命令行工具仅由显式目标或独立的 Simulink 主机构建请求。
    add_executable(pe_replay EXCLUDE_FROM_ALL A00_Products/PC/Replay_Main.c)
    target_link_libraries(pe_replay PRIVATE pe_drive_pc)

    set(PE_PARAMETER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Build/Parameters" CACHE PATH "Motor snapshots")
    set(param_hashes "")
    foreach(file Mtr_Param.c Mtr_Param.h Product_Cfg.c Product_Cfg.h)
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/A00_Products/DTP/${file}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
        file(SHA256 "${source}" hash)
        string(APPEND param_hashes "${hash}")
    endforeach()
    string(SHA256 param_revision "${param_hashes}")
    add_executable(pe_export_motor EXCLUDE_FROM_ALL A09_Tools/Export_Mtr.c)
    target_link_libraries(pe_export_motor PRIVATE pe_dtp_config)
    target_compile_definitions(pe_export_motor PRIVATE PE_PARAM_SOURCE="${param_revision}")
    # 仿真主机显式依赖此目标。日常 PC 回归直接使用 C 参数库。
    add_custom_target(pe_snapshots
        COMMAND ${CMAKE_COMMAND} "-DEXPORTER=$<TARGET_FILE:pe_export_motor>"
            "-DDEST=${PE_PARAMETER_DIR}" "-DREVISION=${param_revision}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/A09_Tools/Export_Mtr.cmake"
        DEPENDS pe_export_motor VERBATIM)
    add_library(pe_board_pc STATIC A01_BSW/PC/PC_BSP.c)
    target_include_directories(pe_board_pc PUBLIC A01_BSW/PC)
    target_link_libraries(pe_board_pc PUBLIC pe_interface)

    add_executable(pe_demo EXCLUDE_FROM_ALL A00_Products/PC/Loop_Demo.c A06_Simulation/PC/Loop_Plant.c)
    target_include_directories(pe_demo PRIVATE A06_Simulation/PC)
    target_link_libraries(pe_demo PRIVATE pe_rte pe_board_pc)

    include(CTest)
    if(BUILD_TESTING)
        option(PE_UNIT_TEST "启用反馈恢复资格和命令沿的单元测试访问" OFF)
        option(PE_INTEGRATION_TEST "启用电流环逐拍观察及 PC 板端入口测试" OFF)
        if(PE_UNIT_TEST)
            target_compile_definitions(pe_drive PUBLIC PE_UNIT_TEST=1)
        endif()
        if(PE_INTEGRATION_TEST)
            target_compile_definitions(pe_drive_pc PUBLIC PE_CCS_TUNE=1)
            target_compile_definitions(pe_drive PUBLIC PE_INTEGRATION_TEST=1)
        endif()
        add_subdirectory(A07_Tests)
    endif()
endif()
