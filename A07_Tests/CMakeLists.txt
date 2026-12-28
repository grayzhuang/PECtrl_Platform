# SPDX-License-Identifier: Apache-2.0
# 仅在 PC 测试中装配。被测库保持原编译开关，测试头与替身仅对各自目标可见。
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
set(pe_runner "${CMAKE_CURRENT_SOURCE_DIR}/Framework/case_runner.py")
set(pe_profile "$<BOOL:${PE_UNIT_TEST}>$<BOOL:${PE_INTEGRATION_TEST}>")
if(UNIX)
    # 静态库也会链接到测试模块中。
    set_target_properties(pe_control pe_asw pe_rte pe_dtp_config pe_services pe_drive
        pe_drive_rte pe_drive_pc pe_board_pc PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

add_custom_target(pe_pc_tests)
function(pe_test_program target source)
    get_filename_component(module "${source}" NAME_WE)
    add_library(${target} MODULE "${source}" ${ARGN})
    add_dependencies(pe_pc_tests ${target})
    target_include_directories(${target} PRIVATE Common)
    target_compile_definitions(${target} PRIVATE PE_TEST_PROFILE="${pe_profile}")
    set_target_properties(${target} PROPERTIES
        OUTPUT_NAME "${module}" PREFIX "" C_VISIBILITY_PRESET hidden
        LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}"
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(${target} PRIVATE "LINKER:--exclude-libs,ALL")
    endif()
endfunction()

# CTest 与 pytest 共用生成后的命令、标签和选择项。每例只装入一个测试库。
function(pe_case name level labels target)
    if(NOT level MATCHES "^(Unit|Integration)$")
        message(FATAL_ERROR "${name} 的测试层级无效: ${level}")
    endif()
    get_target_property(kind ${target} TYPE)
    if(NOT kind STREQUAL "MODULE_LIBRARY")
        message(FATAL_ERROR "${name} 必须使用测试动态库，实际为 ${target} (${kind})")
    endif()
    set(selector "${name}")
    if(ARGC GREATER 4)
        set(selector "${ARGV4}")
    endif()
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" -I -B "${pe_runner}"
             "$<TARGET_FILE:${target}>" "${selector}" "${pe_profile}")
    set_tests_properties(${name} PROPERTIES LABELS "Regression;${level};${labels}" TIMEOUT 40)
endfunction()

# 仅本测试目录重命名两个 main，保持原参数解析、闭环判据和输出格式。
pe_test_program(test_pc_tools Integration/PC/Test_PC_Tools.c
    ../A09_Tools/Export_Mtr.c ../A00_Products/PC/Loop_Demo.c ../A06_Simulation/PC/Loop_Plant.c)
set_source_files_properties(../A09_Tools/Export_Mtr.c PROPERTIES
    COMPILE_DEFINITIONS "main=Test_Export_Mtr_Main;PE_PARAM_SOURCE=\"${param_revision}\"")
set_source_files_properties(../A00_Products/PC/Loop_Demo.c PROPERTIES
    COMPILE_DEFINITIONS "main=Test_Loop_Demo_Main")
target_include_directories(test_pc_tools PRIVATE ../A06_Simulation/PC)
target_link_libraries(test_pc_tools PRIVATE pe_dtp_config pe_rte pe_board_pc)
pe_case(unknown_motor Integration "Config;FaultInjection" test_pc_tools)

pe_test_program(test_drive Integration/Drive/Test_Drive_Ctrl.c
    Integration/Drive/Test_Drive_Motion.c
    Integration/Drive/Test_Drive_Timing.c
    Integration/Drive/Test_Drive_Admission.c
    Integration/Drive/Test_Drive_Cmd.c
    Integration/Drive/Test_Drive_Flt.c
    Integration/Drive/Test_Drive_Elec.c
    Integration/Drive/Test_Drive_Dynamic_Lim.c
    Integration/Drive/Test_Drive_Calib.c
    Integration/Drive/Test_Drive_Snapshot.c)
target_link_libraries(test_drive PRIVATE pe_drive_pc)
pe_case(bus_protection Integration "Drive;ASW;RTE;Config;FaultInjection" test_drive bus_protection)
pe_case(trace       Integration "Drive;ASW;RTE;FaultInjection"     test_drive trace)
pe_case(timing      Integration "Drive;RTE;FaultInjection"         test_drive timing)
pe_case(motion_feedback Integration "Drive;ASW;FaultInjection"      test_drive motion_feedback)
pe_case(pwm_permission Integration "Drive;BSW;FaultInjection"      test_drive pwm_permission)
pe_case(admission   Integration "Drive;ASW;FaultInjection"         test_drive admission)
pe_case(commands    Integration "Drive;ASW;BSW;FaultInjection"     test_drive commands)
pe_case(electrical  Integration "Drive;BSW;RTE;FaultInjection"     test_drive electrical)
pe_case(speed       Integration "Drive;ASW;RTE"                    test_drive speed)
pe_case(bootstrap   Integration "Drive;ASW"                        test_drive bootstrap)
pe_case(calibration Integration "Drive;Config;RTE;FaultInjection"  test_drive calibration)
pe_case(snapshot    Integration "Drive;ASW;RTE;FaultInjection"     test_drive snapshot)
pe_case(isolation   Integration "Drive;ASW;RTE;FaultInjection"     test_drive isolation)
pe_case(qualification Integration "Drive;ASW;RTE;Config;FaultInjection" test_drive qualification)
pe_case(publication Integration "Drive;RTE;Config;FaultInjection"      test_drive publication)
pe_case(rate_update Integration "Drive;ASW;RTE;Config"                 test_drive rate_update)
pe_case(dynamic_limits Integration "Drive;ASW;FaultInjection"            test_drive dynamic_limits)

pe_test_program(test_target Integration/ISR/Test_F28335_Target.c)
target_link_libraries(test_target PRIVATE pe_drive_pc)
pe_case(f28335_dispatch Integration "ISR;RTE;F28335;FaultInjection" test_target)

pe_test_program(test_com Integration/ISR/Test_DTP_Com.c)
target_link_libraries(test_com PRIVATE pe_drive_pc)
target_include_directories(test_com PRIVATE Vectors)
pe_case(board_commands Integration "ISR;ASW;RTE;F28335" test_com commands)
pe_case(board_ovrd Integration "ISR;ASW;RTE;F28335;FaultInjection" test_com ovrd)
pe_case(board_handoff Integration "ISR;ASW;RTE;F28335" test_com handoff)
pe_case(board_reset Integration "ISR;RTE;F28335;FaultInjection" test_com reset)
pe_case(can_heartbeat Integration "ISR;ASW;RTE;F28335;FaultInjection" test_com heartbeat)
pe_case(can_codec Unit "F28335;FaultInjection" test_com codec)
pe_case(can_feedback Unit "F28335;FaultInjection" test_com feedback)

pe_test_program(test_isr Integration/ISR/Test_PWM_ISR.c
    ../A06_Simulation/Simulink/Sim_PWM_ISR.c)
target_compile_definitions(test_isr PRIVATE PE_VIRTUAL_IO=1)
target_include_directories(test_isr PRIVATE Vectors ../A06_Simulation/Simulink)
target_link_libraries(test_isr PRIVATE pe_drive_pc)
pe_case(pwm_isr         Integration "ISR;RTE;F28335;FaultInjection" test_isr)
pe_case(host_inputs     Integration "ISR;ADC;Config;FaultInjection" test_isr host)
pe_case(pwm_raw_startup Integration "ISR;RTE;BSW;F28335"            test_isr raw)

# 只有这个测试库用寄存器替身编译真实的 F28335 驱动。
pe_test_program(test_f28335 Integration/BSW/Test_F28335_Drv.c
    Integration/BSW/Test_F28335_ADC.c
    Integration/BSW/Test_F28335_PWM.c
    ../A01_BSW/Drivers/F28335/F28335_Drv.c
    ../A01_BSW/Drivers/F28335/F28335_CAN.c)
target_include_directories(test_f28335 PRIVATE Mock/F28335 Vectors)
target_link_libraries(test_f28335 PRIVATE pe_drive_pc)
if(PE_INTEGRATION_TEST)
    target_sources(test_f28335 PRIVATE ../A01_BSW/Drivers/F28335/F28335_Main.c)
    pe_case(board_start Integration "BSW;F28335;ISR" test_f28335 board)
    pe_case(board_clock_conflict Integration "BSW;F28335;FaultInjection" test_f28335 clock_conflict)
endif()
pe_case(f28335_acquisition Integration "BSW;F28335;ADC;FaultInjection"      test_f28335 acquisition)
pe_case(f28335_can Integration "BSW;F28335;FaultInjection" test_f28335 can)
pe_case(f28335_overlap     Integration "BSW;F28335;ADC;Resolver;FaultInjection" test_f28335 overlap)
pe_case(adc_sources        Integration "BSW;F28335;ADC"                     test_f28335 adc_sources)
pe_case(adc_switch         Integration "BSW;F28335;ADC;RTE;FaultInjection"  test_f28335 adc_switch)
pe_case(adc_evidence       Integration "BSW;F28335;ADC;FaultInjection"      test_f28335 adc_evidence)
pe_case(adc_concurrent     Integration "BSW;F28335;ADC;RTE;FaultInjection"  test_f28335 adc_concurrent)
pe_case(f28335_resolver    Integration "BSW;F28335;Resolver;FaultInjection" test_f28335 resolver)
pe_case(f28335_rdc_faults  Integration "BSW;F28335;Resolver;FaultInjection" test_f28335 rdc_faults)
pe_case(f28335_zero        Integration "BSW;F28335;ADC"                     test_f28335 zero)
pe_case(f28335_zero_fail   Integration "BSW;F28335;ADC;FaultInjection"      test_f28335 zero_fail)
pe_case(f28335_pwm         Integration "BSW;F28335;PWM;FaultInjection"      test_f28335 pwm)
pe_case(f28335_trips       Integration "BSW;F28335;PWM;FaultInjection"      test_f28335 trips)

# 单元用例按被测库链接，不引入主机板卡、仿真 I/O 或寄存器替身。
pe_test_program(test_control Unit/ControlLib/Test_Ctrl_Lib.c
    Unit/ControlLib/Test_DTP_Trans.c
    Unit/ControlLib/Test_PWM_Mod.c
    Unit/ControlLib/Test_Cur_Ctrl.c
    Unit/ControlLib/Test_Cur_Cmd_Gen.c)
target_link_libraries(test_control PRIVATE pe_control)
pe_case(diagnostic Unit "ControlLib;FaultInjection"    test_control diagnostic)
pe_case(signal     Unit "ControlLib;PI;FaultInjection" test_control signal)
if(PE_UNIT_TEST)
    pe_case(phase_coefficients Unit "ControlLib;Transform" test_control phase_coefficients)
endif()
pe_case(transform  Unit "ControlLib;FaultInjection"    test_control transform)
pe_case(modulation Unit "ControlLib;FaultInjection"    test_control modulation)
pe_case(modulation_division Unit "ControlLib;FaultInjection" test_control modulation_division)
pe_case(current    Unit "ControlLib;FaultInjection"    test_control current)
pe_case(allocation Unit "ControlLib"                   test_control allocation)

pe_test_program(test_pi Unit/ControlLib/Test_PI_Reg.c)
target_link_libraries(test_pi PRIVATE pe_control)
pe_case(pi      Unit "ControlLib;PI"                test_pi pi)
pe_case(invalid Unit "ControlLib;PI;FaultInjection" test_pi invalid)

pe_test_program(pe_tests Integration/RTE/Test_Loop_RTE.c)
target_link_libraries(pe_tests PRIVATE pe_rte pe_board_pc)
pe_case(lifecycle   Integration "RTE;ASW;PI;FaultInjection" pe_tests lifecycle)
pe_case(independent Integration "RTE;ASW;PI;FaultInjection" pe_tests independent)

pe_test_program(test_adapter Unit/ASW/Test_Loop_Ctrl.c)
target_link_libraries(test_adapter PRIVATE pe_asw)
pe_case(adapter Unit "ASW;PI;FaultInjection" test_adapter)

pe_test_program(test_drive_limits Unit/ASW/Test_Drive_Limits.c)
target_link_libraries(test_drive_limits PRIVATE pe_drive)
pe_case(asw_limits Unit "Drive;ASW;FaultInjection" test_drive_limits)

foreach(plant IN ITEMS winding buck demo_selfcheck)
    pe_case(${plant} Integration "Plant;RTE;PI" test_pc_tools)
endforeach()

pe_test_program(test_services Unit/BSW/Test_BSW_Service.c)
target_link_libraries(test_services PRIVATE pe_services)
pe_case(bsw_adc Unit "BSW;ADC;FaultInjection" test_services adc)
pe_case(bsw_pwm Unit "BSW;PWM;FaultInjection" test_services pwm)
pe_case(pwm_bounds Unit "BSW;PWM;Config" test_services bounds)
pe_case(pwm_quantization Unit "BSW;PWM;FaultInjection" test_services quantization)
