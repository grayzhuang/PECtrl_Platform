# SPDX-License-Identifier: Apache-2.0
# 只从启用了 PE_BUILD_PC 和 BUILD_TESTING 的顶层工程进入。
# 保持既有 PC 可执行文件的输出目录。测试头和外设替身均为目标私有依赖。
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")

function(pe_test_program target)
    add_executable(${target} ${ARGN})
    target_include_directories(${target} PRIVATE Common)
endfunction()

# 每项只注册一次。层级互斥，测试对象和故障注入可以叠加。
function(pe_case name level labels)
    if(NOT level MATCHES "^(Unit|Integration)$")
        message(FATAL_ERROR "${name} 的测试层级无效: ${level}")
    endif()
    add_test(NAME ${name} COMMAND ${ARGN})
    set_tests_properties(${name} PROPERTIES LABELS "Regression;${level};${labels}")
endfunction()

# 主机导出器的异常路径。只有拒绝未知电机编号才通过。
pe_case(unknown_motor Integration "Config;FaultInjection" pe_export_motor unknown)
set_tests_properties(unknown_motor PROPERTIES WILL_FAIL TRUE)

pe_test_program(test_drive Integration/Drive/Test_Drive_Ctrl.c)
target_link_libraries(test_drive PRIVATE pe_drive_pc)
pe_case(bus_protection Integration "Drive;ASW;RTE;Config;FaultInjection" test_drive bus_protection)
pe_case(trace       Integration "Drive;ASW;RTE;FaultInjection"     test_drive trace)
pe_case(timing      Integration "Drive;RTE;FaultInjection"         test_drive timing)
pe_case(motion_division Integration "Drive;ASW;FaultInjection"      test_drive motion_division)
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

pe_test_program(test_isr Integration/ISR/Test_PWM_ISR.c
    ../A06_Simulation/Simulink/Sim_PWM_ISR.c)
target_include_directories(test_isr PRIVATE Vectors ../A06_Simulation/Simulink)
target_link_libraries(test_isr PRIVATE pe_drive_pc)
pe_case(pwm_isr         Integration "ISR;RTE;F28335;FaultInjection" test_isr)
pe_case(pwm_raw_startup Integration "ISR;RTE;BSW;F28335"            test_isr raw)

# 只有这个程序用寄存器替身编译真实的 F28335 驱动。
pe_test_program(test_f28335 Integration/BSW/Test_F28335_Drv.c
    ../A01_BSW/Drivers/F28335/F28335_Drv.c)
target_include_directories(test_f28335 PRIVATE Mock/F28335 Vectors)
target_link_libraries(test_f28335 PRIVATE pe_drive_pc)
pe_case(f28335_acquisition Integration "BSW;F28335;ADC;FaultInjection"      test_f28335 acquisition)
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
pe_test_program(test_control Unit/ControlLib/Test_Ctrl_Lib.c)
target_link_libraries(test_control PRIVATE pe_control)
pe_case(diagnostic Unit "ControlLib;FaultInjection"    test_control diagnostic)
pe_case(signal     Unit "ControlLib;PI;FaultInjection" test_control signal)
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

foreach(plant IN ITEMS winding buck)
    pe_case(${plant} Integration "Plant;RTE;PI" pe_demo ${plant})
endforeach()

pe_test_program(test_services Unit/BSW/Test_BSW_Service.c)
target_link_libraries(test_services PRIVATE pe_services)
pe_case(bsw_adc Unit "BSW;ADC;FaultInjection" test_services adc)
pe_case(bsw_pwm Unit "BSW;PWM;FaultInjection" test_services pwm)
pe_case(pwm_bounds Unit "BSW;PWM;Config" test_services bounds)
pe_case(pwm_quantization Unit "BSW;PWM;FaultInjection" test_services quantization)
