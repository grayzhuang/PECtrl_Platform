# 工程文件名迁移对照

控制库已按算法适用范围调整目录。按下表更新外部工程的头文件引用、源文件清单和链接资源。文件名区分大小写，旧路径没有兼容副本。

C 符号迁移表按文件列出改名前后的自研函数、类型、结构体成员、形参和文件级变量。查成员时同时核对所属类型，查形参时同时核对函数。旧名没有兼容别名。表中不含单元测试辅助代码和函数体内的局部变量。

## 接入已有工程

1. 按文件名更新 `#include` 和编译单元，例如将 `#include "pe_pi.h"` 改为 `#include "Common/Regulator/PI_Reg.h"`，对应实现为 `Common/Regulator/PI_Reg.c`。头文件保护宏由新文件名转成大写并把点替换为下划线，例如 `PI_REG_H`。
2. 重新配置 CMake 或刷新 CCS 的链接资源，再重新构建。CMake 目标名和 CTest 用例名保持不变。按 [C 符号迁移表](Symbol_Names.csv)更新函数、类型、成员和形参。例如，PI 仍链接 `pe_control`，原 `pe_pi_step` 改为 `PI_Reg_Step`。不要同时编入改名前后的对象文件。
3. 使用 Simulink 时，重新打开工程并重新生成引用旧源码路径的自定义库。固定顶层仍为 `PeDualHarness.slx`，C Caller 从 `pe_sim_pwm_isr` 改为 `Sim_PWM_ISR`，端口名见 [Sim_PWM_ISR.h](../A06_Simulation/Simulink/Sim_PWM_ISR.h)。仿真主机重新导出参数快照，避免沿用旧的源码版本标识。

## 符号迁移时的版本差异

[符号表](Symbol_Names.csv)保留改名时的记录。Timer 2 的 `timer_us` 与中间名称 `Timer_Read` 均对应 [F28335_Timer_Read](../A01_BSW/Drivers/F28335/F28335_Drv.h#L108)，采集、邮箱和启动代码共用[同一实现](../A01_BSW/Drivers/F28335/F28335_Drv.c#L22)。

以下是改名后随功能调整退出的旧名称，迁移调用者时需按当前职责重新核对。

| 历史名称 | 当前定位 |
|---|---|
| `GPIO_Isolated` | [F28335_ePWM_Is_Inhibited](../A01_BSW/Drivers/F28335/F28335_Drv.c#L253)检查 MCU 内部禁止状态。原 GPIO 复用与方向检查已经取消。 |
| `Struct_Bootstrap` 及其成员、`Bootstrap`、`Bootstrap_Exit_Timeout`、`Total_Time` | [Bootstrap_Step](../A02_ASW/Drive_Ctrl.c#L292)按状态进入时刻和配置的充电时间推进，自举到运行的交接见[整机状态](../A02_ASW/Drive_Ctrl.h#L63)。 |
| `Bootstrap_ID`、`Charging_Mask`、`Exited_Mask` | 现行[门控请求](../A04_Interface/Drive_IO.h)按门控状态交付，[板端自举](../A01_BSW/Drivers/F28335/F28335_Drv.c#L398)执行轮换。 |

## 文件清单

按表中链接查当前实现。一个公开头可以对应多个编译单元。`_Internal.h` 只在对应模块或测试库内共享。

### 产品与参数 `A00_Products`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| `DTP/F28335` | `PeDtpRam.cmd` | [`DTP_RAM.cmd`](../A00_Products/DTP/F28335/DTP_RAM.cmd) |
| `DTP/F28335` | `pe_target.c`<br>`pe_target.h` | [`F28335_Target.c`](../A00_Products/DTP/F28335/F28335_Target.c)<br>[`F28335_Target.h`](../A00_Products/DTP/F28335/F28335_Target.h) |
| `DTP` | `MtrParam.c`<br>`MtrParam.h` | [`Mtr_Param.c`](../A00_Products/DTP/Mtr_Param.c)<br>[`Mtr_Param.h`](../A00_Products/DTP/Mtr_Param.h) |
| `DTP` | `ProductConfig.c`<br>`ProductConfig.h` | [`Product_Cfg.c`](../A00_Products/DTP/Product_Cfg.c)<br>[`Product_Cfg.h`](../A00_Products/DTP/Product_Cfg.h) |
| `PC` | `pe_demo.c` | [`Loop_Demo.c`](../A00_Products/PC/Loop_Demo.c) |
| `PC` | `pe_replay_main.c` | [`Replay_Main.c`](../A00_Products/PC/Replay_Main.c) |

### 基础软件 `A01_BSW`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| `Drivers/F28335` | `pe_f28335.c`<br>`pe_f28335.h` | [`F28335_Drv.c`](../A01_BSW/Drivers/F28335/F28335_Drv.c)、[`F28335_CAN.c`](../A01_BSW/Drivers/F28335/F28335_CAN.c)<br>[`F28335_Drv.h`](../A01_BSW/Drivers/F28335/F28335_Drv.h)、[`F28335_Drv_Internal.h`](../A01_BSW/Drivers/F28335/F28335_Drv_Internal.h) |
| `Drivers/F28335` | `pe_main.c` | [`F28335_Main.c`](../A01_BSW/Drivers/F28335/F28335_Main.c) |
| `PC` | `pe_pc.c`<br>`pe_pc.h` | [`PC_BSP.c`](../A01_BSW/PC/PC_BSP.c)<br>[`PC_BSP.h`](../A01_BSW/PC/PC_BSP.h) |
| 本目录 | `pe_services.c`<br>`pe_services.h` | [`BSW_Service.c`](../A01_BSW/BSW_Service.c)<br>[`BSW_Service.h`](../A01_BSW/BSW_Service.h) |
| 本目录 | `pe_services_internal.h` | [`BSW_Service_Internal.h`](../A01_BSW/BSW_Service_Internal.h) |

### 应用软件 `A02_ASW`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_drive.c`<br>`pe_drive.h` | [`Drive_Ctrl.c`](../A02_ASW/Drive_Ctrl.c)<br>[`Drive_Ctrl.h`](../A02_ASW/Drive_Ctrl.h)、[`Motion_Fbk.h`](../A02_ASW/Motion_Fbk.h) |
| 本目录 | `pe_drive_internal.h` | [`Drive_Ctrl_Internal.h`](../A02_ASW/Drive_Ctrl_Internal.h) |
| 本目录 | `pe_loop.c`<br>`pe_loop.h` | [`Loop_Ctrl.c`](../A02_ASW/Loop_Ctrl.c)<br>[`Loop_Ctrl.h`](../A02_ASW/Loop_Ctrl.h) |
| 本目录 | `pe_motor.c` | [`Mtr_Ctrl.c`](../A02_ASW/Mtr_Ctrl.c)、[`Motion_Fbk.c`](../A02_ASW/Motion_Fbk.c) |

### 控制库 `A03_ControlLib`

以 `A03_ControlLib` 为包含根。下表列出旧平台名、上一版平铺文件名和现行路径。已有入口、状态类型和 CMake 目标 `pe_control` 保持不变。按新路径修改包含语句及手工源清单，不保留旧目录转发头。

| 早期名称 | 平铺名称 | 现行相对路径 |
|---|---|---|
| `pe_math_const.h` | `Math_Const.h` | [`Common/Math/Math_Const.h`](../A03_ControlLib/Common/Math/Math_Const.h) |
| `pe_signal.h` | `Sig_Proc.h` | [`Common/Signal/Sig_Proc.h`](../A03_ControlLib/Common/Signal/Sig_Proc.h) |
| `pe_signal.c` | `Sig_Proc.c` | [`Common/Signal/Sig_Proc.c`](../A03_ControlLib/Common/Signal/Sig_Proc.c) |
| `pe_signal.h` | `Sig_Proc.h` 中的低通 | [`Common/Filter/LPF.h`](../A03_ControlLib/Common/Filter/LPF.h) |
| `pe_signal.c` | `Sig_Proc.c` 中的低通 | [`Common/Filter/LPF.c`](../A03_ControlLib/Common/Filter/LPF.c) |
| `pe_pi.h` | `PI_Reg.h` | [`Common/Regulator/PI_Reg.h`](../A03_ControlLib/Common/Regulator/PI_Reg.h) |
| `pe_pi.c` | `PI_Reg.c` | [`Common/Regulator/PI_Reg.c`](../A03_ControlLib/Common/Regulator/PI_Reg.c) |
| `pe_pi_internal.h` | `PI_Reg_Internal.h` | [`Common/Regulator/PI_Reg_Internal.h`](../A03_ControlLib/Common/Regulator/PI_Reg_Internal.h) |
| `pe_fault.h` | `Flt_Diag.h` | [`Common/Diagnostic/Flt_Diag.h`](../A03_ControlLib/Common/Diagnostic/Flt_Diag.h) |
| `pe_fault.c` | `Flt_Diag.c` | [`Common/Diagnostic/Flt_Diag.c`](../A03_ControlLib/Common/Diagnostic/Flt_Diag.c) |
| `pe_fault_internal.h` | `Flt_Diag_Internal.h` | [`Common/Diagnostic/Flt_Diag_Internal.h`](../A03_ControlLib/Common/Diagnostic/Flt_Diag_Internal.h) |
| `pe_dtp.h` | `DTP_Types.h` | [`DTP/DTP_Types.h`](../A03_ControlLib/DTP/DTP_Types.h) |
| `pe_dtp.h` | `PWM_Mod.h` | [`DTP/DTP_PWM_Mod.h`](../A03_ControlLib/DTP/DTP_PWM_Mod.h) |
| `pe_dtp.c` | `PWM_Mod.c` | [`DTP/DTP_PWM_Mod.c`](../A03_ControlLib/DTP/DTP_PWM_Mod.c) |
| `pe_dtp.h` | `DTP_Ctrl.h` | [`DTP_PMSM/DTP_PMSM_Ctrl.h`](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.h) |
| `pe_dtp.c` | `DTP_Ctrl.c` | [`DTP_PMSM/DTP_PMSM_Ctrl.c`](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c) |
| `pe_dtp_internal.h` | `DTP_Ctrl_Internal.h` | [`DTP_PMSM/DTP_PMSM_Ctrl_Internal.h`](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl_Internal.h) |
| `pe_command.h` | `Cur_Cmd_Gen.h` | [`DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h`](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h) |
| `pe_command.c` | `Cur_Cmd_Gen.c` | [`DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.c`](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.c) |

单独使用一阶低通时显式包含 `Common/Filter/LPF.h`，该头单向引用 `Common/Signal/Sig_Proc.h` 中的标量与滤波历史类型。双三相整机的手工源清单见 [CMake](../CMakeLists.txt#L15) 和 [CCS](../A00_Products/DTP/F28335/CCS/.project)。双桥调制沿用 `PWM_Mod_Step`，电流给定沿用 `Cur_Cmd_Gen_Range_Step`。更改基名后须同步头文件保护宏，避免把同一实现重复编入。

### 接口 `A04_Interface`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_board.h` | [`BSP_Intf.h`](../A04_Interface/BSP_Intf.h) |
| 本目录 | `pe_drive_io.h` | [`Drive_IO.h`](../A04_Interface/Drive_IO.h) |
| 本目录 | `pe_io.h` | [`Loop_IO.h`](../A04_Interface/Loop_IO.h) |

### 运行环境 `A05_RTE`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_drive_rte.c`<br>`pe_drive_rte.h` | [`Drive_RTE.c`](../A05_RTE/Drive_RTE.c)、[`Param_Calib.c`](../A05_RTE/Param_Calib.c)<br>[`Drive_RTE.h`](../A05_RTE/Drive_RTE.h) |
| 本目录 | `pe_drive_rte_internal.h` | [`Drive_RTE_Internal.h`](../A05_RTE/Drive_RTE_Internal.h) |
| 本目录 | `pe_rte.c`<br>`pe_rte.h` | [`Loop_RTE.c`](../A05_RTE/Loop_RTE.c)<br>[`Loop_RTE.h`](../A05_RTE/Loop_RTE.h) |

### 仿真 `A06_Simulation`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| `PC` | `pe_drive_pc.c`<br>`pe_drive_pc.h` | [`Drive_PC.c`](../A06_Simulation/PC/Drive_PC.c)<br>[`Drive_PC.h`](../A06_Simulation/PC/Drive_PC.h) |
| `PC` | `pe_isr_host.c`<br>`pe_isr_host.h` | [`PC_PWM_ISR.c`](../A06_Simulation/PC/PC_PWM_ISR.c)<br>[`PC_PWM_ISR.h`](../A06_Simulation/PC/PC_PWM_ISR.h) |
| `PC` | `pe_plant.c`<br>`pe_plant.h` | [`Loop_Plant.c`](../A06_Simulation/PC/Loop_Plant.c)<br>[`Loop_Plant.h`](../A06_Simulation/PC/Loop_Plant.h) |
| `PC` | `pe_replay.c`<br>`pe_replay.h` | [`Drive_Replay.c`](../A06_Simulation/PC/Drive_Replay.c)<br>[`Drive_Replay.h`](../A06_Simulation/PC/Drive_Replay.h) |
| `Simulink` | `pe_reference_sfun.c` | [`Ref_SFun.c`](../A06_Simulation/Simulink/Ref_SFun.c) |
| `Simulink` | `pe_sim_isr.c`<br>`pe_sim_isr.h` | [`Sim_PWM_ISR.c`](../A06_Simulation/Simulink/Sim_PWM_ISR.c)<br>[`Sim_PWM_ISR.h`](../A06_Simulation/Simulink/Sim_PWM_ISR.h) |

### 测试 `A07_Tests`

旧工程中下列三个单文件测试库已按场景拆分。表中的首源定义 `Test_Case_Step` 和 `Test_Profile`，也决定输出库名。手工维护工程时，按所链接的 `pe_test_program` 取齐首源及全部附加源，保留同目录私有头。场景与实现的对应关系见[测试组织](Architecture.md#测试组织)。

| 测试库与完整源清单 | 分派以外的测试实现 | 库内共享声明 |
|---|---|---|
| [test_drive](../A07_Tests/CMakeLists.txt#L57) | 9 个文件，从运动反馈到快照与实例隔离 | [Test_Drive_Internal.h](../A07_Tests/Integration/Drive/Test_Drive_Internal.h) |
| [test_control](../A07_Tests/CMakeLists.txt#L138) | 4 个文件，覆盖变换、调制、电流调节与给定 | [Test_Ctrl_Lib_Internal.h](../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib_Internal.h) |
| [test_f28335](../A07_Tests/CMakeLists.txt#L111) | ADC 和 PWM 两个测试文件，另编入外设与 eCAN 驱动。仅 IT 加入启动体 | [Test_F28335_Drv_Internal.h](../A07_Tests/Integration/BSW/Test_F28335_Drv_Internal.h) |

[MATLAB 工程](../PECtrl_Platform.prj)收录模型、脚本和部分源码，包含上述三库的分派、测试实现及私有头。编译归属按 CMake 和 CCS 的源文件清单核对。

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| `Common` | `pe_test.h` | [`Test_Common.h`](../A07_Tests/Common/Test_Common.h) |
| `Integration/BSW` | `test_f28335.c` | 分派入口 [`Test_F28335_Drv.c`](../A07_Tests/Integration/BSW/Test_F28335_Drv.c) |
| `Integration/Drive` | `test_drive.c` | 分派入口 [`Test_Drive_Ctrl.c`](../A07_Tests/Integration/Drive/Test_Drive_Ctrl.c) |
| `Integration/ISR` | `test_isr.c` | [`Test_PWM_ISR.c`](../A07_Tests/Integration/ISR/Test_PWM_ISR.c) |
| `Integration/ISR` | `test_target.c` | [`Test_F28335_Target.c`](../A07_Tests/Integration/ISR/Test_F28335_Target.c) |
| `Integration/RTE` | `test_pe.c` | [`Test_Loop_RTE.c`](../A07_Tests/Integration/RTE/Test_Loop_RTE.c) |
| `Target/F28335` | `link_dtp.c` | [`Test_DTP_Link.c`](../A07_Tests/Target/F28335/Test_DTP_Link.c) |
| `Unit/ASW` | `test_adapter.c` | [`Test_Loop_Ctrl.c`](../A07_Tests/Unit/ASW/Test_Loop_Ctrl.c) |
| `Unit/BSW` | `test_services.c` | [`Test_BSW_Service.c`](../A07_Tests/Unit/BSW/Test_BSW_Service.c) |
| `Unit/ControlLib` | `test_control.c` | 分派入口 [`Test_Ctrl_Lib.c`](../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c) |
| `Unit/ControlLib` | `test_pi.c` | [`Test_PI_Reg.c`](../A07_Tests/Unit/ControlLib/Test_PI_Reg.c) |
| `Vectors` | `f28335_adc.h` | [`F28335_ADC_Vectors.h`](../A07_Tests/Vectors/F28335_ADC_Vectors.h) |

### 工具 `A09_Tools`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `ExportMotor.cmake` | [`Export_Mtr.cmake`](../A09_Tools/Export_Mtr.cmake) |
| 本目录 | `export_motor.c` | [`Export_Mtr.c`](../A09_Tools/Export_Mtr.c) |

## 保留的工程绑定

工程入口 `PECtrl_Platform.prj`、`PECtrl_Platform.code-workspace`、CCS 工程 `PeDtpF28335`、已有 MATLAB 和 PowerShell 入口、Simulink 模型及 Simscape 组件沿用原名。测试替身 `DSP28x_Project.h` 与厂商头文件同名，供 PC 测试替换包含路径。离线探针仍输出 `link_dtp.map` 和 `link_dtp.out`。

S-Function 的名称已从 `pe_reference_sfun` 改为 `Ref_SFun`。重新运行 [TestPeReferences](../A06_Simulation/Simulink/TestPeReferences.m) 可编译新 MEX 并更新绕组与 Buck 示例的模块绑定。
