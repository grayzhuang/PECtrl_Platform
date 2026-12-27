# 工程文件名迁移对照

文件仍在原目录。按下表更新外部工程的头文件引用、源文件清单和链接资源。文件名区分大小写，旧路径没有兼容副本。

C 符号迁移表按文件列出改名前后的自研函数、类型、结构体成员、形参和文件级变量。查成员时同时核对所属类型，查形参时同时核对函数。旧名没有兼容别名。表中不含单元测试辅助代码和函数体内的局部变量。

## 接入已有工程

1. 按文件名更新 `#include` 和编译单元，例如将 `#include "pe_pi.h"` 改为 `#include "PI_Reg.h"`，对应实现为 `PI_Reg.c`。头文件保护宏由新文件名转成大写并把点替换为下划线，例如 `PI_REG_H`。
2. 重新配置 CMake 或刷新 CCS 的链接资源，再重新构建。CMake 目标名和 CTest 用例名保持不变。按 [C 符号迁移表](Symbol_Names.csv)更新函数、类型、成员和形参。例如，PI 仍链接 `pe_control`，原 `pe_pi_step` 改为 `PI_Reg_Step`。不要同时编入改名前后的对象文件。
3. 使用 Simulink 时，重新打开工程并重新生成引用旧源码路径的自定义库。固定顶层仍为 `PeDualHarness.slx`，C Caller 从 `pe_sim_pwm_isr` 改为 `Sim_PWM_ISR`，端口名见 [Sim_PWM_ISR.h](../A06_Simulation/Simulink/Sim_PWM_ISR.h)。仿真主机重新导出参数快照，避免沿用旧的源码版本标识。

## 文件清单

同一模块的头文件和实现共用基名。`_Internal.h` 表示内部声明，`Test_` 标识测试入口。表内链接指向当前文件。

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
| `Drivers/F28335` | `pe_f28335.c`<br>`pe_f28335.h` | [`F28335_Drv.c`](../A01_BSW/Drivers/F28335/F28335_Drv.c)<br>[`F28335_Drv.h`](../A01_BSW/Drivers/F28335/F28335_Drv.h) |
| `Drivers/F28335` | `pe_main.c` | [`F28335_Main.c`](../A01_BSW/Drivers/F28335/F28335_Main.c) |
| `PC` | `pe_pc.c`<br>`pe_pc.h` | [`PC_BSP.c`](../A01_BSW/PC/PC_BSP.c)<br>[`PC_BSP.h`](../A01_BSW/PC/PC_BSP.h) |
| 本目录 | `pe_services.c`<br>`pe_services.h` | [`BSW_Service.c`](../A01_BSW/BSW_Service.c)<br>[`BSW_Service.h`](../A01_BSW/BSW_Service.h) |
| 本目录 | `pe_services_internal.h` | [`BSW_Service_Internal.h`](../A01_BSW/BSW_Service_Internal.h) |

### 应用软件 `A02_ASW`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_drive.c`<br>`pe_drive.h` | [`Drive_Ctrl.c`](../A02_ASW/Drive_Ctrl.c)<br>[`Drive_Ctrl.h`](../A02_ASW/Drive_Ctrl.h) |
| 本目录 | `pe_drive_internal.h` | [`Drive_Ctrl_Internal.h`](../A02_ASW/Drive_Ctrl_Internal.h) |
| 本目录 | `pe_loop.c`<br>`pe_loop.h` | [`Loop_Ctrl.c`](../A02_ASW/Loop_Ctrl.c)<br>[`Loop_Ctrl.h`](../A02_ASW/Loop_Ctrl.h) |
| 本目录 | `pe_motor.c` | [`Mtr_Ctrl.c`](../A02_ASW/Mtr_Ctrl.c) |

### 控制库 `A03_ControlLib`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_command.c`<br>`pe_command.h` | [`Cur_Cmd_Gen.c`](../A03_ControlLib/Cur_Cmd_Gen.c)<br>[`Cur_Cmd_Gen.h`](../A03_ControlLib/Cur_Cmd_Gen.h) |
| 本目录 | `pe_dtp.c`<br>`pe_dtp.h` | [`DTP_Ctrl.c`](../A03_ControlLib/DTP_Ctrl.c)<br>[`DTP_Ctrl.h`](../A03_ControlLib/DTP_Ctrl.h) |
| 本目录 | `pe_dtp_internal.h` | [`DTP_Ctrl_Internal.h`](../A03_ControlLib/DTP_Ctrl_Internal.h) |
| 本目录 | `pe_fault.c`<br>`pe_fault.h` | [`Flt_Diag.c`](../A03_ControlLib/Flt_Diag.c)<br>[`Flt_Diag.h`](../A03_ControlLib/Flt_Diag.h) |
| 本目录 | `pe_fault_internal.h` | [`Flt_Diag_Internal.h`](../A03_ControlLib/Flt_Diag_Internal.h) |
| 本目录 | `pe_math_const.h` | [`Math_Const.h`](../A03_ControlLib/Math_Const.h) |
| 本目录 | `pe_pi.c`<br>`pe_pi.h` | [`PI_Reg.c`](../A03_ControlLib/PI_Reg.c)<br>[`PI_Reg.h`](../A03_ControlLib/PI_Reg.h) |
| 本目录 | `pe_pi_internal.h` | [`PI_Reg_Internal.h`](../A03_ControlLib/PI_Reg_Internal.h) |
| 本目录 | `pe_signal.c`<br>`pe_signal.h` | [`Sig_Proc.c`](../A03_ControlLib/Sig_Proc.c)<br>[`Sig_Proc.h`](../A03_ControlLib/Sig_Proc.h) |

### 接口 `A04_Interface`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_board.h` | [`BSP_Intf.h`](../A04_Interface/BSP_Intf.h) |
| 本目录 | `pe_drive_io.h` | [`Drive_IO.h`](../A04_Interface/Drive_IO.h) |
| 本目录 | `pe_io.h` | [`Loop_IO.h`](../A04_Interface/Loop_IO.h) |

### 运行环境 `A05_RTE`

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| 本目录 | `pe_drive_rte.c`<br>`pe_drive_rte.h` | [`Drive_RTE.c`](../A05_RTE/Drive_RTE.c)<br>[`Drive_RTE.h`](../A05_RTE/Drive_RTE.h) |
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

| 相对目录 | 原文件名 | 新文件名 |
|---|---|---|
| `Common` | `pe_test.h` | [`Test_Common.h`](../A07_Tests/Common/Test_Common.h) |
| `Integration/BSW` | `test_f28335.c` | [`Test_F28335_Drv.c`](../A07_Tests/Integration/BSW/Test_F28335_Drv.c) |
| `Integration/Drive` | `test_drive.c` | [`Test_Drive_Ctrl.c`](../A07_Tests/Integration/Drive/Test_Drive_Ctrl.c) |
| `Integration/ISR` | `test_isr.c` | [`Test_PWM_ISR.c`](../A07_Tests/Integration/ISR/Test_PWM_ISR.c) |
| `Integration/ISR` | `test_target.c` | [`Test_F28335_Target.c`](../A07_Tests/Integration/ISR/Test_F28335_Target.c) |
| `Integration/RTE` | `test_pe.c` | [`Test_Loop_RTE.c`](../A07_Tests/Integration/RTE/Test_Loop_RTE.c) |
| `Target/F28335` | `link_dtp.c` | [`Test_DTP_Link.c`](../A07_Tests/Target/F28335/Test_DTP_Link.c) |
| `Unit/ASW` | `test_adapter.c` | [`Test_Loop_Ctrl.c`](../A07_Tests/Unit/ASW/Test_Loop_Ctrl.c) |
| `Unit/BSW` | `test_services.c` | [`Test_BSW_Service.c`](../A07_Tests/Unit/BSW/Test_BSW_Service.c) |
| `Unit/ControlLib` | `test_control.c` | [`Test_Ctrl_Lib.c`](../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c) |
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
