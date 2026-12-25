# PECtrl_Platform

面向电机驱动和数字电源的电力电子控制开发平台。用同一份 C99 控制算法运行 PC 闭环示例，并通过 Simulink C Caller 复用该算法。

公开示例覆盖单回路 PI、静止绕组、同步 Buck 和双三相 PMSM。PC 测试可独立运行。Simulink 试验复用主机 C 库。目标端提供 C28x 对象编译和可选的 F28335 离线链接检查，尚无实际 ADC/PWM 驱动、中断绑定和经过硬件验证的保护链路。

## 第一次运行

准备 CMake 3.20 或更高版本、C 编译器和 PowerShell 7。在仓库根目录运行下面的脚本，或从 [VS Code 工作区](PECtrl_Platform.code-workspace) 运行默认测试任务。

工作区列出公开平台和可选的 `Private/` 两个根目录，默认测试任务固定从公开平台运行。仅使用公开平台时，可直接打开仓库根目录并运行下方命令。

```powershell
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1
```

脚本在 `Build/pc` 下构建示例，执行 CTest 并导出两份 CSV。两台合成电机的默认参数快照在 `Build/Parameters/<motorId>/MotorParam.json`。Windows 下可直接使用 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。

| 示例 | 给定 | 控制周期 | 时长 | 波形 |
|---|---:|---:|---:|---|
| 静止电机绕组电流环 | 3 A | 100 μs | 120 ms | `winding.csv` |
| 同步 Buck 平均模型电压环 | 12 V | 20 μs | 120 ms | `buck.csv` |

每个 CSV 的第一列是时间（秒），其余三列依次是给定、反馈和控制量。参数、控制时序和判据见 [架构与验证说明](A08_Doc/Architecture.md)。

也可以直接运行 CMake。以下命令执行构建和测试，不导出 CSV。

```sh
cmake -S . -B Build/pc
cmake --build Build/pc --config Release
ctest --test-dir Build/pc -C Release --no-tests=error
```

## 接入 MATLAB 和 Simulink

在 MATLAB R2025b 中打开 [PECtrl_Platform.prj](PECtrl_Platform.prj)。运行 `PlotPeDemo` 前先执行 PC 脚本。生成 C Caller 库需要 Simulink 和已配置的 C 编译器。

```matlab
PlotPeDemo();
libraryFile = BuildPeLibrary();
open_system(libraryFile);
```

[BuildPeLibrary](A06_Simulation/Simulink/BuildPeLibrary.m) 从 [pe_pi.h](A03_ControlLib/pe_pi.h) 和 [pe_pi.c](A03_ControlLib/pe_pi.c) 生成 `PeControlLib.slx`。每次输出到 `Build/Simulink` 下的新目录。重新生成前先保存并关闭同名库。将 `next_integral` 通过单精度 Unit Delay 接回 `integral`，初值设为 0，延迟块周期与控制周期一致。用 `valid` 判断本拍结果是否有效。

在 Windows 使用 Visual Studio 2022 的 MSVC Release 静态库和同版 MEX 编译器，可运行下面两项试验。脚本分别返回本次生成模型及轨迹的文件夹。重新打开模型时，将 MATLAB 当前目录切到对应文件夹以加载同目录的 MEX。

```matlab
driveFolder = TestPeDrive();
referenceFolder = TestPeReferences();
```

[TestPeDrive](A06_Simulation/Simulink/TestPeDrive.m) 先运行 PC 构建脚本，再建立双三相平均模型，逐拍对比独立 PC 进程的回放结果。[TestPeReferences](A06_Simulation/Simulink/TestPeReferences.m) 依赖先前构建的库及两份 CSV，检查 1,200 拍绕组和 6,000 拍 Buck。

如果 R2025b 在打开工程时提示源代码管理启动失败，可先用 `git rev-parse --show-object-format` 查看仓库格式。本项目验证时，MATLAB 内置 Git 接口对 `sha256` 返回 `unknown object format`。此时用命令行 Git 管理版本，仍可执行工程检查和生成 C Caller 库。

## 复用控制库

- 只使用 PI 时，链接 CMake 目标 `pe_control`。每个回路独立保存积分状态。
- 双三相控制单元链接 `pe_drive`，带同步虚拟交接的整机入口链接 `pe_drive_rte`。配置、端口、仿真参数和验证范围见[双三相示例](A08_Doc/DualThreePhase.md)。本例只使用合成参数。
- 复用整个控制回路时，链接 `pe_rte`，由产品实现 [pe_board.h](A04_Interface/pe_board.h) 的两个函数。配置 `-DPE_BUILD_PC=OFF` 可关闭 PC 驱动、演示与测试。
- 在 Windows 上可用 `pwsh -File ./A09_Tools/TestC28x.ps1 -CompilerRoot <TI编译器根目录>` 做离线编译。编译器根目录应包含 `bin/cl2000.exe` 和 `include`。脚本使用 C28x、FPU32 和 COFF ABI，只生成目标文件。
- 加上 `-C2000WareRoot <C2000Ware根目录>` 会用 F28335 命令文件和 TI 运行库链接[离线探针](A07_Tests/link_dtp.c)，输出 `Build/c28/link_dtp.map`。探针没有设备初始化和 ISR，禁止烧录。
- 私有算法和板卡工程由独立仓库管理。私有工程按需引用本平台的接口与控制库。公开示例可独立运行。

## 许可证

[Apache License 2.0](LICENSE)
