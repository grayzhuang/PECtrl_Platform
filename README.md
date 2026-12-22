# PECtrl_Platform

面向电机驱动和数字电源的电力电子控制开发平台。用同一份 C99 控制算法运行 PC 闭环示例，并通过 Simulink C Caller 复用该算法。

首版提供 PC 仿真驱动、离散 PI、故障锁存与复位、两个简化对象和自动测试。运行示例无需 MATLAB 或开发板。当前没有目标机启动代码、实际 ADC/PWM 驱动或经过硬件验证的保护链路。

## 第一次运行

准备 CMake 3.20 或更高版本、C 编译器和 PowerShell 7。在仓库根目录运行下面的脚本，或从 [VS Code 工作区](PECtrl_Platform.code-workspace) 运行默认测试任务。

工作区列出公开平台和可选的 `Private/` 两个根目录，默认测试任务固定从公开平台运行。仅使用公开平台时，可直接打开仓库根目录并运行下方命令。

```powershell
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1
```

脚本在 `Build/pc` 下构建示例，执行 6 项 CTest 检查，并导出两份 CSV。Windows 下可直接使用 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。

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

如果 R2025b 在打开工程时提示源代码管理启动失败，可先用 `git rev-parse --show-object-format` 查看仓库格式。本项目验证时，MATLAB 内置 Git 接口对 `sha256` 返回 `unknown object format`。此时用命令行 Git 管理版本，仍可执行工程检查和生成 C Caller 库。

## 复用控制库

- 只使用 PI 时，链接 CMake 目标 `pe_control`。每个回路独立保存积分状态。
- 复用整个控制回路时，链接 `pe_rte`，由产品实现 [pe_board.h](A04_Interface/pe_board.h) 的两个函数。配置 `-DPE_BUILD_PC=OFF` 可关闭 PC 驱动、演示与测试。
- 在 Windows 上可用 `pwsh -File ./A09_Tools/TestC28x.ps1 -CompilerRoot <TI编译器根目录>` 做离线编译。编译器根目录应包含 `bin/cl2000.exe` 和 `include`。脚本使用 C28x、FPU32 和 COFF ABI，只生成目标文件。
- 私有算法和板卡工程由独立仓库管理。私有工程按需引用本平台的接口与控制库。公开示例可独立运行。

## 许可证

[Apache License 2.0](LICENSE)
