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

### 双三相闭环仿真

在 Windows 上准备 MATLAB R2025b、Simulink、Simscape、Simscape Electrical、PowerShell 7 和 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。

1. 打开 [PECtrl_Platform.prj](PECtrl_Platform.prj)，工程自动打开固定顶层 [PeDualHarness.slx](A06_Simulation/Simulink/PeDualHarness.slx)。加载时由 [BuildPeDrive.ps1](A09_Tools/BuildPeDrive.ps1) 增量构建 控制器静态库和参数导出工具。首次运行时 Simulink 使用已配置的 MSVC 编译 C Caller 仿真目标。
2. 在 Simulink 点击 **运行**。默认使用第一台电机，空载、转矩给定 1.2 N·m，记录 400 个控制采样点。正常运行无需执行测试脚本或切换目录。
   双击 `Controller` 进入虚拟 BSW，沿 `RTE → ASW → MtrCtrl → CurCtrl → CurLoop → Four axis PI` 查看调度、启停保护、四轴电流控制和双桥调制。四个 PI 块直接调用 [pe_pi_step](A03_ControlLib/pe_pi.c)。[控制器分层与测点](A08_Doc/DualThreePhase.md#sim-controller) 列出了适配接口和信号单位。
3. 停仿后双击顶层 `Plant`，在“逆变器模式”中选择 `Switching` 或 `Average`，确认后按 Ctrl+U 更新模型，再运行。两座逆变器同步切换，重新初始化电路。打开 [PeDualPlant.slx](A06_Simulation/Simulink/PeDualPlant.slx) 可查看两种桥路共用的传感器、[电机元件](A06_Simulation/Simulink/PeDualPmsm.ssc)和转轴。

| 模式 | 桥臂和时序 | 默认电路步长 |
|---|---|---|
| `Switching`（默认） | 理想半导体开关与反并联二极管，10 kHz 同步三角载波，互补门极死区 1 μs | 0.25 μs，每周期 400 步 |
| `Average` | 保留平均开关模型，按占空比驱动，支持原有半拍延迟工况 | 5 μs，每周期 20 步 |

两个模式均每 100 μs 调用一次 C99 控制器。死区与每周期步数可以在 `Plant` 参数窗口调整。开关模式下执行 `open_system('PeDualHarness/Plant/Inverters/Switching/PWM/PWM Scope')` 可查看载波、占空比与两桥的代表相门极。详见[双三相算例与验证范围](A08_Doc/DualThreePhase.md#simscape-plant)。

按需执行 `driveFolder = TestPeDrive();` 运行 [自动化测试](A06_Simulation/Simulink/TestPeDrive.m)。测试调用 PC 构建脚本，在固定模型上临时设置各工况并逐拍核对独立 PC 回放。`driveFolder` 仅保存试验数据。单独运行 `referenceFolder = TestPeReferences();` 可检查 1,200 拍绕组和 6,000 拍 Buck。[TestPeReferences](A06_Simulation/Simulink/TestPeReferences.m) 仍使用 C 对象，依赖先前构建的库及两份 CSV。

如果 R2025b 在打开工程时提示源代码管理启动失败，可先用 `git rev-parse --show-object-format` 查看仓库格式。本项目验证时，MATLAB 内置 Git 接口对 `sha256` 返回 `unknown object format`。此时用命令行 Git 管理版本，仍可执行工程检查和生成 C Caller 库。

## 复用控制库

- 只使用 PI 时，链接 CMake 目标 `pe_control`。每个回路独立保存积分状态。
- 双三相控制单元链接 `pe_drive`，带同步虚拟交接的整机入口链接 `pe_drive_rte`。配置、端口、仿真参数和验证范围见[双三相示例](A08_Doc/DualThreePhase.md)。本例只使用合成参数。
- 复用整个控制回路时，链接 `pe_rte`，由产品实现 [pe_board.h](A04_Interface/pe_board.h) 的两个函数。配置 `-DPE_BUILD_PC=OFF` 可关闭 PC 驱动、演示与测试。
- 在 Windows 上可用 `pwsh -File ./A09_Tools/TestC28x.ps1 -CompilerRoot <TI编译器根目录>` 做离线编译。编译器根目录应包含 `bin/cl2000.exe` 和 `include`。脚本使用 C28x、FPU32 和 COFF ABI，只生成目标文件。
- 加上 `-C2000WareRoot <C2000Ware根目录>` 会用 F28335 命令文件和 TI 运行库链接[离线探针](A07_Tests/link_dtp.c)，输出 `Build/c28/link_dtp.map`。探针没有设备初始化和 ISR，禁止烧录。
- 私有算法和板卡工程由独立仓库管理。私有工程按需引用本平台的接口与控制库。公开示例可独立运行。

## 通过命令行访问 CCS

[ccs-debug](.agents/skills/ccs-debug/SKILL.md) 随仓库提供 [init.ps1](.agents/skills/ccs-debug/scripts/init.ps1) 和 [ccs.ps1](.agents/skills/ccs-debug/scripts/ccs.ps1)。两者可从 PowerShell 独立运行，使用 CCS 自带的 Node.js 和 TI MCP 代理，无需安装 Codex、系统级 Node.js 或 npm 包。PC 测试和 C28x 离线编译无需启动 CCS。

### CLI 按需调用（推荐）

1. 准备 Windows、PowerShell 7.2 或以上版本和带 TI MCP 代理的 CCStudio IDE。本项目在 CCS 21.1 上验证。
2. 用 CCS 打开仓库根目录，在 **Help → Get Started with AI** 中启用 **Enable CCStudio IDE ecosystem MCP servers**。保持工作区打开，详见 [TI 配置说明](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_ai.html)。
3. 首次配置时在仓库根目录运行初始化脚本。它检查安装并保存本机路径，不启动代理或连接目标板。配置未变时重复运行不会改写文件。

```powershell
./.agents/skills/ccs-debug/scripts/init.ps1
```

之后按需查询。每条命令只启动对应的代理，结束时自动回收。以下查询不会连接目标板或打开串口。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
& $ccs project list       # CCS 工程列表
& $ccs debug sessions     # 已有调试会话
& $ccs serial list        # TI 串口列表
& $ccs sysconfig list     # 工作区的 SysConfig 文件
```

标准输出为 JSON。工程或会话返回 `[]` 表示查询成功、当前无条目。调用失败时脚本向标准错误输出原因并以非零状态退出。`-Verbose` 可显示安装位置的识别方式、代理进程号和耗时。默认超时 15 秒，可用 `-TimeoutSec` 调整。超时后 IDE 可能仍在执行已收到的操作，重试前先核对状态。

### 换电脑或使用多个 CCS 版本

安装位置的优先级为 `-CcsRoot`、环境变量 `CCS_ROOT`、Skill 的 `local/config.json`，最后从运行中的 CCS 和 Windows 安装记录自动匹配。脚本默认访问本 Skill 所在的项目根目录，与终端所在目录无关。可用 `-Workspace` 为本次调用指定其他已打开的工作区。

Git 跟踪脚本和 Skill 说明。Skill 内只忽略 `.agents/skills/ccs-debug/local/config.json`，其中只保存 `ccsRoot`。工作区端口由 CCS 写入仓库根目录下的 `.ccs-temp/`。换电脑后重新运行初始化脚本即可，无需复制这两处本机数据。

缺少本机配置时 CLI 仍可自动发现安装，查询本身不会写入配置。自动发现有歧义时，可指定包含 `ccs` 子目录的安装根目录或 `ccs` 子目录本身。

```powershell
# 只检查，不写入本机配置
./.agents/skills/ccs-debug/scripts/init.ps1 -CheckOnly

# 保存指定的安装位置
./.agents/skills/ccs-debug/scripts/init.ps1 -CcsRoot (Read-Host 'CCS 安装根目录')
```

### 查询工具和传参

先用 `tools` 核对工具及参数，再用 `call` 执行指定操作。部分工具会修改工程或控制硬件。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
& $ccs debug tools
& $ccs project tools getProjectDescriptors
& $ccs project call getProjectDescriptors -Json '{"properties":["name","activeBuildConfiguration"]}'
```

### 在 Codex 中使用 CCS MCP（可选）

[项目级 ccs-debug Skill](.agents/skills/ccs-debug/SKILL.md) 让 Codex 根据任务调用同一套 CLI。可直接说“查看当前 CCS 工程和活动调试会话”，也可用 `$ccs-debug` 显式指定。无需在 Codex 的用户级或项目级配置中注册 CCS 服务。加载 Skill 本身不会启动代理。

## 许可证

[Apache License 2.0](LICENSE)
