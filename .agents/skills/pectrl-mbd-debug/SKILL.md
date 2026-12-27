---
name: pectrl-mbd-debug
description: 调试 PECtrl_Platform 的双三相 PMSM 模型、虚拟 F28335 采集与 PC 同输入回放。用于检查 PeDualHarness 的历史记录，复现 Simulink 或 Simscape 工况，按 EVENT 定位速度环、四轴 PI、ADC、旋变、PWM 许可和门极波形的首个差异，或执行 TestPeDrive 回归。仅编译用 pectrl-build，目标板和实测记录走实机调试。
---

# PECtrl MBD 调试

先确认要分析的模型、C 版本、Motor ID、桥模式、激励、故障注入和预期来源。记录 `git rev-parse --short HEAD` 与相关工作区改动。已有数据注明采集版本和文件来源，无法确认时保留这个限制。仅授权分析时只读现有记录，到诊断结论为止。

## 按任务选择入口

在平台根目录用 PowerShell 7.2+ 运行 [mbd.ps1](scripts/mbd.ps1)。它使用独立 MATLAB 批处理进程，默认取 PATH 中第一套 MATLAB，可用 `-MatlabExe` 指定已核实的安装。以下各行按需选用，`$mat` 和 `$csv` 指本次工况的 MAT 和 ISR 回放文件。

```powershell
$mbd = './.agents/skills/pectrl-mbd-debug/scripts/mbd.ps1'
& $mbd -Record $mat -Event 19
& $mbd -Mode inspect -Record $mat -Reference $csv
& $mbd -Mode replay -Record $mat
& $mbd -Mode run -Case speed -Event 31
& $mbd -Mode run -Case Ideal -MotorId 2 -Bridge Average
& $mbd -Mode run -Case adcMissAt -Event 2240
& $mbd -Mode run -Case F28335 -Bridge Switching
& $mbd -Mode regression
```

| 模式 | 操作和结论范围 |
|---|---|
| `inspect`（默认） | 只读可信的单工况 MAT。优先比较明确指定的 `.isr.csv`，否则查同目录同名文件。缺少回放时返回 `NOT_RUN`。不会打开工程、仿真、构建或运行 PC 程序。 |
| `replay` | 用 MAT 的 `p`、`u` 和本次检出的现有 Simulink 主机程序重新回放，输出到 `Build/Simulink` 的新目录。固定历史输入，观察当前 C 的行为。缺少 `u` 时需要原始输入文件。 |
| `run` | 用 [单工况脚本](scripts/pe_mbd_debug.m) 打开工程，以 `Simulink.SimulationInput` 临时覆盖模型工作区和桥设置，保存本次 MAT、输入和回放，再比较。只用于复现和定位。 |
| `regression` | 在干净会话运行 [TestPeDrive](../../../A06_Simulation/Simulink/TestPeDrive.m)，含 PC 回归、模型结构、平均桥、开关桥、虚拟采集和独立断言。核对本轮 `PeDualHarness PASS`、退出状态、各工况和结果目录。失败时保留首错、最后完成的工况与已有记录。 |

- 需要新仿真时，复用 [pectrl-env](../pectrl-env/SKILL.md) 与 [pectrl-project](../pectrl-project/SKILL.md) 的主机工具、MEX、模型路径和工程检查。工程加载由 [InitPeDriveHost](../../../A06_Simulation/Simulink/InitPeDriveHost.m) 构建依赖，[InitPeDrive](../../../A06_Simulation/Simulink/InitPeDrive.m) 校验电机快照。完整回归已执行 `TestPc.ps1`，不要预跑。单独缺主机或 PC 程序且获准构建时，交给 [pectrl-build](../pectrl-build/SKILL.md) 的 `Simulink` 或 `PC`。
- 保护已打开的模型、未保存工作与已有结果。独立 MATLAB 进程仍会共用检出中的固定构建目录。存在并发写入、已加载的旧库或需要重建取证时，使用包含待测改动且不带旧 `Build` 的独立副本。不要自动关闭、保存、重建固定模型或清空共享缓存。
- 先按[实际接入边界](../../../A08_Doc/Architecture.md#每拍调用关系)核对模型与控制入口。从现有输出取数可用 `[D,E] = PeDriveDiag(out)`。

## 按集成测试设计取数

- 保持实际调度。依次读取正式输出、调用者状态、`Diag` 与 `Event`，最后才用已批准并实际编入的 IT 观察点。观察只取数，不拆分 C Caller、不重调算法或重复提交，不为一次调试扩充正式总线。
- 在相同输入、参数和初态下对齐实例、事件、轴或桥与采样时刻。区分本拍候选、拍末提交和下一拍读取。需要专用观察时标明配置，正式闭环回归使用两项测试开关均关闭的版本。涉及观察改动时比较两版控制输出、状态和故障序列。
- 现有记录不能区分原因时，说明缺少的量、有效时点及替代信号的局限，交给 [pectrl-edit](../pectrl-edit/SKILL.md#逐函数核对测试入口) 核对设计。缺项不妨碍其他独立判据的验证。

- 涉及状态时核对模型记忆和实例布局。按对应契约区分反馈取值、保持、提交、失效和重启时点。原 MBD 与当前产品的取样时点分别验证。

## 选工况与输入

- 按[复现与判据](../../../A08_Doc/DualThreePhase.md#复现与判据)及 [TestPeDrive](../../../A06_Simulation/Simulink/TestPeDrive.m) 核电机、桥模式、速度调度、注入事件和期望。预设参数见 [pe_mbd_debug.m](scripts/pe_mbd_debug.m)。不把平均桥结论外推到开关死区。
- 自定义激励按对应工况重新生成输入，保存参数、输入、输出及诊断和事件。

### 仅用 PC 回放

已有冷启动原始输入时可用 [replay.ps1](scripts/replay.ps1)。下例只适用于当前 speed 预设。输出须用新的 `.isr.csv` 文件。默认 PC，模型主机用 `-Target Simulink`。

```powershell
& './.agents/skills/pectrl-mbd-debug/scripts/replay.ps1' -Samples $txt -Options '1 --isr 1 0 31' -Output $newCsv
```

- 依据[输入定义](../../../A06_Simulation/PC/Drive_Replay.h)和[程序参数](../../../A00_Products/PC/Replay_Main.c)从原始工况还原选项，确认转换和时标只计一次。
- 原始码工况由主机用物理采样构造虚拟 ADC 和旋变帧。单独标明实测输入、仿真输入、仿真输出和 PC 输出。实测记录的解码、目标板时序、保护与下载由实机调试处理。本 Skill 不连接设备。

## 定位首个差异

1. [对比脚本](scripts/pe_mbd_trace.m) 按[当前 C 目录](../../../A06_Simulation/Simulink/PeDriveCatalog.m)核表结构与零基 EVENT。先排除版本错配、漏拍和非有限值。无 control 的记录仅核诊断和事件。普通 CSV 不可冒充 ISR 回放。
2. 按[回放比较](../../../A06_Simulation/Simulink/PeDriveReplayDiff.m)核精确字段和容差。DIFF 取首个失配，首次非零故障单列。用 `-Event` 对照相邻拍或初态。
3. 先核模式、故障与实际调用，再对齐给定来源、保持和反馈版本。按轴比较参考、实测、限幅、原值、积分候选、提交与下一拍初值。
4. 追踪请求、出口跳闸、装载事件和实际采样点。核[观测口](../../../A06_Simulation/PC/PC_PWM_ISR.h)能证明什么，不能由请求推断实际写入。回放一致而闭环偏离时查采集、校零、位置、门极和物理电路。

报告复现命令、版本、输入来源、工况和结果路径。把首个异常及上一拍的预期、仿真值、PC 值和单位并列，标明预期依据。分开报告单工况观察、记录间一致性、本轮同输入回放和独立断言。没有独立判据时保留未验证项。
