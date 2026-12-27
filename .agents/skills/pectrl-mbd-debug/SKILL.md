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
- [PeDualHarness](../../../A06_Simulation/Simulink/PeDualHarness.slx) 的 `Controller/PWM ISR` 中仅有一个控制 C Caller，调用 `pe_sim_pwm_isr`。直接观察现有 `out` 时用 `[D,E] = PeDriveDiag(out)`。沿只读观测口定位，保留 ISR 调用次序。

## 按集成测试设计取数

- 保留单一 `pe_sim_pwm_isr` 调用。依次读取正式输出、调用者状态、`Diag` 与 `Event`，最后才用已批准并实际编入的 IT 观察点。观察只取数，不拆分 C Caller、不重调算法或重复提交，不为一次调试扩充正式总线。
- 在相同输入、参数和初态下对齐实例、事件、轴或桥与采样时刻。区分本拍候选、拍末提交和下一拍读取。需要专用观察时标明配置，正式闭环回归使用两项测试开关均关闭的版本。涉及观察改动时比较两版控制输出、状态和故障序列。
- 现有记录不能区分原因时，说明缺少的量、有效时点及替代信号的局限，交给 [pectrl-edit](../pectrl-edit/SKILL.md#逐函数核对测试入口) 核对设计。缺项不妨碍其他独立判据的验证。

## 选工况与输入

- `run` 默认电机 1、`F28335`、`Switching`，保留冷启动、校零和原始码转换。`Ideal` 默认 `Average`，用于工程量对照。两者可选电机 1 或 2 及两种桥模式。开关模式每周期 400 个子步，F28335 和 Ideal 预设死区分别为 2 μs 和 1 μs。
- `speed` 用电机 1、Ideal 平均桥，给定 50 r/min，40 拍。预期 `EVENT` 9、19、29 实调速度环，20 取用来源 19，31 发生出口跳闸。`adcMissAt`、`rdcTimeoutAt`、`rdcFaultAt`、`badZeroAt`、`exitTripAt` 用电机 1、原始码平均桥，注入拍分别为 2240、2240、2240、1220、2200。对照[复现与判据](../../../A08_Doc/DualThreePhase.md#复现与判据)区分预设故障和异常。
- 不在预设中的条件先查 `TestPeDrive` 对应工况。需要自定义激励时按其 `driveCase` 临时设置 `plant`、`motorId` 和重新生成的 `PeDriveStimulus(p)`，保存 `p,u,y,D,E`，再用 `replay`。保留平均与开关的参数差异，不把平均桥观察外推到开关死区。

### 仅用 PC 回放

已有从冷启动开始的 14 列空白分隔输入时，可直接用 [replay.ps1](scripts/replay.ps1)，无需 MATLAB。下例仅适用于上述速度工况。`$txt` 为原始输入，`$newCsv` 须指向新文件，后缀为 `.isr.csv`。默认使用 `Build/pc/Release`，指定 `-Target Simulink` 使用模型主机程序。

```powershell
& './.agents/skills/pectrl-mbd-debug/scripts/replay.ps1' -Samples $txt -Options '1 --isr 1 0 31' -Output $newCsv
```

- 按[输入列定义](../../../A06_Simulation/PC/Drive_Replay.h)和[程序参数](../../../A00_Products/PC/Replay_Main.c)核对原始帧。`--isr` 前是电机序号，之后依次为 `speedMode boardTiming exitTripAt`。`--raw` 在这三个参数后追加`adcMissAt rdcTimeoutAt rdcFaultAt badZeroAt` 和四个 `adcCal` 值。优先从原始 `p` 取值，缺少条件时不要猜。
- 原始码工况由主机用物理采样构造虚拟 ADC 和旋变帧。单独标明实测输入、仿真输入、仿真输出和 PC 输出。实测记录的解码、目标板时序、保护与下载由实机调试处理。本 Skill 不连接设备。

## 定位首个差异

1. [对比脚本](scripts/pe_mbd_trace.m) 按[当前 C 目录](../../../A06_Simulation/Simulink/PeDriveCatalog.m)核对表名、类型和连续的零基 `EVENT`。原始码工况的 `SAMPLE` 从有效采集开始计数。先排除版本错配、漏拍、错位和无效数值。`.isr.csv` 无表头，依次为 19 列 `control`、77 列 `Diag`、80 列 `Event`。普通 `.csv` 可能是具名观测表或直接 RTE 回放。`adc/mode*.mat` 只比较 157 列观测量。
2. 按 `TestPeDrive.checkReplay`，`control` 第 7、16～18 列和全部事件量要求完全相等，其他列绝对误差达到 `1e-6` 即失配。`DIFF` 打印最早事件和该拍首个不同字段，随后返回失败。`first_fault` 单独报告首次非零故障。用 `-Event` 查看指定拍和相邻拍的四轴量。首拍没有前一拍时说明初态。
3. 首先查 `MODE`、`FAULTS`、`LOOP_CALLED`。速度给定再核对 `SPEED_DUE/CALLED/UPDATED/VALID`、`SPEED_FBK` 与上拍 `SPEED_NOW`，在 `CMD_VALID` 时追溯 `CMD_EVENT`、`TORQUE_ORIGIN`、`TORQUE_HOLD` 和 `TORQUE_READ`。
4. 同轴对照 `MD/MQ/DD/DQ` 的 `I_REF_*`、`I_FBK_*`、`U_RAW_*`、`U_FF_*`、`U_CMD_*`。结合 `LIMIT_MASK`、`MOD_LIMITING`、`INTEGRATED` 比较 `INT_OLD_*`、`INT_CAND_*`、`INT_STATE_*` 和下一拍初值。候选值与拍末不同可能符合未提交条件。
5. 查 `REQUEST`、`TRIP_EXIT`、`control(:,7)`、`CMP_*` 和 `LOAD_ID/LOAD_US`，再核对开关波形 `pwm` 与实际采样点 `phase`。当前 [Event 端口](../../../A06_Simulation/PC/PC_PWM_ISR.h) 没有 `WRITTEN`、`ACCEPTED`，不得据请求或计划装载号断言已经写入和受理。回放一致而闭环偏离时，继续检查 ADC 原码、校零、位置、采样时刻、门极与[物理电路](../../../A08_Doc/DualThreePhase.md#simscape-electrical-物理电路)。

报告复现命令、版本、输入来源、工况和结果路径。把首个异常及上一拍的预期、仿真值、PC 值和单位并列，标明预期依据。分开报告单工况观察、记录间一致性、本轮同输入回放和独立断言。没有独立判据时保留未验证项。仅默认原始码工况用最后 100 拍的交轴电流和转矩均值对照 2 A 与 1.2 N·m，绝对误差分别应小于 0.05 A 和 0.05 N·m。
