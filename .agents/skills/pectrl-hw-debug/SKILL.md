---
name: pectrl-hw-debug
description: 排查 PECtrl_Platform 的实机故障、F28335 采集和校零问题。读取已有板端日志、CCS 变量记录和示波器波形，定位首个可见异常，按授权通过 ccs-debug 核对现有会话、内核及目标标量。虚拟采集和 Simulink 回放用 pectrl-mbd-debug，构建和映像检查用 pectrl-build。
---

# PECtrl 实机调试

从 Skill 目录向上三级定位平台根。先分清已有记录、在线观测和执行操作。按证据选择入口，单独分析历史记录时直接开始，无需启动 CCS、编译、连接设备或改变运行状态。

## 确认本次对象

- 核对板卡与接线版本、固件或构建标识、参数版本、电机、工况、采集来源、触发沿及操作范围。保留原件，记录文件哈希与通道换算。缺少身份信息可分析记录本身，结论限定在该文件。当前检出的提交号和本地映像时间不能证明板内运行版本。
- 根据[工程说明](../../../A08_Doc/Architecture.md#输出与验证边界)，当前 `PeDtpF28335 / RAM` 示例固定禁用，功率引脚隔离。该映像和[离线探针](../../../A07_Tests/Target/F28335/Test_DTP_Link.c)均禁止下载到设备。仅检查构建、符号和映像时使用 [pectrl-build](../pectrl-build/SKILL.md) 的 `check`。
- 本 Skill 的脚本不主动连接目标板，不执行启动、暂停、复位、写入、下载、解除保护或打开串口等操作。对其他真实目标，只有用户明确授权且目标、现场安全条件均明确时才处理对应操作。授权观察某个量不包含改变设备状态。条件不清时继续做已有资料分析，只暂停依赖该操作的步骤。
- 评价 PWM 中断时间时核对板内固件、编译选项、`PE_UNIT_TEST` 和 `PE_INTEGRATION_TEST` 的实际配置、计时起止点及工况。含测试观察的计时仅作定位，单独列出。正式性能结论限于确认两项开关均关闭的目标实测。版本或配置不明时保留原测量并注明限制。

## 已有板端记录

在平台根用 PowerShell 7.2+ 和 Python 3.9+ 标准库。先查看文件及表头，具体字段、时间基准和波形对齐见[记录分析](references/records.md)。下例的变量取自实际试验，缺项留空或省略。`--source board` 只用于来源已确认为板端的记录。

```powershell
$hw = './.agents/skills/pectrl-hw-debug/scripts'
python -B "$hw/trace.py" $record
python -B "$hw/trace.py" $record --source board --board $board --firmware $firmware --run $runId
```

1. [trace.py](scripts/trace.py) 按原始文件顺序返回 `first`、`last`，可用 `--event` 另选一拍。核对 `fields`、`missing_identity`、`missing_zero_fields` 和 `first_discontinuities`。`first_evidence_line` 是文件行号。`first.row.event` 是事件号。前后行可能有丢拍。开头已有锁存故障、非零累计计数或记录不连续时，标明首因和发生时刻尚未确定。
2. 按[目标状态](../../../A00_Products/DTP/F28335/F28335_Target.h)和[板端实现](../../../A00_Products/DTP/F28335/F28335_Target.c)核对同一时刻的输入、故障和输出。字段解码使用当前检出。版本不一致时先核对原固件的头文件，保留原始数值。工具只识别已映射的证据，未找到告警不能判定设备正常。
3. 校零未完成时先看计数和原因，再看末拍提交。`count` 未满且无拒绝记录时补查进入 Calib 的时间、有效样本和记录长度。`reason` 非零时逐位解释，`bad_channels` 给出受影响的电流通道。`pending` 是待复核候选，`ready` 表示工作组已提交。检查出口跳闸、软件禁止、状态和下一拍实际使用的偏置。即使 `ready` 成立，确认实际无流仍需独立电流测量。
4. 位置异常核对 `target.rdc.fault`、`latched`、`bad_event`、`bad_us`、`bad_word`、`bad_delta` 和 `bad_reason`，区分当前故障、锁存和最近异常。丢采集核对 `raw.adc_ready`、有效掩码和 `target.adc_misses`。[校零、旋变与保护说明](../../../A08_Doc/Architecture.md#采集和保护)给出信号和边界。
5. PWM 按[中断顺序](../../../A01_BSW/Drivers/F28335/F28335_Main.c)核对 `target.status`、`target.rte.pwm.inhibited`、比较值、出口 `target.trip_phases` 与故障。分别说明软件请求、内部禁止回读、外设状态、引脚或门极实测和电流响应。单凭软件许可、比较值或内部强制低均不能确认实际功率输出、关断或装载时刻。

## 已授权的在线观测

[observe.ps1](scripts/observe.ps1) 仅使用 [ccs-debug](../ccs-debug/SKILL.md) 的 `debug` 角色。每行是独立查询，按需逐步执行。`$sid`、`$core` 和 `$frame` 来自当次查询，禁止把未取得的编号填为零。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
& $observe -Mode sessions
& $observe -Mode cores -SessionId $sid
& $observe -Mode info -SessionId $sid -CoreId $core
& $observe -Mode state -SessionId $sid -CoreId $core
```

- 先看 `Result`。成功返回空数组仅说明当前 CCS 工作区没有可见会话。调用失败或响应未知要保留原错误，核对工作区和服务，不能报告为零会话。需要时由 [pectrl-env](../pectrl-env/SKILL.md) 诊断安装，由 [pectrl-project](../pectrl-project/SKILL.md) 核对工程归属。
- 核对板卡、工程、会话、内核、运行状态、固件与已加载符号的一致性。现有会话无法确认身份时停止目标读取。只有获准读取且内核已经暂停、栈帧及符号可确认时，才执行下列查询。运行中不自动暂停或设置断点。
- `target` 和 `raw` 是 `F28335_Main.c` 的文件静态变量。先核实所选帧能解析对应符号。`getVariables` 默认只返回顶层局部量。`evaluate` 也接受写表达式，因此脚本只传固定清单中的单个标量，禁止拼接或转发任意表达式。符号缺失、优化不可见或帧已失效时报告未读到。不要猜测地址或通过重新加载程序补齐。

```powershell
& $observe -Mode frames -SessionId $sid -CoreId $core
& $observe -Mode read -SessionId $sid -CoreId $core -FrameId $frame -Field target.zero.reason
```

`StartedUtc`、`FinishedUtc` 是主机查询时间。分次读取要分别标记来源和状态，不能拼成同拍快照。只有同一快照或共同触发证据才能用于严格时序判断。

## 交付

给出板卡、固件、工况、记录来源和复现命令，列明最早可见异常、上一条有效记录、命中的判据、尚缺测量和可验证范围。无共同触发时分别报告波形和日志。需要复现且用户要求时，将原始输入、参数、初始状态和时序交给 [pectrl-mbd-debug](../pectrl-mbd-debug/SKILL.md)，分别报告实测和回放。模型的 `F28335` 虚拟采集结果始终标为仿真。
