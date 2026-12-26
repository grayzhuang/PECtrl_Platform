---
name: pectrl-dev
description: 统筹 PECtrl_Platform 的跨阶段开发、验证和中断恢复。用于从修改到 PC 或模型回归、组合检查工程与产物、重建并核验 F28335 RAM、对照仿真与实测、判断失败后从哪里继续。仅指定一个阶段时直接使用对应 Skill。
---

# PECtrl 开发流程

从本目录向上三级定位平台根，遵循 [AGENTS.md](../../../AGENTS.md)。由当前 Agent 按需读取下表的同级 `SKILL.md`，使用其中的实际入口并核实返回结果。单一目标可直接进入对应阶段。

## 明确本轮交付

1. 确定目标、配置、工况和停止位置。只要方案就只列路径。只问现状就读取已有证据。只要求诊断时定位首个异常，保留现场。明确要求实施时直接完成范围内的步骤及验证。
2. 核对检出根、`git rev-parse --short HEAD`、`git status -sb` 和相关差异，包含未跟踪的输入。按需记录工具链、工程与模型路径、Motor ID、参数来源和输出目录。分析历史记录时，另记采集时的版本。
3. 只补查影响目标的前提。一次工具调用可能已完成多个阶段，先核实已覆盖的工作。遇到“调试”先按证据来源选择仿真或实机分支。仍有歧义且会改变操作范围时再问。阶段切换不扩大修改或设备操作权限。

## 从用户目标选择入口

| 目标 | 读取并执行 | 交付边界 |
|---|---|---|
| 工具可用性、换机或 SDK 切换 | [pectrl-env](../pectrl-env/SKILL.md) | 区分 `check`、`diagnose` 与已授权的 `setup`、`repair`。只查 PC 不启动 MATLAB 或 CCS。只要求配置时回读后停止。 |
| 审阅接口、定位调用方、修改控制或模型 | [pectrl-edit](../pectrl-edit/SKILL.md) | 审阅保持只读。实施前核对设计批准范围和判据，按受影响的目标选择验证。 |
| 能否直接编译、源文件归属、模型或工程装配 | [pectrl-project](../pectrl-project/SKILL.md) | 先 `check`，区分 `Issues`、`Review`、`Pending`。仅配置时按需 `configure`。已有 C 文件内部修改通常复用原工程。 |
| 核对旧产物、编译、链接或 PC 测试 | [pectrl-build](../pectrl-build/SKILL.md) | 旧产物用 `check`。仅编译 PC 程序用 `PC`，运行 PC 测试用 `Regression`。仿真依赖用 `Simulink`。离线对象用 `C28x`，`Probe` 已含对象编译和探针链接，无需 IDE。 |
| 模型、虚拟 F28335、同输入 PC 回放 | [pectrl-mbd-debug](../pectrl-mbd-debug/SKILL.md) | 按已有记录、重新回放、单工况、完整回归选 `inspect`、`replay`、`run`、`regression`。模型结果始终标为仿真。 |
| 板端历史记录、实测波形、已授权的在线观测 | [pectrl-hw-debug](../pectrl-hw-debug/SKILL.md) | 历史数据直接离线分析。在线查询限已授权范围和已确认的会话、内核及符号，保持设备状态。 |
| 只查 CCS 工程或会话，或其他阶段需要 IDE | [ccs-debug](../ccs-debug/SKILL.md) | 所有 IDE 操作复用该入口。仅查会话用 `debug sessions`，区分成功返回空列表与查询失败。 |

## 组合时避免漏项和重复执行

### 通用 C 与 PC

审阅 PI 用 edit 的 [impact.py](../pectrl-edit/scripts/impact.py)，检查源文件归属用 project 的 [inspect.ps1](../pectrl-project/scripts/inspect.ps1) 加 `-Target PC -Source A03_ControlLib/PI_Reg.c`。若还要核对已有 PC 产物，用 build 的 [build.ps1](../pectrl-build/scripts/build.ps1) 加 `-Target PC -Mode check`。要求修复和回归时按原判据复现、修改、复验，`Regression` 入口已含配置和编译。共享 PI 另含四轴和整机隔离用例，仅选 PI 标签会漏测。

### 四轴电流环与整机回归

1. edit 核对积分提交与故障出口，env 和 project 按需确认主机依赖、模型来源、未保存状态与电机快照。
2. 加载模型会触发主机构建，完整回归由 mbd-debug 的 `regression` 执行一次。[TestPeDrive](../../../A06_Simulation/Simulink/TestPeDrive.m) 先加载模型、检查结构，再调用 [TestPc.ps1](../../../A09_Tools/TestPc.ps1)。不要预跑。若在 PC 步骤前受阻且用户也要求 PC 回归，确认没有并发写入后单独完成该项。
3. 核对实际完成的 PC 测试、平均桥、开关桥、虚拟采集、回放及 `raw_default` 波形，保留本轮日志、结果目录和未完成工况。

### PeDtpF28335 / RAM

1. 中断后优先查原任务。核对其终态、工程、基线和构建类型。原任务若已完成所要求的重建，直接核验该轮产物。增量成功不能证明完整重建。
2. 需要新构建时，env 和 project 核对变量、SDK、原生工程、源清单和配置。build 经 ccs-debug 查会话。查询失败、相关会话存在或归属不明时不提交。
3. 普通 `submit` 自带预检，固定 `reloadProgram=false`。完整重建先核实接口能力。需要 IDE 的 Re-build Project(s) 时先做 `preflight`，另记此次重建的 UTC 起点和日志。
4. 核实同轮编译、链接和 [ram.ps1](../pectrl-build/scripts/ram.ps1) 的映像检查结果后停止。使用 `-Mode check -SinceUtc` 并传入实际重建起点。仅查已有映像时直接 `-Mode check`。禁止下载当前 RAM 示例和离线探针，不连接或运行设备。

### 实机校零与模型对照

先由 hw-debug 核实板卡、固件、通道、校零计数和拒绝原因。按共同触发点对齐波形。缺少独立电流测量时，无法确认实际无流。要求复现且具备原始帧、初态、参数和时序时再由 mbd-debug 回放。分列实测现象、模型或 PC 结果和不能对齐的条件。

## 失败后从哪里继续

| 现场证据 | 恢复方式 |
|---|---|
| 缺工具、路径冲突、源文件漏编 | 分别回 env 或 project。服务不可达时保留磁盘检查结果。查询不自动转为安装、改配置或重新导入。 |
| `PE:Shadow`、`PE:Busy`、`PE:Unsaved` | 由 project 核对桌面会话、模型位置与运行状态，不代为保存或关闭。独立 MATLAB 进程仍共用构建目录。只验证磁盘版时可用包含待测改动且不带旧 `Build` 的独立副本。若目标包含未保存内容，取得该版本后再继续。 |
| `PE:Snapshot` 或 Motor ID 变化 | 核对同一检出、主机导出器与参数目录。经授权补建受影响依赖，按同一 Motor ID 复核后重新初始化。 |
| CCS 返回任务号、超时、回复丢失或映像过旧 | 保留原 `TaskId`、`SubmittedUtc` 和日志，不能用轮询结果覆盖。收到任务号用 `wait` 跟踪原任务。终态不明时核实 IDE 和原日志，不重复提交。映像过旧时仅报告结构检查，先核实输入和产物归属。 |
| 同输入回放不一致 | mbd-debug 保留首个差异及相邻事件，排除版本、参数、时序和接线问题。确定实现原因且获准修改后回 edit，沿原条件复验。 |

只暂停依赖异常的步骤，继续独立且已授权的分支。缺少阶段入口时按 [README](../../../README.md) 核对已有工具，说明替代路径与未覆盖项，仍遵守 CCS 访问约定。

## 交接与报告

同一会话按目标维护基线、已执行入口及关键参数、返回值、日志或产物、首个异常与剩余检查。跨会话先复核变化的输入、模型和会话。`NewerInputs` 仅筛查时间，旧日志或文件齐全不能证明本轮已验证。若交接时源码变动，回 project 判断受影响目标，只复用基线一致且证据充分的结果。

逐项报告 **通过**（本轮满足判据）、**失败**（有明确首错或偏差）、**受阻**（缺前提或授权）、**待核实**（任务终态或产物来源未知）、**跳过**（不适用或同轮已覆盖，注明依据）。说明恢复条件和接续阶段。分开报告配置、编译、链接、测试、仿真和实测中与请求有关的结论。
