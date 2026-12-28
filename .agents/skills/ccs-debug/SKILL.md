---
name: ccs-debug
description: 在 PECtrl_Platform 中访问 TI Code Composer Studio（CCS）。用于查询或构建工程，排查 XDS100v3 与 JTAG 连接，按授权用 Project-less Debug 连接 C28xx，核对会话、日志、断点、变量、寄存器和内存，或访问 TI 串口和 SysConfig。纯离线编译与 PC 测试无需调用。
---

# CCS 按需调试

在项目根目录用 PowerShell 7.2+ 调用 [scripts/ccs.ps1](scripts/ccs.ps1)。只调用所需角色，优先用下表快捷命令。无需在 Codex 注册 MCP 或预热四个代理。

- 首次配置或切换 CCS 版本时运行 [scripts/init.ps1](scripts/init.ps1)。它校验安装，只把安装目录写到本 Skill 的 `local/config.json`。有多个版本时可传 `-CcsRoot`。
- 普通查询直接调用 CLI。缺少本机配置时会自动发现安装，无需为只读请求写文件。工作区默认取本 Skill 所属项目的根目录。仅在用户指定其他工作区时传 `-Workspace`。

| 用户要做的事 | 入口 | 相关工具示例 |
|---|---|---|
| 查看 CCS 工程、配置或编译器，导入或构建工程 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 project list` | `getProjectDescriptors`、`getCompilers`、`buildProject` |
| 查询调试会话、内核、断点、变量和寄存器 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 debug sessions` | `listCores`、`getBreakpoints`、`getVariables`、`readRegister` |
| 读取 F28335 项目变量 | [按场景选择变量读取方式](../pectrl-hw-debug/SKILL.md#选择变量读取方式) | 分散标量优先 TI Scripting `named`，核对存储字用 `memory`，指定帧用 MCP `read` |
| 运行中观测 F28335 静态变量 | [核对 Polite 实时访问](references/jtag.md#确认-polite-实时访问)和[运行中只读](../pectrl-hw-debug/SKILL.md#运行中只读变量) | `polite` 只查设置和状态，`running` 要求 CPU 已在运行，均不改变运行状态 |
| 多次独立查询同一暂停内核，每次立即交付结果 | [复用 TI Scripting 客户端](../pectrl-hw-debug/SKILL.md#复用-ti-scripting-客户端) | 在同一 PowerShell 会话中一次附加，逐次传 `-Client`，最后关闭客户端 |
| 读取连续缓冲区或批量查询栈帧、目标信息 | [按地址读取连续内存](references/jtag.md#按地址读取连续内存)或[复用调试代理](references/jtag.md#复用调试代理) | 已暂停内核上按区间回读 RAM，混合查询用 MCP `debug batch` |
| 查看 TI 串口或处理串口收发 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 serial list` | `listSerialPorts`、`readFromSerial`、`writeToSerial` |
| 查找工作区 .syscfg 文件，检查模块和配置 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 sysconfig list` | `openFile`、`listModules`、`getErrorsAndWarnings` |

## 连接和排障

- 复用现有会话。MCP 按 `debug sessions` → `listCores` → `getTargetState` 核对工作区、内核和运行状态。用 TI Scripting 或遇到 MCP 内核查询溢出时，按[保留现有调试会话](references/jtag.md#保留现有调试会话)核实实例及当前运行状态。读日志、遇到超时、锁屏或需要重新连接时，查[实机连接和 JTAG 排障](references/jtag.md)。
- 只连接 F28335 时用目标配置启动 Project-less Debug。连接前分别核对自动连接、暂停、复位和 GEL 回调。已连接就保留现场。确认内核状态后，板端信号和故障交给 [pectrl-hw-debug](../pectrl-hw-debug/SKILL.md)。

## 调用与核对

需要其他操作时，用对应角色的 `tools` 查找工具，`tools 工具名` 查看当前参数定义，再用 `call 工具名 -Json` 传入 JSON 对象。只查询工程名称和活动配置的示例见下。

```powershell
./.agents/skills/ccs-debug/scripts/ccs.ps1 project tools getProjectDescriptors
./.agents/skills/ccs-debug/scripts/ccs.ps1 project call getProjectDescriptors -Json '{"properties":["name","activeBuildConfiguration"]}'
```

- 命令能力以所选工作区当前返回的工具定义为准。产品、板卡和下载限制查[工程说明](../../../README.md#构建-f28335-双三相-ccs-工程)。工具可用不代表获得了设备操作授权。
- 以实时查询结果选择目标。多个会话或内核时明确指定 `sessionId`、`coreId`。SysConfig 工具作用于当前选中的文件，调用前核对 `selected`。串口列表默认只显示 TI 端口，查询全部端口时给 `serial list` 传 `-Json '{"disableTIFiltering":true}'`。
- 仅构建时核对工程和活动配置，确认该工程无活动调试会话，设置 `reloadProgram=false`。构建可用 `-TimeoutSec 270`。返回 `taskId` 时用同一角色的 `waitForResult` 查询进度，超时先核实操作结果，避免重复执行。
- 只读查询不主动连接设备、打开串口、暂停或结束调试。涉及复位、运行控制、写寄存器或内存、串口发送、程序下载等操作，先核对用户授权、目标和安全条件。本项目的 F28335 示例 RAM 映像和[离线链接探针](../../../A07_Tests/Target/F28335/Test_DTP_Link.c) 仅用于离线验证，禁止下载到设备。
- 命令成功时按 JSON 报告结果。`[]` 表示当前无条目。失败时说明具体错误，检查 CCS 是否打开本仓库根目录、是否启用工作区 AI 服务和安装目录是否匹配，见 [CLI 配置](../../../README.md#cli-按需调用推荐)。不要把失败解释为列表为空或沿用历史结果。
