---
name: ccs-debug
description: 在 PECtrl_Platform 中需要访问 TI Code Composer Studio（CCS、CCStudio IDE）时，按需调用项目 CLI。适用于查询工程和编译器、构建 CCS 工程、查看 C2000 调试会话、断点、变量、寄存器和内存，以及访问 TI 串口或 SysConfig（.syscfg）。纯代码讨论、PC 测试和不依赖 IDE 的离线编译无需调用。
---

# CCS 按需调试

在项目根目录用 PowerShell 7.2+ 调用 [scripts/ccs.ps1](scripts/ccs.ps1)。只调用所需角色，优先用下表快捷命令。无需在 Codex 注册 MCP 或预热四个代理。

- 首次配置或切换 CCS 版本时运行 [scripts/init.ps1](scripts/init.ps1)。它校验安装，只把安装目录写到本 Skill 的 `local/config.json`。有多个版本时可传 `-CcsRoot`。
- 普通查询直接调用 CLI。缺少本机配置时会自动发现安装，无需为只读请求写文件。工作区默认取本 Skill 所属项目的根目录。仅在用户指定其他工作区时传 `-Workspace`。

| 用户要做的事 | 入口 | 相关工具示例 |
|---|---|---|
| 查看 CCS 工程、配置或编译器，导入或构建工程 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 project list` | `getProjectDescriptors`、`getCompilers`、`buildProject` |
| 查询调试会话、内核、断点、变量和寄存器 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 debug sessions` | `listCores`、`getBreakpoints`、`getVariables`、`readRegister` |
| 查看 TI 串口或处理串口收发 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 serial list` | `listSerialPorts`、`readFromSerial`、`writeToSerial` |
| 查找工作区 .syscfg 文件，检查模块和配置 | `./.agents/skills/ccs-debug/scripts/ccs.ps1 sysconfig list` | `openFile`、`listModules`、`getErrorsAndWarnings` |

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
