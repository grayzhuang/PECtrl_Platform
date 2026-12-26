---
name: pectrl-env
description: 检查、初始化或修复 PECtrl_Platform 的 PC、MATLAB/Simulink、C28x 和 CCS 开发环境。适用于首次配置、换机、移动仓库、切换 CCS 或 SDK、自动匹配 C2000_CGT_ROOT、排查 MATLAB 会话查询失败、配置 PE_ROOT 和 C2000WARE_ROOT。单纯构建或查询调试会话时用对应工程入口。
---

# PECtrl 环境配置

从本 Skill 所在目录向上三级定位平台根目录，在该目录使用 PowerShell 7。按用户目标执行操作并复查结果。仅当任务涉及 CCS 时加载同级 [ccs-debug](../ccs-debug/SKILL.md)。

## 选择动作

- `check` 检查可用性。未指定动作时只读，未指定目标时分列 PC、Simulink、C28x 和 CCS。缺少一项工具不影响其他目标。
- `diagnose` 从首个报错反查实际使用的路径、变量来源和配置，指出失效的一层。不要用重装、删缓存或重新导入代替定位。
- `setup` 按用户指定目标实际初始化，补齐缺项并回读。已有可用配置原样保留。
- `repair` 修复已确认的错配，保留修改前的值和无关改动，以原失败条件复查。仅在选择会改变目标或影响其他使用者且现有信息无法判定时询问。

用户只要求配置时止于配置复查。不要顺带构建、下载程序、连接目标板或改变运行状态。系统级安装、全局环境变量和其他工程共用设置须在相应授权范围内处理。

## 按目标执行

| 目标 | 操作与判断 |
|---|---|
| PC | 对照 [TestPc.ps1](../../../A09_Tools/TestPc.ps1) 检查 CMake ≥ 3.20、同目录 CTest 和可用的 C 编译器。PATH 无 CMake 时按脚本用 VS Installer 的 `vswhere.exe` 查找。已有 `Build/pc/CMakeCache.txt` 时核对源目录、生成器和工具路径。只在当前调用中补足已确认的工具路径。 |
| Simulink | 按下文核实 MATLAB R2025b、Simulink、Simscape、Simscape Electrical 和选中的 MEX C 编译器。另查 [主机构建入口](../../../A09_Tools/BuildPeDrive.ps1) 需要的 VS 2022 x64 和 CMake。 |
| C28x 离线 | 按下文选择和核验 [TestC28x.ps1](../../../A09_Tools/TestC28x.ps1) 的编译器。仅链接探针时再检查运行库和显式的 `-C2000WareRoot`。离线检查无需启动 IDE。 |
| CCS | 按下文分别检查安装、工作区、原生工程和路径变量。仅配置 CCS 时不加载 MATLAB，不写 C28x 离线变量。 |

## 选择和配置 C28x 编译器

运行 [c28x.ps1](scripts/c28x.ps1)。优先使用 `-CompilerRoot`，否则依次查进程、当前用户和系统的 `C2000_CGT_ROOT`。若已有值失效，报告来源和冲突，避免自动覆盖。`check` 仅返回候选和各作用域的原值。`ProcessRoot` 为空时，当前终端直接运行离线脚本仍需传入 `-CompilerRoot`。

- 未指定目录且变量缺失时，从原生工程的 RAM 配置读取 `OPT_CODEGEN_VERSION`。检查范围包含 CCS 且工程服务可用时加 `-UseCcs`，通过 `ccs-debug` 匹配本次检出、活动配置和 `C2000:<版本>`。指定 IDE 时同时传 `-CcsRoot`。
- 纯离线或服务不可用时省略 `-UseCcs`，从 Windows 已登记的 CCS 安装中查找唯一同版本目录。分别报告 IDE 查询失败和离线结果。工程位置或版本有冲突时先诊断。候选不唯一或独立安装时用已确认的 `-CompilerRoot`。
- 脚本核实 `include` 和 `bin/cl2000.exe --compiler_revision`。核对 `MatchesRam`，区分离线可用和 RAM 版本匹配。不要按 IDE 版本或最新 CGT 推测路径。

```powershell
$c28x = './.agents/skills/pectrl-env/scripts/c28x.ps1'
& $c28x -Mode check
```

`c28x.ps1 -Mode setup` 默认只设置本次 PowerShell 进程。用户要求配置当前电脑时，按以下示例持久化到当前 Windows 用户。仅补缺，不改系统变量、PATH、CCS 工程或其他已配置的值。纯离线时去掉 `-UseCcs`。替换已有用户值仅用于获准的 `-Mode repair -CompilerRoot <已核实目录> -PersistUser`，记录原值。

```powershell
& $c28x -Mode setup -UseCcs -PersistUser
& $c28x -Mode check
```

比较 `UserRoot`、`ProcessRoot` 和实测版本。再从独立终端复查用户值。旧父进程启动的子进程可能继承旧环境，需区分持久化成功和当前进程已生效。需要在旧终端继续工作时，执行 `& $c28x -Mode setup` 或向离线脚本传 `-CompilerRoot`。

## 查询 MATLAB 与回退

1. 运行 `& './.agents/skills/pectrl-env/scripts/matlab.ps1' -QueryOnly`，把输出原样交给 MATLAB MCP 的 `evaluate_matlab_code`，不指定工程目录。查询不创建工作区变量。仅在授权打开工程时加载 [平台工程](../../../PECtrl_Platform.prj)，它可能触发构建。
2. MCP 未提供、无法附加或连接超时时，直接运行 [matlab.ps1](scripts/matlab.ps1)（去掉 `-QueryOnly`）。脚本按注册表和 PATH 定位 R2025b，使用 `-wait -sd <安装目录下的 bin> -batch` 在独立进程执行同一查询。指定安装时传 `-MatlabExe <matlab.exe 的完整路径>`。查询已返回的缺项按实报告，不能用另一会话掩盖。
3. 两种路径均核对 `release`、`arch`、`root`、`products`、`mexC`。对双三相示例确认 R2025b、win64、表中产品和 MSVC。`mexC` 为空表示尚未选定 C 编译器。批处理须退出码为零且有唯一 `PECTRL_ENV=` 结果。出现 `PrefdirNotWritable` 时按权限流程重试同一查询，保留用户偏好与 ACL。说明实际查询方式和失败原因，区分工具箱安装、许可证和仿真验证。

## 配置 CCS 和 PeDtpF28335 / RAM

### 发现与选择

使用 PowerShell 7.2+。用户指定安装时，给初始化与后续 CLI 传入相同的 `-CcsRoot`。安装选择顺序为显式参数、`CCS_ROOT`、现有本机配置、自动发现。

```powershell
$init = './.agents/skills/ccs-debug/scripts/init.ps1'
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
$installation = & $init -CheckOnly
$installation | Select-Object CcsRoot, Workspace, Roles
```

若环境变量或旧配置指错位置，给 `-CheckOnly` 显式传入已核实的 `-CcsRoot`。首次配置或切换安装时，在 `setup` 或 `repair` 中执行 `& $init -CcsRoot $installation.CcsRoot`，再次运行只读检查。它只保存 CCS 工具位置。工程变量还需单独处理。

按 [CCS 调用规则](../ccs-debug/SKILL.md) 用 `project tools` 核对接口，再按需查询。若工作区服务不可用，继续检查磁盘上的工程，单列 IDE 未核实项。

```powershell
& $ccs project tools
& $ccs project call getProjectDescriptors -Json '{"nameFilter":"/^PeDtpF28335$/","properties":["name","location","activeBuildConfiguration","toolVersion"]}'
& $ccs project call getCompilers
```

确认工程位于 `A00_Products/DTP/F28335/CCS`，配置为 `RAM`。排除旧同名副本。根据 `toolVersion` 匹配 C2000 编译器的实际位置，本工程基线为 CGT 22.6.1.LTS，可来自另一套 IDE。必要时查 `getToolFlags` 的 compiler 和 linker 原始选项。描述符、未展开的标志以及服务登记均不足以证明最终路径。

### 配置并复查工程变量

读取 [链接资源](../../../A00_Products/DTP/F28335/CCS/.project) 的 `variableList` 和 [RAM 构建配置](../../../A00_Products/DTP/F28335/CCS/.cproject) 中同一配置的 `macros/stringMacro`。用 CCS 系统变量 `PROJECT_ROOT`、`CCS_INSTALL_ROOT`、`CG_TOOL_ROOT` 分别定位原生工程、IDE 和所选编译器，不重定义系统变量。

当前工程默认布局如下。先解析现值，再决定是否需要配置。

| 工程变量 | .project 的 value 原文 | .cproject 的 value 原文 |
|---|---|---|
| `PE_ROOT` | `$%7BPARENT-4-PROJECT_LOC%7D` | `${PROJECT_ROOT}/../../../..` |
| `C2000WARE_ROOT` | `$%7BPARENT-2-CCS_INSTALL_ROOT%7D/c2000/C2000Ware_5_02_00_00` | `${CCS_INSTALL_ROOT}/../../c2000/C2000Ware_5_02_00_00` |

1. 对路径变量先做 URI 解码，`PARENT-n-` 表示从给定目录向上 n 级。对构建宏按实际来源逐项展开。比较规范化的绝对目录，避免把两种写法误判为冲突。只读模式不写入任何文件。
2. 默认目录已核实时，按请求直接补齐或修复缺失、失效的工程变量。若工具不支持设置变量，局部修改原生 XML 对应节点，保留其他配置、格式和资源链接。构建宏沿用 `type="VALUE_PATH_ANY"`。只改错误的一侧，不整份覆盖，不用 `setToolFlags` 替代变量设置。
3. SDK 分开安装时，先核对用户指定目录、已有自定义变量和实际 SDK 元数据。不要假定 `TI_PRODUCTS_DIR` 或产品列表准确。在 CCStudio IDE Settings → General → Variables 查系统和用户变量，按授权复用或设置独立的目录变量，在 Project Properties → General → Variables 引用它。接口无法写入且缺少已解析的目录变量时，明确指出待设置的变量和路径，不把本机绝对路径写入受跟踪的工程。
4. 重新读两份 XML。确认 `PE_ROOT` 指向本次检出，SDK 的 `.metadata/sdk.json` 版本与工程基线 5.02.00.00 一致。逐个解析 `linkedResources` 中的文件，核对编译器包含目录和链接器库搜索路径。RAM 输出指向 `Build/ccs/PeDtpF28335/RAM`，首次构建前可不存在。不要改生成的 makefile。
5. 复核变更范围。若能读取 IDE 再确认活动工程和配置。首次构建或切换 SDK 后，只有请求包含构建验证时才按 [工程入口](../../../README.md) 重建并运行 [映像检查](../../../A09_Tools/TestF28335Image.ps1)。遵守 ccs-debug 的会话、禁止重载与硬件边界。

按目标报告实际来源、已修改项、复查结果及剩余缺项。把磁盘解析、IDE 读回、编译验证分别列明。未执行的验证单列。
