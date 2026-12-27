---
name: pectrl-project
description: 选择、检查、配置或生成 PECtrl_Platform 的 PC、Simulink 主机和 F28335 CCS 工程。用于核对 CMake 目标和编译单元、判断已有配置能否复用、排查漏编源文件或同名工程、检查固定模型与电机快照、原位导入 CCS。环境安装和路径修复用 pectrl-env，编译、仿真与实机调试另按相应入口执行。
---

# PECtrl 工程配置与生成

从 Skill 目录向上三级定位平台根，在该目录用 PowerShell 7.2+。记录目标、当前检出、`git rev-parse --short HEAD` 和相关未提交变化。按请求选择分支。仅查询时默认 `check`，未指定范围的整体验证分列 PC、Simulink 与 CCS。缺少 IDE 或 MATLAB 不影响 PC。

- `check` 只读，不导入、加载、保存、编译或清理。优先复用同轮 [pectrl-env](../pectrl-env/SKILL.md) 的结果。工具缺失、SDK 或工程变量错位交给它定位。
- `configure` 在用户要求配置或生成工程时执行。目标、源文件归属和编译条件匹配且只改 C 文件内部实现时直接复用。新增、移动或移除编译单元时，按任务核实目标归属。仅在授权修改清单后编辑正式来源并复查，保留用户改动。不要手改生成的 VS 工程、Makefile 或缓存。
- 任务还包含构建时，把配置交给已有组合入口执行一次。只做工程配置时不用会连带编译、测试或加载模型的入口。

## 只读检查

运行 [inspect.ps1](scripts/inspect.ps1)。示例按需选择，`$inspect` 在下文沿用。

```powershell
$inspect = './.agents/skills/pectrl-project/scripts/inspect.ps1'
$pc = & $inspect -Target PC -Source 'A03_ControlLib/PI_Reg.c'
$pc | Format-List
$pc.SourceOwners.GetEnumerator()
$sim = & $inspect -Target Simulink
$sim.Model | Format-List
```

`SourceOwners` 列出工程清单和所属目标。把本次明确要求编入的文件作为 `-Source` 数组传入，按仓库相对路径比较。`Review` 列出未在该目标登记的新增文件，先区分其他平台专用文件与真正的漏项。`Issues` 表示已知冲突或缺项，`Pending` 列出待生成、待构建或尚未核实的依赖。逐项判断，不能仅看退出码。脚本抛错时保留首错，独立目标仍可检查。

## 核对测试编译条件

- 对照[测试设计](../../../AGENTS.md#逐函数测试设计与接口复用)检查实际目标。分别记录 `PE_UNIT_TEST`、`PE_INTEGRATION_TEST` 的有效值和依据。未接入或无法核实时明确标记，不能假定传入同名 CMake 变量就能启用。仅复用现有接口时可用正式配置。
- 沿声明、定义和最终链接追踪被测库与调用者。核对 `pe_control`、`pe_drive` 等实际编译单元，宏只给测试程序时不能启用库内接口。检查内部测试头与正式接口隔离，PC、Simulink 和 C28x 共用正式算法源码。不同测试配置不能混用对象、静态库或旧模型依赖。
- `PE_BUILD_PC` 与 `BUILD_TESTING` 控制目标，`PE_VIRTUAL_IO` 用于主机虚拟外设，CTest 标签筛选用例。它们均不能证明测试访问代码已编入。交接实际可用配置和缺项，不为检查任务改工程。

## PC 与 Simulink 主机

| 目标 | 配置依据 | 构建交接 |
|---|---|---|
| PC 公开回归 | [根工程](../../../CMakeLists.txt)、[测试清单](../../../A07_Tests/CMakeLists.txt)，`Build/pc`，`PE_BUILD_PC=ON`、`BUILD_TESTING=ON` | [TestPc.ps1](../../../A09_Tools/TestPc.ps1) 会配置、编译和运行测试。纯库构建使用独立目录和 `PE_BUILD_PC=OFF`，不套用回归判据。 |
| Simulink 主机 | [仿真子工程](../../../A06_Simulation/Simulink/CMakeLists.txt)，`Build/Simulink/Host/Win64`，VS 2022 x64，`pe_sim_host` 依赖 `pe_replay` 和 `pe_snapshots` | [BuildPeDrive.ps1](../../../A09_Tools/BuildPeDrive.ps1) 生成并编译 Release 主机依赖。`Sim_PWM_ISR.c` 归模型仿真目标，PC 的 `test_isr` 也单独编入它。 |

检查缓存的源目录、输出目录和生成器。仅 Simulink 核对 `PE_PARAMETER_DIR` 与 `pe_snapshots` 依赖。PC 保留导出程序供未知电机编号测试使用，默认构建和回归均不依赖参数快照。发现其他检出、不同生成器或参数目录冲突，先确认应使用的目录，不覆盖或删除旧目录。脚本按本仓库现有的显式 CMake 声明提取清单，并对照已有 VS 编译项。遇到变量展开、条件分支、新宏或其他生成器，另查对应的 CMake 定义和生成结果，避免仅凭文本判定。

仅要求生成且确有需要时，用环境检查定位的 `cmake.exe` 完整路径作为 `$cmake`，只执行对应的一行。单配置 PC 生成器按 `TestPc.ps1` 补 `-DCMAKE_BUILD_TYPE=Release`。检查退出码，再重跑对应的只读检查。

```powershell
& $cmake -S . -B Build/pc -DPE_BUILD_PC=ON -DBUILD_TESTING=ON
& $cmake -S A06_Simulation/Simulink -B Build/Simulink/Host/Win64 -G 'Visual Studio 17 2022' -A x64
```

## 固定模型和参数

`Simulink` 分支自动调用 [harness.ps1](scripts/harness.ps1)，只读 [PeDualHarness.slx](../../../A06_Simulation/Simulink/PeDualHarness.slx) 的 Plant 引用、加载回调、工作区初始化、PWM C Caller 和库路径。只检查 `Build/Simulink/Host/Win64/Parameters` 下的快照。格式版本取自 [InitPeDrive.m](../../../A06_Simulation/Simulink/InitPeDrive.m) 中 `readMotor` 接受的 `schemaVersion`，另查电机编号和参数源摘要。无法唯一识别版本时核对读取端。缺失、损坏或过期的快照列入 `Pending`，由仿真主机构建重新导出。只读检查不执行导出器。

涉及已打开的模型或即将加载工程时，先在用户的实际 MATLAB 会话中查询。对 [PeDualPlant](../../../A06_Simulation/Simulink/PeDualPlant.slx) 和本次涉及的 `PePlantProbe` 也核对已加载实例的文件位置与未保存状态。独立 `-batch` 无法判断桌面模型状态。会话不可达时只报告磁盘证据，保留待核实项。

```matlab
if bdIsLoaded('PeDualHarness')
    fprintf('File=%s Dirty=%s Status=%s FastRestart=%s\n',get_param('PeDualHarness','FileName'),get_param('PeDualHarness','Dirty'),get_param('PeDualHarness','SimulationStatus'),get_param('PeDualHarness','FastRestart'));
    assert(strcmp(get_param('PeDualHarness','Dirty'),'off'),'PE:Unsaved','请先处理未保存的模型修改。');
    assert(strcmp(get_param('PeDualHarness','SimulationStatus'),'stopped') && strcmp(get_param('PeDualHarness','FastRestart'),'off'),'PE:Busy','模型运行中或快速重启已启用。');
end
```

比较 `FileName` 和本次检出的完整路径，核对当前 MATLAB 工程、模型工作区中的 `motorId`、`plant` 与 `stimulus`。同名错位、未保存、忙或快速重启时停止受影响的加载与重载。不要代用户关闭、保存或覆盖。打开 [PECtrl_Platform.prj](../../../PECtrl_Platform.prj) 会加载固定顶层，[InitPeDriveHost.m](../../../A06_Simulation/Simulink/InitPeDriveHost.m) 会触发主机构建。只有任务包含这些动作时才执行。控制源码或配置变化后，已经打开的模型可能仍引用旧依赖，核实可安全重载后再更新。

## F28335 原生工程

先按 `pectrl-env` 核对 [链接变量](../../../A00_Products/DTP/F28335/CCS/.project)、[RAM 构建宏](../../../A00_Products/DTP/F28335/CCS/.cproject)、包含目录和 SDK。将解析出的 SDK 绝对目录作为 `$sdk`。遵循 [ccs-debug](../ccs-debug/SKILL.md) 的安装选择和查询方式。用户指定 `-CcsRoot` 时各次 CLI 调用保持一致。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
& $ccs project tools
$json = & $ccs project call getProjectDescriptors -Json '{"nameFilter":"/^PeDtpF28335$/","properties":["name","location","activeBuildConfiguration","toolVersion"]}'
$ram = & $inspect -Target CCS -C2000WareRoot $sdk -ProjectJson $json
$ram | Format-List
```

服务不可用时省略 `-ProjectJson` 继续查磁盘。只有查询成功返回空列表才判断未导入。核对活动工程、`PeDtpF28335 / RAM`、工具版本、板级配置和链接文件。原生工程固定在 `A00_Products/DTP/F28335/CCS`，`Build/ccs/PeDtpF28335/RAM` 仅为输出目录。新增板端源码时维护原生链接并检查排除规则，保持 `PE_VIRTUAL_IO` 只用于主机。

只在明确要求原位导入且当前工作区确实缺少该工程时执行。先查 `project tools importProject`。接口若无法确认原位语义，按 [工程导入说明](../../../README.md#构建-f28335-双三相-ccs-工程) 在 IDE 中保留原位置。遇到同名冲突不要复制、自动改名或移除已有工程。导入后重新查询位置和配置，禁止在工程检查中触发下载或连接设备。

## 交接

按目标给出工程位置、配置、源文件归属、依赖和证据来源、可否复用、缺项及下一步入口。把已执行、待执行和未验证分开。C28x 离线对象使用 [TestC28x.ps1](../../../A09_Tools/TestC28x.ps1) 自身清单，不以 CCS 链接表替代。工程配置通过只能证明已核对的输入，不能推断产物、仿真或设备状态。
