---
name: pectrl-build
description: 编译、链接或检查 PECtrl_Platform 的 PC 程序、CTest 回归、Simulink 主机依赖、TI C28x 对象、F28335 离线链接探针与 CCS RAM 映像。适合增量构建、按标签测试、核对旧产物和追踪 CCS 构建任务。只查能否编译或生成工程时用 pectrl-project，配置开发环境用 pectrl-env。
---

# PECtrl 编译与链接

从 Skill 所在目录向上三级定位本次检出，在平台根目录用 PowerShell 7.2+。记录 `git rev-parse --short HEAD`、`git status -sb`、相关源码差异、目标和配置。按任务选一条入口。仅当用户要求全量构建时才组合多个目标。

## 先确定动作

- 只问能否编译时交给 [pectrl-project](../pectrl-project/SKILL.md)。只查已有结果时使用下文的 `check`，不生成工程、运行已有程序或提交任务。
- 编译前复用同轮 [pectrl-env](../pectrl-env/SKILL.md) 的工具路径和工程检查。核对 `Issues`、`Review`、`Pending`。输出尚未生成可由本轮构建补齐。工程位置、源文件归属、生成器或 SDK 冲突先定位，避免盲目清缓存。
- 仅编译 PC 用 `PC`。运行测试才用 `Regression`。主机依赖、离线对象、链接探针和 RAM 固件各自取证。目标不清时依据工程和用户用途判断，仍会影响操作范围时再询问。
- 按现有脚本约定使用固定输出目录。需保留历史结果或同时验证不同版本时，先隔离输出或在独立检出中操作，说明实际使用的版本。避免并发写入同一目标。独立检出必须包含用户要求验证的改动。

## 选择与核验测试配置

1. 先看 [pectrl-project](../pectrl-project/SKILL.md#核对测试编译条件) 确认的配置。只复用现有接口时用正式配置。需要专用访问时按批准设计选择 `PE_UNIT_TEST` 或 `PE_INTEGRATION_TEST`，仅同时需要时才联合启用。以工程和脚本实际支持为准，`-Label` 仅选用例。缺少对应编译能力时报告缺项，继续独立可做的检查。
2. 按目标核实被测库和调用者的实际编译选项、预处理条件及链接对象。涉及测试隔离时，检查正式构建中两开关均关闭，结合符号、MAP 和必要的反汇编排除专用调用、分支、存储与写入。缺证据时说明未核实项。
3. 涉及新增观察时，对照相同输入、初态和事件下开关前后的输出、状态和故障序列。涉及性能时，采用相同目标、优化选项及工况，分别报告正式代码段、RAM、栈、离线指令估算与目标计时。主机耗时不能代替 PWM 中断实测。

## PC、Simulink 与 C28x

运行 [build.ps1](scripts/build.ps1)。默认 `-Mode check`，实际构建显式传 `-Mode build`。下列命令按目标选用，避免把示例整段执行。

```powershell
$build = './.agents/skills/pectrl-build/scripts/build.ps1'
& $build -Target PC -Mode build
& $build -Target Regression -Mode build -Label 'Unit,BSW'
& $build -Target Regression -Mode build
& $build -Target Simulink -Mode build
& $build -Target C28x -Mode build
& $build -Target Probe -Mode build -C2000WareRoot $sdk
```

`PC` 和 `Regression` 直接使用 C 参数库，不生成、读取或校验电机参数快照。仅 `Simulink` 要求快照有效。

| 目标 | 入口与核验 |
|---|---|
| `PC` | 直接用 [CMake](../../../CMakeLists.txt) 配置与编译 `Build/pc` 的 Release 程序，检查示例、回放和导出程序。不运行 CTest、自检或导出示例波形。只编译某个库时按工程检查给出的目录与目标执行 `cmake --build <目录> --config Release --target <目标>`。 |
| `Regression` | 调用 [TestPc.ps1](../../../A09_Tools/TestPc.ps1)。[标签](../../../A07_Tests/CMakeLists.txt) 区分大小写，逗号分隔取交集。检查 `Testing/Temporary/LastTest.log` 的实际用例数与结果，零匹配不能通过。仅全量回归运行闭环自检并核对本轮 `winding.csv` 和 `buck.csv` 的表头与 1200、6000 行数据。标签回归不更新波形。 |
| `Simulink` | [BuildPeDrive.ps1](../../../A09_Tools/BuildPeDrive.ps1) 构建 `pe_sim_host`。核对 `Build/Simulink/Host/Win64` 的静态库、回放程序、导出器和快照。只读时复用 [模型检查](../pectrl-project/scripts/harness.ps1) 的电机编号、格式版本和来源核验。实际构建后重新检查，并将快照与本轮导出器的输出逐字符比较。仿真目标另行编译 [Sim_PWM_ISR.c](../../../A06_Simulation/Simulink/Sim_PWM_ISR.c)。主机成功后仍需单独验证模型。 |
| `C28x` | 用 [c28x.ps1](../pectrl-env/scripts/c28x.ps1) 只读选择编译器，显式传给 [TestC28x.ps1](../../../A09_Tools/TestC28x.ps1)。支持 `-CompilerRoot`，不要求当前终端已刷新环境变量。按离线清单检查本轮 `Build/c28/*.obj`，忽略旧的探针产物。 |
| `Probe` | 同一离线入口额外链接 [Test_DTP_Link.c](../../../A07_Tests/Target/F28335/Test_DTP_Link.c)。`$sdk` 使用已核实的 C2000Ware 根目录。核对链接脚本、运行库、`Test_DTP_Link.obj`、`link_dtp.out` 和 MAP 符号。探针缺少板级启动与 ISR，不能替代完整 RAM 映像。 |

同时要求对象和探针时，一次 `Probe` 已覆盖对象编译。若 [模型加载入口](../../../A06_Simulation/Simulink/InitPeDriveHost.m) 已在本轮构建主机，核对结果即可。[TestPeDrive](../../../A06_Simulation/Simulink/TestPeDrive.m) 内含 PC 回归，不重复预跑。只要求主机编译时不启动 MATLAB 或加载模型。

## F28335 RAM

使用 [ram.ps1](scripts/ram.ps1)。`check` 可离线运行，支持 `-RamDir` 指定已有目录。`preflight`、`submit` 和 `wait` 通过 [ccs-debug](../ccs-debug/SKILL.md) 访问真实 IDE。指定安装时保持相同的 `-CcsRoot` 和工作区。

1. 先按环境和工程 Skill 核对 `PE_ROOT`、`C2000WARE_ROOT`、工具版本、链接文件和输出目录。`$sdk` 取当前工程解析出的 SDK 绝对路径。核实原生 [PeDtpF28335](../../../A00_Products/DTP/F28335/CCS/.project) 和 [RAM 配置](../../../A00_Products/DTP/F28335/CCS/.cproject)。会话查询失败、存在相关调试会话或归属不明时停止提交，不自动结束会话。
2. 只查提交条件时用 `preflight`。明确要求普通构建时用 `submit`，它已内含预检，按工程名调用一次 `buildProject`，固定 `reloadProgram=false`。记录返回的 `SubmittedUtc`、`Log`、`TaskId` 和 `Reply`。任务号仅表示需要继续跟踪。
3. 收到任务号后仅用 `wait` 查询同一任务。`running` 时保留原任务号继续等待。传输超时、回复丢失或状态不明时标记待核实，查 IDE 和原日志，禁止重复提交。检查最终回复、输出日志和首个诊断后再判断编译及链接结果。
4. 首次构建、切换 SDK 或要求完整 RAM 验收时按 [工程说明](../../../README.md#构建-f28335-双三相-ccs-工程) 执行完整重建。当前 21.1 工作区暴露的 `buildProject` 没有强制重建参数。先核对实时工具定义，接口不支持时使用 IDE 的 **Re-build Project(s)**，操作前同样预检并记录 UTC 起点。不能把普通增量构建称为完整重建。
5. 明确链接成功后，使用 `check -SinceUtc` 核对本轮 `.out`、`.map`、`_linkInfo.xml` 和 XML 链接时间，调用 [TestF28335Image.ps1](../../../A09_Tools/TestF28335Image.ps1) 校验入口、对象、运行库、符号、寄存器和栈。增量构建若未重新链接，报告复用了已有映像，单独执行 `check` 核实结构。禁止下载 RAM 示例或链接探针，禁止主动连接、复位或运行设备。

```powershell
$ram = './.agents/skills/pectrl-build/scripts/ram.ps1'
& $ram -Mode check
& $ram -Mode preflight -C2000WareRoot $sdk
```

仅在要求构建时提交。下列后两行分别用于已收到任务号和已确认本轮完成链接的情形。

```powershell
$job = & $ram -Mode submit -C2000WareRoot $sdk
$poll = & $ram -Mode wait -TaskId $job.TaskId
& $ram -Mode check -SinceUtc $job.SubmittedUtc
```

## 如何报告

- 列明检出、目标、实际入口与参数、结论、首个失败及证据、产物和日志位置。构建日志位于 `Build/Logs`。涉及测试时列出用途、实际生效的两项测试宏、筛选条件、执行数量及适用的隔离证据。区分已编译、已链接、复用和只检查历史结果。
- `NewerInputs` 提示有可能使旧产物失效的输入。时间比较只作筛查，空列表无法证明来源或完整依赖。`check` 下的 `TestsInLog` 是历史记录。没有本轮成功证据，不能用旧文件或上次日志给本次构建判通过。
- 失败后保留诊断，编译首错查源码与包含路径，链接缺符号查对象、库与配置。输入在执行期间变化时，重新核实受影响范围。给后续 MBD 或实机调试分开交接已验证的结果和未测项。
