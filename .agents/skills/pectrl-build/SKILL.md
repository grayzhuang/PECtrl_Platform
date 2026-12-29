---
name: pectrl-build
description: 编译、链接或检查 PECtrl_Platform 的 PC 程序、pytest 与 CTest 回归、Simulink 主机依赖、TI C28x 对象、F28335 离线链接探针与 CCS RAM 映像。适合增量构建、按标签测试、核对旧产物和追踪 CCS 构建任务。只查能否编译或生成工程时用 pectrl-project，配置开发环境用 pectrl-env。
---

# PECtrl 编译与链接

从 Skill 所在目录向上三级定位本次检出，在平台根目录用 PowerShell 7.2+。记录 `git rev-parse --short HEAD`、`git status -sb`、相关源码差异、目标和配置。按任务选一条入口。仅当用户要求全量构建时才组合多个目标。

## 先确定动作

- 只问能否编译时交给 [pectrl-project](../pectrl-project/SKILL.md)。只查已有结果时使用下文的 `check`，不生成工程、运行已有程序或提交任务。
- 编译前复用同轮 [pectrl-env](../pectrl-env/SKILL.md) 的工具路径和工程检查。核对 `Issues`、`Review`、`Pending`。输出尚未生成可由本轮构建补齐。工程位置、源文件归属、生成器或 SDK 冲突先定位，避免盲目清缓存。
- 仅编译 PC 用 `PC`。运行测试才用 `Regression`。主机依赖、离线对象、链接探针和 RAM 固件各自取证。目标不清时依据工程和用户用途判断，仍会影响操作范围时再询问。
- 按现有脚本约定使用固定输出目录。需保留历史结果或同时验证不同版本时，先隔离输出或在独立检出中操作，说明实际使用的版本。避免并发写入同一目标。独立检出必须包含用户要求验证的改动。

## 选择与核验测试配置

1. 按[实际目标](../pectrl-project/SKILL.md#核对测试编译条件)选择配置。复用正式接口可用 0/0，专用访问用[独立 CMake 目录](../../../README.md#专用测试配置)。核对被测库、调用者、链接对象及实际登记用例，标签只筛选。缺配置单列。
2. 正式构建核实两宏关闭，查预处理、符号和 MAP。沿真实入口核对可传值、普通函数里的分支、传参、写入和备用调用，涉及快环时结合反汇编。未见测试符号只证明符号层结果。相同输入和初态比较观察开关前后的输出、状态和故障。
3. 同目标、选项和工况比较代码段、RAM、栈和 ISR 各路径。区分静态可达、条件成立和实际计时。地址与转移检查通过不证明每条支路必要。

状态变更用[严格审核](../../../A08_Doc/Architecture.md#主机状态审核)。同版全量已完成比对可单跑 `python -B -X utf8 A07_Tests/Integration/Drive/Test_StateAudit.py` 补反例。跳过依赖、标签回归或待审差异均不能计通过。

专用配置另查该目录的 `CMakeCache.txt`、库与用例的编译定义、链接依赖及本轮 `summary.json` 和 `junit.xml`。直接使用 CTest 时查 `Testing/Temporary/LastTest.log`。同名用例可能仅部分配置编入观察断言。`Regression -Mode check` 只看默认目录。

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
| `PC` | [根 CMake](../../../CMakeLists.txt) 的 `pe_pc_tests`，只构建 Release 测试动态库及其依赖，显式关闭两开关。不运行用例。 |
| `Regression` | [TestPc.ps1](../../../A09_Tools/TestPc.ps1) 运行 0/0 配置。pytest 读取 CTest 清单，每例由独立 Python 进程装入测试库。日常 PC 构建和回归不生成或启动项目可执行程序。标签区分大小写，逗号取交集，零匹配失败。核对 `Build/pc/TestResult.json` 及本轮目录，区分部分与全量。`demo_selfcheck` 属于登记用例，未筛选的全量通过后才发布并校验两份 CSV。 |
| `Simulink` | [主机构建](../../../A09_Tools/BuildPeDrive.ps1) 核对库、回放、导出器与快照。实际构建与本轮导出逐字符比对，旧产物按[模型检查](../pectrl-project/scripts/harness.ps1)核身份。 |
| `C28x` | [离线入口](../../../A09_Tools/TestC28x.ps1) 按选定编译器与源清单检查对象，忽略旧探针。 |
| `Probe` | 额外传入已核实的 SDK。核[探针](../../../A07_Tests/Target/F28335/Test_DTP_Link.c)对象、链接脚本、库、OUT 和 MAP。缺启动与 ISR，不能用作 RAM 验收。 |

同时要求对象和探针时，一次 `Probe` 已覆盖对象编译。若 [模型加载入口](../../../A06_Simulation/Simulink/InitPeDriveHost.m) 已在本轮构建主机，核对结果即可。[TestPeDrive](../../../A06_Simulation/Simulink/TestPeDrive.m) 内含 PC 回归，不重复预跑。只要求主机编译时不启动 MATLAB 或加载模型。

## F28335 RAM

[ram.ps1](scripts/ram.ps1) 的 `check` 可用 `-RamDir` 离线核查已有映像，不重新反汇编。需要追踪实际转移时，按[映像检查](../../../README.md#核对-ram-映像来源)另传 `-CompilerRoot` 给 `TestF28335Image.ps1`。`preflight`、`submit` 和 `wait` 通过 [ccs-debug](../ccs-debug/SKILL.md) 访问真实 IDE。指定安装时保持相同的 `-CcsRoot` 和工作区。

1. 先按环境和工程 Skill 核对 `PE_ROOT`、`C2000WARE_ROOT`、工具版本、链接文件和输出目录。`$sdk` 取当前工程解析出的 SDK 绝对路径。核实原生 [PeDtpF28335](../../../A00_Products/DTP/F28335/CCS/.project) 和 [RAM 配置](../../../A00_Products/DTP/F28335/CCS/.cproject)。会话查询失败、存在相关调试会话或归属不明时停止提交，不自动结束会话。
2. 只查提交条件时用 `preflight`。明确要求普通构建时用 `submit`，它已内含预检，按工程名调用一次 `buildProject`，固定 `reloadProgram=false`。记录返回的 `SubmittedUtc`、`Log`、`TaskId` 和 `Reply`。任务号仅表示需要继续跟踪。
3. 收到任务号后仅用 `wait` 查询同一任务。`running` 时保留原任务号继续等待。传输超时、回复丢失或状态不明时标记待核实，查 IDE 和原日志，禁止重复提交。检查最终回复、输出日志和首个诊断后再判断编译及链接结果。
4. 首次构建、切换 SDK 或完整验收按[工程说明](../../../README.md#构建-f28335-双三相-ccs-工程)重建。先核实实时接口，缺强制重建能力时经预检用 IDE 的 **Re-build Project(s)** 并记录 UTC 起点。增量成功不能冒充重建。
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

- 列检出、配置、目标、入口、产物、实际宏、筛选条件、用例数、失败和未测项。报告 FAIL（明确违规）、REVIEW（差异待核）和 INFO（事实）的作用范围。区分构建、复用与只读核查。日志在 `Build/Logs`。
- `NewerInputs` 按时间戳筛查[源文件、同目录头及控制库和接口目录下的头文件](scripts/inputs.ps1)。CCS 可能在链接后写回同内容的工程文件，需对照构建摘要。空列表无法证明来源或完整依赖。`check` 下的 `TestsInLog` 是历史记录。没有本轮成功证据，不能用旧文件或上次日志给本次构建判通过。
- 失败后保留诊断，编译首错查源码与包含路径，链接缺符号查对象、库与配置。输入在执行期间变化时，重新核实受影响范围。给后续 MBD 或实机调试分开交接已验证的结果和未测项。
