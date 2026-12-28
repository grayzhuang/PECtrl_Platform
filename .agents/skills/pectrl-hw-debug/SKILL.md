---
name: pectrl-hw-debug
description: 规划 PECtrl_Platform 的 F28335 板端调试，排查实机采集、校零、命令和保护问题。分析日志和波形，离线解析 .out 布局，按场景用 TI Scripting 或 CCS MCP 读取变量和 RAM，复用 TI 客户端执行独立查询。获准后可读取暂停现场或在 Polite 实时模式下观测已运行的内核。JTAG 连接用 ccs-debug，虚拟采集和仿真回放用 pectrl-mbd-debug，构建与映像检查用 pectrl-build。
---

# PECtrl 实机调试

从 Skill 目录向上三级定位平台根。先分清已有记录、在线观测和执行操作。按证据选择入口，单独分析历史记录时直接开始，无需启动 CCS、编译、连接设备或改变运行状态。

## 确认本次对象

- 核对板卡与接线版本、固件或构建标识、参数版本、电机、工况、采集来源、触发沿及操作范围。保留原件，记录文件哈希与通道换算。缺少身份信息可分析记录本身，结论限定在该文件。当前检出的提交号和本地映像时间不能证明板内运行版本。
- [当前启动代码](../../../A01_BSW/Drivers/F28335/F28335_Main.c)会在确认内部禁止后切换 GPIO0～11 为 ePWM，[整机命令](../../../A08_Doc/Architecture.md#f28335-command)可触发自举和运行。软件禁止、内核暂停均不能证明功率级物理隔离。按[工程限制](../../../README.md#构建-f28335-双三相-ccs-工程)，`PeDtpF28335 / RAM` 示例和[离线探针](../../../A07_Tests/Target/F28335/Test_DTP_Link.c)均禁止下载。仅查映像时用 [pectrl-build](../pectrl-build/SKILL.md) 的 `check`。
- 本 Skill 的脚本不主动连接目标板，不执行启动、暂停、复位、写入、下载、解除保护或打开串口等操作。对其他真实目标，只有用户明确授权且目标、现场安全条件均明确时才处理对应操作。授权观察某个量不包含改变设备状态。条件不清时继续做已有资料分析，只暂停依赖该操作的步骤。
- 评价 PWM 中断时间时核对板内固件、编译选项、`PE_UNIT_TEST` 和 `PE_INTEGRATION_TEST` 的实际配置、计时起止点及工况。含测试观察的计时仅作定位，单独列出。正式性能结论限于确认两项开关均关闭的目标实测。版本或配置不明时保留原测量并注明限制。

## 规划实机调试

只做规划时列出每步的前提、观察量、通过判据和异常去向，不操作设备。复用可核实的证据，从第一个缺口切入。连接、查日志和无复位附加按 [CCS 与 JTAG 排障](../ccs-debug/references/jtag.md)执行。下表适用于与当前代码相符的记录或获准试验的固件。只有连接证据时先核对固件身份，不能据此判定程序已运行。

| 顺序 | 证据与判定 |
|---|---|
| 固件和现场 | 核实板内版本、运行状态与隔离条件。按名读须确认已加载的符号，按地址读须核实固件与布局。仅有本地 `.out` 时继续离线分析，不能由此认定板内版本。 |
| 启动与中断 | 在已知采集点比较 `Target.Entries`、`Completed`、`Reentries`、`e_Status`，结合 `Target.In.Evt` 和 `Raw.IRQ_Time` 看进展。核对停点是否在中断内。`Completed` 在出口复核前更新，单次暂停不能验证周期。 |
| 采集与校零 | 先核对 ADC 就绪、有效掩码、位置及跳闸，再看 `Target.Zero` 的计数、拒绝位和出口提交。用下一拍 `Target.In.ADC.is_Offs_Ready` 与有效帧核对使用时点。独立确认静止、无流。 |
| 待机与命令 | 当前产品允许无命令进入待机。确认待机、输出禁止且无意外使能后，对比 `Target.In` 下的 `e_Cmd_Input`、`is_Drive_Cmd_New`、`Drive_Cmd.is_Valid`、`Drive_Cmd.is_Enb` 与心跳。区分 CAN 和本地采样，样本交付与命令有效分开判断。 |
| 输出与保护 | 沿 `Target.Out.Gate_Req`、`Target.RTE.PWM.is_Inhibit_Cmd`、入口禁止回读和跳闸掩码检查。出现故障先保存 `Target.RTE.Drive.First_Cause` 与 `First_Evt`，保留锁存和原始波形。验证物理门极须另有共同触发的独立测量。 |

## 已有板端记录

在平台根用 PowerShell 7.2+ 和 Python 3.9+ 标准库。先查看文件及表头，具体字段、时间基准和波形对齐见[记录分析](references/records.md)。下例的变量取自实际试验，缺项留空或省略。`--source board` 只用于来源已确认为板端的记录。

```powershell
$hw = './.agents/skills/pectrl-hw-debug/scripts'
python -B "$hw/trace.py" $record
python -B "$hw/trace.py" $record --source board --board $board --firmware $firmware --run $runId
```

1. [trace.py](scripts/trace.py) 按原始文件顺序返回 `first`、`last`，可用 `--event` 另选一拍。核对 `fields`、`missing_identity`、`missing_zero_fields` 和 `first_discontinuities`。`first_evidence_line` 是文件行号。`first.row.event` 是事件号。前后行可能有丢拍。开头已有锁存故障、非零累计计数或记录不连续时，标明首因和发生时刻尚未确定。
2. 依据记录对应版本的[目标声明](../../../A00_Products/DTP/F28335/F28335_Target.h)、[实现](../../../A00_Products/DTP/F28335/F28335_Target.c)和[采集说明](../../../A08_Doc/Architecture.md#采集和保护)解码。保留未知位和原始值，核采集资格、时刻及丢样。
3. 校零从有效样本、拒绝原因追到候选、出口复核和下一拍使用。软件就绪不能证明实际无流。位置异常区分当前、锁存、最近异常和首因。
4. 沿[中断顺序](../../../A01_BSW/Drivers/F28335/F28335_Main.c)区分请求、禁止回读、出口跳闸、外设、引脚与电流响应。软件许可或强制低都不足以证明实际功率输出、关断或装载时刻。

## 已授权的在线观测

用 [observe.ps1](scripts/observe.ps1) 读取[清单](scripts/fields.json)中的 `Target`、`Raw` 静态标量。`-Field` 按输入顺序指定字段，`-AllFields` 读全表。先核实板卡、工程、原会话、内核、固件和本次读取范围。常规读数要求内核已连接且暂停。已在运行时只用下述独立的 `running` 入口。脚本不验证板内程序与符号是否匹配。仅做获准的工具测速时可使用指定的参考映像，记录差异，结果不作固件运行证据。向 CCS 加载符号须有相应授权。

### 选择变量读取方式

| 调试问题 | 优先入口 | 使用条件与取舍 |
|---|---|---|
| 不暂停 CPU 查看运行中状态 | TI Scripting [`running`](#运行中只读变量) | 先用 `polite` 确认模式，用匹配映像定位静态变量。无需切换停点。 |
| 看状态机、首故障、校零、命令或中断计数等分散标量 | TI Scripting [`named`](#直接按名读取静态变量) | 已加载匹配符号，当前上下文能解析所选名称。直接按名读，无需传 `.out`。单个变量和整组分散变量都可用。 |
| 核实原始存储字、字序或密集分布的字段 | TI Scripting [`memory`](#合并读取静态变量) | 用匹配的 `.out` 离线提取布局，读取 L6 RAM，无需 CCS 预先加载符号。字段密集时先比较段数和总字数。 |
| 指定帧求值、核对同名遮蔽，或通过工作区代理读少量标量 | CCS MCP [`read`](#指定栈帧读取) | 核实当前帧及已加载符号，清单内字段一次传入。函数局部量另查 Call Stack、`getVariables` 或该帧的 `evaluate`。 |
| 通过工作区代理批量读取已知布局或核对原始字 | CCS MCP [`memory`](#合并读取静态变量) | 用匹配的 `.out` 生成分段计划，复用 `debug batch`。按名逐项往返开销大时，减少请求数可能更快。 |

- 只查地址、类型或范围时用离线 [`layout`](#合并读取静态变量)。**连续数组及波形缓存**停止采集后按[原始 RAM 区间](../ccs-debug/references/jtag.md#按地址读取连续内存)读取。`memory` 只返回所选标量，不会交付整段缓冲区。
- **查看停点数据**通常一轮即可。连续交互用[持久客户端](#复用-ti-scripting-客户端)逐次返回。运行中看趋势用已有 CAN 等通信记录，追溯逐拍顺序用板端同步快照或共同触发的波形。暂停模式的 `-Repeat` 在同一停点串行读取，整批结束才返回，不能据此还原 ISR 历史或承诺刷新率。
- **接口异常**时先保留错误和原会话。MCP 内核查询溢出时按[保留现有调试会话](../ccs-debug/references/jtag.md#保留现有调试会话)独立核实 TI 实例。TI 句柄不明时，停点查询可在 MCP 独立确认目标和停点后执行。运行中读取不降级。目标身份不明、内核恢复运行、换帧或符号变化时舍弃受影响批次并重新核对，不自动重连、暂停或加载程序。

## 运行中只读变量

仅用于已获准观测、身份明确且**已经运行**的 F28335。先核实板内固件与 `$image` 匹配，按[原实例核对步骤](../ccs-debug/references/jtag.md#保留现有调试会话)确认完整核名和非零句柄。`polite` 只检查[实时模式和 Polite](../ccs-debug/references/jtag.md#确认-polite-实时访问)，可在已暂停的现场核对配置。检查失败时停止，不为取得读数运行、暂停、改设置或重新连接。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
$instance = @{InstanceHandle=$instanceHandle; CoreName=$coreName}
$status = & $observe -Mode polite @instance
$status.Result
if ($status.Result.ready -ne $true) { throw '尚不满足运行中观测条件' }

$selection = @{Image=$image; Field=@('Target.RTE.Drive.e_Mode','Target.Zero.is_Ready')}
$plan = & $observe -Mode layout @selection -MaxGapWords 0
$plan.Requests
# 核对读区间与授权后再单独执行
$sample = & $observe -Mode running @instance @selection -TimeoutSec 15
$sample.Result[0].Values
$sample.Query.finalMode
```

- `running` 用[同一清单](scripts/fields.json)按名选取字段，由本地映像解析地址，仅通过 TI Scripting 读取普通 L6 RAM，不对变量执行在线表达式求值。只合并相邻或重叠区间。可用 `-AllFields` 或 `-Repeat`，默认一轮，整批返回。此入口不复用暂停客户端，不走 MCP。
- 每段前与批末复核连接、运行和模式。状态变化、短读、超时或响应异常时舍弃整批。观察期间不要切换配置或操作运行控制。检查点不能排除间隔内的短暂停顿。
- 只作趋势和状态观察。跨段、跨轮和双字值均无同拍或原子性保证，先用少量慢变量。多字量可能撕裂，逐拍因果分析用同步快照或板端记录。主机耗时含状态核对，不能当成采样周期。

## 直接按名读取静态变量

按[显式附加步骤](../ccs-debug/references/jtag.md#保留现有调试会话)取得当前 `$instanceHandle` 和唯一完整的 `$coreName`。`named` 与 TI 的 `memory` 共用这对参数，不混用 MCP 的 `-SessionId`、`-CoreId`。下例在同一停点查模式与首因。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
$target = @{InstanceHandle=$instanceHandle; CoreName=$coreName}
$names = 'Target.RTE.Drive.e_Mode','Target.RTE.Drive.First_Cause','Target.RTE.Drive.First_Evt'
$named = & $observe -Mode named -Field $names @target
$named.Result[0].Values
```

- `named` 逐项调用 TI Scripting 的 [expressions.evaluate](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/scripting/javascript/TaskObjects/Expressions.html)，不加载符号或切换帧。仅传大小写匹配的成员名，禁止算式、赋值和函数调用。符号缺失、优化不可见或名称有歧义时，核对映像和上下文，不猜地址。
- `named` 与 `memory` 均从零开始按 `Result[轮号].Values[字段序号]` 取 `Name`、`Value`、`Raw`。`named` 的 `Raw` 由求值结果换算，负整数按当前清单的 16 位有符号类型，浮点按单精度重新编码。检查 NaN 载荷等原始位时以 RAM 为准。

## 复用 TI Scripting 客户端

| 调试需求 | 选择 |
|---|---|
| 偶尔查看一个停点 | 直接传 `-InstanceHandle` 和 `-CoreName`。每次调用启动一个客户端，附加原实例，取完即退出。 |
| 已知整组请求，可等到最后统一取回 | 用 `-Repeat`。一次请求共用一个客户端，整批前后核对暂停状态。 |
| 每次先看本次结果，再决定下一次读哪些字段 | 在同一 PowerShell 会话中用 `open`、`-Client`、`close`。每个请求独立核对目标状态并返回，可切换 `named` 和 `memory`。 |

用[显式附加步骤](../ccs-debug/references/jtag.md#保留现有调试会话)核实原实例、目标及暂停状态。用同一 PowerShell 运行空间串行执行，命令执行器会新开进程时把整个 `try/finally` 放在一次脚本调用内。下例先查模式与首因，再查校零。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
$client = & $observe -Mode open -InstanceHandle $instanceHandle -CoreName $coreName
try {
    $drive = & $observe -Mode named -Client $client -Field Target.RTE.Drive.e_Mode,Target.RTE.Drive.First_Cause
    $drive.Result[0].Values
    $zero = & $observe -Mode named -Client $client -Field Target.Zero.Cnt,Target.Zero.Reason
    $zero.Result[0].Values
} finally {
    & $observe -Mode close -Client $client
}
```

- `open` 绑定已核实的工作区、CCS 安装、调试实例和内核。返回标识仅在原运行空间有效，后续用 `-Client` 替代连接参数。核实布局与全部区间后可用 `& $observe -Mode memory -Client $client -Image $image -AllFields`。读取范围和权限不因复用改变。
- [TiReadClient.psm1](../ccs-debug/scripts/TiReadClient.psm1) 通过私有管道复用 CCS 自带 Node 和已打开的内核会话，不缓存读数。`Query.clientPid` 标识子进程，`Query.requestId` 从 1 逐请求递增。超时、进程退出或通信校验失败时丢弃客户端，不重发。`close` 只回收脚本客户端，可在异常后的 `finally` 中调用。
- 批前批后均暂停不能排除两次请求之间曾经运行。切换目标、停点、固件或符号后，先结束复用并重新核实。不要沿用旧客户端推断数据属于同一快照。
- 测独立请求时每次调用只读一轮，拿到结果再发下一次。两组用相同字段和顺序，一组逐次显式附加，另一组只开一次客户端。按调用方计时到解码完成，另列 `open`、`close` 和含两者的总耗时。`-Repeat 50` 只产生一次请求。

## 合并读取静态变量

用 [F28335Ram.psm1](scripts/F28335Ram.psm1) 和工程配套的 [TI 编译工具](../pectrl-env/scripts/c28x.ps1) 从指定 COFF `.out` 解析 DWARF。先在主机检查本次字段顺序、类型、地址以及全部待读区间。`-AllFields` 选择观测清单全表，可换成 `-Field $names`。下例的 `$image` 是已核实的映像路径。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
$selection = @{Image=$image; AllFields=$true; MaxGapWords=256}
$plan = & $observe -Mode layout @selection
$plan.Fields
$plan.Requests
```

- 只接受 `F28335_Main.c` 的 `Target` 和 `Raw` 中已列出的普通标量，支持本工程的 16 位整数和枚举、32 位无符号长整型和单精度浮点数。文件静态地址须位于 [RAML6](../../../A00_Products/DTP/F28335/DTP_RAM.cmd)。类型、位置或宽度不支持时停止，不猜测偏移。按 C28x 低字在前解码，枚举按有符号 16 位数值返回。
- 按地址排序合并，每段最多 1024 个 16 位字。默认允许在同一 L6 段内跨过最多 256 个空隙字，以减少往返。读取授权须覆盖空隙，仅允许所选字时用 `-MaxGapWords 0`。同一 PowerShell 进程只缓存最近一次的地址和类型，以映像 SHA-256、字段名和顺序核对。更换间隔会重新分段。
- `layout` 只查本地文件。`memory` 不向 CCS 加载程序或符号。确认固件和布局匹配、内核已暂停且所有待读区间均已获准后再执行下例。

以下用[已核实的 TI 实例](../ccs-debug/references/jtag.md#保留现有调试会话)。通过工作区 MCP 读取时换用注释中的命令，`-SessionId` 和 `-CoreId` 取自[当前会话](#指定栈帧读取)。两种方式共用 `$selection` 和解码器，脚本不会自动切换接口。

```powershell
$read = & $observe -Mode memory @selection -InstanceHandle $instanceHandle -CoreName $coreName
# $read = & $observe -Mode memory @selection -SessionId $sid -CoreId $core
$read.Layout.CacheHit
$read.Result[0].Values
```

## 指定栈帧读取

[ccs-debug](../ccs-debug/SKILL.md) 的工作区代理用于会话、内核及栈帧查询。分步读取 `Result`，`$sid` 取会话 `id`，`$core` 取内核 `index`，`$frame` 取本次停点的帧编号。编号缺失不能填零，重新连接或运行后重新核对。

```powershell
$observe = './.agents/skills/pectrl-hw-debug/scripts/observe.ps1'
& $observe -Mode sessions
& $observe -Mode cores -SessionId $sid
& $observe -Mode state -SessionId $sid -CoreId $core
& $observe -Mode info -SessionId $sid -CoreId $core
```

- 成功返回空数组仅说明当前 CCS 工作区没有可见会话。调用失败或响应未知要保留原错误，不能报告为零会话。需要时由 [pectrl-env](../pectrl-env/SKILL.md) 诊断安装，由 [pectrl-project](../pectrl-project/SKILL.md) 核对工程归属。
- 确认已连接且暂停后查 `frames`，再核实所选帧能解析 [F28335_Main.c](../../../A01_BSW/Drivers/F28335/F28335_Main.c) 的静态对象，避开同名形参或指针。`frames` 和 `read` 每批前后均检查暂停状态。

```powershell
& $observe -Mode frames -SessionId $sid -CoreId $core
# 从上述结果核实 $frame 后再读
$names = 'Target.Entries','Target.Completed','Target.Reentries','Raw.IRQ_Time'
$batch = & $observe -Mode read -SessionId $sid -CoreId $core -FrameId $frame -Field $names
$batch.Result
```

`read` 单字段返回一个结果，多字段按 `Query.expression` 顺序返回数组，不接受 `-Repeat`。重复按帧读取或混合查询见[复用调试代理](../ccs-debug/references/jtag.md#复用调试代理)。清单外的局部量先用 CCS 的 Call Stack 选择帧，`getVariables` 默认仅列顶层局部量。按授权用该帧求值时仅传已核实可安全读取的变量或成员路径。

## 比较读取效率与一致性

1. 先用同一停点、同一字段顺序做一轮核对。首次使用或更换映像时，核对 `layout` 的地址、类型、宽度与分段，和按名结果逐项比较名称、值及可还原的位模式。若不一致，先查符号、帧、字序和类型，保留差异。
2. 看 `$plan.Requests` 的段数及每段 `numberOfBytes`。分散字段合并后可能读入大量空隙。已有对照中，同一组分散字段经 MCP 合并读更快，经 TI Scripting 直接按名读更快。换布局或接口时重新比较，不按变量个数或请求数单独决定。
3. 对照 TI 两种读法时复用同一实例和清单，轮数相同。逐轮核对字段数、顺序、数值和位模式，分批采集时另核对首尾基准。记录成功轮数、超时、短读与差异，保留慢样本。
4. `ReadMs` 计逐项或逐段读取及结果整理，`DecodeMs` 计主机解码。对两者的逐轮之和报告中位数、P95 和最大值。`LayoutMs` 区分首次解析与缓存命中。批量吞吐按完整命令计时，包含附加、回传和解析。`StartedUtc`、`FinishedUtc` 均为主机时间。

获准对照整张清单、已核实默认合并区间时，可沿用上面的 `$target` 和 `$image` 各读 50 轮。

```powershell
$test = @{AllFields=$true; Repeat=50; TimeoutSec=60}
$named = & $observe -Mode named @target @test
$ram = & $observe -Mode memory -Image $image @target @test
$named.Result | Select-Object ReadMs,DecodeMs
$ram.Result | Select-Object ReadMs,DecodeMs
```

## 交付

给出板卡、固件、工况、记录来源和复现命令，列明最早可见异常、上一条有效记录、命中的判据、尚缺测量和可验证范围。无共同触发时分别报告波形和日志。需要复现且用户要求时，将原始输入、参数、初始状态和时序交给 [pectrl-mbd-debug](../pectrl-mbd-debug/SKILL.md)，分别报告实测和回放。模型的 `F28335` 虚拟采集结果始终标为仿真。
