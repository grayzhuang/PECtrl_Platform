# F28335 与 XDS100v3 连接

按问题进入相应小节。查状态、看日志或做计划时保留现场。更换板卡、重新接线或供电条件改变后重新核实受影响的条件。已明确且仍有效的授权和现场信息可沿用。

## 先看现有会话

在平台根目录执行。先核对工作区、[目标配置](../../../../A00_Products/DTP/F28335/CCS/targetConfigs/F28335XDS100v3.ccxml)、探头和实物。下例仅匹配工程默认配置。多目标时按现场身份选择，重启会话后重新取编号。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
$sid = $cpu = $null
$sessions = & $ccs debug sessions | ConvertFrom-Json -NoEnumerate
if ($sessions -isnot [array]) { throw '会话查询失败或响应未知' }
$selected = @($sessions | Where-Object name -CEQ 'F28335XDS100v3.ccxml')
if ($selected.Count -ne 1 -or !$selected[0].id) { throw '未匹配到唯一目标会话' }
$sid = $selected[0].id
$cores = & $ccs debug call listCores -Json (@{sessionId=$sid} | ConvertTo-Json -Compress) |
    ConvertFrom-Json -NoEnumerate
if ($cores -isnot [array] -or $cores.Count -ne 1 -or $cores[0].name -cne 'Texas Instruments XDS100v3 USB Debug Probe_0/C28xx' -or
    $null -eq $cores[0].index) { throw '请核对探头和内核' }
$cpu = $cores[0]
$ids = @{sessionId=$sid; coreId=$cpu.index} | ConvertTo-Json -Compress
& $ccs debug call getTargetState -Json $ids
```

- `Running` 或 `Halted` 均说明内核已连接。记录实际状态，保留原会话。若预期暂停却仍在运行，先报告差异，勿自动补发暂停。只有会话名或 `Disconnected` 时，尚未确认连上 CPU。
- 成功返回 `[]` 仅说明该工作区无可见会话。超时或锁屏时先核对工作区与 IDE，不复用旧编号或旧 `$cpu`。`init.ps1 -CheckOnly` 只能核实服务登记。CCS 监听本工作区的服务端口属正常现象，不能证明探头被占用。命令有 `taskId` 就查询原任务，状态未明时不重发启动、连接或复位命令。
- 查窗口日志时优先核对本次操作对应的 **Debug Output** 和 **GEL Output**，保留首个完整错误号、脱敏原文和操作阶段。CLI 的 `cpuName` 取 `listCores` 路径末段。同名内核无法区分时回到对应窗口。缓冲区为空不能证明连接成功。

```powershell
$log = @{cpuName=($cpu.name -split '/')[-1]; maxChars=4096} | ConvertTo-Json -Compress
& $ccs debug call readFromDebugOutput -Json $log
& $ccs debug call readFromGelOutput -Json $log
```

## 按地址读取连续内存

读已停止采集的数组或波形缓存前，用匹配固件的符号、链接布局和缓冲区定义核实起址、有效长度、元素宽度及写指针。只在已获准读取、目标已暂停且数据不再被改写时取数。环形缓存按写指针和有效样本数恢复顺序。核对全部区间，避开外设、读清和 FIFO。

- **TI Scripting** 适用于已核实的 F28335 RAML6 区间。按[保留现有调试会话](#保留现有调试会话)确认 `$install`、`$tools`、`$coreName` 和 `$instanceHandle`。以下用已核实的整数起址 `$startWord` 和字数 `$wordCount` 读取一段。每段 1～1024 个 16 位字，`numberOfBytes` 在此入口按字数传给 `memory.read`。更长区间按字递增地址，分段放入同一 `requests` 数组。按段核对字数及 `addressInc` 为 1，再按元素类型解码。
- **工作区 MCP** 适用于已核实会话和内核、需要按其他支持位宽显示或混合查询的情况。使用下节的 `debug batch`。这两个入口返回原始元素。需要按项目清单解码时改用 [`observe.ps1 -Mode memory`](../../pectrl-hw-debug/SKILL.md#合并读取静态变量)。

```powershell
$segment = @{
    name='readMemory'
    location=('0x{0:X}@DATA' -f $startWord)
    type='16'
    numberOfBytes=$wordCount
    format='CSTYLEHEX'
}
$plan = @{requests=@($segment); repeat=1; timeoutSec=60}
$json = ConvertTo-Json -InputObject $plan -Depth 5 -Compress
$raw = $json | & $install.Node "$tools/attached-state.cjs" $coreName $instanceHandle --read-l6
if ($LASTEXITCODE -or !$raw) { throw '读取失败，舍弃本批' }
$reply = ConvertFrom-Json -InputObject $raw -AsHashtable
$reply.rounds[0]['values'][0]['values']
```

## 复用调试代理

沿用[当前会话](#先看现有会话)核实的 `$ccs`、`$sid` 和 `$cpu`。仅在获准读取且内核已经暂停时使用。需要 MCP 指定帧重复求值、混合查询或分段读 RAM 时，把请求放进同一次 `debug batch`，避免为每个字段重启代理。下例在核实 F28335 的 L6 数据区可读后读取前 64 个字。

```powershell
$requests = @(
    @{name='readMemory'; location='0xE000@DATA'; type='16'; numberOfBytes=64; format='CSTYLEHEX'}
)
$job = @{sessionId=$sid; coreId=$cpu.index; requests=$requests; repeat=3}
$json = ConvertTo-Json -InputObject $job -Depth 5 -Compress
$raw = & $ccs debug batch -Json $json -TimeoutSec 60
if (!$raw) { throw '本批未成功返回' }
$reply = ConvertFrom-Json -InputObject $raw -AsHashtable
$reply.rounds.elapsedMs
$reply.rounds[0]['values'][0]['values']  # 首轮首段的元素
```

- `requests` 按顺序串行执行。可放 `getTargetInfo`、`getTargetState`、`getStackFrames`、`getProfileClockCount`，或放已核实帧及符号的 `@{name='evaluate'; frameId=$frame; expression='Target.Entries'}`。仅接受变量或成员路径。单项也保留数组，不在子请求里传会话或内核编号。
- `readMemory` 只读已核实的普通 RAM，避开外设、读清和 FIFO 区。CCS 21.1 的 F28335 DATA 页实测 `numberOfBytes` 按 [C28x 的 16 位字](https://software-dl.ti.com/ccs/esd/documents/c2000_byte-accesses-with-the-c28x-cpu.html)计，每段 1～1024。读 32 位时用对齐地址和偶数长度。跨段按字递增地址。用字符串 `'16'`、`'32'` 和 `format='UNSIGNEDINT'` 或 `'CSTYLEHEX'`。`'16u'`、`'32u'` 实测可能只返回一项。换目标或版本先核对 `addressInc` 和返回数量。
- 每批先校验全部请求，共用一次代理初始化，前后核对同一内核的暂停状态。默认一轮，`repeat` 重复整张清单，`-TimeoutSec` 是整批通信时限。所有轮次结束才输出，退出只回收本次代理。失败时舍弃该批。批内如发生运行、换帧或符号变化，重新核实现场。
- `rounds[].elapsedMs` 计一轮请求和响应解析。`startupMs` 计代理启动和握手，`totalMs` 含前后状态查询，均不含最终 JSON 输出和回收。评估一次调用的等待时间时，在调用方另计到结果解析完毕。串行读取不能保证同拍。

项目标量按[变量读取场景](../../pectrl-hw-debug/SKILL.md#选择变量读取方式)选入口。`observe.ps1 -Mode memory` 传会话和核编号时复用本节的代理，传实例句柄和完整核名时直接用 TI Scripting。

## 只连接，不下载或复位

1. 确认目标、控制侧供电、功率级物理隔离及允许连接导致的暂停。对已存在的断开会话从第 3 步继续。在线观测、恢复运行、复位和下载分别按操作范围判断。
2. 在资源管理器中右击上述 `.ccxml`，选 **Start Project-less Debug**。先核对 `.theia/launch.json` 的对应配置及各核选项，排除自动连接、加载程序、运行及自定义启动动作。手动启动默认不自动连接，配置可覆盖默认值。避免启动工程调试。CLI 可先查 `debug tools launchTargetConfiguration`，仅在能唯一定位配置且后续可核实 GEL 时使用。[TI CCS 21.1 调试与手动启动](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_debug-main.html)
3. 在 **Threads** 核对 C28xx 仍为 `Disconnected`。核实 `AutoResetOnConnect=false`，要求连接即暂停时还要确认 `HaltOnConnect=true`。再看 **View → GEL Files**。安装目录下 `ccs_base/common/targetdb/devices/f28335.xml` 可引入 `ccs_base/emulation/gel/f28335.gel`。CCS 21.1 随附脚本的 `OnTargetConnect()` 在停止模式调用 `GEL_Reset()`，独立于自动复位选项。在本次新建的免复位会话中右击该脚本选 **Remove**，确认已卸载。保留磁盘文件和工程配置。其他脚本或用户已有会话先核对回调及影响，不能确认时停在连接前。[TI GEL 文件管理](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/gel/files.html)
4. 右击 **Threads → C28xx → Connect Target** 一次。若用 CLI，在同样前提下按 `debug tools connectTarget` 传入已核对的两个编号。只选一种方式。回读状态和日志，核对是否符合授权，报告会话是否保留。无符号仍可确认内核连接。

### 只读复核连接设置

需要核对连接选项或工作区代理异常时，可用 [attached-state.cjs](../scripts/attached-state.cjs) 附加到已启动的调试器。仅在本机唯一调试器能归属本工作区、仅一颗可调试内核、完整路径已核实时使用。路径也可从已核实的目标配置连接名与 Threads 核名拼出。脚本用安装自带 Node，未连接时 `halted` 为 `null`。它不检查 GEL 列表，不能代替第 3 步。

```powershell
$tools = './.agents/skills/ccs-debug/scripts'
$install = & "$tools/init.ps1" -CheckOnly
& $install.Node "$tools/attached-state.cjs" $cpu.name
```

[TI Scripting 的 attach 选项](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/scripting/javascript/api.html)中 `auto` 为实验功能。Windows 上若 WMI 查询进程被拒绝，表示客户端无法发现调试器，板卡状态仍未知。自动发现报 `comName` 或工作区接口报错时，可按下节核实原实例。不要为排障新建独立调试器或重新连接探头。

### 保留现有调试会话

TI Scripting 可显式附加已核实的原实例，正常观测和 MCP 故障时均可用。若 `debug sessions` 正常，而 `listCores`、`getTargetState` 都报 `Maximum call stack size exceeded`，先核对原会话 ID、Threads 和 **Output → CCStudio: ccstudio-ai**。CCS 21.1.0.1199 中观察到扩展反复包装同一会话的 `customRequest`。重启命令行代理不会清除 IDE 内的包装。该错误不能直接判断为 DSP 程序栈溢出。

1. 优先取原 TI Scripting 实例的 [`getInstanceHandle()`](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/scripting/javascript/DebuggerObjects/DebuggerRootObject.html)。本机 CCS 21.1 可按随附的 `scripting/node_modules/scripting/scriptingWrapper.js` 核对句柄与原 TI Cloud Agent 主端口的对应关系。只在同一工作区、唯一 DSLite、其父进程为匹配安装的 Cloud Agent、原 CCS 客户端与主端口的连接均可确认时使用。不能取最小端口、DSLite 子端口、MCP 服务端口或历史编号。身份有歧义时不尝试附加。
2. 取[只读复核连接设置](#只读复核连接设置)示例的前两行初始化 `$tools` 和 `$install`。用核实的完整核名和非零数值句柄运行 `& $install.Node "$tools/attached-state.cjs" $coreName $instanceHandle`。核对唯一内核的完整名称，读取停点数据须确认 `connected`、`halted` 均为真。检查运行中的内核用[Polite 专用检查](#确认-polite-实时访问)，跳过上述通用状态命令。再次启动 IDE 或变更调试器后须重新取得句柄。
3. 已授权读取暂停内核时，调试器已加载相应符号可用 [named 按名称读取标量](../../pectrl-hw-debug/SKILL.md#直接按名读取静态变量)。从指定映像解析地址后读取 L6 数据区用 [memory 合并读](../../pectrl-hw-debug/SKILL.md#合并读取静态变量)。需要逐次返回时可[复用 TI Scripting 客户端](../../pectrl-hw-debug/SKILL.md#复用-ti-scripting-客户端)，用 `open` 绑定原实例，`close` 只关闭本次脚本客户端。一次性调用结束会自行关闭客户端。分别报告脚本读数是否可用、原 MCP 查询是否恢复。保留会话时不重载 IDE 或终止原调试器。

### 确认 Polite 实时访问

先按[原实例核对步骤](#保留现有调试会话)确认句柄、完整核名和工作区。检查或读取均不启动 CPU。只查状态用 [`observe.ps1 -Mode polite`](../../pectrl-hw-debug/SKILL.md#运行中只读变量)。配置与读取是两项独立操作。启用实时模式可能影响暂停时的中断服务，即使当前显示 Halted 也须单独确认变更许可、固件、隔离与安全条件。

CCS 21.1 的 `ccs_base/DebugServer/propertyDB/PropertiesDB.xml` 在 `RealtimeGroup` 中定义以下布尔项。先用 [`session.settings.getDetailedSettings()`](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/scripting/javascript/TaskObjects/Settings.html) 确认本次内核实际提供的 ID，用 `get` 读取。属性库的默认值不能证明本次生效值。

| 设置 ID | 要求 | `polite` 返回字段 | 含义 |
|---|---|---|---|
| `UseLegacyStopMode` | `false` | `legacy` | 排除访问前暂停。为真时不再查询目标状态或执行 GEL。 |
| `AllowInterruptsWhenHalted` | `true` | `realtime` | 开启高级实时模式，Polite 选项依赖它。 |
| `PoliteRealtimeMode` | `true` | `polite` | 调试访问遵守 DBGM。只开启实时模式仍可能采用 Rude。 |

**仅在另获配置授权后**，在已核实的 TI Scripting 会话中按下面的顺序修改不匹配项。以下为配置示例，观测脚本没有写设置的路径。先记录原值。某项缺失、被拒绝或回读不符时立即停止，报告已改项，不能假定先前修改已回滚。不要用 `f28335.gel` 的 `Run_Realtime_with_Reset` 或 `Run_Realtime_with_Restart` 代替，它们会改变目标状态。

```javascript
const options = [
    ["UseLegacyStopMode", false],
    ["AllowInterruptsWhenHalted", true],
    ["PoliteRealtimeMode", true]
];
const before = options.map(([id]) => session.settings.get(id));
if (!before.every(v => typeof v === "boolean")) throw Error("设置类型异常");
for (const [id, expected] of options) {
    if (session.settings.get(id) !== expected) session.settings.set(id, expected);
    if (session.settings.get(id) !== expected) throw Error("回读不符 " + id);
}
```

配置后重新执行 `polite`。三个布尔项符合且已连接时，用固定的 [`GEL_IsInRealtimeMode()`](https://software-dl.ti.com/ccs/esd/documents/users_guide/gel/GEL_IsInRealtimeMode.html) 交叉确认实时模式。它返回 1 只说明实时模式有效，不能替代 Polite 回读。`active=null` 表示跳过此查询。`ready=true` 还要求 `connected=true`、`halted=false`。若原来暂停则保持暂停。接口不支持时停止，不改为 Rude，不清 ST1、不写 DBGIER。

[CCS 实时模式](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_debug-main.html)控制对 DBGM 的处理。[C28x CPU 手册第 7.6 节](https://www.ti.com/lit/ug/spru430f/spru430f.pdf#page=480)另区分抢占和非抢占总线访问。Polite 回读无法证明零等待或 ISR 无抖动。验证扰动需另行授权，在一致工况下比较无轮询和有轮询时的中断响应、执行时间及 PWM 更新时刻。

## 连接失败时按证据分流

| 首个可复核现象 | 优先检查 |
|---|---|
| Windows 找不到 XDS，或驱动报无法打开探头 | 查 USB 枚举、驱动、序列号、其他 CCS 或独立调试器是否持有探头。服务端口、串口号与 JTAG 探头占用分别核实。不要结束其他会话来试错。 |
| `-180` 且提示目标供电检测失败 | 核对控制侧供电、TVRef、地线与插接方向。USB 已识别只证明主机可见探头。 |
| `-233`、`-235` 且报告扫描位无法循环，IR 或 DR 恒为 1 或 0 | 优先检验排线、连接器、方向、供电参考与 JTAG 信号连续性。按现场规程安全断电后用已知良好线缆做单变量替换，复用原时钟复测。恒值不能单独定位某根线。 |
| 扫描通过但内核连接失败 | 核对设备型号、所选核、复位状态、GEL 和首条内核错误。保留原始输出，勿用下载程序验证连通性。 |

仅在探头空闲、无占用会话且允许测试扫描链时执行 **Test Connection**。该测试可能复位探头和 JTAG 测试逻辑。命令行复现时复用当前配置生成的板卡数据和 CCS 输出的命令，勿猜测缓存中的 `ccBoard*.dat`。记录时钟配置、IR/DR 路径长度及各自通过数和失败数。换线后用同配置对照，最终再核对真实内核状态。[TI 常见 JTAG 错误](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_troubleshooting-jtag-errors.html)
