# PECtrl Monitor V0.3

Windows x64 本机只读 CAN 实验 CLI。新连接默认显示原始报文（RAW），采集、回放和分析均可独立于 DBC 使用。[Agent 快速使用](Agent.md)给出可复现的查询和 Python 示例。

服务进程独占一台适配器的一个通道，GUI 与 CLI 共享会话号、顺序号和记录任务。工具没有应用层发送接口。**正常模式会参与 CAN 应答，关闭窗口后服务仍会继续接收。** 适配器实收、板内固件身份和时间精度须在现场单独验证。

## 环境与离线使用

在仓库根目录使用 Python 3.12 x64。以下基础安装能运行全部 RAW 检查、定时采集和实验脚本。在线 IPC 使用 pywin32，连接硬件另需 ZLG SDK。

```powershell
python -m pip install -c A09_Tools/PeMonitor/constraints-win-py312.txt -e ./A09_Tools/PeMonitor
pe-monitor doctor --json
```

`doctor` 只做静态检查，缺少 SDK 不妨碍离线复算。缺 Qt 不影响 CLI，缺 cantools 不影响 RAW。在工具路径后加 `[gui]` 安装图形窗口，`[dbc]` 安装协议解析器，`[gui,dbc,test]` 安装完整回归环境。GUI 首次打开只附加或启动空闲服务。图形回放直接读 SQLite。

**无硬件演练。** 基础安装可在普通 Windows 登录会话使用临时管道运行 [合成实验](tests/headless_smoke.py)，无需真实 CAN 设备、GUI 和协议文件。示例连续运行配置冲突、通过、错误判据、再次通过四种情况，最后核对独立任务数。每次选择尚不存在的输出目录。

```powershell
python A09_Tools/PeMonitor/tests/headless_smoke.py --root Build/cli_demo --seconds 1
$file = 'Build/cli_demo/first/record/capture.sqlite'
pe-monitor check length --file $file --id 0x140 --frame std-data --dlc 7 --json
pe-monitor check period --file $file --id 0x140 --frame std-data --expected-ms 10 --tolerance-ms 0 --json
```

**图形演练。** 安装 `[gui,dbc]` 后可另用以下合成负载生成文件并回放。离屏变量只用于合成阶段。

```powershell
$env:QT_QPA_PLATFORM = "offscreen"
python A09_Tools/PeMonitor/tests/load_capture.py --root Build/monitor_demo --seconds 5
Remove-Item Env:QT_QPA_PLATFORM
pe-monitor replay Build/monitor_demo/capture/capture.sqlite
pe-monitor analyze Build/monitor_demo/capture/capture.sqlite --json
pe-monitor export Build/monitor_demo/capture/capture.sqlite --output Build/monitor_demo/csv
```

压力入口需要普通 Windows 登录会话的本机管道权限。它只接入测试替身。单看文件可跳过生成步骤。图形回放支持 `--speed 2`、暂停和拖动进度条。回退会从头重建状态，大文件定位需要时间。合成数据不能作为板端证据。

### 本机配置

默认读 `%LOCALAPPDATA%\PeMonitor\config.toml`，可通过 `PE_MONITOR_CONFIG` 指向另一个文件。以下为占位路径，按实际安装替换。仅服务启动进程的环境决定在线配置。不要将本机配置、第三方驱动或实验文件提交到仓库。

```toml
sdk = 'X:/vendor/ControlCAN-x64'
default_bitrate = 500000
[profiles]
bench = 'X:/measurements/profiles/bench.toml'
```

**换波特率**　GUI 在连接前直接选档。CLI 可写 `--bitrate 500k` 或 `--bitrate 500000`，也可写 `--bitrate 1M`。一次指定只影响新会话。本机常用值写在 `[profiles]` 之前，用整数 bit/s。省略单次值时服务重新读默认值，两处都未指定才选 1 Mbit/s。无效值会阻止连接。支持 50、100、125、200、250、400、500、800、1,000 kbit/s。显示值为适配器配置，工具不测算总线速率，不轮询试速，也不修改板卡。

已连接时，所有客户端共享当前配置。换档前先结束记录，等其封存，再显式断开并重连。关闭失败会保留错误会话，禁止重复打开。旧服务未声明对应能力时，先确认现有采集安排，不能直接接管。仅需 RAW 时可省略整个 `[profiles]`。

设备后端使用经典 CAN、ZLG ControlCAN x64，需同一发行包下的 `ControlCAN.dll` 与 `kerneldlls/usbcan.dll`。只使用可信来源。驱动按 [ZLG 接口手册 V3.10 的位定时与工作模式表](https://zlg.cn/data/upload/software/Can/CAN_cs_V3.10.pdf#page=19)和 [VCI_CAN_OBJ 时标说明](https://zlg.cn/data/upload/software/Can/CAN_cs_V3.10.pdf#page=16)配置。先核对实际适配器及 SDK 对应版本。

保留厂商 SDK 的目录结构和设备映射文件。使用 ControlCAN 5.0.0.2 时请核对 `kerneldlls/kerneldll.ini` 中设备类型 4 到 `USBCAN.dll` 的映射。缺少该文件时，即便 `doctor` 的两份 DLL 清单检查均通过，打开设备仍可能失败。

参考[合成配置](src/pe_monitor/examples/demo.toml)和[配套 DBC](src/pe_monitor/examples/demo.dbc)。`dbc` 相对于配置文件。标准 ID 的位序、缩放、枚举由 DBC 提供。可选 `sha256` 固定原文件摘要，`required` 校验十进制 ID 和长度，`labels`、`aliases`、`units`、`missing`、`bits` 分别指定名称、简写、单位、缺测原码和故障位。简写须唯一。面板使用 `cards` 和 `trends`，按信号分组，四窗用 `plots`。每条消息的 `expiry_ms` 以十进制 ID 为键，默认 100 ms。在线显示与离线重算均使用同一配置语义。

## 一次通信实验

[can_smoke.py](examples/can_smoke.py) 调用当前解释器下的 `python -m pe_monitor`，无需 AI 或 GUI 持续运行。先在上面的合成文件上离线演练。以下数值仅适用于示例，正式工况的目标和允许误差由试验要求给定。

```powershell
python A09_Tools/PeMonitor/examples/can_smoke.py --file $file `
  --id 0x140 --frame std-data --dlc 7 --max-silence-ms 500 `
  --expected-ms 10 --tolerance-ms 0 --output Build/cli_recheck --json
$code = $LASTEXITCODE
```

在线实验使用 `--session $sid --index 0 --channel 0 --mode listen --bitrate 500k --wait-timeout 5 --duration 30` 替换 `--file $file`，同时调整目标、规则和新目录。此处只是参数示例，须按已获准的设备配置填写。脚本不会建立或更改连接。核对身份、模式、速率和占用后，先等新帧再录制，触发前的数据不在保证范围内。录制会占用本会话的记录任务。需要完整前史时按授权提前录制，再离线检查。

每次使用全新目录。在线原始记录在 `record/capture.sqlite`，离线输入保留原位。摘要和各步骤存入 `result.json`，其中包含实际窗口、输入摘要、规则、计数、首个反例或未执行原因。固件和板号未知时留空。脚本退出后，工位应同时核对退出码、终态文件和各步骤结果。

### 命令组合

```powershell
pe-monitor wait --session $sid --id 0x140 --frame std-data --timeout 5 --json
pe-monitor capture --session $sid --duration 30 --output Build/record01 --json
pe-monitor check presence --file $file --id 0x140 --frame std-data --max-silence-ms 500 --json
pe-monitor check length --session $sid --duration 2 --id 0x140 --frame std-data --dlc 7 --json
pe-monitor check counter --file $file --id 0x140 --frame std-data --byte 0 --step 1 --modulus 256 --json
```

- `wait` 只接受启动后新增的目标。会话已有注册配置时，改用 `--signal NAME --changed` 等待两个新鲜有效值之间的变化。缺测、到龄及跨时钟段重新建基线。必须完整观察到截止时刻才会报告未命中。
- `capture` 显式新建定时任务，前台默认等待录制时长加 15 s。`--timeout` 只改变前台等待预算。超时或中断后任务仍由服务管理。检查 `record_id`、终态、时长和完整性。完整空录不等于见到目标。要异步运行使用现有 `record` 命令。
- `check` 指定一个帧键。选择 `--file` 检查全段，或 `--session --duration` 只观察后续指定秒数，不录制。历史查询仍用 `inspect`。不确定规则时先观察，不用本次观测值充当验收标准。

| 规则 | 必填参数及语义 |
|---|---|
| `presence` | 至少出现一次。可加 `--max-silence-ms`，检查主机窗口首段、相邻到达与末段，等于上限时合格 |
| `length` | `--dlc` 为 0～8，RTR 比较请求长度。样本为空时证据不足 |
| `period` | `--expected-ms` 与 `--tolerance-ms` 共同指定闭区间。要求同段有效设备时标，`--min-intervals` 默认 2。无设备时标不能判通过 |
| `counter` | 单字节无符号计数，`--byte` 从 0 起，`--modulus` 为 2～256，正的 `--step` 小于模数。区分递增、回绕、重复、跳变。脚本可选，三参数一起提供 |

新增命令加 `--json` 时向标准输出返回一个终态对象。成功等待是 `MATCHED`，完整录制是 `CAPTURED`，只有规则判定或整场实验能给 `PASS`。等待本身无匹配返回 4，脚本对“限时必须出现”这一要求返回 9。规则违反为 `FAIL`，记录不完整或样本不足为 `INCONCLUSIVE`，执行错误为 `ERROR`。早停可能文件完整但时长不足。仅依据未覆盖窗口不能判定故障。

## 两端协作

1. 在现场确认设备身份、总线速率、接线、应答条件及授权。设备未打开前，`pe-monitor devices --json` 只查 Windows 即插即用信息。让一个进程持有适配器。遇到第三方占用时不会强制关闭对方。
2. GUI 选择 RAW 或协议、设备索引、通道、速率和工作模式后点“连接设备”。双节点台架无其他应答者时，只听模式不能提供 ACK。有其他正常节点且需要被动观察时才选只听。工具不会自动切换模式。
3. 另一个终端用以下查询命令。用同一个 Windows 登录会话。即使窗口暂停，服务也继续记录。访问受限的沙箱可能无法附加，不能通过放宽管道 ACL 解决。
4. 停止时先结束记录并等待 Complete 或 Incomplete，随后显式断开共享设备。最后可关闭空闲服务。正在记录时断开会被拒绝。没有设备且无人查询的服务在空闲约 60 s 后自动结束。

```powershell
$state = pe-monitor status --json | ConvertFrom-Json
$sid = $state.session_id
pe-monitor monitor --session $sid --duration 10 --interval 1 --jsonl
pe-monitor stats --session $sid --json
pe-monitor discover --session $sid --seconds 2 --json
pe-monitor inspect --session $sid --duration 2 --json
pe-monitor frames --session $sid --seconds 1 --json
pe-monitor record status --session $sid --json
```

只有带协议的会话能查询 `faults` 和 `recent`。RAW 会话不评价产品故障。查询 `recent` 可加 `--signals Ramp,Reference`，应使用当前配置里的名称。信号历史最多 60 s 或 318,000 帧，原始帧最多 5 s 或 26,500 帧。返回值的 `gap` 与 `truncated` 指出游标或窗口缺口。查看完整实验请读取封存文件。GUI 暂停冻结曲线，恢复时追至最新。双击报文查看物理量。切换显示不会过滤原始记录。

在“CAN 报文”页按十六进制 ID 搜索、切换按 ID 汇总、输入会话序号定位原始数据。变化字节与本页上一条同型、同长度、同段报文比较。双击 RAW 报文目录中的数据帧查看四窗波形，可选 `B0` 至 `B7` 或单个位，`B4.0` 为第五字节最低位。切换 ID 或位时用本地最近 5 s 原始缓存重画，随后持续积累显示。回放拖动和高速播放可能跳过显示窗口，可从文件按序号取证。

### 明确的管理操作

下表是独立命令。管理作用于所有客户端。开始记录后由服务计时，终端退出不会停止记录。确认使用当前的会话号和记录号。

| 操作 | 命令 |
|---|---|
| 启动空闲服务 / 查看状态 | `pe-monitor service start` / `pe-monitor service status` |
| 核实管理请求结果 | `pe-monitor result $requestId --json`，仅当前实例最近 128 个已处理管理请求可查 |
| 前台诊断服务启动错误 | `pe-monitor service run`，与已有实例互斥 |
| 建立 RAW 连接 | `pe-monitor connect --channel 0 --mode listen --bitrate 500k`。按实际速率及应答条件选值，`--raw` 可省略 |
| 带协议连接 | `pe-monitor connect --profile bench --channel 0 --mode listen`，根据现场明确选择 `listen` 或 `normal` |
| 定时记录 | `pe-monitor record start --session $sid --duration 60 --output .\run01 --notes "实验条件"`。不指定时长则手动结束 |
| 提前结束 | `pe-monitor record stop --session $sid --record $rid`，用记录状态返回的 `record_id` 替换变量 |
| 断开和退出 | `pe-monitor disconnect --session $sid`，空闲后再用 `pe-monitor service stop` |

使用 `--json` 可输出单条 JSON，监控使用 `--jsonl`。日志写标准错误。退出码 0 成功，1 程序错误，2 参数或配置问题，3 设备失败，4 目标数据未出现，5 文件失败，6 记录不完整，7 服务或协议不可用，8 会话或记录冲突，9 明确违反规则，10 观察窗口或统计覆盖不足，130 用户中断。管理请求超时后先核对现有状态，避免重复操作。

## 文件与时间

每次记录独占新目录。SQLite 为主记录。V2 保存原始帧、会话、事件和完整性标志，RAW 时 `decoder=null`，带协议时嵌入经摘要核验的协议快照。V1 只读兼容。`analyze`、`replay`、`export` 默认优先读取快照，缺解析依赖时提示并退回 RAW，损坏的定义须显式指定 `--raw` 跳过。指定 `--profile` 时使用登记的别名，加载失败即报错。`metadata.json` 是终态辅助文件。记录在接收批次之间起止，每批最多 512 帧。GUI 已接收、已处理、已提交是三种不同进度。记录完整仅说明记录范围内交给 PC 的原始数据成功保存。心跳跳号、上游发送缺口、设备缓存错误、处理队列溢出和客户端历史覆盖分别解释。

时效判定使用主机单调时间。批内可共享主机时标。SDK 报告的有效时标按 0.1 ms/码统计间隔，回退或来源切换时分段。导出固定生成 `frames.csv`、`events.csv` 和 `metadata.json`。原始表按会话序号保留所有选中报文。解码视图另存 `decode_issues.csv` 和按 ID 区分的信号 CSV，`time_s` 基于首帧的主机相对秒，保留设备原码、有效位与信号质量。可用 `export --start 2 --end 4` 选起止秒。不会把不同报文插值为同拍。信号缺测不填零。原始记录未封存时可检查已提交前缀，输出必须保留不完整状态。

## 测试

基础安装先运行上面的无硬件演练。以下 pytest 回归需要安装 `[gui,dbc,test]`。

```powershell
$env:QT_QPA_PLATFORM = "offscreen"
$env:PE_TEST_PIPE = "1"
python -m pytest -q A09_Tools/PeMonitor/tests
```

只有正常 Windows 登录会话设置 `PE_TEST_PIPE=1` 才执行本机管道测试。其他测试包括离线 GUI、驱动替身、并发请求、记录异常、回放和只读边界。专用 `tests/load_capture.py` 默认 5,300 帧/s，持续 1,800 s，创建新目录并校验序号与载荷。用 `--rate 10600 --seconds 60` 检查超载。加 `--raw` 运行原始组。两组均只使用合成数据，测试报告保存在输出目录的 `result.json`，记录受损时仍然返回失败。
