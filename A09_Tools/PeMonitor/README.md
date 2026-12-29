# PECtrl Monitor V0.6

Windows x64 本机 CAN 实验 CLI，供 AI、工位脚本和人工调试共用。默认只读，直接记录原始报文（RAW）。采集、回放和分析均可独立于 DBC 使用。[Agent 快速使用](Agent.md)给出查询和自动判定方法。[单帧实验](#单帧实验)提供完全隔离的模拟入口。

服务进程独占一台适配器的一个通道，GUI 与 CLI 共享会话号、顺序号和记录任务。**正常模式会参与 CAN 应答，关闭窗口后服务仍会继续接收。** 只有显式开通的新实验会话接受单帧提交。普通会话无法在线升级，GUI 没有发送入口。

## 批量实验

`pe-monitor experiment` 每批用一份 JSON 重复 1～16 轮，客户端逐轮执行。设备仍归原服务，普通会话继续只读。`preview`、`locate`、`verify` 和 `compare` 完全离线。`run` 要求已经明确的活动会话和相应操作授权。V0.6 可直接[复核主机接收间隔](#复核主机接收间隔)，也能在下一轮主动记录接收函数耗时。

### 无硬件演练三轮

从工程根目录用基础安装执行。示例脚本使用随机命名管道和独立模拟节点，不接管默认服务。保留整个输出目录，重复实验请选择新目录。

```powershell
$demo = "A09_Tools/PeMonitor/examples"
$plan = "$demo/echo-demo.json"
pe-monitor experiment preview --plan $plan --json
python "$demo/tx_smoke.py" --simulate --experiment $plan --output Build/echo-a --json
pe-monitor experiment verify --dir Build/echo-a/run --output Build/review-a --json
pe-monitor experiment locate --file Build/echo-a/run/round1/record/capture.sqlite --id 0x5A1 --frame std-data --before-ms 20 --after-ms 20 --output Build/response --json
python "$demo/tx_smoke.py" --simulate --experiment $plan --output Build/echo-b --json
pe-monitor experiment compare --base Build/echo-a/run --candidate Build/echo-b/run --output Build/diff --json
```

[示例计划](examples/echo-demo.json)只引用同目录的[回显动作](examples/bench_echo.json)。脚本只接受原合成动作和 `synthetic` 来源。每轮独立记录 2 s。预期三个槽位各调用一次，`passed=3`，脚本同时给出 `driver_calls` 和独立复算 `verified`。可另选新目录并加 `--scenario lost` 验证提交回执丢失。原执行返回 7，后续轮未执行。即使第一轮后来复算通过，也不改变原执行状态。

### 在已有记录或已确认的会话上工作

[RX 示例](examples/rx-demo.json)是通道 0、500 kbit/s、只听、标准数据帧 `0x140` 的合成用例。实际使用请按已确认的工况、帧定义和门限保存计划副本。`source` 区分 `synthetic` 与 `device`，不会创建数据源。`bus.bitrate` 支持整数 bit/s 或 `"500k"`、`"1M"` 等配置。与会话不同返回 8，前台不改速率。单轮时长 `duration_ms` 以毫秒计。轮间有分析时间，不能用分轮结果证明连续覆盖。

- `checks` 中每项有唯一 `name`、整数 `id`、明确 `frame` 和 `kind`。`presence` 可用 `max_silence_ms`，`length` 要求 `dlc`，`period` 要求 `expected_ms / tolerance_ms` 并可指定 `min_intervals`，`counter` 要求 `byte / step / modulus`。时间用数值。规则共用同一条原始序列，独立判定，主机静默和设备时标周期分列。
- 可选 `context.before_ms / after_ms` 用主机时间截取首个反例或回显周围的闭区间。保留同刻全部原帧。诊断窗口缩短单独报告 `context.exit_code=10`，不会把原规则结论改成成功。
- `verify --plan P --input F1 --input F2 ...` 的输入数等于轮数。RX 输入逐个指定 V1/V2 封存库，回显指定含 `record/` 的单轮目录。旧数据不能补造原执行身份。`verify --dir D` 用本组冻结的输入重新计算，原件和旧报告不改写。
- `locate --file F` 选 `--seq N` 或 `--id ID --frame TYPE`。可加 `--byte 4 --mask 0xFF --value 0xFF`。需同时给 `--before-ms / --after-ms`。单独定位的 4、6、10 分别表示确认未命中、记录不完整、覆盖不足。实际窗口见 `event.json` 和 `frames.jsonl`。
- 所有写入操作用新的本机 `--output D`。组终态在 `summary.json`，每轮见 `round1/evaluation.json` 等。运行结果只在 `operation=experiment.run`、退出 0、`result=PASS` 且计划轮数全部通过时才合格。预览、定位、复核和比较的 0 各自只说明对应操作成功。

仅在操作者已确认本轮录制及目标会话后执行下面的 RX 命令。`$sid` 和实验声明由调用方明确传入。

```powershell
pe-monitor experiment run --plan $rxPlan --session $sid --board $board --firmware $build --condition $condition --output $out --json
```

回显批次须满足[原有隔离实验条件](#已授权的隔离实验)，执行时还要给出 `--digest` 和完整 `--slots A-B`，如明确批准的三个槽位 `1-3`。额度和有效期由原服务决定。批次不支持固定帧、不连接、不开通、不重试、不续期。中断和回执不明时只查原任务。保持原有单次入口用于已授权的单独操作。

`compare` 仅比较原生运行目录。来源、标准化计划、服务版本、时钟、工况和硬件须可比，实物需板号与固件声明。固件标识可以变化。基线须通过，候选失败可报告已完成前缀。差值为候选减基线，比较结论以原规则为准，缺少可比条件返回 10。`comparison.json` 保留原值、差异与阻断原因。

### 复核主机接收间隔

已有 RX 批次时先执行 `pe-monitor experiment verify --dir $run --output $review --json`。用新的输出目录，保留原计划与原件。只要有一条 `presence.max_silence_ms`，就能在旧记录上定位超限。超限返回 9，原批次停在失败轮，复核不会接入服务或补采。

下面的[合成源](tests/batch_load.py)在普通 Windows 登录会话创建随机管道，每 10 ms 产生两个不同 ID 的帧。设备计数按固定周期递增，主机按实际到达时间判定。只需基础安装，退出 9 时也应保留结果。输出目录每次另选。

```powershell
python A09_Tools/PeMonitor/tests/batch_load.py --rate 200 --seconds 30 --rounds 1 --trace --output Build/rx-timing
pe-monitor experiment preview --plan Build/rx-timing/load.json --json
pe-monitor experiment verify --dir Build/rx-timing/run --output Build/rx-review --json
$round = (Get-Content Build/rx-review/summary.json -Raw | ConvertFrom-Json).rounds[0]
$round.rx_diagnosis
Get-Content Build/rx-review/round1/rx-gaps.jsonl | ForEach-Object { $_ | ConvertFrom-Json }
```

| 证据 | 怎么读 |
|---|---|
| `rounds[i].rx_diagnosis` | `violations` 是超过主机上限的规则命中次数。相同边界类型及左右时刻只计一个 `intervals`。`first` 按最早截止时刻选，`longest` 按时长选。`line` 从 1 开始。扫描 `COMPLETE` 与检查是否通过分别判断 |
| `roundN/rx-gaps.jsonl` | 每行一段。`LEADING / BETWEEN / TRAILING` 分别表示首段、相邻目标、尾段。`hits` 给出各规则的实际序号、限制、截止时刻与同一对帧的设备间隔。`OTHER_TRAFFIC` 表示开区间内有其他原帧。`NO_INTERVENING_FRAME` 只说明本机记录在这段内没有原帧 |
| `roundN/evaluation.json` | 逐条看 `checks`、原库完整性和摘要。原库记录的本轮录制队列丢失帧数为 `record_queue_lost`，缺值为 `null`。现有库没有本轮处理队列丢失计数，`process_queue_lost` 为 `null`。整轮目标缺席见 `TARGET_ABSENT`。未设置静默上限为 `NOT_REQUESTED`，原件或主机时标不可信为 `UNAVAILABLE`。这两类不生成区间文件，空文件表示已扫描且无超限 |
| `roundN/record/rx-trace.jsonl` | 仅显式开启计时时写入。每个非空返回一行，另有头尾。用序号与原库配对。`right_same_host_frames` 包含所有同刻帧，可能跨多次接收。单次返回帧数看 `receive_timing.return_frames` |

只在普通 RX 计划顶层加入 `"rx_trace": true` 才开启计时。预览列出能力 `rx_trace_v1`、最大非空返回次数 65536 和固定数据区 3.5 MiB。默认关闭，旧服务可继续普通采集。要求计时时若服务缺少能力或会话已开通发送，录制前返回 8。客户端不会更换服务。回显计划不接受该字段。

主机静默、设备周期和高分辨率调用耗时分别计算。首次违反的 `event.json` 可能位于无帧的窗口，按 `hits[].previous_seq / seq` 重新 `locate` 查看真实两端。接收计时只在相邻非空返回可配对时给出。`receive_ns`、`empty_total_ns` 和 `outside_ns` 分别是右端非空调用耗时、中间空调用累计耗时和其余时间。三个量均可能含线程暂停。缺计时或无法配对时不推断原因。

原库封存后才写计时文件。计时超过容量时保留连续前缀，原始采集继续。要求计时但证据缺失、错配或损坏返回 6，已确认写入失败返回 5。仅计时截断返回 10，已有独立违反仍返回 9。`compare` 要求计时开关一致，开启时还要证据完整、计时实现可比。原始判定、原执行与 `differences` 一并查看。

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

## 单帧实验

### 先用合成节点验证脚本

基础安装可以在普通 Windows 登录会话中执行下列演练。选择一个尚未使用的输出目录。示例只启动带随机后缀的独立模拟管道，使用虚构的应答节点和同一解释器下的 CLI 子进程。隔离失败即退出。无需 SDK、GUI、DBC 或真实适配器。

```powershell
pe-monitor tx preview --spec A09_Tools/PeMonitor/examples/bench_echo.json --json
python A09_Tools/PeMonitor/examples/tx_smoke.py --simulate --scenario ok --output Build/Monitor/echo01 --json
pe-monitor tx verify --dir Build/Monitor/echo01/round1 --json
```

[模拟脚本](examples/tx_smoke.py) 的 `ok` 场景按顺序运行三轮。每轮只在前一轮通过后开始，生成独立的 `round1`、`round2`、`round3`。报告的 `source=synthetic` 只说明软件闭环。`--load` 可选 `idle`、`rated`、`burst`、`slow`，分别用于空闲、5,300 帧/s、每 50 ms 集中交付 265 帧及记录线程写回执前额外等待 150 ms。背景帧以各自实际记录区间的源序号和字节核对。

| `--scenario` | 预期结果 | 脚本行为 |
|---|---|---|
| `ok` | `PASS`，0 | 三个不同标识，每轮一条匹配响应 |
| `fixed` | `SUBMITTED`，0 | 驱动接受固定字节，只做一轮 |
| `status` / `silent` | `FAIL`，9 | 分别保留错误状态、完整观察窗内无应答的证据 |
| `missing` | `INCONCLUSIVE`，6 | 缺少封存事件。保留已经写出的结果，不能宣称通过 |
| `lost` | `ERROR`，7 | 丢失提交回执后只查原任务并离线复核。`verified` 可为 `PASS`，原请求仍按未确认退出 |

### 审核一项动作

[回显示例](examples/bench_echo.json) 规定标准数据帧 `0x5A0`，载荷 `A5 01 TT TT TT TT`。四个 `TT` 由服务生成，同一开通期内不重复。对端按原字节顺序返回 `0x5A1`、`5A 81 TT TT TT TT 00`。示例状态码为 0，窗口为 100 ms。[固定示例](examples/bench_mark.json) 只提交 `0x5A2`、`AA 55`。两个示例中的 ID、500 kbit/s 及字节都仅供替身演示。

动作是最多 4 KiB 的 UTF-8 JSON。`schema=1`，`device` 固定索引、通道和整数 bit/s。仅支持经典 CAN 标准数据帧，ID 用十进制整数 0～2047，字节用单空格分隔的两位十六进制。`fixed` 使用 1～8 字节 `request.data`。`echo` 使用 1～4 字节请求前缀，响应须为不同 ID、1～3 字节前缀、原四字节标识及一个状态字节。`timeout_ms` 为 20～500。运行命令不能临时改写 ID、字节和判断规则。没有周期发送、自动重试或回灌。

### 已授权的隔离实验

需要已审核的动作原件与独立留存的 SHA-256、核实过的适配器和隔离测试节点。主机实发、适配器行为和总线帧数须用独立分析仪验证。以下接口中的变量由操作者传入。预览摘要用于比对内容，不授予操作许可。不得把合成示例直接用于现场总线。

| 阶段 | 接口和约束 |
|---|---|
| 启动 | `pe-monitor service run --tx-spec $spec --tx-sha256 $digest` 在新进程前台固定一项动作，需与已有服务互斥。普通 `service start` 不加载动作 |
| 开通 | 在另一终端执行 `pe-monitor connect --index $index --channel $channel --mode normal --bitrate $rate --tx-digest $digest --tx-limit $limit --json`。新会话配置须完整、明确、与动作匹配。省略 `--tx-limit` 为 1 次，上限 16 次。省略两项发送参数则只读 |
| 执行 | `pe-monitor tx run --session $sid --digest $digest --slot $slot --output $out --json`。目录须全新且位于本机。序次从 1 开始，成功占用后不退回。一次开通从进入监控起有效 60 s，不自动延长。断开后不能复用 |
| 追查 | `pe-monitor tx status --session $sid --slot $slot --json`。检查任务号、阶段、调用事实、记录和旁证。可用 `result` 查原服务中尚未淘汰的管理请求。查询拿不到提交票据 |
| 撤销 | `pe-monitor tx cancel --session $sid --slot $slot --task $task --json`。只有 `CANCELLED_BEFORE_CALL` 确认该次调用已阻止。`ALREADY_COMMITTED` 表示已进入驱动，继续查原任务。撤销不产生另一个总线动作 |
| 复核 | `pe-monitor tx verify --dir $out --json`。指向单轮目录，读取 `record/capture.sqlite` 与 `record/tx.jsonl`。不依赖 `result.json`、当前配置或在线服务 |

每轮先录制、刷新发送意图，累计至少 100 ms 主机前窗。记录开始满 1,000 ms 或开通期已满时禁止新提交。服务在接收批次间争取一次单帧调用，指定 `SendType=1`，只接受返回数 1。[SDK 的帧结构](https://zlg.cn/data/upload/software/Can/CAN_cs_V3.10.pdf#page=16)和[发送接口](https://zlg.cn/data/upload/software/Can/CAN_cs_V3.10.pdf#page=44)用于核对参数。主机调用次数只约束本进程。接收按 2 s 定时封存，检查应答窗结束后至少 50 ms 的覆盖。前台等待预算为 15 s，超时不代表驱动已停止。

应答从调用前的主机时刻起算，包含截止时刻，序号须大于提交边界。扫描整库后，唯一合格的同标识响应才可通过。迟到、长度或状态错误返回 9。重复、前窗已有同标识、无法读取标识或时基不足返回 10。旁证缺失、缺行、摘要不符返回 6。只见 `intent` 时调用状态未知。`queue_ns`、`driver_ns`、`rx.observed_delay_ns` 来自主机单调时钟，值为零可表示同一时钟刻度，不能当作芯片响应时间。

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

只有正常 Windows 登录会话设置 `PE_TEST_PIPE=1` 才执行本机管道测试。若已有 V0.3 安装副本，可把 `PE_TEST_V03_SRC` 设为包含旧 `pe_monitor` 包的目录，验证旧 CLI 与 GUI 附加新只读服务。其他测试包括离线 GUI、驱动替身、并发请求、记录异常、回放和只读边界。专用 `tests/load_capture.py` 默认 5,300 帧/s，持续 1,800 s，创建新目录并校验序号与载荷。用 `--rate 10600 --seconds 60` 检查超载。加 `--raw` 运行原始组。两组均只使用合成数据，测试报告保存在输出目录的 `result.json`，记录受损时仍然返回失败。


### 复现接收计时与观察负载对照

在正常 Windows 登录会话，使用完整依赖。选择空闲工位并保留运行时其他活动的记录。下面的[对照脚本](tests/rx_trials.py)会启动多个独立合成服务、离屏 GUI 和本机空进程，预热加正式试验约需 15 分钟。全部走随机管道，不触及默认会话。正式单轮对照独立于最后两项批次回归，每项都执行自身的停止规则。任何一份失败都保留原始结果，脚本最终返回非零。

```powershell
python A09_Tools/PeMonitor/tests/rx_trials.py --output Build/rx-trials
python A09_Tools/PeMonitor/tests/rx_report.py --dir Build/rx-trials --output Build/rx-costs.json
```

- `schedule.json` 固定顺序。200 和 5300 帧/s 分别做 3 对开启、关闭，第二对颠倒顺序。200 帧/s 下以同组开启计时且仅用 CLI 的一份作为共同参照，另测状态查询、按 ID 聚合、逐帧显示和额外空进程。最后沿用 5300 帧/s 带 GUI 三轮和 10600 帧/s 无 GUI 单轮。
- 每份 `measurement.json` 保留服务侧进程 CPU 时间、峰值工作集、写线程结束时刻、实际负载时间表、CLI 和队列信息。`cli.json` 是正式命令返回。观察端记录在 `viewer.json`。测量目录下的 `run` 可供独立 `verify`。
- [统计脚本](tests/rx_report.py)仅读取上述合成样本。它逐个核对原库摘要、事件端点、设备计数和计时行覆盖，包含零间隔的分位数按目标分开计算，首尾单列。`costs` 逐对列出开启减关闭的差值及其中位数。该对照用于量化本次机器上的观测成本，不能替代实物验收。
