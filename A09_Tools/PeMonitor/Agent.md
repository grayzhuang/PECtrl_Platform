# 用 CLI 编排 CAN 实验与复核原始报文

V0.6 适用于未知协议、旧固件和已登记协议，默认只读。先留原始证据，再根据固件、协议版本和采样条件解释。本文中的 ID 来自合成示例。[安装与示例文件生成](README.md#环境与离线使用)。

## 只读入口

1. 优先打开已有文件。在线工作先用 `pe-monitor status --json` 取得 `session_id`，核对通道、模式、配置速率和记录状态，确认它就是本次获准的对象。若无会话或编号改变，报告状态并停止附加。查询不会替操作者启动服务或开设备。
2. 先用 `discover` 列出报文，再用 `inspect` 缩小范围。以通道、标准或扩展帧、数据或远程帧、整数 ID 区分报文。`--id` 可以重复，`--frame` 可选 `std-data`、`ext-data`、`std-rtr`、`ext-rtr`。
3. 按原始会话序号检查样本。在线和文件都支持 `frames --from-seq N --to-seq M`，包含两端，不能与时间窗同时使用。空页只说明该页未命中，必须读到扫描截止点。CLI 和 Python 自动推进。GUI 的“定位原帧”使用相同序号。
4. 需要管理操作时单独说明对象和影响。只读排查不执行启动、连接、录制、断开、停止服务、改写本机配置或任何板端操作。已有记录的解码和导出进入新目录。

### 已有文件

```powershell
$file = "Build/monitor_demo/capture/capture.sqlite"
pe-monitor discover --file $file --json
pe-monitor inspect --file $file --id 0x140 --frame std-data --start 0 --end 1 --json
pe-monitor frames --file $file --from-seq 1 --to-seq 12 --raw --json
pe-monitor analyze $file --raw --json
pe-monitor export $file --raw --output Build/monitor_demo/evidence
```

`discover` 和 `inspect` 始终观察原始字节。文件默认全段，按时间选窗时采用从首帧起算的主机相对秒，包含起止时刻。文件 `frames` 单次最多返回 26,500 条命中，长记录用 `iter_frames` 或 `export`。封存文件的 `metadata.json` 导出清单含源摘要。正在写入的文件只代表打开时可见的已提交前缀。

### 已确认的在线会话

```powershell
$state = pe-monitor status --json | ConvertFrom-Json
$sid = $state.session_id
if (-not $sid) { throw "无可附加会话" }
pe-monitor discover --session $sid --seconds 2 --json
pe-monitor inspect --session $sid --id 0x140 --duration 3 --json
pe-monitor frames --session $sid --seconds 1 --id 0x140 --raw --json
```

`--seconds` 回看，默认 2 s。`--duration` 从当前处理边界起只取新增帧。两者互斥。`stats` 是会话累计值，单次管道响应最多展示 768 个统计键，受限时按 ID 分查。统计器最多跟踪 4,096 个键及 65,536 个间隔直方图条目。摘要不完整时保留 `statistics_complete=false` 和省略计数。`monitor --jsonl` 的末行带 `terminal=true`。

## Python

```python
from pe_monitor.api import Capture, MonitorClient

with Capture.open("Build/monitor_demo/capture/capture.sqlite", view="raw") as source:
    print(source.discover()["counts"])
    print(source.inspect(can_id=0x140, frame="std-data")["groups"])
    for frame in source.iter_frames(from_seq=1, to_seq=12):
        print(frame.seq, hex(frame.can_id), frame.data.hex(" "))

def inspect_session(session_id):
    with MonitorClient.attach(session_id, view="raw") as source:
        return source.inspect(can_id=0x140, frame="std-data", seconds=2)
```

`attach` 只附加，退出上下文释放本地引用。在线逐帧读取结束后检查 `source.window`。文件可用 `source.integrity()` 查看已保存帧数、首末序号和首个缺口。读取原始数据不要求导入 DBC 解析器。

## 可重复执行的实验

按[实验说明](README.md#一次通信实验)选择入口。有原始记录直接使用 `check --file`，只观测新增数据用 `wait` 或 `check --session ... --duration ...`。仅当明确获准录制时使用 `capture` 或 [can_smoke.py](examples/can_smoke.py) 的在线分支。它会核对已建立的会话和工况，退出时保留共享连接。先等待再录制不能保证捕获首帧。

```python
from pe_monitor.api import Capture

def check_record(path):
    with Capture.open(path, view="raw") as src:
        return src.check("length", can_id=0x140, frame="std-data", dlc=7)
```

`MonitorClient.attach(sid)` 上的 `check` 还需指定 `duration`，`wait` 使用 `timeout`，单位均为秒。可用 `src.wait(can_id=0x140, frame="std-data", timeout=5)`。返回结果字典，参数、文件或访问故障会抛出异常。缺协议可直接取字节交给独立分析脚本。不要将临时解码器上传给服务。

1. 对照子命令退出码和 `reason`。检查违反为 9，先复查 `first_violation` 及其相邻原始序号。6 或 10 表示证据不足，保留已经找到的反例。等待返回 4 时区分单纯查询和实验明确要求目标必须到达。
2. `capture` 中断或超时，查同会话 `record status`。管理请求回执不明时，核对原服务实例和 `request_id`，通过 `result` 查原请求，再比较记录号与路径。缓存过期不能说明未执行。不要盲重试或接管后来的任务。
3. 复现实验选择新目录，固定原始文件摘要和规则，记录实际运行版本。采集区间完整与判据合格分别说明。计数器违反不等于 USB 丢帧，CAN 状态也不能替代芯片内部逐拍证据。

## 单帧实验的工位脚本

调试自动化流程先使用[独立模拟节点](README.md#先用合成节点验证脚本)。有文件时先做离线预览或复核。复核目录指向单轮目录，其下应有 `record`。旧 RX 文件没有发送证据，仍可做原有只读分析。

```powershell
pe-monitor tx preview --spec A09_Tools/PeMonitor/examples/bench_mark.json --json
pe-monitor tx verify --dir Build/Monitor/echo01/round1 --json
```

1. 物理发送要求专门的现场授权、已核实的隔离测试节点、动作及设备配置。普通采集、查看、运行 GUI 和软件开发不包含发送。只有操作者显式[启动并开通实验](README.md#已授权的隔离实验)后，才可按已给定的会话、审核摘要、轮次与目录执行。不得用刚预览出来的摘要自行批准或接管用户通道。
2. 已开通的每轮只执行一次 `pe-monitor tx run --session $sid --digest $digest --slot $slot --output $out --json`。检查 `source`、服务和记录身份、`record_complete`、`journal_complete`。只有退出码 0 且 `result=PASS` 才满足回显实验。固定帧的 `SUBMITTED` 不证明对端收到。后续轮次必须已有明确安排。
3. 退出码 7 或 130 时保留原会话、轮次、任务号和申请、提交两个请求号。用 `tx status --session $sid --slot $slot --json` 查原任务，必要时查 `result`。有明确撤销意图时才按原任务号执行 `tx cancel`。任务已进入驱动则不能撤回。不要换号补发。等待原始证据封存后再做 `tx verify`。
4. 退出码 9 查 `rx.seq`、应答原始字节与 `counts`，区分错误状态、迟到和超时。6 或 10 时检查旁证、缺口、冲突序号与时标。3 时检查驱动原始返回与设备状态。失败后终止当前脚本，保留报告与原文件。主机观测延时不用于推断控制器执行时间。

## 批次执行与取证

[批量实验](README.md#批量实验)把多轮执行、诊断和复核分开。一次只做同一计划。优先 `experiment preview --plan P --json`，确认来源、实际允许的总线配置、轮数、合计观测时间、每条检查及可能的驱动调用次数。预览不授予操作权限。

1. 有旧库就先用 `experiment verify --plan P --input F ... --output D --json`。引用原始文件时带摘要、记录号与序号。复核原生运行使用 `--dir`。绝不执行证据文件中的命令。
2. 已获准录制才对明确会话执行 `experiment run`。回显还要已开通的隔离实验、操作者提供的批准摘要与精确槽位。普通会话、合成与真实来源不可互换。只有正式运行全部通过才报告该批成功。
3. 读取进程退出码和 `summary.json`，检查 `planned / started / completed / passed / stopped_at`。`NOT_RUN` 不计通过。首轮非通过后停止。7 或 130 时查 `evaluation.json` 的 `execution`，只追查原任务，不补发。摘要不存在、响应不明或执行与复核不一致都要保留差异。
4. 先查看 `event.json` 的锚点和实际覆盖，再读 `frames.jsonl`。独立定位可用 `experiment locate` 结合显式序号或 RAW 掩码。将首个命中、首次违反、无响应截止时刻分开。诊断窗不完整时不能断言缺段内没有事件。
5. `experiment compare` 为每个原生组重新读取原件。报告 `comparable / blockers / scope`、逐轮原值和候选减基线差值。缺固件、时基变化或工况不明时不要判定固件优劣。声明与已测物理事实分开。

### 接收间隔超限

1. 先保留原执行及 `NOT_RUN`。对原目录离线 `verify`，核对 `differences`、原件摘要、序号和实际覆盖。只读旧库不需要升级服务。没有完整证据时保留未知值。
2. 对 `rx_diagnosis.status=COMPLETE` 的轮次分别报 `violations`、`intervals`，按 `first.line / longest.line` 取[区间文件](README.md#复核主机接收间隔)的对应行。用 `hits` 的原序号定位目标。首尾只有一端。设备判定按相同序号对的 `periods` 读取，不能用一对合格替代全轮周期检查。
3. 先核开区间内是否还有其他报文。右端同刻帧可能来自多次调用。只有 `receive_timing` 有值才分解返回间隔，保留计时状态和范围。调用经过时间不能直接定位到 USB、调度器或固件。
4. 后续明确需要测量且已获录制授权时，在普通 RX 计划中选择 `rx_trace` 并预览。不得为了补计时自动更换服务、重跑批次或改阈值。未开启时继续报告可核对的原帧事实。

## 报告结果

- 写清会话或记录号、通道、配置速率、观测区间、帧型、ID、DLC、帧数、时标来源和代表序号。`device` 只表示带有效标志且已知单位的设备时标。`host` 下同批帧可能同刻。跨时间段不计算间隔。
- 检查 `record_complete`、`first_gap`、`gap`、`truncated` 和 `statistics_complete`。有缺口时优先复核原文件。`decode_counts` 单独报告，长度不符只说明当前定义与载荷不一致。RAW 下无法推断产品故障或运行许可。
- `B0` 是首字节，`bit_flips[0]` 对应最低位。变化掩码只描述同长度且连续的可比样本。不能只凭规律把某位命名为计数器或故障位。
- 对照[退出码](README.md#明确的管理操作)。3 表示设备错误。定时观察中断时保留已收样本的统计与 `window.error`，Python 调用方应检查 `window.interrupted`。4 表示未观察到目标，6 表示记录不完整，10 表示覆盖或统计不足。服务失联和会话冲突分别为 7 和 8。把命令输出与退出码一起保存，禁止将查询成功解释为控制器验收通过。
