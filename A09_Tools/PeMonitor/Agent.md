# 用 CLI 和 Python 复查 CAN 原始报文

V0.2 适用于未知协议、旧固件和已登记协议。先留原始证据，再根据固件、协议版本和采样条件解释。本文中的 ID 来自合成示例。[安装与示例文件生成](README.md#环境与离线使用)。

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

## 报告结果

- 写清会话或记录号、通道、配置速率、观测区间、帧型、ID、DLC、帧数、时标来源和代表序号。`device` 只表示带有效标志且已知单位的设备时标。`host` 下同批帧可能同刻。跨时间段不计算间隔。
- 检查 `record_complete`、`first_gap`、`gap`、`truncated` 和 `statistics_complete`。有缺口时优先复核原文件。`decode_counts` 单独报告，长度不符只说明当前定义与载荷不一致。RAW 下无法推断产品故障或运行许可。
- `B0` 是首字节，`bit_flips[0]` 对应最低位。变化掩码只描述同长度且连续的可比样本。不能只凭规律把某位命名为计数器或故障位。
- 对照[退出码](README.md#明确的管理操作)。3 表示设备错误。定时观察中断时保留已收样本的统计与 `window.error`，Python 调用方应检查 `window.interrupted`。4 表示未观察到目标，6 表示记录不完整，10 表示覆盖或统计不足。服务失联和会话冲突分别为 7 和 8。把命令输出与退出码一起保存，禁止将查询成功解释为控制器验收通过。
