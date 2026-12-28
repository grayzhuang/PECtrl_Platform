# 板端记录与独立测量

以下命令在平台根目录运行，`$hw` 指向 `.agents/skills/pectrl-hw-debug/scripts`。脚本只向标准输出写 JSON，输入错误时检查退出码和报错。保留采集原件。格式不匹配时先在工作副本中映射已核实的列，记录原列名、单位、比例、时基和导出方式。不要用缺省零填补缺列、丢帧或缺失样本。

## 板端 CSV

[trace.py](../scripts/trace.py) 读取单次采集的 UTF-8 逗号分隔文件，允许 BOM。表头不区分大小写。同一字段只能出现一次。至少有一个事件或时间字段和一列诊断量。整数支持十进制与 `0x`，布尔量支持 `0/1` 和 `true/false`。其他列保留在原文件中，不参与自动解码。多个测量文件分别分析。

下表采用当前 C 变量名。脚本保留旧版导出列名供历史 CSV 使用。在线观测按对应固件的大小写和作用域选择符号。分次查询的标量不能直接拼成一行。

| 标准列 | 接受的原始变量名或含义 |
|---|---|
| `event`、`sample` | `Target.In.Evt`、`Target.In.Sample`。事件、采样号和文件行号分别记录。 |
| `time_us` | `Raw.IRQ_Time` 或 `irq_us`。入口计时值，单位 μs。外部记录保留测量点定义。 |
| `nominal_us` | `Target.In.Now`。首拍定基后按名义周期推进，不用于证明中断耗时或对齐外部波形。 |
| `faults`、`trip_phases` | `Target.Out.Flt`、`Target.Trip_Phs_Mask`。按[故障定义](../../../../A04_Interface/Drive_IO.h)解码。相掩码累计入口和出口跳闸，不能直接归因于本拍出口。 |
| `zero_count`、`zero_pending`、`zero_ready`、`zero_reason`、`zero_bad` | `Target.Zero` 下的 `Cnt`、`is_Pending`、`is_Ready`、`Reason`、`Bad_Ch_Mask`。 |
| `rdc_flags`、`spi_errors` | `Target.RDC.Flt`、`Target.SPI_Err`。旋变芯片低八位与板端诊断高位分别解释。 |
| `adc_ready`、`adc_misses`、`reentries` | `Raw.is_ADC_Ready`、`Target.ADC_Misses`、`Target.Reentries`。后两项是累计计数。 |
| `request`、`inhibited` | `Target.Out.Gate_Req.is_Valid`、`Target.RTE.PWM.is_Inhibit_Cmd`。请求有效、输出许可和禁止命令分开判断，禁止回读另查 `Target.In.is_PWM_Inhibited`。 |
| `raw_io`、`offsets_used`、`enable`、`trip_exit`、`load_id` | 已解码的辅助列。有 `raw_io=0` 时跳过原始采集就绪检查，校零标为 `not_applicable`。 |

`--source` 默认为 `unknown`。实际板卡用 `board`，构造数据用 `synthetic`，仿真用 `simulation`。标签只记录声明的来源，不能认证固件。在本检出的 `Build/Simulink` 下，未声明来源的文件归为仿真。板端原始日志应从采集原件读取。二进制、CAN、串口和示波器专用格式需按当次通道配置或协议解码后再使用。不要用模型内置的 ADC 顺序或给定值补造实测帧。

以下数据仅为演示格式的合成记录，假设每行对应一次中断退出后的同步快照。

```csv
event,time_us,zero_count,zero_pending,zero_ready,zero_reason,zero_bad,faults,trip_phases
2199,220000,999,0,0,0,0,0,0
2200,220100,1000,0,0,0x20,0,1,0x09
```

```powershell
python -B "$hw/trace.py" $record --source synthetic --event 2200
```

预期事件 2200 的 `zero_state` 为 `commit_interrupted`，`PE_ZERO_INTERRUPTED` 与 `PE_F_TRIP` 同时可见，跳闸相掩码指向 A、U。现有数据没有独立门极或电流证据。

## 解读输出

- `first` 定位首次可见的故障、拒绝原因、坏通道、跳闸、旋变诊断、采集未就绪或非零异常累计计数。`last` 给出末条状态。`--event` 仅在唯一命中时生成 `selected`。若只有计数停滞或某个连续量偏离，需按原始记录与该工况判据另查。未识别的位保留十六进制值。
- 默认期望相邻事件递增 1，支持 32 位事件号自然回绕。已知抽取步长时用 `--event-step`。`discontinuities` 合计事件间隔不符和实测时间不递增的次数，可能包括抽取、重复、时钟回绕、记录重启或丢失，不能直接换算成丢帧数。先确认时基和段落再分析相邻关系。
- 对照记录版本的[目标声明](../../../../A00_Products/DTP/F28335/F28335_Target.h)和[采集设计](../../../../A08_Doc/Architecture.md#采集和保护)核对通道顺序、拒绝位、位置和整帧资格。没有通道级异常不证明整帧已接收。
- `count_incomplete` 只说明记录时尚未收满。`rejected_or_interrupted` 需结合拒绝位。`pending_review` 等待出口复核。`commit_unconfirmed` 表示计数已满但没有确认提交。`commit_interrupted` 还要求未就绪且有中断原因。`ready` 只说明软件记录就绪。`check_snapshot_or_version` 提示记录相互矛盾，先核对快照时点和固件。`insufficient_data` 表示字段不足。结合[实现](../../../../A00_Products/DTP/F28335/F28335_Target.c)核对 `F28335_Target_Finish`，不要仅凭计数推断提交。

## 用共同触发点对齐示波记录

[align.py](../scripts/align.py) 读取带 `time_us` 和指定通道的单段 UTF-8 CSV。通道名区分大小写，数值已经按确认过的比例换成声明的单位。先确认是同一次试验、同一物理触发沿，且两个时基在所选窗口内的相对漂移可忽略。没有共同标记或实测时基时不执行对齐。

```powershell
python -B "$hw/align.py" $scope --channel $channel --unit $unit --trigger $edge `
    --board-trigger-us $boardTrigger --scope-trigger-us $scopeTrigger `
    --event-us $measuredEventTime --max-skew-us $allowedSkew
```

三个时间均以微秒输入。`--event-us` 取板端实测时标，`--max-skew-us` 由本次测量要求和采样分辨率确定。工具按共同触发点平移时基，返回最近样本、行号和带符号的时间偏差，正值表示样本晚于目标。仅 `matched` 返回读数。`outside_capture`、`skew_exceeded`、`ambiguous` 分别表示超出记录、偏差过大或两个点等距，均保留为未对齐。单点近邻结果不能替代连续波形、传播延迟和关断过程的独立检查。
