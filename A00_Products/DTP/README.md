# 双三相驱动配置

**改电机**用 [Mtr_Param.c](Mtr_Param.c#L13)，**调控制和保护**用 [Product_Cfg.c](Product_Cfg.c#L14)，**调本地命令**看 [CCS 调试清单](#ccs-调试清单)。公开参数为软件回归用的合成示例，未做功率级标定。

## 电机与控制

| 要改什么 | 编辑位置 | 编辑时核对 |
|---|---|---|
| 默认电机 | [Product_Cfg.h · CFG_MOTOR](Product_Cfg.h#L13) | 板端初始化使用默认型号，修改编译默认值或库记录须重新构建。[PC 回放](../PC/Replay_Main.c#L36)和 [Simulink](../../A06_Simulation/Simulink/Sim_PWM_ISR.c#L23) 可在初始化前指定已编入的 ID，无需为每个工况重编。停机或复位保持原型号 |
| 电机本体 | [01 共差模电感](Mtr_Param.c#L14) · [02 自感与互感](Mtr_Param.c#L35) | 电阻按每相，磁链按每组。每台只填一种电感，另一种留零 |
| 周期、分频、相位 | [C01 控制时序](Product_Cfg.c#L19) | 相位从 0 计数。改周期时联查板端计数、模型步长及保护时限 |
| 旋变装配零偏 | [C02 位置反馈](Product_Cfg.c#L24) | 单位为电角 rad。绕组间的空间相移在电机库 |
| 四轴 PI、限压、解耦 | [C03 电流环](Product_Cfg.c#L27) | 共模用 `PE_MD`、`PE_MQ`，差模用 `PE_DD`、`PE_DQ`。两环的 `Ki` 都填连续增益 |
| 速度 PI、给定斜率 | [C04 速度环](Product_Cfg.c#L43) | 速度给定限幅和超速保护[共用 Spd_Max](Product_Cfg.c#L88) |
| 整机限矩、转矩斜坡 | [C05 转矩给定](Product_Cfg.c#L48) | 上下限包含零，斜率为零时关闭转矩斜坡 |
| 直轴边界、谐波 | [C06 电流给定](Product_Cfg.c#L55) | 启用谐波时同时核对[谐波表、数量及电角速度上限](../../A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h#L12) |
| 各桥电流、占空比、调制下限 | [C07 双桥限幅与调制](Product_Cfg.c#L61) | `Bridge[0]` 对应 ABC，`Bridge[1]` 对应 UVW。调制换算下限和母线欠压阈值分别设置 |

## 故障与启动

| 编辑位置 | 适用范围与边界 |
|---|---|
| [相电流](Product_Cfg.c#L72) | 六相独立计时。顶层 `On_Time`、`Off_Time` 只管过流确认和恢复。两桥的电流给定上限均须低于持续过流阈值 |
| [母线电压](Product_Cfg.c#L79) | 两桥共用阈值，分别计时。`Common_Flt.On_Time`、`Off_Time` 为零时，首个满足相应条件的有效样本即可确认。恢复确认后仍需满足整机复位条件 |
| [位置与速度](Product_Cfg.c#L85) | 机械角增量按单拍判断。超速使用独立的保护测速滤波，时间常数用秒 |
| [时序与 F16](Product_Cfg.c#L90) | 时间用 μs。CAN 断联按[心跳期限](F28335/DTP_Com.h#L13)判断。屏蔽 F16 仍保留断联记录，不清除已有锁存 |
| [启动与复位权限](Product_Cfg.c#L97) | [板端主入口](../../A01_BSW/Drivers/F28335/F28335_Main.c#L164)启用自举。`Startup_Timeout` 为零时，[目标初始化](F28335/F28335_Target.c#L52)补入[板级期限](F28335/F28335_Target.h#L18)，通用 ASW 沿用 `Timeout` |

## CCS 调试清单

在 Expressions 中展开 [`Target.Drive_Cmd_Ovrd`](F28335/DTP_Com.h#L21)。[冷启动](F28335/F28335_Target.c#L35)选 CAN，本地使能与复位均为低，模式为转矩，两个目标均为零。

| 本地编辑字段 | 含义 |
|---|---|
| `enb` | 只选择来源。假为 CAN，真为本地 |
| `is_Enb` · `is_Rst` | 电机使能请求、软件复位请求 |
| `e_Src` | `PE_TORQUE` 使用转矩给定，`PE_SPEED` 使用速度给定 |
| `Trq_Target` · `Spd_Target` | 整机转矩 N·m、机械转速 r/min。每拍只读取当前模式的目标 |

**多次编辑可能跨拍。** [命令采样](F28335/DTP_Com.c#L81)可以读到中间值。改模式和目标前应保持禁用并确认待机。运行或自举中切源会退运，旧来源的使能沿不能沿用。详见[命令与联锁](../../A08_Doc/Architecture.md#f28335-板端命令与通信)。

### 只读观察

| 核对内容 | Expressions 中展开的对象 | 重点字段 |
|---|---|---|
| 本拍收到的命令 | `Target.In` | `e_Cmd_Input`、`Drive_Cmd` 下的 `is_Valid`、`is_Enb`、`e_Src`、`Target` |
| 状态和故障 | `Target.RTE.Drive` | `e_Mode`、`Flt_Latched`、`First_Cause`、`First_Evt` |
| 软件请求和跳闸 | `Target` | `RTE.PWM.is_Inhibit_Cmd`、`Out.Gate_Req`、`Trip_Phs_Mask` |
| 真实生效的参数 | `Target.RTE.Param_Bank.Param[Target.RTE.Param_Bank.Active_Idx]` | `Cfg`、`Mtr`、`Gain`、`Base`、`Ver`、`Derived_Ver` |

## 修改后怎样生效

1. **源码配置**随目标重新构建和初始化生效。[参数构建](Product_Cfg.c#L115)统一校验、换算并生成离散系数。以电流环为例，输入看 `Cfg.Ki`，实际使用的积分系数看 `Gain.Ki_Ts`。不要直接改写活动组或手改导出的 `MotorParam.json`。
2. **受控标定**通过[标定请求](../../A05_RTE/Param_Calib.c#L11)准备候选，按[整组采用条件](../../A08_Doc/DualThreePhase.md#选参与标定)生效。使用下列独立请求区，不修改驱动命令。
3. **本地 Ovrd**由板端逐拍读取。判断是否生效时，先看命令来源和本拍收到的目标，再看运行状态、故障和门极请求。软件请求不能证明硬件已输出。

## CCS 参数标定

[F28335 RAM 工程](F28335/CCS/.cproject)通过 `PE_CCS_TUNE=1` 显式开放，[调试区的结构和单位](F28335/F28335_Target.h)由目标适配层定义。只操作 `Target.Param_Tune.Req`，观察 `Target.Param_Tune.Ack`。电机库、PWM、保护、ADC、派生系数、控制状态、索引和软件回执均不可直接编辑。重新上电丢失标定。示例配置只用于软件验证，实机使用前另行核定电机、范围、实时访问与联锁。

1. 确认 Req.Submit 为 0，读取当前实例活动版。填写 Base_Ver、递增且非零的 Req_ID、Action、Field_Mask 与 Edit 中的选中字段。按次冻结请求，重新使用旧编号不会重复采用。
2. 最后写 Submit=1，此后不再编辑。等待对应编号的 Ack.Status、Reason、Active_Ver 和 Applied_Evt，软件清零 Submit 后才能开始新请求。等待在线 PI 时可写 Submit=2 请求撤销。若 ISR 已提交则保留已采用回执，不能撤回。连续刷新显示的字段未必取自同一时刻。
3. 正常运行用 PE_PI_TUNE 联合或单独调增益，例如 MQ 轴掩码 0x0022，只填 Cur_Kp.X[1] 和 Cur_Ki.X[1]。速度斜率另用 PE_SPEED_RATE，只允许收紧。停机用 PE_EDIT 或 PE_DEFAULTS 准备草稿，再以新编号 PE_APPLY 生效，PE_DISCARD 放弃草稿。PE_SAVE 不支持。未选字段保持当前值。

| Field_Mask | Edit 字段 | 基础量与权限 |
|---|---|---|
| 0x0001～0x0008 的四个位 | Cur_Kp.X[0..3] | MD、MQ、DD、DQ，V/A |
| 0x0010～0x0080 的四个位 | Cur_Ki.X[0..3] | 同轴序，V/(A·s)，不预乘周期 |
| 0x0100、0x0200 | Spd_Kp、Spd_Ki | N·m/(r/min)、N·m/((r/min)·s)，在线需速度模式 |
| 0x0400 | Spd_Rate | (r/min)/s，运行时只收紧 |
| 0x0800 | Rs | 每相 Ω，仅限停机 |

| Action | 使用条件与字段 |
|---|---|
| 0 PE_EDIT、1 PE_DEFAULTS | 选中一个或多个字段，准备同一份草稿。默认值来自启动配置表和已绑定电机的记录 |
| 2 PE_DISCARD、3 PE_APPLY | Field_Mask 填 0。采用须待机、禁用、无故障，且已确认输出禁止 |
| 4 PE_SAVE | 未接入持久化，回报 PE_UNSUPPORTED |
| 5 PE_SPEED_RATE | 速度模式，掩码 0x0400，正且不高于当前斜率 |
| 6 PE_PI_TUNE | 运行中选取 0x03ff 内的非空子集。含速度增益时，整组等速度任务实际执行 |

**回执**按 [枚举定义](../../A05_RTE/Drive_RTE.h)读取。PE_QUEUED 表示载荷已冻结，PE_READY 表示候选已完成，仍在等采用条件。PE_IDLE 表示草稿操作完成。PE_APPLIED 确认整组生效，Applied_Evt 对在线 PI 是迁移拍，该拍输出仍来自原版。PE_DENIED 时查看 Reason，纠正后用新号重提。PE_TUNE_WAIT_SPD 和 PE_TUNE_WAIT_LIMIT 分别表示等待速度任务和等待解除限幅。撤销要等 PE_TUNE_CANCELLED 回执。读最终结果时应确认 Submit 已清零且 Req_ID 匹配。重复提交同号、同动作、同基准只能读取已有回执。

**停机示例**在版本 1 上修改电阻和 MQ 比例增益，使用新编号、Action 0 和掩码 0x0802。等 PE_IDLE 后再用更大编号、基准 1、Action 3 和掩码 0 申请采用。下一次编辑前根据 Ack.Active_Ver 更新 Base_Ver。每次编辑都从活动组起算，分次 EDIT 不叠加，其他在线请求也会占用草稿区。Edit 区只在初始化时预填一次，旧内容不能代表活动值。

**范围**由[产品层](Product_Cfg.c)检查。增益须非负且有限，积分离散量须有限，电阻和速度步长须为有限正值。示例还用两桥较小的峰值电流和 10 r/min 分别作为电流、速度参考误差。比例输出与一次积分增量之和不得超过轴限压或正负转矩限幅中较小的幅值。这两项筛查仅适用于示例参数，无法证明闭环稳定性或实机可调范围。切换与保护顺序见[时序与适用条件](../../A08_Doc/DualThreePhase.md#选参与标定)。
