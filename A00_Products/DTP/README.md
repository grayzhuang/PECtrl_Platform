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
| [启动与复位权限](Product_Cfg.c#L97) | [板端主入口](../../A01_BSW/Drivers/F28335/F28335_Main.c#L161)启用自举。`Startup_Timeout` 为零时，[目标初始化](F28335/F28335_Target.c#L52)补入[板级期限](F28335/F28335_Target.h#L18)，通用 ASW 沿用 `Timeout` |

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
| 真实生效的参数 | `Target.RTE.Active` | `Cfg`、`Mtr`、`Gain`、`Base`、`Ver`、`Derived_Ver` |

## 修改后怎样生效

1. **源码配置**随目标重新构建和初始化生效。[参数构建](Product_Cfg.c#L115)统一校验、换算并生成离散系数。以电流环为例，输入看 `Cfg.Ki`，实际使用的积分系数看 `Gain.Ki_Ts`。不要直接改写活动组或手改导出的 `MotorParam.json`。
2. **受控标定**通过[标定请求](../../A05_RTE/Param_Calib.c#L11)准备候选，按[整组采用条件](../../A08_Doc/DualThreePhase.md#选参与标定)生效。停机可采用相电阻和四轴比例增益，速度运行中仅允许收紧速度给定斜率。板端示例尚未接入外部标定请求源。
3. **本地 Ovrd**由板端逐拍读取。判断是否生效时，先看命令来源和本拍收到的目标，再看运行状态、故障和门极请求。软件请求不能证明硬件已输出。
