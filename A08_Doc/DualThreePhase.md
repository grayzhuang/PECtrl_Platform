# 双三相 PMSM 公开算例

本例使用两套对称三相绕组、两个独立悬浮星点和两座两电平桥。一台电机对应一份可写状态。测试数据和保护阈值都是合成量。模型只检查控制计算与软件联锁，禁止直接用于实际功率级。

## 入口和所有权

| 层级 | 声明和实现 | 调用规则 |
|---|---|---|
| 数值算法 | [坐标变换与电流调节](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.h)、[调制](../A03_ControlLib/DTP/DTP_PWM_Mod.h)、[给定](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h)、[诊断](../A03_ControlLib/Common/Diagnostic/Flt_Diag.h)、[信号](../A03_ControlLib/Common/Signal/Sig_Proc.h) | `pe_control` 不访问寄存器。状态、输出和只读输入独立存放。失败时丢弃候选。 |
| 配置 | [Mtr_Param.c](../A00_Products/DTP/Mtr_Param.c)、[Product_Cfg.c](../A00_Products/DTP/Product_Cfg.c) | `Product_Cfg_Default` 取合成参数，`ASW_Param_Build` 生成离散系数。默认 ID 由 [CFG_MOTOR](../A00_Products/DTP/Product_Cfg.h) 选择。 |
| 应用 | [Drive_Ctrl.h](../A02_ASW/Drive_Ctrl.h)、[主状态](../A02_ASW/Drive_Ctrl.c)、[运动反馈](../A02_ASW/Motion_Fbk.h)、[控制单元](../A02_ASW/Mtr_Ctrl.c) | 独立回放使用 `Drive_Ctrl_Init` 与 `Drive_Ctrl_Step`。调用者提供新鲜快照与到期标志。`Mtr_Ctrl_Step` 可单独回放电机控制，调用方提供诊断和运动结果。两条路径均在本拍生成并消费四轴给定。 |
| 接口 | [Drive_IO.h](../A04_Interface/Drive_IO.h)、[换算服务](../A01_BSW/BSW_Service.h) | 输入为物理量。原始 ADC 码只在采集边界换算一次。F28335 上位命令只接收 V1.0 的 `0x010`，与本地 Ovrd 按来源整组选择。旧 `0x000`、`0x001` 不参与控制或回放，也不更新心跳。 |
| 整机 | [Drive_RTE.h](../A05_RTE/Drive_RTE.h)、[同步交接](../A05_RTE/Drive_RTE.c) | 冷启动用 `Drive_RTE_Init`。独立快照经 `Drive_RTE_Step` 进入，产品调度直接调用内部 `RTE_Path_Step`。每个采样事件仅执行一次控制。 |
| 仿真 | [虚拟帧](../A06_Simulation/PC/Drive_PC.c)、[回放接口](../A06_Simulation/PC/Drive_Replay.h)、[双三相电路](../A06_Simulation/Simulink/PeDualPlant.slx) | PC 和 Simulink 复用 C99 控制库。固定顶层的 `Controller` 按 PWM 事件调用一个 C Caller，用 Unit Delay 独立保存控制状态。Simscape 求解电气和机械状态。 |

每个头文件说明参数类型。单元调用要求输入、状态与输出区分离。整机调用先检查返回码。只有 `PE_OK` 表示完成本拍，本拍也可能因故障而禁止输出。`PE_WAIT` 表示等待首帧，`PE_DUPLICATE` 不重复推进，`PE_REJECTED` 或 `PE_INVALID` 不得继续采用旧输出。

产品适配层在本实例的 `Struct_F28335_Target.In` 准备当前快照。原始码帧的身份、时钟和固定限矩由本实例写入，虚拟接口仍需接收外部目标、模式与使能。外来工程量帧须核对身份、时标和质量。正常准入直接借用只读帧，切版或撤销复位授权才生成修正副本。重入拒绝保持外层帧和输出。

RTE 对首帧、重复帧、准入拒绝及外来帧整组初始化输出。本地原码续拍先清空请求、调用标志和速度观测，写入当拍故障，`Drive_Ctrl_Active_Step` 接着处理。运动、给定、反馈、四轴调节和双桥调制各自在本拍写完结果，未执行或失败的阶段交付零值。等待和首次取得调节资格时保留已完成的观测。待机仍检查实时故障，跳过速度调度和给定发布。

`ASW_Param_Build` 将零直轴转矩系数 `Trq_Factor_Zero_Dx`、两桥较小的电流峰值、两桥占空区间宽度与中点、斜坡步长和本地相对时刻写入 `Struct_Drive_Param`。初始化时按电机极对数计算电角速度换算系数，收紧速度斜率时同步更新步长。配置和派生量须同版使用。

在对称双三相、相峰值基准下，零直轴转矩系数 $K=3p\psi_{\mathrm{f}}$，其中 $p$ 为极对数，$\psi_{\mathrm{f}}$ 为每组永磁磁链（Wb）。速度和转矩模式将限后总转矩（N·m）除以 $K$（N·m/A），共模交轴按两桥较小峰值（A）对称限幅。默认合成电机的系数为 0.6 N·m/A，1.2 N·m 换算为 2 A。直轴和基波差模为零。可选谐波超出适用范围时撤销注入，保留基波。

<a id="direct-current"></a>

授权直接电流给定按直轴优先限幅，跳过谐波注入。设 $I_{\max}$ 为两桥较小峰值，$i_{d,\min}$ 为退磁下界，电流单位均为 A。先将直轴限制在 $[\max(i_{d,\min},-I_{\max}),I_{\max}]$，再用限后直轴 $i_d^*$ 计算剩余交轴上限

$$
I_{q,\max}=\sqrt{(I_{\max}-i_d^*)(I_{\max}+i_d^*)}.
$$

两个因子使用同一峰值，均非负。直轴占满峰值时交轴上限为零。交轴先按剩余幅值对称限幅，再按限后直轴对应的正转矩系数和本拍正、负限矩收紧。默认电机在 3 A 峰值、限矩为 $[-3,3]$ N·m 时，请求 $(-2,3)$ A 得到 $(-2,\sqrt{5})$ A。限幅不写回原请求。

给定不做稳态电压可行性检测、交点投影或弱磁搜索。电流调节与调制按各自的电压边界限幅。电压受限时，给定对应的转矩估计不能代替实际转矩或电流反馈。

整机命令 `In.Drive_Cmd` 使用 `Owner` 区分命令来源，`e_Src` 表示控制模式。`Drive_Cmd_Edge_Step` 分别识别使能和复位上升沿。外部工程量帧带有序号、时戳和转矩范围 `Trq_Lim`，同源同序号的重复命令不产生新沿。原码控制路径使用本地参数限矩。板端 CAN 按新交付判沿，本地 Ovrd 每拍采样使能与复位电平，保持不重发沿。转矩和机械转速分别保存在 `Trq_Target` 和 `Spd_Target`，只将所选给定交付给 `Drive_Cmd.Target`。两种来源均不生成命令序号。200 ms 只判断上位机心跳断联，`Cmd_Time` 仍用于限时外帧和速度结果。[板端接入和恢复条件](Architecture.md#f28335-command)与主机虚拟命令分开。四轴电流给定见 `Out.Cur_Cmd.Point.Cur`，使用前检查本拍的 `Out.Cur_Cmd.is_Valid`。

独立电机调用用一次 `Mtr_Ctrl_Step` 完成给定、调节与收尾，不再拆分发布和收尾。需要单独测试给定时用 `Cur_Cmd_Step`，该入口不负责电机状态提交。

独立 `Cur_Cmd_Step` 和整拍给定均消费已构建的参数组。外来机器及给定配置交给通用库入口。独立给定在运动尚未就绪或未授权直给时不推进斜坡。运动已就绪但角速度非有限或角度越域时，转矩源先更新斜坡，再停止换算并使本次给定无效。独立调用保留斜坡，独立电机单元在给定被拒绝时清零运行状态。

分阶段调用时，`Drive_RTE_Begin` 单独初始化输出，只有返回 `PE_OK` 才写入独立的 `Prepared`。用它调用 `Drive_Ctrl_Step` 后，在同一事件和窗口中调用一次 `Drive_RTE_Finish`。本拍初始禁止，只有全部条件通过才解除禁止。无故障的重复事件不推进运行状态。单独错窗保持禁止，不清调节器。缺样叠加错窗时，RTE 在返回前锁存故障并复位调节器。

故障字第 16 位（从零计）不再分配。硬件跳闸和按本产品判据确认的故障优先于使能和复位。外帧实例或参数版本错配按 `PE_F_FRAME` 处理。实际控制源失联沿用 `PE_F_LINK`。无效载荷不能启动，运行中按退运流程撤权，再次启动需要新使能沿。电流给定被拒绝时本拍不调节，不沿用旧请求，清电流积分与前拍资格。速度环到期未产出时清速度保持。未到期时使用同一中断链内的有效保持值。首指令超时仍按实际等待期限判定。

首次进入 `PE_FAILURE` 或从 `PE_RUN` 正常回到 `PE_STANDBY` 时，[Mtr_Ctrl_Rst](../A02_ASW/Mtr_Ctrl.c) 清除四轴积分与前拍资格、速度积分、两条斜坡、保持转矩和发布标记。持续故障照常诊断，保留首因及恢复证据，不重复清运行历史。合格复位只回到 `PE_INIT`。

`Struct_Drive_State.Ctrl` 按顺序持有 `Spd`、`Cur` 和 `is_Cur_Cmd_Published`。例如，原 `Drive.control.speed` 现写作 `Drive.Ctrl.Spd`。调用方需更新路径并重编。预测资格丢失只清电流子组。参数许可、运动滤波、分频、校零与故障证据各按原事件维护。ADC 偏置起始值为 1.65 V，校准通过后才发布候选。ADC 重配通过独占检查后沿用原电机和控制参数，调用 `Drive_RTE_Rebind`。重建 drive 时只回填首因与首事件，重新等待首帧，重置分频。相别、桥别等本轮明细随重建撤销。外层 ADC 首错原码和旋变累计仍归目标实例持有。

启动或运行实际使用外来命令时核对转矩区间，与静态范围取交集。速度拍与给定共用交集。有限的内部给定由斜坡、PI 或限幅器在产生处约束。区间收紧当拍即作用于保持值，交集退化到零时输出零转矩。已接收的有限转矩或电流请求超限时，发布限后给定并置 `Point.is_Derated`，保留原有调节资格。无效命令、未授权直给和异常反馈仍按原规则处理。电压反馈用于保护、换版和分桥调制。

给定入口 `Cur_Cmd_Gen_Range_Step` 只读借用 `Struct_Cur_Cmd_Cfg`，本拍转矩交集（N·m）单独传入，必须包含零且位于配置范围内。基础给定、直接电流的转矩估计和谐波注入后的回算共用该交集。需要完整范围时第三个参数传 `Cfg.Trq_Lim`。在转矩换算前限矩，直给模式忽略转矩目标。参数、区间或所用输入不合格时返回 `false`，不改写输出。`Cur_Ctrl_By_Ref_Step` 只读借用四轴参考、反馈和拍初积分，允许多个只读输入共用同一对象。四轴全部通过后才交付候选，积分提交仍由电流单元负责。

`Cur_Cmd_Gen_Step` 和 `Cur_Ctrl_Step` 已删除。单元测试与外部调用使用相同的范围入口和引用入口。正式调用示例中，`Cfg` 为有效配置，`Ref`、`Fbk`、`Integral_Old` 为只读四轴对象。仅在各自返回成功时使用输出。

```c
bool cmd_ok = Cur_Cmd_Gen_Range_Step(&Mtr, &Cfg, Cfg.Trq_Lim, Bridge, Omega_Elec, Theta_Elec, Trq, NULL, &Point);
bool reg_ok = Cur_Ctrl_By_Ref_Step(&Mtr, &Gain, &Ref, &Fbk, Omega_Elec, &Integral_Old, &Reg);
```

<a id="motion-feedback"></a>

## 旋变测速与保护

[Motion_Fbk_Step](../A02_ASW/Motion_Fbk.c) 按每个有效位置样本更新本实例的历史。测量电角度 `Theta_Elec` 由当前机械角、极对数和电零偏得到，单位 rad。它不经过速度低通。

| 消费位置 | 采用的速度及更新时刻 |
|---|---|
| 可选谐波注入、电流调节、解耦、前馈和角度预测 | 每 100 µs 取本拍控制电角速度 `Omega_Elec`（rad/s）。它与机械转速 `Spd`（r/min）来自同一两级滤波结果，按电机实际极对数换算。 |
| 速度环 | 每 1 ms 读取拍初已提交的机械转速。快环继续逐拍更新，停用速度环也不中断测速。 |
| 位置和超速保护 | 相邻锁存时间必须相差一个周期，机械角步进按最短方向回绕并检查 `Theta_Mech_Step_Max`。超速检测单独使用相邻机械角差分和一级低通，`Spd_Prot_Fil_Tau` 默认 200 µs。幅值达到 `Spd_Max` 即报 `PE_F_SPEED`。 |

每实例用 10 个零初值槽循环保存机械角。第 $k$ 拍先读取即将覆盖的槽，计算当前角与第 $k-10$ 拍角度的最短有向差 $\Delta\theta_{10}$（rad），随后写入当前角。只有十拍内的机械位移幅值小于半周，两个端点才足以确定方向。[参数构建](../A00_Products/DTP/Product_Cfg.c)要求 `Theta_Mech_Step_Max` 大于零且其 10 倍严格小于 $\pi$，默认 0.1 rad/拍。初始化选用其他机型或调整周期时应把最高转速、量化及位置误差计入步长上界。

十拍差分输入为 $x[k]=K_{10}\Delta\theta_{10}$（r/min），其中 $K_{10}=60/(2\pi\cdot10T_\mathrm{s})$，$T_\mathrm{s}$ 为快环周期（s）。单拍保护使用 $K_1=10K_{10}$。参数构建时一次算好这两个比例和电角速度换算比例，测速时直接相乘。

两级控制低通均从零开始，逐级按 $y[k]=y[k-1]+\alpha(x[k]-y[k-1])$ 更新，第二级输入为本拍第一级的输出。$\alpha=\min(1,471\,T_\mathrm{s})$，其中 471 的单位为 rad/s。100 µs 时窗口为 1 ms，每级系数为 0.0471。合计低频等效延迟约 4.55 ms。升速时可能低估反电动势，须结合电压裕量和速度环稳定性核对。

| 采样时刻 | 控制速度和允许使用的条件 |
|---|---|
| 第 0 拍 | 记录首个真实角度及时间，发布当前电角度。速度为零，`is_Spd_Ready` 为假。 |
| 第 1～9 拍 | 控制差分读取初始零槽，非零初角会产生暂态。`is_Spd_Ready` 置位仅表示已有相邻真实样本。超速检测按首段真实差分初始化，后续使用独立一级低通。 |
| 第 10 拍起 | 差分两端均为真实位置。低通中仍可能有启动暂态。F28335 在 `PE_INIT` 的 120 ms 稳定等待期间持续更新，冷启动再校零 1000 拍。直接提供工程量帧的调用方应在使能沿前连续送入禁用帧，留足滤波稳定时间。 |

独立入口拒绝样本时保留原状态及输出。整机判定运动反馈失效时清空本实例历史，故障复位后经 `PE_INIT` 重新建立。正常停机期间位置连续则保留更新。

`Struct_Motion` 输出字段保持不变。`Struct_Motion_State` 和 `Struct_Drive_Param` 的布局已变更，升级时须重编所有调用方、重新构建参数并冷启动。仿真也须重建 C Caller 依赖，不能复用旧状态快照。

<a id="sim-controller"></a>

## 整机 ISR 与内部测点

打开 [PeDualHarness](../A06_Simulation/Simulink/PeDualHarness.slx) 的 `Controller → PWM ISR`。每个独立 ISR 服务对应一个 C Caller。当前产品仅启用 PWM 控制中断。`PWM event` 每 100 μs 触发一次函数调用子系统（Function-Call Subsystem），其中只有一个 C Caller。速度分频、数据读写和积分提交由 C 语句确定。电路子步不推进控制拍。

1. [Sim_PWM_ISR](../A06_Simulation/Simulink/Sim_PWM_ISR.c) 接收 14 路采样帧、电机序号、12 项工况选项和拍初状态，返回 19 路控制结果、`Diag`、`Evt`（模型记录为 `out.Event`）、下一拍状态和适配状态 `is_OK`。控制输出列序见 [Drive_Replay.h](../A06_Simulation/PC/Drive_Replay.h)。`is_OK` 表示入口完成处理，故障撤权由控制结果和事件标志反映。
2. [主机服务](../A06_Simulation/PC/PC_PWM_ISR.c) 按 ADC 改线顺序和旋变帧格式构造 `Struct_F28335_Raw`。PC 专用 `F28335_Target_Virtual_Step` 和板端 `F28335_Target_IO_Step` 进入同一 [dispatch](../A00_Products/DTP/F28335/F28335_Target.c)，共用采集换算、校零、RTE、ASW 和退出复核。`PE_VIRTUAL_IO` 仅在主机库开启，允许虚拟负载使用测试给定。板端实现范围见[输出与验证边界](Architecture.md#输出与验证边界)。原工程量帧入口 `F28335_Target_PWM_Step` 用于 Ideal 对照。
3. `ISR state` 的 Unit Delay 只在事件边界更新。每次从拍初快照计算下一份状态，整个实例使用同一份积分和任务计数器。4096 字节的主机缓冲区含编译时容量检查，仅在同一进程中回送。全零初态触发初始化。
4. `Controller → Observation` 的示波器只读两组输出。[PeDriveCatalog](../A06_Simulation/Simulink/PeDriveCatalog.m) 从本次构建的 [C 枚举](../A06_Simulation/PC/PC_PWM_ISR.h) 解析名称、单位和顺序，为 Selector 生成一基下标。[PeDriveDiag](../A06_Simulation/Simulink/PeDriveDiag.m) 按同一目录生成具名表。保存数据时保留表，避免跨版本按列号解码。

| 观测端口 | 主要信号与读法 |
|---|---|
| `out.Diag`，77 列 single | `SPEED_FBK` 是速度环实调使用的拍初转速，`SPEED_NOW` 是本拍测速，单位 r/min。`THETA_MECH` 和 `THETA_ELEC` 分别为机械角和电角（rad），`OMEGA_ELEC` 为电角速度（rad/s）。`TORQUE_HOLD` 是速度环保持值，`TORQUE_READ` 是转矩限幅和斜坡前的实际输入，单位 N·m。 |
| 四轴量，顺序 Md、Mq、Dd、Dq | `I_REF_*`、`I_FBK_*` 为给定和反馈（A）。`U_PI_PRE_SAT_*`、`U_FF_*`、`U_CMD_*` 为 PI 限幅前电压、前馈电压及最终电压指令（V）。`INT_OLD_*`、`INT_CAND_*`、`INT_STATE_*` 分别为拍初、候选和拍末积分（V）。用 `CUR_LOOP_CALLED`、`CUR_INT_COMMIT` 判断计算与提交。出口跳闸仍可看到请求和候选值，`INT_STATE_*`、速度保持和下一拍 `INT_OLD_*` 为零。 |
| `out.Event`，80 列 uint32 | `EVENT` 从 0 开始，用 `SPEED_DUE`、`SPEED_CALLED`、`SPEED_CTRL_VALID`、`SPEED_UPDATED` 分辨到期、实调、保持有效和本拍更新。`CUR_CMD_VALID` 为真时核对 `CUR_CMD_EVENT` 与 `TORQUE_ORIGIN`。第 18 项 `PWM_REQ_VALID` 表示控制器的 PWM 请求有效，第 25 项 `EXIT_TRIP_PHASE_MASK` 按相标记出口跳闸。软件许可见 `control` 第 7 列，仿真门极见 `pwm`。 |

`SCALE_ABC` 和 `SCALE_UVW` 分别表示两桥的电压比例。`CUR_PI_LIMIT_MASK` 的低四位按 Md、Mq、Dd、Dq 标记电流 PI 的轴限幅。`MOD_LIMIT_MASK` 位 0、1 表示 ABC、UVW 的跨度饱和。`BUS_LATCHED` 位 3～6 依次表示 ABC 欠压、ABC 过压、UVW 欠压、UVW 过压。整机故障类别仍通过 `FAULTS` 查看。

检查四轴 PI 时，在同一 PWM 事件下对照 `I_REF_*`、`I_FBK_*`、`INT_CAND_*` 和 `INT_STATE_*`。四轴调节和积分提交均在 PWM 服务内执行，观测支路只读取结果。

<a id="adc-calibration"></a>
## ADC 校正与故障观测

[板级接口](../A00_Products/DTP/F28335/F28335_Target.h)默认使用同帧地线码与参考码。校正作用于十路信号，各电流传感器的工作零偏仍按八路整组确认。两种来源可独立选择。

| 零码 / 倍率 | `plant.adcCal` 示例 | `ADC_MANUAL` |
|---|---|---:|
| 自动 / 自动 | `[0 0 0 1]` | 0 |
| 手动 / 自动 | `[1 0 4 0.999]` | 1 |
| 自动 / 手动 | `[0 1 4 0.999]` | 2 |
| 手动 / 手动 | `[1 1 4 0.999]` | 3 |

前两项分别为手动零码、手动倍率的开关，后两项为零码和无量纲倍率。零码须在 0（含）到 4095（不含）之间，倍率须有限、为正且换算范围可表示。表中数值仅供合成试验。Simulink 在原始帧模式的全零初态读取配置，更改后从初态重启。PC 回放可在原有 `--raw` 的参数末尾追加这四项，省略时保持默认。C Caller 的 `Opt` 共 12 项，末四项为 ADC 校正设置，模型、主机库和调用方应一起更新。

自动倍率沿用兼容方向。以 3 V 除以 4095 得到名义每码电压，用同帧参考码减实测地线码得到参考跨度，换算为 V 后除以 2.048 V 得到倍率。信号码减选定零码后乘公共系数。手动零码不改变自动倍率的参考跨度。所有模式都监测参考，参考失效时保留原码并使本组无效，不能沿用旧系数或自动换源。校正方向和精度须以独立标定点核实。

**停机切换**　调用方先停触发、排空旧转换并确认输出禁止。独占调用 `F28335_ADC_Cfg_Apply`，传入配置、当前 `Target.ADC.Active.Ver`、同一时基的当前微秒值和停止、禁止确认。只允许首次采集前或已禁用且无故障的待机状态。成功后 ADC 版号递增，作废原校零资格，重新等待首帧，重走 Init 与 1,000 拍校零。失败保留活动版。接口不操作硬件，板端示例没有外部参数输入通道。

**诊断读法**

- `Target.In.ADC` 与 `Target.ADC.Frame` 同帧。原始帧通过实例、事件、样本号、采样时刻和 ADC 版本核对身份。工程量直入使用原有有效位，ADC 版本为零。首个异常的质量和原码分别存入 `Target.ADC.First`、`First_Data`，只在 `is_Recorded` 为真时读取。没有样本时只保留事件和缺失原因。
- `ADC_ZERO_CODE`、`ADC_GAIN`、`ADC_SCALE` 给出本拍公共零码、倍率、每码电压。未裁剪电压按 A、B、C、U、V、W、Idc1、Idc2、Vdc1、Vdc2 排列。码 4095 仍可计算电压，板端同时标记饱和，禁止将该量作为有效电流。
- `ADC_RECEIVED`、`ADC_SATURATED`、`ADC_LOW`、`ADC_HIGH`、`ADC_FAILED` 和 `ADC_RECOVERY` 的低八位依次对应上述八路电流。电压有效区为 (0.6, 2.8] V，恢复窗暂取 [0.65, 2.75] V。失效通道中断确认与恢复，异常位消失不直接清锁。直流电流观测必须同时检查 `IDC_VALID_MASK`，失效时数值可能保留上次读数。
- `ADC_BUS_SAT` 和 `ADC_BUS_FAIL` 低两位对应两路母线电压。`ADC_REASON` 位 0、1 表示缺帧和参考失效。位 2 保留旧的系数无效编码。新设置在 `ADC_Prepare` 拒绝非法系数，不对已准备的标度逐拍复验。`ADC_Cur_Window_Step` 只处理有效通道位和已换算的有限电压。`ADC_FIRST` 标记已保存首个异常，`ADC_FIRST_EVENT` 与 `ADC_FIRST_SAMPLE` 定位该拍。首帧前坏样本留证等待，采集建立后必需相失效当拍撤销许可。

## 控制和执行时序

### 速度反馈和调节入口

[Drive_Ctrl_Active_Step](../A02_ASW/Drive_Ctrl.c#L403) 先保存上次提交的 `Old_Spd`，再由 [Drive_Fbk_Diag_Step](../A02_ASW/Drive_Ctrl.c#L103) 调用 [Motion_Fbk_Step](../A02_ASW/Motion_Fbk.c#L11) 更新本拍角度和速度。失样后的历史清理由 `Drive_Ctrl.c` 负责。

[Mtr_Ctrl.c](../A02_ASW/Mtr_Ctrl.c) 中有两处调用文件内的 [Spd_Reg_Step](../A02_ASW/Mtr_Ctrl.c#L127)。整机每个合格速度拍只调节一次。

| 调用者 | 谁提供反馈、何时调用 | 对应用例 |
|---|---|---|
| [Spd_Ctrl_Step](../A02_ASW/Mtr_Ctrl.c#L152) | 独立调用者提供反馈、限矩和斜坡初值。入口检查参数后执行一次调节。 | [speed](../A07_Tests/Integration/Drive/Test_Drive_Motion.c)、[asw_limits](../A07_Tests/Unit/ASW/Test_Drive_Limits.c) |
| [Mtr_Ctrl_Path_Step](../A02_ASW/Mtr_Ctrl.c#L406) | 整机在速度模式运行、无故障且速度环到期时直接用 `Old_Spd` 调节。首次发布时用同一反馈初始化斜坡，未到期时保持已生效的转矩。 | [motion_feedback、speed](../A07_Tests/Integration/Drive/Test_Drive_Motion.c)、[rate_update](../A07_Tests/Integration/Drive/Test_Drive_Calib.c)、[dynamic_limits](../A07_Tests/Integration/Drive/Test_Drive_Dynamic_Lim.c) |

<a id="pwm-counts"></a>

### PWM 计数范围

六相保护、调制和 PWM 比较值换算按桥遍历。桥 0 处理 ABC，桥 1 处理 UVW，桥内相号为 0～2。采样时刻、母线和 Duty 边界按桥读取，故障与输出按原六相顺序保存。

`Drive_RTE_Init` 使用 10000 个计数。`F28335_Target_Init` 根据板级时钟和实际采样周期直接绑定 TBPRD，100 μs 对应 7500。两桥分别在启动时用本机单精度回读值 `(float)count / top` 二分查找合法的首末计数。通用实例可使用 0 和 top。F28335 还要与驱动允许的 1 至 TBPRD−1 取交集。任一桥无解时返回 `PE_INVALID`，锁存 `PE_F_CONFIG` 并保持禁止。例如，PC 上闭区间 [0.10013, 0.10014] 在 7500 下仅有 751 可用，在 10000 下无解。不同数学库的端点可能相差一个计数。周期与硬限在实例运行期间只读，变更需在停机禁止输出时重新初始化。每个 `Struct_PWM` 增加四个 16 位值，调用方须重编并重新初始化，仿真须从全零状态启动。

正常拍的 `Cur_Ctrl_Commit` 只发布调制后有限、按桥限幅的 Duty。[Drive_RTE_Finish](../A05_RTE/Drive_RTE.c) 仅在执行成功、无故障、许可有效且六路资源齐备时提交，[内部量化函数](../A01_BSW/BSW_Service.c)对单精度结果 `duty * top + 0.5f` 直接转为 `uint16_t`，再限到所属桥的整数闭区间。占空比在 [0, 1] 内，截断等价于向下取整。例如 PC 上周期 7500、区间 [0.1, 0.10008] 时，取整得到的 751 限至 750。计算和使用之间禁止改写该拍的输入、请求、配置和窗口。

独立 `PWM_Cmp_Step` 自行检查请求和桥配置，现场求界。有限越界取对应的端计数，任一相为 NaN 或无穷大时保留六路旧比较值。驱动使用绑定后的非零下界。写第一相之前对照六个实际 TBPRD，任一比较值达到或超过实测周期均整组禁止。每相写前检查跳闸锁存位 OST，发现跳闸立即停止后续写入。ISR 出口复核跳闸，若已锁存则撤销两桥许可。

Clarke 变换的两个分量分别乘[公共数学常量](../A03_ControlLib/Common/Math/Math_Const.h)中的 `PE_INV_3_F` 和 `PE_INV_SQRT3_F`。倒数和乘积各舍入一次，结果可能与直接相除相差一个单精度末位，见[坐标往返及舍入用例](../A07_Tests/Unit/ControlLib/Test_DTP_Trans.c)。

### 母线反馈、保护和调制

[参数构建](../A00_Products/DTP/Product_Cfg.c)检查各桥电流上限和占空区间。`Struct_Bridge` 无供电值和保护阈值。控制输入 `Dc_Bus_Volt_Meas[2]` 的顺序为 ABC、UVW，`Dc_Bus_Volt_Valid_Mask` 低两位分别表示有效。缺少采样时按帧和质量规则处理，不拿 24 V 补样。独立调制接口在桥数组后接收两路实测值及最小输入电压。[给定接口](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h)只从桥配置读取电流上限。

| 配置 | 默认值 | 用途 |
|---|---:|---|
| `Common_Flt.Dc_Bus_Under_Volt` | 25 V | 本路实测小于或等于此值时欠压 |
| `Common_Flt.Dc_Bus_Over_Volt` | 60 V | 本路实测大于或等于此值时过压 |
| `Common_Flt.On_Time`、`Off_Time` | 0 µs | 默认当拍动作，严格回到两门槛之间即可恢复该路电压健康资格 |
| `Mod.Dc_Bus_Volt_Min` | 24 V | 仅供调制计算下限，保留原始采样 |

两路共用标定，各自计时、记录首个确认事件并锁存。任一确认故障禁止两桥。分路恢复后仍需整机健康且收到授权复位沿。PC 激励 `10 48 3` 可验证 ABC 欠压。电压大于 24 V 且不高于 25 V 时，独立调制按实测计算，整机保护仍会动作。

[三相调制函数 `PWM_3Phs_Step`](../A03_ControlLib/DTP/DTP_PWM_Mod.c) 先求本桥三相最大值与最小值的中点和跨度。计算电压取实测与调制下限的较大值。若跨度严格大于计算电压乘占空区间宽度，增益取区间宽度乘跨度倒数，电压比例取计算电压乘增益。其余情况增益取计算电压倒数，电压比例为 1。每桥只对选中的分母求一次倒数。三相各自减去本桥电压中点，乘增益，再加占空区间中点。

1. 虚拟输入按 A、B、C、U、V、W 排列，低六位逐相标记有效性，电流取流入绕组的相峰值，单位 A。两个母线量单位 V。机械角用 rad，转速给定用 r/min，目标转矩为整机 N·m。时间戳为同源无符号微秒计数，真实间隔须小于一次回绕。
2. 默认每 100 μs 一次采样。首个完整且确认禁止的样本作为第 0 拍。依次检查自检、固定零偏核验、待机与启动沿。F28335 RAM 入口默认启用两桥同步自举，从入态起按产品参数 `Cfg.Charge_Time` 计时，默认 200 ms。到时且许可有效的控制拍直接交付六相 50% 互补 PWM 请求，不插入封波，不触发软件 CBC。[板端开波](Architecture.md#f28335-pwm-on)先恢复互补死区，再过零解除强制。静止启动允许下管在本相恢复死区后、目标零点前导通。带速启动暂不在本轮范围内。启用自举时，两桥占空比窗口均须包含 50%。退运当拍回待机。确认故障后先禁用，再检查原因、健康证据与新的授权复位沿。复位拍不启动。ASW 只对同一来源的 `is_Enb` 本身判断上升沿。待机时在该拍另查非零目标和启动许可。若因目标为零未启动，保持使能再增大目标也不会启动。复位后须重新见到有效禁用，再于待机给出新的使能上升沿。
3. RTE 每个合格控制拍只判一次速度环到期条件，默认分频 10、相位 9。第 9、19 拍读取拍初速度，先发布整机转矩再使用。第 20 拍可保持来源拍 19 的有效转矩，仍按当前约束生成第 20 拍的整组电流。外转矩和授权共模电流路径跳过速度环。整拍速度源每次进入运行后的首次合格到期拍，斜坡和速度 PI 共用上次已提交的转速。按默认 1 ms 速度周期，若拍初为 600 r/min、目标为 1000 r/min，当拍给定为 610 r/min。保持、普通限幅、预测暂失和在线调速率均不重新取起点。独立 `Spd_Ctrl_Step`、`Mtr_Ctrl_Step` 沿用调用者预置。
4. UVW 相轴相对 ABC 正移 30°。电流正变换使用采样角，电压逆变换使用作用中心角，两类时刻分别判断。整拍内两绕组同刻时，[相角计算](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c)由 ABC 的正余弦旋转 −30° 得到 UVW 的正余弦。本地同步路径仅规约并交付两个时刻的 ABC 基准角，保留 UVW 移相后的角域检查，共享时不读取角数组第二项。外部时标仍生成两套角，按采样和作用时刻分别判断是否共享。异时或独立角数组仍按两角分别求值。旋转与直接求值的单精度舍入可能不同，接近半计数时可能改变 PWM 比较值。共模取两组的半和，差模取 UVW 减 ABC 的半差。四轴顺序为共模 d、共模 q、差模 d、差模 q。零差模给定仍参与调节。
5. 免自举直入首拍保持关闭。自举转运行首拍即使给定已就绪也交付六路 50%，不执行电流调节。仅在速度环尚未首次到期、给定未发布且等待未超时时继续 50%。连续两拍合格且指令与反馈有效，电流调节当拍接管。故障、退运或超时当拍撤权，到期未发布或后续丢失给定均不得用 50% 替代。两座桥独立居中和限幅。`Struct_Mod.Span[2]`、`Scale[2]` 和 `Span_Lim_Mask` 分别记录两桥跨度、比例和饱和掩码。有限越界只修正该相并设置 `is_Duty_Corrected`，六路一次交付。
6. 正常交付时，两桥均无跨度饱和则一次提交四轴积分候选。任一桥出现跨度饱和则保持四轴拍初积分，下一拍继续调节。端点修正本身不触发保持。真实数值异常仍走故障路径。
7. `Gate_Req.is_Valid` 与 `Gate_Req.is_Permit` 表示控制器请求状态。只有本拍返回成功且未禁止时，主机才给出 `PWM_PERMIT=1`。缺相配置、无效请求等条件只阻止普通输出。软件许可、候选比较值和禁止命令均不能证明硬件状态。

## 选参与标定

每个实例仅在初始化时按 Motor ID 选择机型。停机、复位、标定和 ADC 重配都沿用原机型。使用其他型号时结束原实例的使用并重新初始化。新实例从第 1 版等待首帧。不能用初始化绕过故障恢复。仿真首次通过 Mtr_ID 选机，续拍型号不匹配时适配器报告失败并清零输出，原状态不推进。

`DTPPMSM_01` 直接保存模态电感。`DTPPMSM_02` 按每轴自感加互感得到共模电感，自感减互感得到差模电感。两种记录不能混填。初始值取自编译后的只读表。主机导出器写入格式版本 3 的默认快照，移除 `configuration.busV`，数值按单精度往返精度输出，来源字段取四个产品配置文件的内容摘要。

PC 默认编译和回归不生成或检查快照。Simulink 的 `pe_sim_host` 通过 `pe_snapshots` 将快照导出到 `Build/Simulink/Host/Win64/Parameters`，模型初始化时再与本轮导出器逐字符核对。需要单独导出时，可在 PC 工程配置后执行 `cmake --build Build/pc --config Release --target pe_snapshots`。该目标默认写入 `Build/Parameters`，可在配置时用 `PE_PARAMETER_DIR` 指定独立目录。

启动时 `ASW_Param_Build` 校验电机、两桥边界、时基、增益和派生值。参数构建要求转矩系数在允许直轴区间内有限且严格大于 `Trq_Factor_Min`。固定电感模型的系数随直轴电流线性变化，绑定时核对零点和区间两端。共模直交轴电感相等时只核零点。独立库仅做转矩换算时也只核零点。正常控制拍使用已绑定的资格。编辑检查新电阻与四轴增益，收紧速度斜率检查新步长，采用已合格的草稿时不重建整组。只有整组成功才能获得运行资格。成功发布将实例、电机、活动版和派生版绑定。在下次受控发布或独占重建前，活动组只读。待机申请进入自举或运行时消费已有许可，正常同步拍和分阶段出口均不再联合校验参数。独立 `Drive_Ctrl_Step` 对外来状态与参数只配对一次，绑定不符报 `PE_F_CONFIG`，普通复位不能清除该故障。外部帧、命令、实时故障和最终请求仍按本拍检查。

使用 [RAM 标定接口](../A05_RTE/Drive_RTE.h) 时，先将 `Struct_Param_Calib` 清零，填写实例号、授权、递增请求号、活动基准版本以及本次操作的字段。

1. 同一后台写者调用 [Param_Calib_Req](../A05_RTE/Param_Calib.c#L11) 冻结一个请求，返回 `PE_QUEUED` 后由 [Param_Calib_Idle_Step](../A05_RTE/Param_Calib.c#L46) 在候选区校验和预计算。轮询直接读取 `Param_Calib.e_Status`。不得对空闲槽调用 `Param_Calib_Idle_Step`，不得覆盖排队或就绪的请求。单线程两拍之间可直接调用 [Param_Calib_Step](../A05_RTE/Param_Calib.c#L111) 合并这两步。
2. `PE_EDIT` 编辑相电阻和四轴比例增益，`PE_DEFAULTS` 恢复默认，`PE_DISCARD` 放弃编辑。另发 `PE_APPLY` 才能在待机且确认禁止时采用。保存到 Flash 返回 `PE_UNSUPPORTED`。
3. 速度运行时只接受独立的 `PE_SPEED_RATE`，单位为 (r/min)/s。新值必须为正且不超过现值，电阻与比例增益字段必须为零。仅在原速度任务到期拍采用，延续斜坡和积分，不重排分频。此操作共用候选区，会替代未提交的编辑。
4. `PE_READY` 期间继续使用旧版，快环不等待。入队时校验授权、实例、请求号与基准版。后台核准编辑或速度斜率，合格的停机草稿仅重新绑定版本。ISR 在分频前由 [Param_Calib_Apply](../A05_RTE/Drive_RTE.c#L110) 复核本拍模式、命令、采样、已知故障和采用时机。拒绝时保留活动组，整组生效后才返回 `PE_APPLIED` 并记录 `Applied_Evt`。其后发生的跳闸仍撤权，保留已生效版本。

应用不得直接改写活动组、就绪候选或资格字段。快环不承担越权内存改写检测。分阶段入口和出口之间不允许其他写者。独立调用者须保证参数归属，参数组本身没有实例号。

`Struct_Drive_RTE` 由 `is_Acquired` 同时表示事件与采样已有历史。旧字段 `seen_event` 已移除。所有依赖方须重建并从初态启动，不能复用旧二进制状态。实际后台与 ISR 的互斥、可见性以及最坏执行时间须在目标上验证。板端示例未接入外部标定通道。

<a id="simscape-plant"></a>

## Simscape Electrical 物理电路

打开 [PECtrl_Platform.prj](../PECtrl_Platform.prj) 后，直接在 [PeDualHarness.slx](../A06_Simulation/Simulink/PeDualHarness.slx) 点击 **运行**。顶层包含 C99 控制器、给定、采样与记录，`Plant` 引用 [PeDualPlant.slx](../A06_Simulation/Simulink/PeDualPlant.slx)。电路和闭环接线都随工程保存。若以前运行过生成式算例，先关闭旧同名模型并离开旧结果目录。

模型加载前，[InitPeDriveHost](../A06_Simulation/Simulink/InitPeDriveHost.m) 调用 [主机构建脚本](../A09_Tools/BuildPeDrive.ps1) 准备主机静态库、参数导出器和回放程序。Simulink 整机仿真目标编译 `Sim_PWM_ISR.c`，通过工程相对路径链接静态库。修改 C 配置或控制器后，关闭并重新打开模型以更新依赖。模型工作区调用 [InitPeDrive](../A06_Simulation/Simulink/InitPeDrive.m) 校验快照，设置 `plant`、`motorId` 和 [激励序列](../A06_Simulation/Simulink/PeDriveStimulus.m) `stimulus`。默认采用第一台电机。无需在基础工作区预置变量。

**切换方法**　停仿后双击顶层 `Plant`，选择“逆变器模式”，确认后按 Ctrl+U，再开始仿真。封装参数 `BridgeMode` 控制 `Inverters` 内的 [Variant Subsystem](https://www.mathworks.com/help/simulink/slref/variantsubsystem.html) 选择。两桥同步切换，每次编译只接入一套功率级。工程顶层默认选择 `Switching`。切换后从初态重跑，不在运行中交接电路状态。

| 端口 | 含义与方向 |
|---|---|
| `Duty`、`PwmPermit` | 按 ABC、UVW 排列的六路上管占空比和整组软件许可。两桥分别生成互补下管指令，本拍许可为零时立即封锁十二路门极，板级时序恢复时还需要上一拍装载许可。 |
| `LoadNm` | 外加负载转矩，单位 N·m，正值阻碍正转。闭环回归均为空载。 |
| `IABC`、`IUVW` | 两组电流传感器各输出三个相电流，单位 A，流入电机为正。 |
| `Theta_Mech`、`Omega_Mech`、`Torque` | 机械角、机械角速度与电磁转矩，单位分别为 rad、rad/s、N·m。角度传感器从零起连续计角。 |

每路直流源接一座 [Converter (Three-Phase)](https://www.mathworks.com/help/simscape-electrical/ref/converterthreephase.html)。两个模式均保留反并联二极管，封锁门极后继续求解绕组电流和转子运动。桥臂导通电阻与二极管参数仅作仿真示例。

| 项目 | `Average` | `Switching` |
|---|---|---|
| 开关器件 | Averaged Switch | Ideal Semiconductor Switch，门极 0 V / 1 V，导通阈值 0.5 V |
| 占空比装载 | 默认延迟一个控制周期，许可同步装载，撤权优先。Ideal 支持即时或半拍延迟 | 默认前一峰值采样，过零中断提交，下一过零点装载。峰值至装载共 150 μs |
| 载波与门极 | 连续占空比，无载波边沿 | 两桥共用 10 kHz 三角载波，六相独立比较，十二路分别延迟开通 |
| 局部后向欧拉步长 | `plant.step`，默认 5 μs | 控制周期除以 `PwmSteps`，默认 400 步即 0.25 μs |

[PeDualPmsm.ssc](../A06_Simulation/Simulink/PeDualPmsm.ssc) 用两个三相电气端口和一对转轴、机壳端口连接物理网络。两套绕组分别投影到各自的同步坐标系，每套三相电流之和为零。共模电感为自感加互感，差模电感为自感减互感。第二台电机的直、交轴差模电感分别为 1.5 mH 和 2.0 mH，需分开建模。R2025b 的内置 PMSM (Six-Phase) 对两个差模分量共用一个电感，见[厂商电机方程中的磁链矩阵](https://www.mathworks.com/help/simscape-electrical/ref/pmsmdualstar.html)。转轴惯量取自快照，只在外接 Inertia 中计入一次。

顶层采用自动固定步长，五路测量通过一个继承物理采样时间的 Unit Delay 读取上一步结果，避免当拍控制量与反馈构成代数环。控制器每 100 μs 执行一次。测试顶层单独提供给定、使能、有效位和改参事件。

### 默认 F28335 采集与启动

`InitPeDrive(1)` 默认开启 `rawIO` 和 `boardTiming`。仿真零时刻对齐第一过零中断，名义计时器读数为 100 μs。首个峰值锁存器预置静止无流状态。之后每次中断读取前 50 μs 峰值处锁存的电流及过零时刻的位置。测量取对应时刻前一物理子步。CMPA 由 [PWM_Cmp_Prepared_Step](../A01_BSW/BSW_Service.c) 按 TBPRD 7500 量化，未生成新候选时保持上次候选值，初始为 3750。新值在中断后 100 μs 装载，作用中心在中断后 150 μs。配置见 [PWM 与采集驱动](../A01_BSW/Drivers/F28335/F28335_Drv.c) 和 [中断外壳](../A01_BSW/Drivers/F28335/F28335_Main.c)。

- ADC 采用 0～3 V、12 位量化，按 Ib/Ia、Iu/Iv、Ic/Iw、Vdc1/Idc1、Idc2/Vdc2、地/参考排列。虚拟前端施加 5 码地偏移和八个不同的合成零点。两种模型均通过 Voltage Sensor 测量两路直流源端电压。Plant 在板级时序下每半周期锁存一次，过零时取前一峰值。Ideal 时序沿用电流侧的物理子步延迟。仿真开始前，锁存器按两路恒压源的初始端电压初始化。母线电流按峰值时上管关闭与封锁续流估算，仅用于校零与观测。产品代码进行地和参考校正、范围检查及电流换算。
- 旋变由机械角生成 12 位位置码，加安装零位 4025 并按整圈回绕。两段 12 位接收字由共用解帧函数提取位置字和帧尾故障。固件检查有效性、跨零差分、跳变与故障并换算机械角。
- 第 0 拍进入 `PE_INIT`，等待 120 ms 后于第 1200 拍进入 `PE_ADC_CALIB`。第 1201～2200 拍连续采集 1,000 组，末拍退出复核通过后整组提交。第 2201 拍使用新偏置进入 Standby，第 2202 拍测试命令给出启动沿，第 2203 拍首次许可，第 2204 拍首次装载。事件号从 0 开始，有效采样号从 1 开始。
- `ADC0` 至 `ADC11` 为原码。`RDC_WORD`、`RDC_STATUS`、`RDC_FAULT`、`RDC_FLAGS` 为位置字、传输状态、帧尾和综合诊断。`ADC_I_*`、`ADC_V_*`、`THETA_MECH` 为换算结果，`OFFSET_*` 为退出复核后的工作组电压。`ZERO_COUNT`、`ZERO_READY`、`OFFSETS_USED` 区分采样、提交和下一拍取用。六路 `CMP_*` 记录影子比较值。
- 主机按逻辑时刻提供已完成或失效的采集帧，未逐时钟模拟 ADC 转换、SPI 线序、指令执行时间和模拟前端噪声。板端实际延迟和门极波形需另行测量。

### 载波比较与死区

打开 `Plant` 封装内部，沿 `Inverters → Switching → PWM` 可查看 `Carrier`、`Compare` 和 `Dead time`。每个载波周期有偶数个等长子步，按子步中点的载波值比较。活动占空比大于载波时请求上管导通，反之请求下管导通。占空比为 0 或 1 时不会因载波端点相等而产生毛刺。

每路开通请求必须连续保持到死区结束，关断请求立即清零相应计数。短于或等于死区的请求不产生开通脉冲。任一拍撤销软件许可，十二路门极立即封锁，无需等待下一谷值。死区 `DeadTimeUs` 的单位为 μs，默认 2 μs，按当前步长向上取整。每周期 400 步时对应 8 步。改成 200 步时，1.1 μs 对应 3 步，实际为 1.5 μs。这些数值只用于主机仿真。

在开关模式下打开 `PWM Scope` 可观察载波与 A 相占空比，以及 A、U 两相的互补门极。完整的 `pwm.signals.values` 按列保存载波（1）、活动占空比（2–7）、上管（8–13）、下管（14–19），各组均按 ABC、UVW 排列。两种模式下 `phase.signals.values` 都保留物理子步的六相电流。各自的 `.time` 单位为秒。

## 复现与判据

打开工程后执行 `driveFolder = TestPeDrive();` 即可运行 PC 测试及两种模式的回归。单元与整机向量见[测试组织](Architecture.md#测试组织)。[电流调节](../A07_Tests/Unit/ControlLib/Test_Cur_Ctrl.c)核对候选值，[整机电气测试](../A07_Tests/Integration/Drive/Test_Drive_Elec.c)核对跨拍提交。默认工况由 `plant.Dc_Bus_Volt_Set` 为两桥各设置 48 V，初始电角、速度、电流与积分为零。第一台合成电机接收 1.2 N·m 时，共模交轴给定为 2 A。首个调节拍请求 2 V，下一拍积分为 0.2 V。保持零测量的第二拍请求为 2.2 V。若改为 W 相失效，应在该拍停止调节并撤销六路。

[TestPeDrive](../A06_Simulation/Simulink/TestPeDrive.m) 通过 `Simulink.SimulationInput` 临时覆盖模型变量和块参数，使用固定的 [PePlantProbe.slx](../A06_Simulation/Simulink/PePlantProbe.slx) 单独检查差模与机械负载。测试结束后保留顶层原有的模式与参数，在 `driveFolder` 中为每个闭环工况保存输入文本、PC 输出 CSV 和 MAT。MAT 中的 `D`、`E` 是具名诊断与事件表，`u`、`y` 是逐拍输入与控制输出，`shaft` 两列分别为机械角速度和电磁转矩，`p` 为工况参数，`err` 为回放最大绝对误差。也可在 MATLAB 外把每行 14 个空格分隔量送入 `pe_replay 1` 或 `pe_replay 2` 的标准输入，每行得到 19 个输出。字段顺序见 [Drive_Replay.h](../A06_Simulation/PC/Drive_Replay.h)。

[回放比较器](../A06_Simulation/Simulink/PeDriveReplayDiff.m)供测试与记录分析共用，只比较同版本、同事件的有限值。control 的许可、故障、版本、模式以及全部 Event 字段逐项相等，其余量按约定绝对容差比较。仅有 Diag 和 Event 时不能据此确认 control。控制行为仍按独立向量验收。

默认原始码工况共 2,603 拍，结果为 `raw_default.mat` 和带列名的 `raw_default.csv`。逐拍核对换算、校零、装载和任务顺序，逐子步重建载波及十二路门极。最后 100 拍分别检查共模交轴电流与转矩均值相对 2 A、1.2 N·m 的绝对误差小于 0.05 A、0.05 N·m，并单列电流范围。另测采集失效、旋变超时、旋变失信号、零偏越界和第 1,000 组校零后退出跳闸。后两项均要求整组偏置保持原值。另在 `adc/` 保存三种非默认校正模式的闭环记录，每种独立执行 2,208 拍，逐拍与 PC 回放比较并验证系数、十路电压和校零提交时序。

以下为 `InitPeDrive(id,'Ideal')` 的工程量对照，保留原跟踪判据和 50 μs 峰值至装载基线。

| 平均模式工况 | 条件 | 核对点 |
|---|---|---|
| 1、2、3 | 电机 A、B、A 各自冷启动 | 两次 A 轨迹相同，基波交轴和差模反馈满足脚本中的尾段判据 |
| 4、5 | 对象电阻增加 10%，另一次在第 250 拍撤销 W 相采样有效位 | 分别检查跟踪、故障当拍封锁与后续转矩衰减。W 相绕组仍接在桥上 |
| 6、7、8 | 控制侧停机改为 0.115 Ω、对象侧增加 20%、两者同时发生 | 对象倍率始终作用于默认快照，控制侧检查活动版与生效拍 |
| 9 | 前半拍保持原门极指令，后半拍切换 | 首个有效控制区间结束时，共模交轴电流应约为基线的一半 |
| `speed.mat` | 电机 A，40 拍，50 r/min 给定，第 31 拍退出时跳闸 | 第 9、19、29 拍速度环使用拍初转速。第 19 拍的转矩同拍可读，第 20 拍保持来源 19。跳闸拍保留请求、锁存 F01 并撤权 |

九组转矩模式及一组速度模式闭环后，脚本断开控制器，单独检查第二台电机。零速起动时，分别沿直轴和交轴向两套绕组施加方向相反、幅值各为 1 V 的电压。100 μs 后，两套绕组的轴电流与各自差模 RL 阶跃计算值的相对误差均应小于 1%。再从静止状态封锁双桥，施加 0.3 N·m 的负载，检查机械角速度的方向和增量。

| 开关模式结果 | 条件 | 核对点 |
|---|---|---|
| `switch1.mat` | 电机 A，400 拍，每周期 400 步，1 μs 死区 | 载波、装载、十二路门极、尾段跟踪和转矩 |
| `switch2.mat` | 电机 B，60 拍，每周期 200 步，1.1 μs 死区 | 死区向上取整，第 40 拍撤销 W 相采样有效位后立即封锁 |
| `switch3.mat` | 电机 A，20 拍，每周期 400 步，零死区 | 互补比较与撤权，不额外插入开通延迟 |
| `switch4.mat` | 电机 A，60 拍，过零中断，连续正常运行 | 峰值采样、位置时刻、下次过零装载、作用中心与连续许可 |

开关模式另存 `pwm`、`phase`、`steps`、`deadUs` 和 `ticks`。步长从 `p.T/steps` 取得。脚本按控制输出独立重建谷值装载与连续开通窗口，逐个物理子步比对十二路门极，检查上下管互斥和反馈锁存时刻。

回放输入前 11 列顺序不变。第 12、13 列为 ABC 和 UVW 的当拍电压（V），第 14 列为有效掩码（0～3）。典型输入行 `0 0 0 0 0 0 0 1.2 0 63 0 48 48 3` 表示六相电流和机械角均为零，给定 1.2 N·m，尚未使能，两路 48 V 均有效。旧 11 列文件需要补齐相应采样值和有效位。

原始码工况使用 `pe_replay <电机号> --raw <速度模式> 1 <跳闸拍> <丢样拍> <旋变超时拍> <失信号拍> <零偏异常拍>`。工程量工况使用 `pe_replay <电机号> --isr <速度模式> <过零中断> <跳闸拍>` 回放，两个模式开关用 0 或 1，故障拍用 -1 禁用。原始码模式还可在末尾追加 公共零码来源、增益来源、手动零码和手动倍率。两种来源均用 0 表示自动、1 表示手动。输出 `*.isr.csv` 共 176 列，依次为 19 列控制、77 列 Diag 和 80 列 Event。事件与标志要求完全相同，连续量最大绝对误差小于 1e-6。原 12 组另用直接 RTE 入口复核 19 路结果。[PC 集成测试](../A07_Tests/Integration/ISR/Test_PWM_ISR.c) 检查重复求值、交错实例和关闭观测后的控制输出。

PC 回放重用仿真采样，检查接口与时序一致性。平均开关无法解析载波纹波和死区。开关模式采用理想器件和离散时间网格，不包含真实驱动传播延迟、寄生参数或二极管反向恢复。测试不覆盖硬件关断、最坏执行时间、持续饱和下的闭环恢复性能或实机稳定裕量。
