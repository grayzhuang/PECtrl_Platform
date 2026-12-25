# 双三相 PMSM 公开算例

本例使用两套对称三相绕组、两个独立悬浮星点和两座两电平桥。一台电机对应一份可写状态。测试数据和保护阈值都是合成量。模型只检查控制计算与软件联锁，禁止直接用于实际功率级。

## 入口和所有权

| 层级 | 声明和实现 | 调用规则 |
|---|---|---|
| 数值算法 | [坐标与调制](../A03_ControlLib/pe_dtp.h)、[给定](../A03_ControlLib/pe_command.h)、[诊断](../A03_ControlLib/pe_fault.h)、[信号](../A03_ControlLib/pe_signal.h) | `pe_control` 不访问寄存器。状态、输出和只读输入独立存放。失败时丢弃候选。 |
| 配置 | [MtrParam.c](../A00_Products/DTP/MtrParam.c)、[ProductConfig.c](../A00_Products/DTP/ProductConfig.c) | `ProductConfig_Default` 取合成参数，`AswParam_Build` 生成离散系数。默认 ID 由 [CFG_MOTOR](../A00_Products/DTP/ProductConfig.h) 选择。 |
| 应用 | [pe_drive.h](../A02_ASW/pe_drive.h)、[主状态](../A02_ASW/pe_drive.c)、[控制单元](../A02_ASW/pe_motor.c) | 独立回放使用 `CtrlSw_Init` 与 `CtrlSw_Exec`。调用者提供新鲜快照与到期标志。直接调用电流单元时还要提供本拍预检、运动和给定结果。 |
| 接口 | [pe_drive_io.h](../A04_Interface/pe_drive_io.h)、[换算服务](../A01_BSW/pe_services.h) | 输入为物理量。原始 ADC 码只在采集边界换算一次。双位命令适配只处理已经解码、来源明确的电平和整机量。 |
| 整机 | [pe_drive_rte.h](../A05_RTE/pe_drive_rte.h)、[同步交接](../A05_RTE/pe_drive_rte.c) | 冷启动用 `pe_drive_init`。PC 与板端每个采样事件只进一次 `pe_rte_fast_step`，内部已调用应用层。板端需另行接入实际写入、独立保护和回执。 |
| 仿真 | [虚拟帧](../A06_Simulation/PC/pe_drive_pc.c)、[回放接口](../A06_Simulation/PC/pe_replay.h)、[双三相电路](../A06_Simulation/Simulink/PeDualPlant.slx) | PC 和 Simulink 复用 C99 控制库。固定顶层的 `Controller` 以 C Caller 调用分层函数，用 Unit Delay 独立保存控制状态。Simscape 求解电气和机械状态。 |

每个头文件说明参数类型。单元调用要求非空、互不覆盖的输入、状态与输出对象。整机调用先检查返回码。只有 `PE_OK` 表示完成本拍，故障关闭也是一种完整交付。`PE_WAIT` 表示等待首帧，`PE_DUPLICATE` 不重复推进，`PE_REJECTED` 或 `PE_INVALID` 不得继续采用旧输出。

<a id="sim-controller"></a>

## 控制器分层与测点

从 [PeDualHarness.slx](../A06_Simulation/Simulink/PeDualHarness.slx) 双击 `Controller`。蓝色子系统可继续展开，绿色块为 C Caller，黄色 `CurLoop` 仅在本拍允许调节时执行。给定和反馈可在相应信号线上启用记录。

| 所在层 | 本拍执行顺序与测点 |
|---|---|
| `Controller` | `BSW Read` 用 11 路输入构造虚拟帧。经过 RTE 后，`BSW Write` 交付 19 路结果并输出下一拍状态。列序见 [pe_replay.h](../A06_Simulation/PC/pe_replay.h)。 |
| `RTE` | `Schedule` 检查时序、应用已获准的标定并输出 `speedDue`。ASW 完成后由 `Submit` 核对同一装载窗口并提交两桥。 |
| `ASW` | `Feedback and protection` 执行六相诊断和运动反馈，`InvState` 判定启停，`MtrCtrl` 给出执行请求，`Fault latch` 记录首因。 |
| `MtrCtrl` | `SpdCtrl` 按命令来源和到期位决定是否执行速度环。`CurCmdGen` 输出四轴给定 `iRef_A`。默认整机转矩模式跳过速度调节。 |
| `CurCtrl` | `Gate check` 先判断发波资格。`PhaseAngle` 预测采样和电压中心角（rad），`Phase to axes` 输出四轴反馈 `iFbk_A` 和调节使能 `run`。停机、故障和首个合格拍均旁路调节，仍执行状态提交。 |
| `CurLoop` | 四轴电流误差 `error_A` 进入 `Four axis PI`。指令 `vPI_V` 与解耦前馈 `vFF_V` 相加，得到 `vAxes_V`，再反变换为六相电压 `vPhase_V` 并调制得到 `duty`。 |
| `Four axis PI` | Md、Mq、Dd、Dq 各有一个 [pe_pi_step](../A03_ControlLib/pe_pi.c) 调用块。逐轴输入误差、比例增益、离散积分增益、下限、上限、拍初积分，输出有效位、指令和候选积分。候选值 `next_V` 经联合调制判据后才可能成为下一拍积分。 |

[端口适配器](../A06_Simulation/Simulink/pe_sim_drive.c) 在主机内用定长字节向量传递同拍上下文 `tick`，控制数值通过单独的单精度端口连接。字节向量只在同一编译目标内有效，不能用作跨平台数据协议。每个控制器实例的 `Controller state` 在 100 μs 控制周期边界更新一次。模型调用 [RTE 分阶段入口](../A05_RTE/pe_drive_rte.h) 和 [ASW 分阶段入口](../A02_ASW/pe_drive.h)，同一拍不再重复调用整机入口。独立 PC 回放仍走完整的 C 调用链。

## 控制和执行时序

1. 虚拟输入按 A、B、C、U、V、W 排列，低六位逐相标记有效性，电流取流入绕组的相峰值，单位 A。两个母线量单位 V。机械角用 rad，转速给定用 r/min，目标转矩为整机 N·m。时间戳为同源无符号微秒计数，真实间隔须小于一次回绕。
2. 默认每 100 μs 一次采样。首个完整且确认禁止的样本作为第 0 拍。依次检查自检、固定零偏核验、待机与启动沿。可选自举按两桥生效回执开始计时，并等待退出回执。确认故障后先禁用，再检查原因、健康证据与新的授权复位沿。复位拍不启动。
3. RTE 每个合格控制拍只判一次速度环到期条件，默认分频 10、相位 9。第 9、19 拍读取拍初速度，先发布整机转矩再使用。第 20 拍可保持来源拍 19 的有效转矩，仍按当前约束生成第 20 拍的整组电流。外转矩和授权共模电流路径跳过速度环。
4. 两组三相分别按采样角变换。UVW 相轴相对 ABC 正移 30°，采样角和作用角各扣除一次偏移。共模取两组的半和，差模取 UVW 减 ABC 的半差。四轴顺序为共模 d、共模 q、差模 d、差模 q。零差模给定仍参与调节。电压逆变换分别使用两座桥的作用中心时刻。
5. 第一次正常候选仍关闭。连续两拍符合资格且指令与反馈有效，才生成六路逻辑占空比。两座桥各自居中，共用最紧桥的缩放比例。若单精度计算只向外越过一个可表示步长，共同比例向零退一步并整组重算一次。更大越界或再次失败即撤销六路。
6. 未发生联合缩放时，一次接受全部四轴积分候选。发生联合缩放时，保留本次输出、原积分、候选、跨度和比例，把 `unresolved` 置真。该状态没有可用于下一正常拍的积分。若继续请求运行，示例拒绝下一次调节并报告本地故障。此分支只支持单拍分析，尚未定义联合饱和下的连续运行与恢复策略。
7. `request.valid` 与 `request.permit` 表示控制器交付。主机 `pwm.written` 记录模拟写入位，`pwm.accepted` 表示受理。若第一座桥已写而随后超期，保留原交付和部分写入，同时报告执行拒绝与超期。禁止标志不能证明硬件已经关断。

## 选参与标定

`DTPPMSM_01` 直接保存模态电感。`DTPPMSM_02` 按每轴自感加互感得到共模电感，自感减互感得到差模电感。两种记录不能混填。初始值取自编译后的只读表。主机导出器写入默认快照，数值按单精度往返精度输出，来源字段取四个产品配置文件的内容摘要。并行构建可用 `PE_PARAMETER_DIR` 隔离目录。PC 脚本使用 `Build/Parameters`，Simulink 独立使用 `Build/Simulink/Host/Win64/Parameters`，两者均由同一套 C 配置导出。

`pe_calibrate` 只提供同一线程两拍之间的 RAM 编辑、放弃、恢复默认与停机提交。请求带实例号、授权、递增请求号和基准版本。READY 不改变活动版。确认停机、无已知故障并核对当前输入后，在分频前整组切换，APPLIED 记录生效拍。支持相电阻和四轴比例增益，拒绝保存到 Flash。换机调用 `pe_motor_select`，清除调节历史并重新等待首帧。实际并发写入、临界区和持久化需另行设计。

<a id="simscape-plant"></a>

## Simscape Electrical 物理电路

打开 [PECtrl_Platform.prj](../PECtrl_Platform.prj) 后，直接在 [PeDualHarness.slx](../A06_Simulation/Simulink/PeDualHarness.slx) 点击 **运行**。顶层包含 C99 控制器、给定、采样与记录，`Plant` 引用 [PeDualPlant.slx](../A06_Simulation/Simulink/PeDualPlant.slx)。电路和闭环接线都随工程保存。若以前运行过生成式算例，先关闭旧同名模型并离开旧结果目录。

模型加载前，[InitPeDriveHost](../A06_Simulation/Simulink/InitPeDriveHost.m) 调用 [主机构建脚本](../A09_Tools/BuildPeDrive.ps1) 准备主机静态库、参数导出器和回放程序。Simulink 仿真目标编译 `pe_sim_drive.c` 和 `pe_pi.c`，通过工程相对路径链接静态库。修改 C 配置或控制器后，关闭并重新打开模型以更新依赖。模型工作区调用 [InitPeDrive](../A06_Simulation/Simulink/InitPeDrive.m) 校验快照，设置 `plant`、`motorId` 和 [激励序列](../A06_Simulation/Simulink/PeDriveStimulus.m) `stimulus`。默认采用第一台电机。无需在基础工作区预置变量。

**切换方法**　停仿后双击顶层 `Plant`，选择“逆变器模式”，确认后按 Ctrl+U，再开始仿真。封装参数 `BridgeMode` 控制 `Inverters` 内的 [Variant Subsystem](https://www.mathworks.com/help/simulink/slref/variantsubsystem.html) 选择。两桥同步切换，每次编译只接入一套功率级。工程顶层默认选择 `Switching`。切换后从初态重跑，不在运行中交接电路状态。

| 端口 | 含义与方向 |
|---|---|
| `Duty`、`Accepted` | 按 ABC、UVW 排列的六路上管占空比和整组受理位。两桥分别生成互补下管指令，受理位为零时同时封锁全部门极。 |
| `LoadNm` | 外加负载转矩，单位 N·m，正值阻碍正转。闭环回归均为空载。 |
| `IABC`、`IUVW` | 两组电流传感器各输出三个相电流，单位 A，流入电机为正。 |
| `Theta`、`Omega`、`Torque` | 机械角、机械角速度与电磁转矩，单位分别为 rad、rad/s、N·m。角度传感器从零起连续计角。 |

每路直流源接一座 [Converter (Three-Phase)](https://www.mathworks.com/help/simscape-electrical/ref/converterthreephase.html)。两个模式均保留反并联二极管，封锁门极后继续求解绕组电流和转子运动。桥臂导通电阻与二极管参数仅作仿真示例。

| 项目 | `Average` | `Switching` |
|---|---|---|
| 开关器件 | Averaged Switch | Ideal Semiconductor Switch，门极 0 V / 1 V，导通阈值 0.5 V |
| 占空比装载 | 基线当拍受理，工况 9 延迟半拍 | 峰值采样后在下一谷值装载，延迟 50 μs，与[主机帧](../A06_Simulation/PC/pe_drive_pc.c)的装载时刻相同 |
| 载波与门极 | 连续占空比，无载波边沿 | 两桥共用 10 kHz 三角载波，六相独立比较，十二路分别延迟开通 |
| 局部后向欧拉步长 | `plant.step`，默认 5 μs | 控制周期除以 `PwmSteps`，默认 400 步即 0.25 μs |

[PeDualPmsm.ssc](../A06_Simulation/Simulink/PeDualPmsm.ssc) 用两个三相电气端口和一对转轴、机壳端口连接物理网络。两套绕组分别投影到各自的同步坐标系，每套三相电流之和为零。共模电感为自感加互感，差模电感为自感减互感。第二台电机的直、交轴差模电感分别为 1.5 mH 和 2.0 mH，需分开建模。R2025b 的内置 PMSM (Six-Phase) 对两个差模分量共用一个电感，见[厂商电机方程中的磁链矩阵](https://www.mathworks.com/help/simscape-electrical/ref/pmsmdualstar.html)。转轴惯量取自快照，只在外接 Inertia 中计入一次。

顶层采用自动固定步长，五路测量通过一个继承物理采样时间的 Unit Delay 读取上一步结果，避免当拍控制量与反馈构成代数环。控制器每 100 μs 执行一次。测试顶层单独提供给定、使能、有效位和改参事件。

### 载波比较与死区

打开 `Plant` 封装内部，沿 `Inverters → Switching → PWM` 可查看 `Carrier`、`Compare` 和 `Dead time`。每个载波周期有偶数个等长子步，按子步中点的载波值比较。活动占空比大于载波时请求上管导通，反之请求下管导通。占空比为 0 或 1 时不会因载波端点相等而产生毛刺。

每路开通请求必须连续保持到死区结束，关断请求立即清零相应计数。短于或等于死区的请求不产生开通脉冲。任一拍撤销受理位，十二路门极立即封锁，无需等待下一谷值。死区 `DeadTimeUs` 的单位为 μs，默认 1 μs，按当前步长向上取整。每周期 400 步时，1 μs 对应 4 步。改成 200 步时，1.1 μs 对应 3 步，实际为 1.5 μs。这些数值只用于主机仿真。

在开关模式下打开 `PWM Scope` 可观察载波与 A 相占空比，以及 A、U 两相的互补门极。完整的 `pwm.signals.values` 按列保存载波（1）、活动占空比（2–7）、上管（8–13）、下管（14–19），各组均按 ABC、UVW 排列。两种模式下 `phase.signals.values` 都保留物理子步的六相电流。各自的 `.time` 单位为秒。

## 复现与判据

打开工程后执行 `driveFolder = TestPeDrive();` 即可运行 PC 测试及两种模式的回归。单元向量见 [test_control.c](../A07_Tests/test_control.c)，整机向量见 [test_drive.c](../A07_Tests/test_drive.c)。正常回放中两桥均为 10 V，初始电角、速度、电流与积分为零。第一台合成电机接收 1.2 N·m 时，共模交轴给定为 2 A。首个调节拍请求 2 V，下一拍积分为 0.2 V。保持零测量的第二拍请求为 2.2 V。若改为 W 相失效，应在该拍停止调节并撤销六路。

[TestPeDrive](../A06_Simulation/Simulink/TestPeDrive.m) 通过 `Simulink.SimulationInput` 临时覆盖模型变量和块参数，使用固定的 [PePlantProbe.slx](../A06_Simulation/Simulink/PePlantProbe.slx) 单独检查差模与机械负载。测试结束后保留顶层原有的模式与参数，在 `driveFolder` 中为每个闭环工况保存输入文本、PC 输出 CSV 和 MAT。MAT 中的 `u`、`y` 是逐拍输入与控制输出，`shaft` 两列分别为机械角速度和电磁转矩，`p` 为工况参数，`err` 为回放最大绝对误差。也可在 MATLAB 外把每行 11 个空格分隔量送入 `pe_replay 1` 或 `pe_replay 2` 的标准输入，每行得到 19 个输出。字段顺序见 [pe_replay.h](../A06_Simulation/PC/pe_replay.h)。

| 平均模式工况 | 条件 | 核对点 |
|---|---|---|
| 1、2、3 | 电机 A、B、A 各自冷启动 | 两次 A 轨迹相同，基波交轴和差模反馈满足脚本中的尾段判据 |
| 4、5 | 对象电阻增加 10%，另一次在第 250 拍撤销 W 相采样有效位 | 分别检查跟踪、故障当拍封锁与后续转矩衰减。W 相绕组仍接在桥上 |
| 6、7、8 | 控制侧停机改为 0.115 Ω、对象侧增加 20%、两者同时发生 | 对象倍率始终作用于默认快照，控制侧检查活动版与生效拍 |
| 9 | 前半拍保持原门极指令，后半拍切换 | 首个有效控制区间结束时，共模交轴电流应约为基线的一半 |

九组平均模式闭环后，脚本断开控制器，单独检查第二台电机。零速起动时，分别沿直轴和交轴向两套绕组施加方向相反、幅值各为 1 V 的电压。100 μs 后，两套绕组的轴电流与各自差模 RL 阶跃计算值的相对误差均应小于 1%。再从静止状态封锁双桥，施加 0.3 N·m 的负载，检查机械角速度的方向和增量。

| 开关模式结果 | 条件 | 核对点 |
|---|---|---|
| `switch1.mat` | 电机 A，400 拍，每周期 400 步，1 μs 死区 | 载波、装载、十二路门极、尾段跟踪和转矩 |
| `switch2.mat` | 电机 B，60 拍，每周期 200 步，1.1 μs 死区 | 死区向上取整，第 40 拍撤销 W 相采样有效位后立即封锁 |
| `switch3.mat` | 电机 A，20 拍，每周期 400 步，零死区 | 互补比较与撤权，不额外插入开通延迟 |

开关模式另存 `pwm`、`phase`、`steps`、`deadUs` 和 `ticks`。步长从 `p.T/steps` 取得。脚本按控制输出独立重建谷值装载与连续开通窗口，逐个物理子步比对十二路门极，检查上下管互斥和反馈锁存时刻。

PC 回放重用仿真采样，检查接口与时序一致性。平均开关无法解析载波纹波和死区。开关模式采用理想器件和离散时间网格，不包含真实驱动传播延迟、寄生参数或二极管反向恢复。测试不覆盖硬件关断、最坏执行时间、连续联合饱和或实机稳定裕量。
