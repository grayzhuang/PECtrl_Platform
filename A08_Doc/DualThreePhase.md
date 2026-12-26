# 双三相 PMSM 公开算例

本例使用两套对称三相绕组、两个独立悬浮星点和两座两电平桥。一台电机对应一份可写状态。测试数据和保护阈值都是合成量。模型只检查控制计算与软件联锁，禁止直接用于实际功率级。

## 入口和所有权

| 层级 | 声明和实现 | 调用规则 |
|---|---|---|
| 数值算法 | [坐标与调制](../A03_ControlLib/pe_dtp.h)、[给定](../A03_ControlLib/pe_command.h)、[诊断](../A03_ControlLib/pe_fault.h)、[信号](../A03_ControlLib/pe_signal.h) | `pe_control` 不访问寄存器。状态、输出和只读输入独立存放。失败时丢弃候选。 |
| 配置 | [MtrParam.c](../A00_Products/DTP/MtrParam.c)、[ProductConfig.c](../A00_Products/DTP/ProductConfig.c) | `ProductConfig_Default` 取合成参数，`AswParam_Build` 生成离散系数。默认 ID 由 [CFG_MOTOR](../A00_Products/DTP/ProductConfig.h) 选择。 |
| 应用 | [pe_drive.h](../A02_ASW/pe_drive.h)、[主状态](../A02_ASW/pe_drive.c)、[控制单元](../A02_ASW/pe_motor.c) | 独立回放使用 `CtrlSw_Init` 与 `CtrlSw_Exec`。调用者提供新鲜快照与到期标志。直接调用电流单元时还要提供本拍预检、运动和给定结果。 |
| 接口 | [pe_drive_io.h](../A04_Interface/pe_drive_io.h)、[换算服务](../A01_BSW/pe_services.h) | 输入为物理量。原始 ADC 码只在采集边界换算一次。双位命令适配只处理已经解码、来源明确的电平和整机量。 |
| 整机 | [pe_drive_rte.h](../A05_RTE/pe_drive_rte.h)、[同步交接](../A05_RTE/pe_drive_rte.c) | 冷启动用 `pe_drive_init`。PC 与板端每个采样事件只进一次 `pe_rte_fast_step`，内部已调用应用层。板端 RAM 工程保持功率引脚隔离。 |
| 仿真 | [虚拟帧](../A06_Simulation/PC/pe_drive_pc.c)、[回放接口](../A06_Simulation/PC/pe_replay.h)、[双三相电路](../A06_Simulation/Simulink/PeDualPlant.slx) | PC 和 Simulink 复用 C99 控制库。固定顶层的 `Controller` 按 PWM 事件调用一个 C Caller，用 Unit Delay 独立保存控制状态。Simscape 求解电气和机械状态。 |

每个头文件说明参数类型。单元调用要求输入、状态与输出区分离。整机调用先检查返回码。只有 `PE_OK` 表示完成本拍，本拍也可能因故障而禁止输出。`PE_WAIT` 表示等待首帧，`PE_DUPLICATE` 不重复推进，`PE_REJECTED` 或 `PE_INVALID` 不得继续采用旧输出。

产品适配层在本实例的 `PeTarget.input` 准备当前快照。调用 `pe_rte_fast_step` 期间，输入和窗口保持只读。正常准入直接借用该帧，只有标定切版或需要撤销复位授权时才生成一份修正后的私有帧。两条路径都让 ASW 和请求核对使用同一帧，调用结束后不保留引用。成功准入后由内部入口 `CtrlSw_ExecActive` 初始化整组输出，提前返回由 RTE 初始化。重入拒绝保留外层正在处理的输入和输出。

分阶段调用时，`pe_rte_begin` 单独初始化输出，只有返回 `PE_OK` 才写入独立的 `prepared`。用它调用 `CtrlSw_Exec` 后，在同一事件和窗口中调用一次 `pe_rte_finish`。本拍初始禁止，只有全部条件通过才解除禁止。保留原计算请求供诊断，出口跳闸可独立撤销许可。

整机每拍校验外部转矩区间，再与静态范围取交集。有限的内部给定由斜坡、PI 或限幅器在产生处约束。区间收紧当拍即作用于保持值，交集退化到零时输出零转矩。无效命令、异常反馈和越界的直接电流请求仍走拒绝路径。两桥母线在本拍反馈诊断时分别核对，给定与调制使用同一帧，各自检查可用电压。调制保持共同缩放和先乘后除的单精度顺序，禁止用单相截断掩盖越界。

给定求解器 `pe_current_command_in_range` 只读借用 `PeSearch`，本拍转矩交集（N·m）单独传入，必须包含零且位于配置范围内。基础给定、直接电流的转矩估计和谐波注入后的回算共用该交集。`pe_current_command` 仍使用配置范围。`pe_current_step_ref` 只读借用四轴参考、反馈和拍初积分，允许多个只读输入共用同一对象。它与 `pe_current_step` 共用求解过程，四轴全部通过后才交付候选，积分提交仍由电流单元负责。

<a id="sim-controller"></a>

## 整机 ISR 与内部测点

打开 [PeDualHarness](../A06_Simulation/Simulink/PeDualHarness.slx) 的 `Controller → PWM ISR`。每个独立 ISR 服务对应一个 C Caller。当前产品仅启用 PWM 控制中断。`PWM event` 每 100 μs 触发一次函数调用子系统（Function-Call Subsystem），其中只有一个 C Caller。速度分频、数据读写和积分提交由 C 语句确定。电路子步不推进控制拍。

1. [pe_sim_pwm_isr](../A06_Simulation/Simulink/pe_sim_isr.c) 接收 11 路采样帧、电机序号、工况选项和拍初状态，返回 19 路控制结果、`Diag`、`Event`、下一拍状态和适配状态 `ok`。控制输出列序见 [pe_replay.h](../A06_Simulation/PC/pe_replay.h)。`ok` 表示入口完成处理，故障撤权由控制结果和事件标志反映。
2. [主机服务](../A06_Simulation/PC/pe_isr_host.c) 按 ADC 改线顺序和旋变帧格式构造 `PeF28335Raw`。PC 专用 `pe_target_virtual_step` 和板端 `pe_target_io_step` 进入同一 [dispatch](../A00_Products/DTP/F28335/pe_target.c)，共用采集换算、校零、RTE、ASW 和退出复核。`PE_VIRTUAL_IO` 仅在主机库开启，允许虚拟负载使用测试给定。固件的本地命令保持禁用。原工程量帧入口 `pe_target_pwm_step` 用于 Ideal 对照。
3. `ISR state` 的 Unit Delay 只在事件边界更新。每次从拍初快照计算下一份状态，整个实例使用同一份积分和任务计数器。4096 字节的主机缓冲区含编译时容量检查，仅在同一进程中回送。全零初态触发初始化。
4. `Controller → Observation` 的示波器只读两组输出。[PeDriveCatalog](../A06_Simulation/Simulink/PeDriveCatalog.m) 从本次构建的 [C 枚举](../A06_Simulation/PC/pe_isr_host.h) 解析名称、单位和顺序，为 Selector 生成一基下标。[PeDriveDiag](../A06_Simulation/Simulink/PeDriveDiag.m) 按同一目录生成具名表。保存数据时保留表，避免跨版本按列号解码。

| 观测端口 | 主要信号与读法 |
|---|---|
| `out.Diag`，76 列 single | `SPEED_FBK` 是速度环实调使用的拍初转速，`SPEED_NOW` 是本拍测速，单位 r/min。`TORQUE_HOLD` 是速度环保持值，`TORQUE_READ` 是转矩限幅和斜坡前的实际输入，单位 N·m。 |
| 四轴量，顺序 Md、Mq、Dd、Dq | `I_REF_*`、`I_FBK_*` 为给定和反馈（A）。`U_RAW_*`、`U_FF_*`、`U_CMD_*` 为调节、前馈及电压指令。`INT_OLD_*`、`INT_CAND_*`、`INT_STATE_*` 分别为拍初、候选和拍末积分（V）。用 `LOOP_CALLED`、`INTEGRATED` 判断计算与提交。 |
| `out.Event`，79 列 uint32 | `EVENT` 从 0 开始，用 `SPEED_DUE`、`SPEED_CALLED`、`SPEED_VALID`、`SPEED_UPDATED` 分辨到期、实调、保持有效和本拍更新。`CMD_VALID` 为真时核对 `CMD_EVENT` 与 `TORQUE_ORIGIN`。第 18 项 `REQUEST` 表示请求，第 25 项 `TRIP_EXIT` 表示出口跳闸。软件许可见 `control` 第 7 列，仿真门极见 `pwm`。 |

检查四轴 PI 时，在同一 PWM 事件下对照 `I_REF_*`、`I_FBK_*`、`INT_CAND_*` 和 `INT_STATE_*`。四轴调节和积分提交均在 PWM 服务内执行，观测支路只读取结果。

<a id="adc-calibration"></a>
## ADC 校正与故障观测

[板级接口](../A00_Products/DTP/F28335/pe_target.h)默认使用同帧地线码与参考码。校正作用于十路信号，各电流传感器的工作零偏仍按八路整组确认。两种来源可独立选择。

| 零码 / 倍率 | `plant.adcCal` 示例 | `ADC_MANUAL` |
|---|---|---:|
| 自动 / 自动 | `[0 0 0 1]` | 0 |
| 手动 / 自动 | `[1 0 4 0.999]` | 1 |
| 自动 / 手动 | `[0 1 4 0.999]` | 2 |
| 手动 / 手动 | `[1 1 4 0.999]` | 3 |

前两项分别为手动零码、手动倍率的开关，后两项为零码和无量纲倍率。零码须在 0（含）到 4095（不含）之间，倍率须有限、为正且换算范围可表示。表中数值仅供合成试验。Simulink 在原始帧模式的全零初态读取配置，更改后从初态重启。PC 回放可在原有 `--raw` 的参数末尾追加这四项，省略时保持默认。C Caller 的 `options` 由 11 个扩至 15 个元素，模型、主机库和调用方应一起更新。

自动倍率沿用兼容方向。以 3 V 除以 4095 得到名义每码电压，用同帧参考码减实测地线码得到参考跨度，换算为 V 后除以 2.048 V 得到倍率。信号码减选定零码后乘公共系数。手动零码不改变自动倍率的参考跨度。所有模式都监测参考，参考失效时保留原码并使本组无效，不能沿用旧系数或自动换源。校正方向和精度须以独立标定点核实。

**停机切换**　调用方先停触发、排空旧转换并确认输出禁止。独占调用 `pe_target_adc_configure`，传入配置、当前 `target.adc.active.version`、同一时基的当前微秒值和停止、禁止确认。只允许首次采集前或已禁用且无故障的待机状态。成功后 ADC 版号递增，作废原校零资格，重新等待首帧，重走 Init 与 1,000 拍校零。失败保留活动版。接口不操作硬件，板端示例没有外部参数输入通道。

**诊断读法**

- `target.input.adc` 与 `target.adc.frame` 同帧。原始帧通过实例、事件、样本号、采样时刻和 ADC 版本核对身份。工程量直入使用原有有效位，ADC 版本为零。首个异常的质量和原码分别存入 `target.adc.first`、`first_data`，只在 `recorded` 为真时读取。没有样本时只保留事件和缺失原因。
- `ADC_ZERO_CODE`、`ADC_GAIN`、`ADC_SCALE` 给出本拍公共零码、倍率、每码电压。未裁剪电压按 A、B、C、U、V、W、Idc1、Idc2、Vdc1、Vdc2 排列。码 4095 仍可计算电压，板端同时标记饱和，禁止将该量作为有效电流。
- `ADC_RECEIVED`、`ADC_SATURATED`、`ADC_LOW`、`ADC_HIGH`、`ADC_FAILED` 和 `ADC_RECOVERY` 的低八位依次对应上述八路电流。电压有效区为 (0.6, 2.8] V，恢复窗暂取 [0.65, 2.75] V。失效通道中断确认与恢复，异常位消失不直接清锁。直流电流观测必须同时检查 `IDC_VALID`，失效时数值可能保留上次读数。
- `ADC_BUS_SAT` 和 `ADC_BUS_FAIL` 低两位对应两路母线电压。`ADC_REASON` 位 0、1、2 分别为缺帧、参考失效和系数无效。`ADC_FIRST` 标记已保存首个异常，`ADC_FIRST_EVENT` 与 `ADC_FIRST_SAMPLE` 定位该拍。首帧前坏样本留证等待，采集建立后必需相失效当拍撤销许可。

## 控制和执行时序

<a id="pwm-counts"></a>

### PWM 计数范围

六相保护、调制和 PWM 比较值换算按桥遍历。桥 0 处理 ABC，桥 1 处理 UVW，桥内相号为 0～2。采样时刻、母线和 Duty 边界按桥读取，故障与输出按原六相顺序保存。

`pe_drive_init` 使用 10000 个计数。`pe_target_init` 根据板级时钟和实际采样周期直接绑定 TBPRD，100 μs 对应 7500。两桥分别在启动时用单精度回读值 `(float)count / top` 二分查找合法的首末计数。任一桥无解时返回 `PE_INVALID`，锁存 `PE_F_CONFIG` 并保持禁止。例如闭区间 [0.10013, 0.10014] 在 7500 下仅有 751 可用，在 10000 下无解。周期与硬限在实例运行期间只读，变更需在停机禁止输出时重新初始化。每个 `PePwm` 增加四个 16 位值，调用方须重编并重新初始化，仿真须从全零状态启动。

正常 PWM 请求经 `submit` 核对有效位、许可、版本、事件和通道配置后，[内部量化函数](../A01_BSW/pe_services.c)逐相检查原始 Duty，再按 `floorf(duty * top + 0.5f)` 取整并检查所属桥的整数闭区间。任一路失败，六路旧比较值全部保留并保持软件禁止。独立接口 `pe_pwm_compare` 自行检查外部请求、周期和桥配置，以直接相除核对取整结果。两条路径都只生成候选，GPIO 隔离、硬件端点和跳闸仍由驱动核对。

[公共数学常量](../A03_ControlLib/pe_math_const.h)统一提供单精度值。坐标变换保留直接除以 3 和 √3 的运算顺序。改乘单精度倒数可能改变最后一位，见[坐标往返及舍入用例](../A07_Tests/Unit/ControlLib/test_control.c)。

1. 虚拟输入按 A、B、C、U、V、W 排列，低六位逐相标记有效性，电流取流入绕组的相峰值，单位 A。两个母线量单位 V。机械角用 rad，转速给定用 r/min，目标转矩为整机 N·m。时间戳为同源无符号微秒计数，真实间隔须小于一次回绕。
2. 默认每 100 μs 一次采样。首个完整且确认禁止的样本作为第 0 拍。依次检查自检、固定零偏核验、待机与启动沿。可选自举按两桥生效回执开始计时，并等待退出回执。确认故障后先禁用，再检查原因、健康证据与新的授权复位沿。复位拍不启动。
3. RTE 每个合格控制拍只判一次速度环到期条件，默认分频 10、相位 9。第 9、19 拍读取拍初速度，先发布整机转矩再使用。第 20 拍可保持来源拍 19 的有效转矩，仍按当前约束生成第 20 拍的整组电流。外转矩和授权共模电流路径跳过速度环。
4. 两组三相分别按采样角变换。UVW 相轴相对 ABC 正移 30°，采样角和作用角各扣除一次偏移。共模取两组的半和，差模取 UVW 减 ABC 的半差。四轴顺序为共模 d、共模 q、差模 d、差模 q。零差模给定仍参与调节。电压逆变换分别使用两座桥的作用中心时刻。
5. 第一次正常候选仍关闭。连续两拍符合资格且指令与反馈有效，才生成六路逻辑占空比。两座桥各自居中，共用最紧桥的缩放比例。若单精度计算只向外越过一个可表示步长，共同比例向零退一步并整组重算一次。更大越界或再次失败即撤销六路。
6. 未发生联合缩放时，一次接受全部四轴积分候选。发生联合缩放时，保留本次输出、原积分、候选、跨度和比例，把 `unresolved` 置真。该状态没有可用于下一正常拍的积分。若继续请求运行，示例拒绝下一次调节并报告本地故障。此分支只支持单拍分析，尚未定义联合饱和下的连续运行与恢复策略。
7. `request.valid` 与 `request.permit` 表示控制器请求状态。只有本拍返回成功且未禁止时，主机才给出 `PWM_PERMIT=1`。缺相配置、无效请求等条件只阻止普通输出。软件许可、候选比较值和禁止命令均不能证明硬件状态。

## 选参与标定

`DTPPMSM_01` 直接保存模态电感。`DTPPMSM_02` 按每轴自感加互感得到共模电感，自感减互感得到差模电感。两种记录不能混填。初始值取自编译后的只读表。主机导出器写入默认快照，数值按单精度往返精度输出，来源字段取四个产品配置文件的内容摘要。并行构建可用 `PE_PARAMETER_DIR` 隔离目录。PC 脚本使用 `Build/Parameters`，Simulink 独立使用 `Build/Simulink/Host/Win64/Parameters`，两者均由同一套 C 配置导出。

启动与换机时，`AswParam_Build` 校验电机、搜索点分母、两桥边界、时基、增益和派生值。只有整组成功才能获得运行资格。RTE、主状态机及请求处理点核对资格、实例、电机、配置版本和派生版本。活动资格失效时锁存 `PE_F_CONFIG`，撤销两桥许可，普通故障复位不能恢复该资格。换机需停机、确认禁止并独占调用 `pe_motor_select`，清除调节历史后重等首帧。

使用 [RAM 标定接口](../A05_RTE/pe_drive_rte.h) 时，先将 `PeCalibration` 清零，填写实例号、授权、递增请求号、活动基准版本以及本次操作的字段。

1. 同一后台写者调用 `pe_cal_request` 冻结一个请求，返回 `PE_QUEUED` 后由 `pe_cal_idle` 在候选区校验和预计算。不得覆盖排队或就绪的请求。单线程两拍之间可直接调用 `pe_calibrate` 合并这两步。
2. `PE_EDIT` 编辑相电阻和四轴比例增益，`PE_DEFAULTS` 恢复默认，`PE_DISCARD` 放弃编辑。另发 `PE_APPLY` 才能在待机且确认禁止时采用。保存到 Flash 返回 `PE_UNSUPPORTED`。
3. 速度运行时只接受独立的 `PE_SPEED_RATE`，单位为 (r/min)/s。新值必须为正且不超过现值，电阻与比例增益字段必须为零。仅在原速度任务到期拍采用，延续斜坡和积分，不重排分频。此操作共用候选区，会替代未提交的编辑。
4. `PE_READY` 期间继续使用旧版，快环不等待。ISR 在分频前核对请求、版本、权限和已知故障。拒绝时保留活动组，整组生效后才返回 `PE_APPLIED` 并记录 `applied_event`。其后发生的跳闸仍撤权，保留已生效版本。

应用不得直接改写活动组、就绪候选或资格字段。版本核对无法发现同版本内容被任意写坏。实际后台与 ISR 的互斥、可见性以及最坏执行时间须在目标上验证。板端示例未接入外部标定通道。

<a id="simscape-plant"></a>

## Simscape Electrical 物理电路

打开 [PECtrl_Platform.prj](../PECtrl_Platform.prj) 后，直接在 [PeDualHarness.slx](../A06_Simulation/Simulink/PeDualHarness.slx) 点击 **运行**。顶层包含 C99 控制器、给定、采样与记录，`Plant` 引用 [PeDualPlant.slx](../A06_Simulation/Simulink/PeDualPlant.slx)。电路和闭环接线都随工程保存。若以前运行过生成式算例，先关闭旧同名模型并离开旧结果目录。

模型加载前，[InitPeDriveHost](../A06_Simulation/Simulink/InitPeDriveHost.m) 调用 [主机构建脚本](../A09_Tools/BuildPeDrive.ps1) 准备主机静态库、参数导出器和回放程序。Simulink 整机仿真目标编译 `pe_sim_isr.c`，通过工程相对路径链接静态库。修改 C 配置或控制器后，关闭并重新打开模型以更新依赖。模型工作区调用 [InitPeDrive](../A06_Simulation/Simulink/InitPeDrive.m) 校验快照，设置 `plant`、`motorId` 和 [激励序列](../A06_Simulation/Simulink/PeDriveStimulus.m) `stimulus`。默认采用第一台电机。无需在基础工作区预置变量。

**切换方法**　停仿后双击顶层 `Plant`，选择“逆变器模式”，确认后按 Ctrl+U，再开始仿真。封装参数 `BridgeMode` 控制 `Inverters` 内的 [Variant Subsystem](https://www.mathworks.com/help/simulink/slref/variantsubsystem.html) 选择。两桥同步切换，每次编译只接入一套功率级。工程顶层默认选择 `Switching`。切换后从初态重跑，不在运行中交接电路状态。

| 端口 | 含义与方向 |
|---|---|
| `Duty`、`PwmPermit` | 按 ABC、UVW 排列的六路上管占空比和整组软件许可。两桥分别生成互补下管指令，本拍许可为零时立即封锁十二路门极，板级时序恢复时还需要上一拍装载许可。 |
| `LoadNm` | 外加负载转矩，单位 N·m，正值阻碍正转。闭环回归均为空载。 |
| `IABC`、`IUVW` | 两组电流传感器各输出三个相电流，单位 A，流入电机为正。 |
| `Theta`、`Omega`、`Torque` | 机械角、机械角速度与电磁转矩，单位分别为 rad、rad/s、N·m。角度传感器从零起连续计角。 |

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

`InitPeDrive(1)` 默认开启 `rawIO` 和 `boardTiming`。仿真零时刻对齐第一过零中断，名义计时器读数为 100 μs。首个峰值锁存器预置静止无流状态。之后每次中断读取前 50 μs 峰值处锁存的电流及过零时刻的位置。测量取对应时刻前一物理子步。CMPA 由 [pe_pwm_compare_prepared](../A01_BSW/pe_services.c) 按 TBPRD 7500 量化，未生成新候选时保持上次候选值，初始为 3750。新值在中断后 100 μs 装载，作用中心在中断后 150 μs。配置见 [PWM 与采集驱动](../A01_BSW/Drivers/F28335/pe_f28335.c) 和 [中断外壳](../A01_BSW/Drivers/F28335/pe_main.c)。

- ADC 采用 0～3 V、12 位量化，按 Ib/Ia、Iu/Iv、Ic/Iw、Vdc1/Idc1、Idc2/Vdc2、地/参考排列。虚拟前端施加 5 码地偏移和八个不同的合成零点。母线电压取模型理想电源，母线电流按峰值时上管关闭与封锁续流估算，仅用于校零与观测。产品代码进行地和参考校正、范围检查及电流换算。
- 旋变由机械角生成 12 位位置码，加安装零位 4025 并按整圈回绕。两段 12 位接收字由共用解帧函数提取位置字和帧尾故障。固件检查有效性、跨零差分、跳变与故障并换算机械角。
- 第 0 拍进入 Init，等待 120 ms 后于第 1200 拍进入 Calib。第 1201～2200 拍连续采集 1,000 组，末拍退出复核通过后整组提交。第 2201 拍使用新偏置进入 Standby，第 2202 拍测试命令给出启动沿，第 2203 拍首次许可，第 2204 拍首次装载。事件号从 0 开始，有效采样号从 1 开始。
- `ADC0` 至 `ADC11` 为原码。`RDC_WORD`、`RDC_STATUS`、`RDC_FAULT`、`RDC_FLAGS` 为位置字、传输状态、帧尾和综合诊断。`ADC_I_*`、`ADC_V_*`、`RDC_ANGLE` 为换算结果，`OFFSET_*` 为退出复核后的工作组电压。`ZERO_COUNT`、`ZERO_READY`、`OFFSETS_USED` 区分采样、提交和下一拍取用。六路 `CMP_*` 记录影子比较值。
- 主机按逻辑时刻提供已完成或失效的采集帧，未逐时钟模拟 ADC 转换、SPI 线序、指令执行时间和模拟前端噪声。实板功率引脚仍隔离，实际延迟需上板另测。

### 载波比较与死区

打开 `Plant` 封装内部，沿 `Inverters → Switching → PWM` 可查看 `Carrier`、`Compare` 和 `Dead time`。每个载波周期有偶数个等长子步，按子步中点的载波值比较。活动占空比大于载波时请求上管导通，反之请求下管导通。占空比为 0 或 1 时不会因载波端点相等而产生毛刺。

每路开通请求必须连续保持到死区结束，关断请求立即清零相应计数。短于或等于死区的请求不产生开通脉冲。任一拍撤销软件许可，十二路门极立即封锁，无需等待下一谷值。死区 `DeadTimeUs` 的单位为 μs，默认 2 μs，按当前步长向上取整。每周期 400 步时对应 8 步。改成 200 步时，1.1 μs 对应 3 步，实际为 1.5 μs。这些数值只用于主机仿真。

在开关模式下打开 `PWM Scope` 可观察载波与 A 相占空比，以及 A、U 两相的互补门极。完整的 `pwm.signals.values` 按列保存载波（1）、活动占空比（2–7）、上管（8–13）、下管（14–19），各组均按 ABC、UVW 排列。两种模式下 `phase.signals.values` 都保留物理子步的六相电流。各自的 `.time` 单位为秒。

## 复现与判据

打开工程后执行 `driveFolder = TestPeDrive();` 即可运行 PC 测试及两种模式的回归。单元向量见 [test_control.c](../A07_Tests/Unit/ControlLib/test_control.c)，整机向量见 [test_drive.c](../A07_Tests/Integration/Drive/test_drive.c)。原有 Ideal 回放中两桥均为 10 V，初始电角、速度、电流与积分为零。第一台合成电机接收 1.2 N·m 时，共模交轴给定为 2 A。首个调节拍请求 2 V，下一拍积分为 0.2 V。保持零测量的第二拍请求为 2.2 V。若改为 W 相失效，应在该拍停止调节并撤销六路。

[TestPeDrive](../A06_Simulation/Simulink/TestPeDrive.m) 通过 `Simulink.SimulationInput` 临时覆盖模型变量和块参数，使用固定的 [PePlantProbe.slx](../A06_Simulation/Simulink/PePlantProbe.slx) 单独检查差模与机械负载。测试结束后保留顶层原有的模式与参数，在 `driveFolder` 中为每个闭环工况保存输入文本、PC 输出 CSV 和 MAT。MAT 中的 `D`、`E` 是具名诊断与事件表，`u`、`y` 是逐拍输入与控制输出，`shaft` 两列分别为机械角速度和电磁转矩，`p` 为工况参数，`err` 为回放最大绝对误差。也可在 MATLAB 外把每行 11 个空格分隔量送入 `pe_replay 1` 或 `pe_replay 2` 的标准输入，每行得到 19 个输出。字段顺序见 [pe_replay.h](../A06_Simulation/PC/pe_replay.h)。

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

原始码工况使用 `pe_replay <电机号> --raw <速度模式> 1 <跳闸拍> <母线1电压> <母线2电压> <丢样拍> <旋变超时拍> <失信号拍> <零偏异常拍>`。工程量工况使用 `pe_replay <电机号> --isr <速度模式> <过零中断> <跳闸拍>` 回放，两个模式开关用 0 或 1，故障拍用 -1 禁用。原始码模式还可在末尾追加 公共零码来源、增益来源、手动零码和手动倍率。两种来源均用 0 表示自动、1 表示手动。输出 `*.isr.csv` 共 174 列，依次为 19 列控制、76 列 Diag 和 79 列 Event。事件与标志要求完全相同，连续量最大绝对误差小于 1e-6。原 12 组另用直接 RTE 入口复核 19 路结果。[PC 集成测试](../A07_Tests/Integration/ISR/test_isr.c) 检查重复求值、交错实例和关闭观测后的控制输出。

PC 回放重用仿真采样，检查接口与时序一致性。平均开关无法解析载波纹波和死区。开关模式采用理想器件和离散时间网格，不包含真实驱动传播延迟、寄生参数或二极管反向恢复。测试不覆盖硬件关断、最坏执行时间、连续联合饱和或实机稳定裕量。
