# 控制链路与验证基准

本页的两组单回路基准继续使用 `Loop_RTE_Step`。新增的[双三相整机示例](DualThreePhase.md)有独立的调度入口。两条链只共享算法和接口定义，各自保存可写状态。

## 每拍调用关系

[产品入口](../A00_Products/PC/Loop_Demo.c) 配置周期、控制增益和被控对象。[Loop_RTE_Step](../A05_RTE/Loop_RTE.c) 每拍读取一次输入快照，调用应用层，再提交一次输出。PC 示例随后更新对象，下一拍读取更新后的反馈。

| 路径 | 职责 | 移植时的处理 |
|---|---|---|
| `A00_Products` | 装配具体产品和参数 | 每个目标自行确定任务周期、采样时刻及输出生效时刻 |
| `A01_BSW` | 提供板级输入输出、换算服务和目标启动入口 | PC 使用内存驱动，F28335 离线工程通过 ADC、SPI 和 ePWM 寄存器交接 |
| `A02_ASW` | 管理使能、故障与复位，调用控制算法 | 单回路参考、双三相整机和电流、速度单元 |
| `A03_ControlLib` | 执行 PI、滤波、诊断、转矩换算、坐标变换与调制 | 由 PC、嵌入式应用或 Simulink 适配器调用 |
| `A04_Interface` | 定义快照、输出和板级接口 | 明确单位、有效性和时序约定 |
| `A05_RTE` | 协调一次读取、计算和写入 | 外部调度器决定何时调用 |
| `A06_Simulation` | 提供 PC 被控对象、Simulink 导入和波形工具 | 可独立更换对象 |
| `A07_Tests` | 单元测试、集成测试及共用测试数据 | PC 用例由 CTest 登记，pytest 逐例启动进程，目标链接探针单独构建 |
| `A09_Tools` | 构建 PC 示例、导出电机快照、编译 C28x 对象并核验 CCS 链接结果 | 独立编译脚本由调用者提供工具路径，原生工程使用 CCS 变量 |

控制库按适用范围归类，目录与构建关系见[文件迁移表](File_Names.md#控制库-a03_controllib)。`Common` 包含数学常量、标量处理、滤波、调节和故障诊断。通用 [LPF_Step](../A03_ControlLib/Common/Filter/LPF.h) 仅在收到新样本时调用，由调用方持有历史。运动反馈仍按本身的位置窗口、首值及两级滤波时序更新。`DTP` 存放双桥调制与拓扑类型。`DTP_PMSM` 存放电流给定、电流调节和同文件的双三相变换。三类源码共同构成 `pe_control`，调制仍使用控制文件提供的桥参数校验。

双三相整机中，每个独立 ISR 服务对应一个 C Caller。[PeDualHarness](../A06_Simulation/Simulink/PeDualHarness.slx) 仅启用 PWM 服务。每次函数调用事件经[仿真入口](../A06_Simulation/Simulink/Sim_PWM_ISR.c)取得峰值电流与过零位置。[虚拟外设](../A06_Simulation/PC/PC_PWM_ISR.c) 构造 ADC 原码与两段 SPI 接收字，与板端共用 [acquire、dispatch 与退出复核](../A00_Products/DTP/F28335/F28335_Target.c)。`PE_VIRTUAL_IO` 仅在 PC 库定义，测试给定和使能沿不能编入 C28x。板端 `F28335_Target_IO_Step` 接收驱动采集的原始帧。[RTE_Path_Step](../A05_RTE/Drive_RTE.c) 在 C 内判定分频任务、执行 ASW 并交接两桥。每个实例只反馈一份跨拍状态。`Diag` 与 `Event` 仅供[观测与回放](DualThreePhase.md#sim-controller)。

产品适配层持有每个实例的采样快照。同步 RTE 调用期间，外部写者不得改动输入或事件上下文。准入成功后，ASW 和请求核对使用同一版本。RTE 分阶段调用按 `Drive_RTE_Begin`、`Drive_Ctrl_Step`、`Drive_RTE_Finish` 的顺序使用同一准备区。电机控制在 `Mtr_Ctrl_Path_Step` 内完成给定、调节和提交，调节器直接消费本拍生成的给定。给定配置和四轴输入只在本次调用中借用，候选与跨拍状态分开保存。各入口的初始化和失败处理见[双三相调用规则](DualThreePhase.md)。

双三相实例初始化时绑定 Motor ID。相同型号的两套参数区由 16 位索引选择，实例复制时不携带内部地址。[后台](../A05_RTE/Param_Calib.c)冻结请求并在非活动区构建候选。停机及收紧斜率在[帧准入](../A05_RTE/Drive_RTE.c)采用，入口切换后重新取得 ASW 使用的只读地址。在线 PI 按[控制拍末契约](DualThreePhase.md#选参与标定)提交。旧参数区仅在同步读者退出后复用。跨拍观察复制必要字段，不保留区内地址。

<a id="f28335"></a>

## 主机状态审核

分组依据是**谁持有状态，哪些事件可以改变它**。同一转换共同归零的成员属于一个结构，成员初值为零不代表它们都能在停机时丢弃。对非零默认值、跟踪反馈和需保留的数据，所属函数规定来源及失效时刻。见[双三相实例](DualThreePhase.md#入口和所有权)。

1. 在仓库根运行 `python -B -X utf8 A09_Tools/StateAudit.py`。需要 Python 3.9 及以上和可从 PATH 调用的 Clang。工具读 Clang 的抽象语法树，分别检查正式、UT、IT、联合、虚拟输入及板级寄存器替身。对扫描到的自研函数核对声明与定义的类型和形参名，缺少形参名或同一位置拼写不一致时报告函数和文件。递归展开数组和结构，比较声明、静态对象、指针、取址、写入、整组复制、状态条件和提前返回。另读 SLX 延迟、MATLAB 持久变量及 S-Function 状态线索。
2. 有差异时用 `python -B -X utf8 A09_Tools/StateAudit.py --base <改前源码目录> --report`。指定旧目录应包含相应公开源码和寄存器替身。工具列出分配置差异，在 `Build/StateAudit` 写出 `inventory.json` 和两个候选文件。当前摘要与已审版不同仍返回失败，旧目录仅用于定位。省略 `--base` 可只导出当前清单。
3. 按契约复核新增、移动或改型的字段、写入者、例外来源和退出路径。仅在审核批准范围内将候选 [StateReview.json](../A07_Tests/Integration/Drive/StateReview.json) 和 [StateZero.h](../A07_Tests/Integration/Drive/StateZero.h) 同步至 `A07_Tests/Integration/Drive`。前者保存按类别计算的摘要，后者按运行组的实际叶成员生成非零激活和清零断言。本组用真实工况激活，互斥状态分向量。若零也可表示有效前态，先明确能区分漏清和正确写入的独立判据，复审后同步测试，不可直接去掉断言。不要手工维护第二份状态表。
4. 运行 `pwsh -File ./A09_Tools/TestPc.ps1 -StateAudit`。严格入口还执行[变更反例](../A07_Tests/Integration/Drive/Test_StateAudit.py)。普通全量回归在具备依赖时自动比对，依赖缺失时告警。按标签筛选时需显式选择 `-StateAudit`。测试头只由主机驱动用例引用，不改变固件。

检查采用合并审查翻译单元，依赖项目现有的命名和头文件约定。板级使用 PC 替身，S-Function 和模型做静态定位。新声明形式、宏、跨文件别名、间接写入、回调和真实目标专有分支需人工复查。比较结果不能证明反馈语义、故障可达性或初值合理，仍需实际构建、运行和目标反汇编。

## 测试组织

每个库保留一个分派文件。沿 `Test_Case_Step` 找到选择参数对应的函数，再按下表查看激励和断言。跨文件声明只在本库的 `*_Internal.h` 中共享，库名、[CTest 登记](../A07_Tests/CMakeLists.txt)与进程隔离方式保持不变。

| 库与分派入口 | 场景和实现 |
|---|---|
| [test_drive](../A07_Tests/Integration/Drive/Test_Drive_Ctrl.c) | [运动反馈与速度](../A07_Tests/Integration/Drive/Test_Drive_Motion.c) · [轨迹与时序](../A07_Tests/Integration/Drive/Test_Drive_Timing.c) · [准入与复位](../A07_Tests/Integration/Drive/Test_Drive_Admission.c) · [命令与自举](../A07_Tests/Integration/Drive/Test_Drive_Cmd.c) · [母线保护与 PWM 许可](../A07_Tests/Integration/Drive/Test_Drive_Flt.c) · [电气量与积分提交](../A07_Tests/Integration/Drive/Test_Drive_Elec.c) · [动态限矩](../A07_Tests/Integration/Drive/Test_Drive_Dynamic_Lim.c) · [标定与发布](../A07_Tests/Integration/Drive/Test_Drive_Calib.c) · [快照、资格与隔离](../A07_Tests/Integration/Drive/Test_Drive_Snapshot.c) |
| [test_control](../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c) | 诊断和信号处理在分派文件中。其余按[坐标变换](../A07_Tests/Unit/ControlLib/Test_DTP_Trans.c)、[PWM 调制](../A07_Tests/Unit/ControlLib/Test_PWM_Mod.c)、[电流调节](../A07_Tests/Unit/ControlLib/Test_Cur_Ctrl.c)和[电流给定](../A07_Tests/Unit/ControlLib/Test_Cur_Cmd_Gen.c)查找。 |
| [test_f28335](../A07_Tests/Integration/BSW/Test_F28335_Drv.c) | 采集、旋变、eCAN 和启动中断共用寄存器替身。[ADC 校零与切换](../A07_Tests/Integration/BSW/Test_F28335_ADC.c)和[PWM 与跳闸](../A07_Tests/Integration/BSW/Test_F28335_PWM.c)复用同一采样准备和零点装载。 |
| [test_com](../A07_Tests/Integration/ISR/Test_DTP_Com.c) | 板端命令与通信。该库的 `commands` 对应 `board_commands`，整机库的 `commands` 对应同名登记。 |

[CTest 清单](../A07_Tests/CMakeLists.txt)按调用边界组织源码，同一个用例只注册一次。只有 `PE_BUILD_PC` 和 `BUILD_TESTING` 同时开启时才进入该目录。关闭测试时，控制库与 Simulink 主机库无需测试解释器。

每个 PC 测试目标编成一个动态库。默认入口读取 CTest 的 JSON 清单，每条 C 测试登记启动一个新的 [Python 子进程](../A07_Tests/Framework/case_runner.py)。子进程只加载该项对应的测试库，核对只读的 `Test_Profile`，再调用一次 [Test_Case_Step](../A07_Tests/Common/Test_Intf.h)。选择串使用清单中的参数，省略时用登记名。C 返回 0 表示通过，1 表示断言失败，2 表示未知选择。崩溃、超时、加载或配置错误及漏跑分别记录，均不能放行。

进程退出后，静态状态、模拟寄存器和加载的模块随之释放。pytest 为每项分配独立的工作目录、临时目录和日志。同一登记内保留连续多拍、组合断言和多实例比较。

日常回归只构建 `pe_pc_tests` 依赖的测试库和静态库。[PC 工具测试库](../A07_Tests/Integration/PC/Test_PC_Tools.c)直接编入原导出器和闭环示例的源文件。两个 `main` 仅在测试目录编译时分别命名，避免符号冲突。`unknown_motor` 向导出器传入 `unknown`，只有导出入口返回 2 时测试才返回 0。测试入口自身返回 2 始终表示未知用例。

`demo_selfcheck` 调用无参数入口，依次检查绕组与 Buck。`winding`、`buck` 复用单对象入口的逐拍检查和波形输出。全量通过后从各例的 `stdout.log` 发布 CSV，不再重复执行这两个闭环。`pe_demo`、`pe_export_motor`、`pe_replay` 仅供[显式工具构建](../README.md#pc-工具与分支覆盖)或仿真主机按依赖选择。

| 目录 | 职责 |
|---|---|
| `Framework/` | 从 CTest 读取用例和标签，逐项执行并归档结果。C 测试内保留激励和独立判据。 |
| `Unit/` | 分别验证 ControlLib 算法、ASW 适配器、BSW 的 ADC 换算与 PWM 比较值服务。 |
| `Integration/` | RTE 检查状态与实例隔离，Drive 检查整机，ISR 检查调度和回放，BSW 检查 F28335 驱动，PC 检查配置拒绝行为和闭环示例。 |
| `Common/`、`Vectors/` | 共享断言和固定输入。相序映射和启动校零使用各自的原始码向量，预期值由测试独立给出。 |
| `Mock/F28335/` | 仅供 `test_f28335` 在 PC 上编译真实驱动。寄存器替身不进入目标构建。 |
| `Target/F28335/` | 由 `TestC28x.ps1` 单独链接的离线探针，不计入 PC 测试数。 |

`Unit` 和 `Integration` 表示层级。含异常激励的用例同时带 `FaultInjection`，`Regression` 选中整套 PC 用例。按模块和层级可组合筛选，例如 `-Label 'Unit,BSW'` 只检查公共服务，`-Label 'Integration,BSW'` 则覆盖驱动及跨层调用。筛选的是整项用例，同一用例中的正常拍与故障拍一并执行。

[PC 专用配置](../README.md#专用测试配置)只在 `PE_BUILD_PC` 与 `BUILD_TESTING` 同时启用时提供。两个开关默认关闭，独立于 CTest 标签。已有入口可给出可判定结果时直接复用，例如用单候选给定检查投影，用独立的轴 PI 入口检查积分裕量。

单独回放属于明确支持的主机用法。板端按实际入口、来源和绑定审核。即便复用同一份算法，也应分别追踪各调用点可传入的值。固件中的测试专用访问须消失，其他分支是否必要按运行需求和反汇编分析。核对库和调用者实际编译定义、链接对象与同轮日志，区分同名用例中受宏控制的断言。

- [反馈诊断测试入口](../A02_ASW/Drive_Ctrl_Internal.h)和[实现](../A02_ASW/Drive_Ctrl.c)仅在 `#if PE_UNIT_TEST` 下提供 `UT_Drive_Ctrl_Fbk_Step`。`electrical` 用独立状态调用一次诊断核心，同时核对当拍故障和恢复资格。正式路径经 `Drive_Ctrl_Step` 或 RTE 整拍完成诊断与锁存。同一实例不得再用测试入口推进同一帧。
- [phase_coefficients](../A07_Tests/Unit/ControlLib/Test_DTP_Trans.c) 在四种配置中调用 [Axes_To_Phs_Prepared](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c)。共模 d 轴取 1 或共模 q 轴取 −1，其余分量清零。两组绕组的 A、U 相分别给出对应角的余弦或正弦。共享首组和独算第二组与 `cosf`、`sinf` 精确比较，第二组共享与独算的绝对误差各不超过 `1e-6f`。旋转系数类型仅在变换源文件内使用。
- `PE_UNIT_TEST` 仅从 `pe_drive` 向调用方传递。[板端命令测试](../A07_Tests/Integration/ISR/Test_DTP_Com.c) 按实例和事件匹配 `UT_Cmd_Edge`，核对目标值及许可筛选前的启动沿和复位沿。零目标拒绝启动、复位未获授权时也应识别合格上升沿，保持高电平不得再次判沿。
- 四种测试配置共用正式接口。[current](../A07_Tests/Unit/ControlLib/Test_Cur_Ctrl.c) 通过 `Cur_Ctrl_By_Ref_Step` 核对四轴限幅前电压、前馈、合成电压、积分候选和限幅掩码，检查失败时原输出保持。[allocation](../A07_Tests/Unit/ControlLib/Test_Cur_Cmd_Gen.c) 通过 `Cur_Cmd_Gen_Range_Step` 分别检查配置本身的非对称限矩和配置内收紧的本拍范围。
- `PE_INTEGRATION_TEST` 在 [Mtr_Ctrl.c](../A02_ASW/Mtr_Ctrl.c) 中编入 `IT_Cur`。仅供 PC 单线程在本次 `Mtr_Ctrl_Path_Step` 返回后、下次调用前读取。入口登记实例和事件并清除有效位。逆变换成功后一起记录 `Theta_Sample`、`Theta_Center`、两个共享标志和调制前六相电压 `Volt_Phs_Cmd`。只有实例、事件匹配且 `is_Transformed` 为真时才能读取这些数据。测试对同一实例号和事件号重复试算前，将旧记录的实例号置零，防止误读。未进入电机控制的拒收帧或重复帧不得取用前一次记录。
- 同一集成开关只在 [test_f28335](../A07_Tests/CMakeLists.txt) 中配合 [PC 寄存器替身](../A07_Tests/Mock/F28335/DSP28x_Project.h) 编译 [F28335_Main.c](../A01_BSW/Drivers/F28335/F28335_Main.c)。`IT_Board_Start` 复用启动体。启动后由 [IT_Board_Valid](../A07_Tests/Integration/BSW/Test_F28335_Drv.c) 通过已登记的向量触发两次中断，并在中断外调用后台函数。正常启动核对计时、事件确认、禁止、请求消费及跳闸锁存。时钟冲突则检查不会启用中断。

[坐标变换测试](../A07_Tests/Unit/ControlLib/Test_DTP_Trans.c)直接给正逆变换独立输入，在后续限幅前按相轴投影核对。[电流调节](../A07_Tests/Unit/ControlLib/Test_Cur_Ctrl.c)与[整机电气测试](../A07_Tests/Integration/Drive/Test_Drive_Elec.c)从已知旧积分核对比例项、前馈、候选值与最终提交。[主机回放](../A07_Tests/Integration/ISR/Test_PWM_ISR.c)通过已有入口验证原码、校正来源和版本。两个[参考模型](../A06_Simulation/Simulink/TestPeReferences.m)另查最初三拍、采样时刻、重启和全波形。

正式控制、C Caller 和目标构建不依赖这些测试接口。板端固件仍由原 `main` 无限轮询后台，PC 替身不能验证实际中断时延或引脚电平。

## F28335 双三相 RAM 工程

原生工程随产品维护。[.project](../A00_Products/DTP/F28335/CCS/.project) 通过路径变量链接仓库与 SDK 原件，[.cproject](../A00_Products/DTP/F28335/CCS/.cproject) 保存 RAM 编译和链接选项，[.ccsproject](../A00_Products/DTP/F28335/CCS/.ccsproject) 选择手动维护的 [XDS100v3 目标配置](../A00_Products/DTP/F28335/CCS/targetConfigs/F28335XDS100v3.ccxml)。新增编译单元时在 CCS 中按变量链接，映像检查直接读取原生工程的文件清单和编译器版本。

工程中的 `RAM` 是链接到 `Build/ccs/PeDtpF28335/RAM` 的文件夹。CCS 在此生成 Makefile，构建器用 `gmake -C` 在同一目录执行编译和清理，并读取编译器生成的 `.d_raw` 以跟踪头文件依赖。维护输出路径时同步核对文件夹链接和构建器参数。IDE 在工程目录生成的 `.clangd`、索引和 `ccsObjs.opt` 留在本机。

[Ram.mk](../A09_Tools/F28335/Ram.mk) 仅为正常构建的 `all` 目标加入检查。编译及链接仍调用 CCS 生成的规则。[构建脚本](../A09_Tools/F28335/Build.ps1)在编译前后比较[输入摘要](../A09_Tools/F28335/Inputs.ps1)。工程、头文件、SDK 或工具变更时重编全部对象。单独变更 C 文件时，即使时间戳未变也要求重编对应对象。成功链接且检查通过后，用一份清单记录本次输入与产物。无变化时保留原记录。正式目录和历史结果的复核方式见 [README](../README.md#核对-ram-映像来源)。

RAM 配置选用 C99、C28x、FPU32、COFF ABI 和 O2。TI `DSP2833x_CodeStartBranch.asm` 从地址 0 的 `code_start` 转入运行库 `_c_int00`。由运行库调用 [BSW 主函数](../A01_BSW/Drivers/F28335/F28335_Main.c)。[RAM 链接文件](../A00_Products/DTP/F28335/DTP_RAM.cmd) 将代码和常量放在 L0～L5，实例放在 L6，L7 给栈预留 3072 个 16 位字。外设由 C2000Ware 的 `DSP2833x_Headers_nonBIOS.cmd` 定位。构建方法见 [README](../README.md)。

[映像检查](../A09_Tools/F28335/ReadImage.ps1)按 PAGE 0 的 `0x008000～0x00DFFF` 校验 `.text`、`.TI.ramfunc` 的整个装载和运行区间、输入节和代码符号，交叉核对 MAP 与链接 XML。[调用检查](../A09_Tools/F28335/CheckCalls.ps1)使用 `dis2000` 读取同一份 OUT，分别从 `ePWM_ISR`、`eCAN0_ISR` 按输入节追踪直接调用和分支。目标落在代码区外或发现无法解析的转移时构建失败。`FFC` 的返回地址由 XAR7 保存，见 [TI SPRU430F 第 195 页](https://www.ti.com/lit/ug/spru430f/spru430f.pdf#page=195)。可达输入节包含节内不同分支，数量不能当作单拍实际调用次数或执行时间。

CCS 的 RAM 配置优先使用 TI FastRTS FPU32 COFF 库。`FPUmathTables.obj` 与 `exptable_f32.obj` 随映像装入 L0～L5，按两个 16 位字对齐。C2000Ware 5.02.00.00 的两张表共占 1866 个 16 位字。[参数构建](../A00_Products/DTP/Product_Cfg.c)在采样周期达到超速检测滤波时间常数的 18 倍时直接采用单精度系数 1，避免大自变量超出指数表。可核对同版 SDK 的 `libraries/math/FPUfastRTS/c28/source/fpu32/exp_f32.asm` 和 `exptable_f32.asm`。

1. 该配置假设外部时钟为 30 MHz，PLL 倍频 10、分频 2，系统时钟为 150 MHz。启动期间关闭全局中断、冻结 ePWM 时基，初始化 PIE、向量表和双三相实例。配置校验失败时保持中断关闭。启动 Timer 2 后配置 eCAN-A，CCE 进入或退出超时则保持普通输出低。配置成功后开放 ePWM1 与 eCAN0-A 中断。[主函数](../A01_BSW/Drivers/F28335/F28335_Main.c#L155)在启动等待时间内观察到 `Target.Entries` 变化，再在关中断期间核对 OFF 请求和六路禁止生效，满足条件才一次性接出 ePWM。超时进入启动失败处理。主循环的 `Background_Step` 处理收发、累计空闲次数，有排队请求时调用 `Param_Calib_Idle_Step`。启用 PE_CCS_TUNE 的调试构建还接收 [CCS 标定请求](../A00_Products/DTP/README.md#ccs-参数标定)，与 CAN 命令独立。
2. [外设驱动](../A01_BSW/Drivers/F28335/F28335_Drv.c) 固定使用 100 μs 的[产品周期](../A00_Products/DTP/Product_Cfg.c)，不分频、上下计数，要求 `TBPRD = 7500`。ePWM1 在峰值发出 SOCA，过零触发 PIE 第 3 组第 1 路。CPU Timer 2 以 1 MHz 自由递减，用于记录入口时刻和检查 SPI 超时，不触发控制。
3. `ePWM_ISR` 清事件，读取位置、ADC 和跳闸，经 [F28335_Target_IO_Step](../A00_Products/DTP/F28335/F28335_Target.c) 进入一次 [RTE_Path_Step](../A05_RTE/Drive_RTE.c)。RTE 统一分频、调用 ASW，按本拍许可和六路可用掩码交接。ISR 根据本拍结果分别执行普通 PWM、自举下管轮换或双路强制低。出口读取 OST，必要时立即撤权，调用 `F28335_Target_Finish` 后按期冻结本拍反馈，再应答 PIE 第 3 组。
4. 名义控制时间以首次过零入口的 Timer 2 读数为起点，之后每拍增加 100 μs。以本次过零为 0 μs，ADC 组触发、位置锁存、下一次比较值装载和作用中心的名义时刻分别为 −50、0、100、150 μs。两桥共用 SOCA 时间戳，六对转换有先后，未补偿逐通道孔径及隔离延迟。

#### 主控触发与分频

ePWM1 是唯一主控触发源。[峰值 SOCA](../A01_BSW/Drivers/F28335/F28335_Drv.c#L320)、[零点中断](../A01_BSW/Drivers/F28335/F28335_Main.c#L111)和[下一零点装载](../A01_BSW/Drivers/F28335/F28335_Drv.c#L301)共用载波时基。仅把 Timer 0 设为 10 kHz 无法确定其首拍与载波的相位。Timer 0、1 目前空闲，Timer 2 只计时。100 μs 是零点到下一零点的名义窗口，响应时间和末次必要配置均占用该窗口。

| 执行位置 | 触发条件 | 本次工作与交接 |
|---|---|---|
| 主控中断（PIE 3.1） | 每 100 μs 请求一次 | 采集、取命令、判准入。准入后运行整机，按许可控制输出，复核跳闸后发布反馈 |
| 速度环（同一主控中断） | [默认分频 10、相位 9](../A00_Products/DTP/Product_Cfg.c#L21) | [RTE](../A05_RTE/Drive_RTE.c#L331) 从 0 起先判后增。每 10 个准入拍到期一次，仅在速度模式且获准时调节。转矩模式跳过速度环 |
| 反馈快照（同一主控中断） | [按中断出口次数独立计数](../A00_Products/DTP/F28335/DTP_Com.c#L150) | 每 10 次按条件发布示波快照，每 100 次尝试发布业务快照。后台打包发送 |
| CAN 接收中断（PIE 9.5） | 异步接收 | 取时并入队，可被主控单向抢占。两个中断均不自重入 |
| 后台主循环 | 无固定周期 | 按次解包、准备排队标定、打包和非阻塞发送。通过完整命令槽向主控交付，后台不推进控制拍 |

### 采集和保护

| 信号 | 原始来源 | 交接规则 |
|---|---|---|
| A、B、C、U、V、W | ADCRESULT 1、0、4、2、3、5 | 逐相转换为 A，传感器电压须大于 0.6 V 且不超过 2.8 V |
| 两路母线电压、两路母线电流 | ADCRESULT 6、9 和 7、8 | 电压以 V 交给 ASW，电流以 A 保存到 `Target.Dc_Cur`，使用前检查 `Dc_Cur_Valid_Mask` |
| 地线、参考 | ADCRESULT 10、11 | 3 V 满量程。默认用同帧地线码和实测参考电压与 2.048 V 之比作乘法修正。可独立指定零码和增益。所有模式下参考码未高于地线或达到满码时整组无效 |
| 旋变 | GPIO58 接 SAMPLE，GPIO48/49 接 A1/A0，GPIO59/60 接 RES1/RES0 | 位置模式，12 位分辨率。位置字高 12 位扣机械零偏 4025 码后按 4096 码每转回绕，电角换算由 ASW 完成 |
| ABC、UVW 驱动故障 VFO | ABC 接 GPIO12/TZ1，UVW 接 GPIO15/TZ4 | 两脚先设输入和异步采样，再将复用设为 1。GPIO15 在该复用下由方向位选择 TZ4 输入或 XHOLDA 输出，见 [TI SPRUI07 第 104 页](https://www.ti.com/lit/ug/sprui07/sprui07.pdf#page=104)。ePWM1～3 仅选 OSHT1（`0x0100`），ePWM4～6 仅选 OSHT4（`0x0800`）。所属桥 A/B 输出强制低。软件保留六个 OST 位，任一相触发均撤销整机许可，无自动清锁 |
| ABC、UVW 外部过热 | GPIO13、GPIO16 保持普通输入 | 当前装配两路过热电路均未焊接，不选择 TZ2/5，无独立过温反馈。不能由 VFO 未触发推断温度正常 |

ADC 以 6.25 MHz 运行，采集窗 0.8 μs。驱动在 SPI 首字传输期间检查 SOCA、SEQ1 完成和非忙状态。若尚未取到结果，收尾时再查一次。每拍最多读取一组 12 路结果，随后复位序列并清标志，不等待 ADC 转换。

**F14 采集缺样**　首帧前缺样不推进 ASW，达到 5 ms 时优先锁存 `PE_F_FRAME`。采集建立后，任一路径缺样都在当拍锁存并禁止两桥。板端和虚拟原码通过 `is_ADC_Ready` 交付取数结果。本地采样号仅在取得原码后递增，[RTE](../A05_RTE/Drive_RTE.c) 仅对外部快照检查序号连续性和两桥帧龄。ASW 保留 ADC 版本及样本消费历史，防止重复消费。整个 PWM 中断未执行时，这些判断也不会执行。

#### 改线后的同步采样与自动校零

[ADC 服务](../A01_BSW/BSW_Service.c)按[板级映射](../A00_Products/DTP/F28335/F28335_Target.c)解码。每帧仅准备一份公共系数，八路电流和两路母线电压共用。原始码、未裁剪电压和通道质量都属于当前实例。公共校正与各路零偏分开管理，设置和切换方法见[ADC 校正](DualThreePhase.md#adc-calibration)。

BSW 负责饱和、换算失败、低越界、高越界与恢复窗判定。ASW 在电流保护前核对同帧证据，不再重算电压窗。原始帧采集建立后，任一必需相不可信即触发 `PE_F_SENSOR`，其他可信且已校零相仍可同时触发 `PE_F_PHASE`。丢帧或外来帧的实例、版本与接收实例不符，记 `PE_F_FRAME`。旧故障保持锁存，坏样本打断恢复计时。两路直流电流参与启动校零和观测，尚未启用运行期直流过流保护。

使用控制板 CPU 页的最终重排注释。四条原网络 Ia、Idc1、Iu、Idc2 对应现信号 Idc2、Iu、Idc1、Ia。下表已应用这次调整，读取结果时不能再按原网络名换序。只有同一行的 A/B 同时采样。

| 转换顺序 | A 输入与信号 | B 输入与信号 | ADCRESULT 编号 |
|---|---|---|---|
| 1 | A3 · Ib | B3 · Ia | 0、1 |
| 2 | A1 · Iu | B1 · Iv | 2、3 |
| 3 | A2 · Ic | B2 · Iw | 4、5 |
| 4 | A0 · Vdc1 | B0 · Idc1 | 6、7 |
| 5 | A4 · Idc2 | B4 · Vdc2 | 8、9 |
| 6 | A7 · 地 | B7 · 参考 | 10、11 |

1. [目标适配](../A00_Products/DTP/F28335/F28335_Target.c)沿用 20 ms 加 100 ms 的初始化等待，从进入 Init 计满 120 ms。F28335 默认给 `PE_INIT` 和 `PE_ADC_CALIB` 各 150 ms 期限，达到期限优先报错。新字段 `Struct_Drive_Cfg.Startup_Timeout` 为零时通用 ASW 沿用原期限，F28335 初始化时补入板级默认值。首帧和运行首指令仍用 `Timeout`。引用配置结构的模块需一起重编。
2. `PE_ADC_CALIB` 期间须确认输出已禁止，无故障和跳闸，位置和整组采样均有效。对六相及两路母线电流传感器分别累计 1000 个连续样本，名义 100 ms。每路暂按 1.65 V 上下 50 mV、窗内峰峰值不超过 10 mV、机械码相对窗口首点偏移不超过 2 码检查。门限仅用于离线测试，静止和近中点读数不能排除恒定小电流，实机校零须独立确认无流。
3. 校零前保留名义中点换算值供观察，启动阶段不累计相过流和恢复证据。任一路越界、丢样、位置异常或跳闸均不得部分替换工作组。末拍经 `F28335_Target_Finish` 复核后整组提交到 RAM，下一拍使用新零偏换算并核验进入 Standby。无在线跟踪或 Flash 写入。
4. 在 `Target.Zero` 下查看 `Cnt`、`is_Pending`、`is_Ready`、`Reason` 和 `Bad_Ch_Mask`。工作值 `Offs` 和候选值 `Cand` 的单位为 V，数组及掩码从低位起按 A、B、C、U、V、W、Idc1、Idc2 排列。

#### AD2S1210 位置和故障

GPIO48、49 拉低，GPIO59 拉高，GPIO60 拉低。GPIO54～56 为 SPI-A 数据和时钟，GPIO57 软件控制 WR/FSYNC。SAMPLE 拉低后等 2 μs，同一次 WR/FSYNC 低电平内收两个 12 位字符，MSB 先行。SPI 时钟约 2.083 MHz，极性、相位均为 0。两段共用 20 μs 期限及 512 次轮询上限。仅完整收齐后拆出前 16 位位置和后 8 位故障，位置字低四位不参与故障判断。依据 [AD2S1210 Rev. B 表 8、9、26 及第 28 页](https://www.analog.com/media/en/technical-documentation/data-sheets/AD2S1210.pdf#page=28) 和 [TI SPRUI07 表 9-3](https://www.ti.com/lit/ug/sprui07/sprui07.pdf#page=558)。

`Target.RDC.Flt` 低八位从 D7 到 D0 表示输入削顶、丢信号、幅值过高、幅值不匹配、失跟、跟踪速度越限、相位失锁、配置奇偶校验错误。高位区分旧字、SPI 超时、接收溢出、错拍和角度跳变，定义见[诊断结构](../A00_Products/DTP/F28335/F28335_Target.h)。角增量按最短方向回绕，与产品 `Theta_Mech_Step_Max` 比较。任一错误使当拍位置无效、锁存 `PE_F_MOTION` 并中断差分历史。下一次有效位置只重建历史，连续同值本身不判故障。保留 `Latched`、`Device_Cnt`、`Consecutive` 和最近异常的事件、时间、原始字、增量与原因。无自动清锁或芯片清故障序列。

[旋变测速](DualThreePhase.md#motion-feedback)在 `PE_INIT` 期间就开始更新。采集端检查相邻原码，[运动反馈](../A02_ASW/Motion_Fbk.c)按连续锁存时刻检查机械角步长。控制速度采用固定十拍机械角差分与两级低通，历史与低通从零开始。`Motion.is_Spd_Ready` 表示已有相邻真实位置。超速检测取相邻真实角差与独立一级低通，控制速度的启动暂态不进入保护。

#### PWM ISR 执行时间

在开发阶段用 CCS Profile Clock 对照同配置映像和真实指令，分别测量入口至末次比较值写入、必要配置结束及返回。触发响应、外设同步与装载须独立验证。固件没有 ISR 耗时统计、周期超限故障或写前时间预测。[全局时间戳服务](../A01_BSW/Drivers/F28335/F28335_Drv.c#L22)读取 CPU Timer 2，为采集、CAN 接收、启动等待及通信超时提供统一的微秒时基。旋变锁存的 2 μs 等待由 [`DELAY_US`](../A01_BSW/Drivers/F28335/F28335_Drv.c#L100) 实现。

时间戳以 `uint32_t` 表示，每 4 294 967 296 μs（约 71.58 min）回绕一次。同一次连续计时且实际间隔短于回绕周期时，用无符号差值 `Now - Start` 判断经过时间。两个读数无法区分相隔一个或多个完整回绕周期的事件。

### 输出与验证边界

ePWM1 为同步源，ePWM2～6 从零相位同步。六相按 A、B、C、U、V、W 顺序写 CMPA。上数比较清零、下数比较置位，上升沿和下降沿延时各 300 个时基计数（2 μs）。内部正常模式采用高有效互补，退运时逐相撤销待装载的解除，立即软件强制 A/B 低，再旁路死区。随后恢复过零装载，影子仍为双低。普通 OFF 清零 CMPA，异常中止不补写。硬件 OST 独立生效，不触发软件 CBC。寄存器定义见 [TI SPRUI07 第 1、3、7、9 章](https://www.ti.com/lit/ug/sprui07/sprui07.pdf)。

<a id="f28335-pwm-on"></a>

**F28335 静止启动开波**　自举期间死区旁路，上管保持低，下管按相组过零轮换。[普通 PWM 获准](../A01_BSW/Drivers/F28335/F28335_Drv.c#L368)后，驱动先写完六相 `CMPA` 影子，再逐相恢复互补死区（`DBCTL=0x000B`）并写本相解除影子（`AQCSFRC=0`，`RLDCSF=0`）。死区配置无需等待零点。B 路改由 A 路信号反相生成，该相下管从恢复死区起允许导通。比较值和解除请求在目标零点装载，下一 TBCLK 边沿解除强制。六路下管无需同时翻转，同一桥臂的上下管不得同时导通。50% 是逻辑占空比，首脉宽和实际死区待测。带速启动暂不在验证范围内。见 [TI SPRUI07 表 3-13](https://www.ti.com/lit/ug/sprui07/sprui07.pdf#page=256) 和[表 3-32～3-34](https://www.ti.com/lit/ug/sprui07/sprui07.pdf#page=306)。

两路母线的唯一控制输入是 `Struct_Drive_In.Dc_Bus_Volt_Meas[2]`（单位 V，ABC 在前、UVW 在后），通道质量由 `Dc_Bus_Volt_Valid_Mask` 低两位表示。板端取 ADC 换算值，Simulink 从两个直流源端子取样，PC 工况显式构帧。初始化只校验 `Struct_Bridge` 的静态约束。首帧前的存储初值不参与保护，收到有效 0 V 则按欠压处理。

[共用故障诊断](../A02_ASW/Drive_Ctrl.c) 使用 `Cfg.Common_Flt` 的共用阈值。任一路实测电压不高于 25 V 或不低于 60 V，默认当拍确认并禁止两桥。回到开区间内即满足该路电压恢复条件，无额外回差或延时。两路及两个方向分别记录时间和来源，两路都恢复后仍须满足整机复位条件。调制只在计算增益时取 `Cfg.Mod.Dc_Bus_Volt_Min` 与实测值的较大者，默认下限 24 V。换版检查直接使用实测值。电流指令生成不读取母线电压。

[DTP_PWM_Mod.c](../A03_ControlLib/DTP/DTP_PWM_Mod.c) 集中实现分桥调制。[独立入口](../A03_ControlLib/DTP/DTP_PWM_Mod.h) `PWM_Mod_Step` 校验输入，再由 `PWM_Mod_Staged_Step` 生成占空比窗口，两桥都成功后才写入结果。整机的 [`Cur_Loop_Step`](../A02_ASW/Mtr_Ctrl.c) 将已准备的窗口传给 `PWM_Mod_Prepared_Step`，直接写入本拍候选区。独立电机入口沿用分阶段提交。内部声明见 [DTP_PMSM_Ctrl_Internal.h](../A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl_Internal.h)。

`PWM_3Phs_Step` 每桥独立居中、选择分母并求一次倒数。每桥输出各自的电压比例，六路全部成功后一次发布。任一桥发生跨度饱和，`Cur_Ctrl_Commit` 保留整组拍初积分，下一拍继续调节。单相端点修正不触发该保持，非有限计算失败仍撤权。

目标适配层把最终 TBPRD 和驱动端点要求传给 RTE 初始化。BSW 按桥计算[可用计数范围](DualThreePhase.md#pwm-counts)，RTE 与 1 至 TBPRD−1 取交集。调制在产生 Duty 时完成浮点域约束。`Cur_Ctrl_Commit` 对已完成电流调节的本拍请求交付调制占空比，自举转 Run 首拍及正常首令等待期按[接管条件](../A02_ASW/Mtr_Ctrl.c#L485)交付六相 50%。RTE 在无故障时消费 `is_Permit` 与六路可用掩码，BSW 直接取整并夹到已绑定的两桥整数范围。外部请求用 `PWM_Cmp_Step` 单独核对请求、数值和配置。

`Struct_Window_State` 描述时钟域、目标装载编号、通道配置 `PWM_Available_Mask` 和既有故障。调用方需按当前头文件重编。ISR 要求 `PE_OK` 且本拍无故障，按 `!RTE.PWM.is_Inhibit_Cmd` 选择普通写入，按 `PE_GATE_BOOT` 选择自举。普通 PWM 量化保证比较值非零，正常 OFF 清零 CMPA，异常中止不补写。驱动在写入第一相前确认六相比较值均小于各自的实时 TBPRD。每相写前读取异步跳闸状态，发现锁存即停止后续写入。出口负责撤权和 F01 记录，保留跳闸相、桥号及本拍计算请求。ASW 锁存、RTE 提前拒收时的故障和出口跳闸共用[故障入口](../A02_ASW/Drive_Ctrl.c)，首次进入故障态就在当拍[复位调节器](DualThreePhase.md)。上数、下数都可写，本周期计算，下一零点装载。方向、零点标志、影子满标志均不参与软件许可。六次访问、内部命令和仿真门极都无法证明外设实际装载。

**当前 RAM 代码的接入范围**　[GPIO 初始化](../A01_BSW/Drivers/F28335/F28335_Drv.c)先将 GPIO0～11 以普通输出拉低，[主函数](../A01_BSW/Drivers/F28335/F28335_Main.c)确认禁止后才一次性切换为 ePWM。板端的整机命令现可从待机启动，经自举进入运行。PC 虚拟命令、外部回放与实际板端输入分别验证。

<a id="pc-端只读采集"></a>

### PC 端采集与单帧实验

[PECtrl Monitor](../A09_Tools/PeMonitor/README.md) 是独立的 Windows 上位机，不加入控制器构建。一个[采集会话](../A09_Tools/PeMonitor/src/pe_monitor/core/session.py)拥有一个物理通道。接收线程按批复制驱动缓冲区并分配顺序号，处理线程发布信号与统计，记录线程独立将原始帧写入 SQLite。监控数值的过期只影响 PC 显示。记录按接收批次划定边界，不能把 PC 收到报文的时刻当作 DSP 采样拍。

CLI、[Python 只读接口](../A09_Tools/PeMonitor/src/pe_monitor/api.py)和可选 GUI 通过[本机服务](../A09_Tools/PeMonitor/src/pe_monitor/service/server.py)分别查询同一会话，按各自的游标取历史。关闭客户端保留采集和记录，显式断开才会释放通道。普通会话不发送应用帧。CAN 控制器在正常模式仍参与总线应答。离线回放只读文件，不连接设备。

[单帧实验](../A09_Tools/PeMonitor/README.md#单帧实验)由 CLI 发起。服务显式启动时固定一项动作，首次匹配的实验连接取得有限次数与时长。已有会话不能追加授权。服务串行分配[实验轮次与任务](../A09_Tools/PeMonitor/src/pe_monitor/core/tx.py)，保留原记录独占规则。前台取得一次性票据，等记录线程建库、刷新意图和接收线程积累基线后提交。票据不写盘或进入查询缓存。普通停录和断开不能截断该轮。

设备线程在接收批次间持短锁核对期限、记录健康与撤销，进入 `IN_FLIGHT` 时冻结接收序号，随后在锁外调用一次驱动。此后撤销无法阻止在途调用。设备调用不重试，界面无发送入口。原写线程独立封存 RX 库和 `tx.jsonl`，发送尝试不占 RX 序号。[应答判据](../A09_Tools/PeMonitor/src/pe_monitor/tx.py)由前台和离线复算共用。固定帧只报告驱动是否接受。回显须关联唯一标识、正确状态和有效窗口。单次主机提交无法证明物理总线帧数。

实验判据只在客户端执行。`wait` 和在线 `check` 从接收侧已编号边界开始，按处理进度消费后续帧。等待超时不证明设备故障。[`capture`](../A09_Tools/PeMonitor/src/pe_monitor/capture.py) 使用现有录制任务，按记录号核对封存文件和实际时长。[逐帧检查](../A09_Tools/PeMonitor/src/pe_monitor/checks.py) 将主机接收静默与设备时标周期分开。脚本对同一份封存文件给出结果，未覆盖的区间和不可比较的样本不得当作合格。

[批量实验](../A09_Tools/PeMonitor/src/pe_monitor/experiment.py)由前台固定计划、服务及会话身份，每轮只申请一次原有录制或已开通的回显任务。跨轮无锁，轮前复核，失败即停。单份 RX 原件只推进一次规则时间轴，各规则和各轮状态独立。旧服务可继续普通采集。前台从原库按主机时标[定位事件](../A09_Tools/PeMonitor/src/pe_monitor/events.py)，分开保存执行事实、复算与诊断窗口。两组[对比](../A09_Tools/PeMonitor/src/pe_monitor/comparison.py)复算两侧原件后再核对可比条件，不以回显主机延时推断板内控制拍。

对有静默上限的 RX 计划，[区间诊断](../A09_Tools/PeMonitor/src/pe_monitor/rx_diagnosis.py)在同一遍扫描中合并相同主机区间，保留各目标真实序号及对应设备时间证据。显式请求 `rx_trace` 时要求服务具备 `rx_trace_v1`，且会话未开通发送。只有接收线程在原有调用两侧计时并更新[本轮固定缓冲区](../A09_Tools/PeMonitor/src/pe_monitor/storage/rx_trace.py)。停止时先冻结，再通知原写线程。原库关闭后按记录身份、序号范围和原库摘要封存旁证，结束前保持录制互斥。帧表和设备驱动不变。高分辨率计时仅用于解释调用间隔，不参与原有主机静默及设备周期判定。

新会话以原始报文为默认视图。速率由服务在打开时选定，单次值优先于本机配置，缺省 1 Mbit/s。可选协议只参与解释。原始帧先分发至记录和处理两条队列，处理或客户端历史的缺口与文件丢失分开报告。V2 允许空协议快照，V1 保持只读。时标回退、时间来源切换或序号缺口会分段，先识别原始序列的间断，再过滤 ID。关闭失败保留错误会话。

<a id="f28335-command"></a>

### F28335 板端命令与通信

[目标实例](../A00_Products/DTP/F28335/F28335_Target.h)冷建时默认选择 CAN，尚无命令。`Target.Drive_Cmd_Ovrd.enb` 只选来源，电机使能取所选命令的 `is_Enb`。两源只使用本机活动参数的正负限矩，切源当拍退运，旧来源的低电平、使能和复位沿均不沿用。待机收到同源低到高的使能沿才检查目标及许可。零目标时上升沿已消费，保持高并改成非零不会启动。

| 入口 | 交接与时序 |
|---|---|
| eCAN-A | GPIO30 接收、GPIO31 发送，1 Mbit/s。每 10 ms 一条标准数据帧 `0x010`，DLC 4，小端。B0 位 0～3 为 Enable、Reset、Mode、ComScopeEnb，其余位发零。B1 为上位发令任务心跳，B2～3 为有符号 16 位目标。模式 0 每码 0.01 N·m，模式 1 每码 1 r/min。旧控制帧不进入板端。 |
| 本地 Ovrd | 每 100 μs 在 [DTP_Com_Take](../A00_Products/DTP/F28335/DTP_Com.c#L81) 采样一次。选本地才读 `is_Enb`、`is_Rst` 和 `e_Src`。模式为 `PE_TORQUE` 时读 `Trq_Target`（整机 N·m），为 `PE_SPEED` 时读 `Spd_Target`（机械 r/min）。仅核对模式及所选值的有限性，非法样本撤权。有效样本进入本拍唯一的 `In.Drive_Cmd`，ASW 不回读编辑区。 |
| 反馈 | 每 10 ms 发布 `0x0E0`，两桥母线独立编码，每码 3 V，FF 表示缺测。电机测量有效时另发 `0x0E1`，机械速度每码 25 r/min。示波默认关闭，开启并有合格测量时每 1 ms 发布 `0x0F0～0x0F4`。 |

**本地调试**　所有字段直接位于 [`Target.Drive_Cmd_Ovrd`](../A00_Products/DTP/F28335/DTP_Com.h#L21)。冷建默认转矩模式、使能和复位为低、两个给定为零。选本地后，先保持禁用，确认待机并设置模式与给定，最后使能。旧给定非零时提前使能可能按旧值启动。各字段独立生效，无需另行提交。运行时仅改当前给定，下一次采样即可读到，速度调节仍在分频到期时执行。自举或运行中采到禁用或换模式当拍退运。调试器分次写入允许出现中间状态，两个采样点之间结束的脉冲可能不被采到。CCS 单个 32 位给定的写入完整性尚未实测。

**交付标志**　`is_Drive_Cmd_New` 表示本拍交付了 CAN 新命令或本地采样结果，样本是否可用看 `Drive_Cmd.is_Valid`。本地每拍读当前电平，相同电平不重复发沿。本地命令用采样时刻，CAN 保留上次有效接收时刻。两者均无命令超时。

**命令保持和断联**　CAN 最后一次有效命令持续保持。完成校零且已收到第一条合格心跳后开始计时，后续按合格帧的接收时刻更新。8 位心跳只看是否改变，允许跳号和回绕。错误帧和重复心跳整帧丢弃，冻结心跳附带的禁用也不生效。Bus-Off 留证，时限继续。满 200 ms 未进展且选 CAN、F16 未屏蔽时，本拍锁存故障、进入 Failure 并禁止两桥。默认不屏蔽。**F16 屏蔽时可能持续运行，CAN 禁用不能承担独立急停。** 选本地时远程断联不新增 F16，切源不会清锁。通信恢复后仍需健康证据、禁止生效和同源禁用下的有效复位沿。`is_CAN_Rst_Authorized` 默认关闭。软件复位不清硬件 OST，成功后仍须重新见低并在待机收到新的使能上升沿。

**任务分工**　[CAN 中断](../A01_BSW/Drivers/F28335/F28335_Main.c#L60)由 PIE 9.5 触发，取 Timer 2 时标后只允许 PIE 3.1 的主控抢占，返回后继续原中断。两个中断均不重入。[eCAN 邮箱驱动](../A01_BSW/Drivers/F28335/F28335_CAN.c)负责配置、覆盖重读和非阻塞发送。首次读用中断入口时标，覆盖后重读时重新读取 [Timer 2](../A01_BSW/Drivers/F28335/F28335_Drv.c#L22)。[PWM 采集](../A01_BSW/Drivers/F28335/F28335_Drv.c#L332)先取时，检查 Bus-Off 并按需取消七个发送邮箱的请求，再锁存位置。两处共用[驱动私有头](../A01_BSW/Drivers/F28335/F28335_Drv_Internal.h)中的状态位和发送掩码。[产品通信](../A00_Products/DTP/F28335/DTP_Com.c)使用两槽原始帧队列、单槽完整命令及独立的业务和示波快照。后台校验解包和非阻塞发送。主控每拍最多接收一条完整命令，持续检查心跳，在 OST 复核后才发布反馈。实际总线、目标抢占时延与门极波形尚未实测。

实际改线、标定、门极极性、外部联锁和时序尚未验证。板端两路过流网络的上拉和有效性待核实，当前 TZ 选择不含 TZ3/6。看门狗按 TI 示例关闭，未实现独立停调监视。

[调度测试](../A07_Tests/Integration/ISR/Test_F28335_Target.c)、[驱动采集](../A07_Tests/Integration/BSW/Test_F28335_Drv.c)、[ADC](../A07_Tests/Integration/BSW/Test_F28335_ADC.c) 和 [PWM](../A07_Tests/Integration/BSW/Test_F28335_PWM.c) 在 PC 上覆盖首帧、通道顺序、整组校零及拒绝、AD2S1210 八位故障和断帧、回绕和跳变、两种计数方向、影子标志、六相端点及跳闸禁止。[f28335_can](../A07_Tests/Integration/BSW/Test_F28335_Drv.c#L395) 核对覆盖重读的数据与时标，并在正常和 Bus-Off 两种状态下检查 `CANTRR` 写值。测试用寄存器替身不模拟芯片副作用或真实延迟。目标离线链接检查地址、运行库和分配空间，未测栈峰值及最坏执行时间。

## 离散控制器

用 $k$ 表示采样序号，$T_s$ 为采样周期（s），$r$ 和 $y$ 分别为同量纲的给定与反馈。$e$ 是误差，$z$ 是积分状态，$v$ 是限幅前的控制量，$u$ 是输出。$z$、$v$ 和 $u$ 的单位相同。

$$
\begin{aligned}
e[k] &= r[k] - y[k] \\
v[k] &= K_p e[k] + z[k] \\
u[k] &= \min(u_{\max},\max(u_{\min},v[k])) .
\end{aligned}
$$

[PI_Reg_Step](../A03_ControlLib/Common/Regulator/PI_Reg.c) 先输出，再用 $K_i T_s e[k]$ 更新积分。正增量最多用到上限的剩余空间，负增量最多用到下限的剩余空间。饱和后，继续加深饱和的积分方向被冻结，反向积分仍然允许。每个实例保存独立的 `Integral`，首次调用时置零。

C Caller 的输入顺序为 `Err`、`Kp`、`Ki_Ts`、`Lower`、`Upper`、`Integral`，均为单精度。`Ki_Ts` 只乘一次采样周期。三个输出依次为 `is_Valid`（uint16）、`Cmd` 和 `Next_Integral`（均为 single）。C 调用方必须传入两个有效且不同的输出地址。参数或数值无效时，返回值为 0，合规的输出地址会收到零。

[应用层](../A02_ASW/Loop_Ctrl.c) 在跳闸、采样无效或计算异常时锁存故障，清除积分并输出零。解除锁存需要采样有效、给定和反馈有限、跳闸撤销、使能关闭且复位请求有效。随后重新使能才会运行。PC 的零指令只表示演示状态，板级安全输出、硬件保护和恢复联锁需要在具体产品上独立设计与验证。

## 两组闭环算例

所有示例均从零状态出发，给定在首拍施加。离散对象均使用显式欧拉法，以同一采样时刻的状态求导，步长等于控制周期。

### 静止绕组

单轴电流 $i$（A）由电压 $u$（V）驱动。电阻 $R=0.6\,\Omega$，电感 $L=3\,\mathrm{mH}$。假设静止并忽略反电动势与轴间耦合。

$$
L\frac{\mathrm{d}i}{\mathrm{d}t}=u-Ri .
$$

给定为 3 A，电压限幅为 ±12 V。$T_s=100\,\mathrm{\mu s}$，$K_p=2.4\,\mathrm{V/A}$，$K_i=480\,\mathrm{V/(A\,s)}$。稳态电压应接近 1.8 V。该算例只验证单轴绕组电流环。

### 同步 Buck

输入电压 $V_{\mathrm{in}}=24\,\mathrm{V}$，电感 $L=1\,\mathrm{mH}$，电容 $C=470\,\mathrm{\mu F}$，负载电阻 $R=4\,\Omega$。$i_L$ 是电感电流（A），$v_o$ 是输出电压（V），占空比 $d$ 无量纲，范围为 0 到 1。周期平均模型忽略开关纹波与器件损耗。

$$
\begin{aligned}
L\frac{\mathrm{d}i_L}{\mathrm{d}t}&=dV_{\mathrm{in}}-v_o \\
C\frac{\mathrm{d}v_o}{\mathrm{d}t}&=i_L-\frac{v_o}{R}.
\end{aligned}
$$

给定为 12 V。$T_s=20\,\mathrm{\mu s}$，$K_p=0.015\,\mathrm{V}^{-1}$，$K_i=6\,\mathrm{V}^{-1}\mathrm{s}^{-1}$。理想稳态占空比应接近 0.5。

两个示例都运行 120 ms。程序检查控制量的范围与有效性，要求反馈峰值不超过给定的 120%，最后 10% 的每个采样点及最终状态的绝对误差均不超过给定的 1%。这些阈值只用于本仓库的回归测试。

## 私有项目接入

私有工程依赖本平台的已验证版本。使用工作区中的独立私有仓库时，私有算法放在 `Private/ControlLib/`，专用模型、板卡配置和产品参数由私有工程管理。公开侧只提供可独立使用的通用接口和实现。私有宿主可在自己的 CMake 工程中引用公共控制库。

```cmake
set(PE_BUILD_PC OFF CACHE BOOL "Build platform libraries only")
add_subdirectory("${PE_PLATFORM_ROOT}" pe_platform)
target_link_libraries(product PRIVATE pe_control)
```

这里的 `product` 是宿主预先定义的目标，`PE_PLATFORM_ROOT` 指向平台源码目录。复用整条调度链时，产品还需链接 `pe_rte` 并实现 `BSP_Read`、`BSP_Write`。私有 MATLAB 工程应将缓存和代码生成路径指向自己的构建目录。公共仓库仅提交可独立运行的示例及其源码。
