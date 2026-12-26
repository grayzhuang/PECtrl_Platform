# 通用 PI 接口影响检查

先确认变更对象是公开入口 `pe_pi_step`、共享的 `PI_Axis_Calc`、具体控制环还是 C Caller 映射。先看 `pi_path` 确认所查检出的调用方式，修改三路共用的计算时均需复核单环、速度环和四轴电流环。

## 当前接口基线

[头文件](../../../../A03_ControlLib/PI_Reg.h) 声明 6 个 `float` 输入，依次是 `error`、`kp`、`ki_ts`、`lower`、`upper`、`integral`。`ki_ts` 已含采样周期。两个互异且有效的输出指针为 `command` 和 `next_integral`，`uint16_t` 返回值指示有效性。状态由调用方保存。分别检查本拍输出、候选积分、最终提交与下一拍读值，不能只验证输出限幅。

- `direct` 适用于三路都调用 [pe_pi_step](../../../../A03_ControlLib/PI_Reg.c) 的版本。四轴调节在 `pe_current_prepared` 内只有一个逐轴调用点，另行计算限幅前原值。
- `shared_axis` 适用于提取了 `PI_Axis_Calc` 的版本。公开入口与 `pe_current_prepared` 分别调用一次轴计算，后者复用第 9 个实参返回的原值。内部声明中的 `raw` 对应定义中的 `raw_value`。调用方保证增益、边界、拍初积分有效，三个输出指针有效且互异。

出现 `A03_ControlLib/PI_Reg_Internal.h`、相关包含指令或轴计算的 C 引用时，脚本按共享轴路径核对完整声明、定义和调用。迁移不完整时保留告警。

[影响脚本](../scripts/impact.py) 的 `mapping` 对照 C 声明、定义与 [BuildPeLibrary.m](../../../../A06_Simulation/Simulink/BuildPeLibrary.m) 的参数顺序。第 7、8 个参数都映射为单精度标量输出，返回值标签为 `valid`。库中应有一个 `pe_pi_step` C Caller，6 个输入和 3 个输出。单精度 Unit Delay 将 `next_integral` 回送到 `integral`，初值为零，周期与本实例控制周期一致。生成库只验证库块，模型使用者还需核对接线与状态反馈。

## 按调用路径复核

在平台根运行 `python -B ./.agents/skills/pectrl-edit/scripts/impact.py`。`references` 和 `PI_Axis_Calc` 分别列出公开与内部引用。`call_paths` 按下表的入口和必经函数分段查找实际调用，每段保留一条最短路径。`call_sites` 给出对应的文件、行号和调用双方。缺少某一段时查看 `review`，用 `--symbol pe_current_prepared` 等查询补查直接调用。

| 路径 | 重点核对 |
|---|---|
| `loop`、`adapter` | [pe_tick](../../../../A05_RTE/Loop_RTE.c) 与 [pe_asw_fast_step](../../../../A02_ASW/Loop_Ctrl.c) 经 `pe_loop_step` 调用公开 PI。核对本拍积分、实例回写、禁用、故障与复位。 |
| `speed`、`speed_checked` | [Mtr_Ctrl.c](../../../../A02_ASW/Mtr_Ctrl.c) 中 `MtrCtrl_Run` 经 `speed_gate` 进入速度环。已核准参数支路直接进入 `speed_step`，另一支经 `SpdCtrl_Exec` 校验。分开追踪，核对拍初转速、限幅上下界相等、候选状态及未到期保持。 |
| `current`、`current_ref` | 产品侧从 `MtrCtrl_Run` 经 `current_loop` 进入 [pe_current_prepared](../../../../A03_ControlLib/DTP_Ctrl.c)。独立入口 `pe_current_step` 经 `pe_current_step_ref` 核准外来参数。两路共用一个逐轴调用点，核对旧积分、原值、限幅、前馈与后续提交。 |
| `independent`、`isolation` | 分别从测试函数追到 `pe_tick` 和 `MtrCtrl_Run`，再接上对应控制环。单环隔离与整机隔离使用各自的状态和判据。 |

以上路径按函数体定位，同文件的 `static` 函数优先，跨文件只连接唯一的外部定义。不展开宏、条件编译或函数指针。分支条件、实际执行次数和状态提交需对照源码及运行证据。若设计已批准变更，按批准版本同步检查规则并保留独立判据。

## 根据变更选择验证

`pi_cases` 只列 [CTest 登记](../../../../A07_Tests/CMakeLists.txt) 中带 PI 标签的用例。`test_scope` 按下表列出相关用例。`multi_instance_cases` 提供两级测试的登记行、命令、源文件、函数和实例线索，兼容字段 `multi_instance` 仍指向单环。检查登记、分派和源码断言只证明用例可定位。

| 变更范围 | 优先复核的用例与判据 |
|---|---|
| 公开标量接口或计算 | `pi_unit` 下的 [pi、invalid](../../../../A07_Tests/Unit/ControlLib/Test_PI_Reg.c) 和 [signal](../../../../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c) 覆盖单步、连续调用、指针约束和饱和。接口变化另查 C Caller，沿单环和速度环复核使用者。`direct` 还需核对四轴调用。 |
| 单环状态、复位或适配 | `loop` 下的 `lifecycle`、`adapter` 和 [independent](../../../../A07_Tests/Integration/RTE/Test_Loop_RTE.c)。`pe_tests independent` 调用 `two_channels`，交错执行两组板级对象和 `PeLoop`，一路反馈无效时另一路仍应继续工作。参考波形另查 `plant` 下的 `winding`、`buck`。 |
| 速度环、四轴电流环或整机状态 | 分别核对 `speed`、`current`，再查 `drive` 下的 [isolation](../../../../A07_Tests/Integration/Drive/Test_Drive_Ctrl.c)。`test_drive isolation` 对两个不同 ID 的实例交错运行，对一路注入故障并复位，核对另一路的速度环调度，并与独立运行对照比较计数器和四轴积分。 |
| 共享轴计算 | 合并上述范围，保留公开接口、四轴原值与候选积分、两级实例隔离的独立判据。 |

- 文件归属有疑问时，用 `pectrl-project` 的 `inspect.ps1 -Target PC -Source 'A03_ControlLib/PI_Reg.c'` 检查 `pe_control`。检查模型主机时将目标改为 `Simulink`。涉及目标代码时另查 [C28x 编译清单](../../../../A09_Tools/TestC28x.ps1) 和 [CCS 工程](../../../../A00_Products/DTP/F28335/CCS/.project)。
- 获准运行测试时，选取与变更范围相符的入口。下例仅运行 PI 标签用例，未覆盖 `current`、`speed`、`isolation`，也不会重新导出参考 CSV。共享计算或整机路径变动时可省略 `-Label PI` 做完整 PC 回归。执行完整 PC 回归后才复用同一检出的主机库和波形。

```powershell
$build = './.agents/skills/pectrl-build/scripts/build.ps1'
& $build -Mode build -Target Regression -Label PI
```

需要验证模型时，在独立 MATLAB 会话中确认相关脚本来自当前检出。按需选用下列入口。`BuildPeLibrary()` 会在新目录生成库。若同名库已加载，保护用户工作。`TestPeReferences()` 要求同轮完整 PC 回归生成的库、`winding.csv` 和 `buck.csv`。

```matlab
libraryFile = BuildPeLibrary();
referenceFolder = TestPeReferences();
```

[参考测试](../../../../A06_Simulation/Simulink/TestPeReferences.m) 使用 C 对象，按单精度逐点比较绕组 1,200 拍和 Buck 6,000 拍。双三相控制路径受影响时，另按授权由 `pectrl-mbd-debug` 运行 [TestPeDrive](../../../../A06_Simulation/Simulink/TestPeDrive.m)。若已选择该完整回归，可以复用其中的 PC 构建和导出结果。
