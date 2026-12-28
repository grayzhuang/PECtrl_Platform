# 通用 PI 接口影响检查

先确认变更对象是公开入口 `PI_Reg_Step`、共享的 `PI_Axis_Step`、具体控制环还是 C Caller 映射。先看 `pi_path` 确认所查检出的调用方式，修改三路共用的计算时均需复核单环、速度环和四轴电流环。

## 当前接口基线

核对[正式头文件](../../../../A03_ControlLib/Common/Regulator/PI_Reg.h)中的单位、输入顺序、输出指针、有效返回值和[轴计算声明](../../../../A03_ControlLib/Common/Regulator/PI_Reg_Internal.h)。区分本拍输出、限幅前原值、候选积分、最终提交和下一拍读值。按实际版本核对周期换算与输出地址互异。共享轴的声明、定义和调用缺项须独立核实。

用[影响脚本](../scripts/impact.py)的 `mapping` 对照 [BuildPeLibrary.m](../../../../A06_Simulation/Simulink/BuildPeLibrary.m) 与公开声明，核对输入顺序、输出方向、返回标签、端口尺寸和数量。生成的库块还需核对使用者接线、延迟、初值与实例周期。

## 按调用路径复核

在平台根运行 `python -B ./.agents/skills/pectrl-edit/scripts/impact.py`。`references` 和 `PI_Axis_Step` 分别列出公开与内部引用。`call_paths` 按下表的入口和必经函数分段查找实际调用，每段保留一条最短路径。`call_sites` 给出对应的文件、行号和调用双方。缺少某一段时查看 `review`，用 `--symbol Cur_Ctrl_Prepared_Step` 等查询补查直接调用。

| 路径 | 重点核对 |
|---|---|
| `loop`、`adapter` | 从调度和适配入口核对公开标量接口及独立状态。 |
| `speed`、`speed_checked` | 对照整拍与独立入口的实际路径，核拍初反馈与更新，检查前者是否绕经独立校验。 |
| `current`、`current_ref` | 分清产品和库调用，核同轴原值、下一积分及提交。 |
| `independent`、`isolation` | 检查单环和整机两实例的状态、故障及调度隔离。 |

路径描述本次检出的证据。重命名、提取或内联时审查职责是否丢失，不要求为定位脚本恢复旧层级。

以上路径按函数体定位，同文件的 `static` 函数优先，跨文件只连接唯一的外部定义。不展开宏、条件编译或函数指针。分支条件、实际执行次数和状态提交需对照源码及运行证据。若设计已批准变更，按批准版本同步检查规则并保留独立判据。

## 根据变更选择验证

`pi_cases` 只列 [CTest 登记](../../../../A07_Tests/CMakeLists.txt) 中带 PI 标签的用例。`test_scope` 按下表列出相关用例。`multi_instance_cases` 提供两级测试的登记行、命令、源文件、函数和实例线索，兼容字段 `multi_instance` 仍指向单环。检查登记、分派和源码断言只证明用例可定位。

| 变更范围 | 优先复核的用例与判据 |
|---|---|
| 公开标量接口或计算 | `pi_unit` 下的 [pi、invalid](../../../../A07_Tests/Unit/ControlLib/Test_PI_Reg.c) 和 [signal](../../../../A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c) 覆盖单步、连续调用、指针约束和饱和。接口变化另查 C Caller，沿单环和速度环复核使用者。`direct` 还需核对四轴调用。 |
| 单环状态、复位或适配 | `loop` 下的 `lifecycle`、`adapter` 和 [independent](../../../../A07_Tests/Integration/RTE/Test_Loop_RTE.c)。`pe_tests independent` 调用 `Test_Two_Ch`，交错执行两组板级对象和 `Struct_Loop_State`，一路反馈无效时另一路仍应继续工作。参考波形另查 `plant` 下的 `winding`、`buck`。 |
| 速度环、四轴电流环或整机状态 | 取 `test_scope` 的适用项。接管要同时核整拍 [speed](../../../../A07_Tests/Integration/Drive/Test_Drive_Motion.c) 和独立预置反例 [dynamic_limits](../../../../A07_Tests/Integration/Drive/Test_Drive_Dynamic_Lim.c)，改动配置或重启时补查 `rate_update`、`admission`。四轴查 [current](../../../../A07_Tests/Unit/ControlLib/Test_Cur_Ctrl.c)，整机查 [isolation](../../../../A07_Tests/Integration/Drive/Test_Drive_Snapshot.c) 单路复位后另一实例的调度和积分。 |
| 共享轴计算 | 合并上述范围，保留公开接口、四轴原值与候选积分、两级实例隔离的独立判据。 |

- 文件归属有疑问时，用 `pectrl-project` 的 `inspect.ps1 -Target PC -Source 'A03_ControlLib/Common/Regulator/PI_Reg.c'` 检查 `pe_control`。检查模型主机时将目标改为 `Simulink`。涉及目标代码时另查 [C28x 编译清单](../../../../A09_Tools/TestC28x.ps1) 和 [CCS 工程](../../../../A00_Products/DTP/F28335/CCS/.project)。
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

按[参考测试](../../../../A06_Simulation/Simulink/TestPeReferences.m)核对当前波形。双三相路径受影响时，按授权由 `pectrl-mbd-debug` 验证 [TestPeDrive](../../../../A06_Simulation/Simulink/TestPeDrive.m)。
