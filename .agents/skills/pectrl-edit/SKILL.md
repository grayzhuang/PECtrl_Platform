---
name: pectrl-edit
description: 审阅或修改 PECtrl_Platform 的 C 接口、控制实现、产品参数、Simulink 模型与观测映射。用于逐函数设计单元测试和集成测试、判断接口复用与校验职责、定位正式定义和调用方，评估 PI 接口或 C Caller 端口变更，修复已复现的缺陷，按已批准的设计实施改动并选择回归范围。只检查工程配置用 pectrl-project，编译和调试由对应阶段执行。
---

# PECtrl 代码与模型编辑

从 Skill 目录向上三级定位平台根。先读本次适用的 [AGENTS.md](../../../AGENTS.md)，存在配套私有仓库时按平台约定查阅其规则。只有公开检出时依靠公开接口、设计说明、源码和测试工作。

## 先分清审阅和实施

- 只问影响、原因、方案或要求审阅时保持只读。列出源码位置、受影响路径、判据和缺项，不自动配置、生成、编译、打开模型或修复。请求包含复现或测试时只执行相关验证。
- 明确要求修改时，记录任务层级、原行为、预期变化、保留项和用户授权的结束位置。用 `git rev-parse --short HEAD`、`git status -sb` 和相关路径的工作区及暂存差异确认基线，未跟踪文件单独检查。不要覆盖用户工作。
- 按[编码准入](../../../AGENTS.md#设计先行与编码准入)复核批准范围。先确定使用场景、交付目标及行为依据。若设计本身存疑，列出保留、合并或取消的影响，获准前保持原行为。

## 逐函数核对测试入口

按[接口复用原则](../../../AGENTS.md#逐函数测试设计与接口复用)核对受影响函数及共用者。简单函数共用条目。

1. 区分正式外部入口、内部算法、主机适配和测试访问。查调用者、目标、上游保证和失效点。名称、现有断言和仅在仓内测试中出现都不能独立决定取舍，外部兼容性未知须列明。
2. 从每个交付入口跟踪模式参数的可传值，留意中间转换。若目标已固定，检查层层传参、未消除的比较或备用调用。分别说明接口需求、差异语义和运行时开销依据。
3. UT 依次查正式函数、内部接口、等效上层及共用测试入口，证明能控制输入与初态并分辨错误。IT 按真实调度核事件、实例、观察时点、候选与提交，检查上层固定分支或下游覆盖是否掩盖偏差。
4. 缺口先核判据是否有来源。上游已保证的异常在负责入口验证。确需访问才提交最小方案，获准后在同源文件按用途隔离。保留原作用域和内联属性。禁止测试直接包含正式 `.c` 或临时插入调试分支。

## 核对跨拍状态

仅涉及状态声明、生命周期、写入者或退出时按[主机审核](../../../A08_Doc/Architecture.md#主机状态审核)核对。审阅不导出候选。变更时按真实工况区分漏写、误写和保留，核重启及实例隔离。工具差异不决定初值，禁止盲刷摘要或用整实例重建替代停机。

## 从正式来源追踪影响

在平台根目录执行 [impact.py](scripts/impact.py)，使用 Python 3.9+ 标准库。默认检查公开 PI、间接调用、C Caller 映射和两级多实例测试。`pi_path` 区分直接调用（`direct`）与共享轴计算（`shared_axis`），按对应路径检查。指定其他 C 标识符时只定位源码与 MATLAB 脚本中的引用。

```powershell
$impact = './.agents/skills/pectrl-edit/scripts/impact.py'
python -B $impact
python -B $impact --symbol Cur_Ctrl_Prepared_Step
```

先读 `status`、`fail` 和 `review`。硬错误和待审均非零退出，结构变化先查新调用证据。按 `references` 的位置、调用者和实参回查，PI 专项再查路径、端口及两级隔离。标签 PI 不涵盖全部控制环。

脚本按源码静态定位，不能推断宏、条件编译、函数指针或二进制模型的实际行为。路径可达只表示找到了调用关系。即使 `review` 为空，仍需按任务区分契约审核、编译和运行验证。

| 改动对象 | 从哪里开始 | 要跟到哪里 |
|---|---|---|
| 通用 PI | [PI_Reg.h](../../../A03_ControlLib/PI_Reg.h)、[PI_Reg.c](../../../A03_ControlLib/PI_Reg.c) | 按 [PI 影响检查](references/pi.md) 区分 `PI_Reg_Step` 和 `PI_Axis_Step` 的使用者，追踪状态与复位、多实例、端口和参考波形。 |
| 双三相控制与调度 | [产品入口](../../../A00_Products/DTP/F28335/F28335_Target.c)、[RTE](../../../A05_RTE/Drive_RTE.c)、[ASW](../../../A02_ASW/Drive_Ctrl.c) | 沿实际 ISR 路径核对首拍、分频、读点、状态提交和出口撤权。按影响检查单元、集成、模型和目标编译。 |
| 电机与产品参数 | [Mtr_Param.c](../../../A00_Products/DTP/Mtr_Param.c)、[Product_Cfg.c](../../../A00_Products/DTP/Product_Cfg.c) 和选机入口 | 核对 Motor ID、单位、周期、派生参数和使用者。经[导出器](../../../A09_Tools/Export_Mtr.c)验证对应主机快照，避免手改派生 JSON。 |
| 模型与观测 | [固定顶层](../../../A06_Simulation/Simulink/PeDualHarness.slx)、[物理对象](../../../A06_Simulation/Simulink/PeDualPlant.slx)、[激励](../../../A06_Simulation/Simulink/PeDriveStimulus.m) 和 [ISR 适配器](../../../A06_Simulation/Simulink/Sim_PWM_ISR.c) | 当前整机沿 `Controller/PWM ISR` 的唯一 `Sim_PWM_ISR` 调用。观测变更由 [C 端口目录](../../../A06_Simulation/PC/PC_PWM_ISR.h) 追到 [PeDriveCatalog](../../../A06_Simulation/Simulink/PeDriveCatalog.m)、Selector 和回放。核对列名、顺序、类型及单位，验证观测不改变控制结果。 |
| 编译单元或工程清单 | [根 CMake](../../../CMakeLists.txt)、[模型子工程](../../../A06_Simulation/Simulink/CMakeLists.txt)、[CCS 链接资源](../../../A00_Products/DTP/F28335/CCS/.project) 和 [构建选项](../../../A00_Products/DTP/F28335/CCS/.cproject) | 追踪各目标的源文件归属、包含路径与测试登记。修改受版本控制的正式来源，生成文件交给已有工具更新。 |

## 实施与交接

1. 复现首个偏差，按原判据做授权内最小修改。反查共用者、映射、时序、故障与开销。设计争议单列。
2. 核模型路径、同名库、状态和未保存修改。保留用户工作，在含本次变更的独立副本验证，避免并发写入或旧库。
3. 工程归属用 [project](../pectrl-project/SKILL.md)，编译、PC 与链接用 [build](../pectrl-build/SKILL.md)，仿真和回放用 [mbd-debug](../pectrl-mbd-debug/SKILL.md)。完整模型回归已含 PC 测试。按影响同步公开用法和架构，分库交接证据及未测项。
