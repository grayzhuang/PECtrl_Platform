---
name: pectrl-edit
description: 审阅或修改 PECtrl_Platform 的 C 接口、控制实现、产品参数、Simulink 模型与观测映射。用于逐函数设计单元测试和集成测试、判断接口复用与校验职责、定位正式定义和调用方，评估 PI 接口或 C Caller 端口变更，修复已复现的缺陷，按已批准的设计实施改动并选择回归范围。只检查工程配置用 pectrl-project，编译和调试由对应阶段执行。
---

# PECtrl 代码与模型编辑

从 Skill 目录向上三级定位平台根。先读本次适用的 [AGENTS.md](../../../AGENTS.md)，存在配套私有仓库时按平台约定查阅其规则。只有公开检出时依靠公开接口、设计说明、源码和测试工作。

## 先分清审阅和实施

- 只问影响、原因、方案或要求审阅时保持只读。列出源码位置、受影响路径、判据和缺项，不自动配置、生成、编译、打开模型或修复。请求包含复现或测试时只执行相关验证。
- 明确要求修改时，记录任务层级、原行为、预期变化、保留项和用户授权的结束位置。用 `git rev-parse --short HEAD`、`git status -sb` 和相关路径的工作区及暂存差异确认基线，未跟踪文件单独检查。不要覆盖用户工作。
- 修改自研函数前按仓库的设计准入要求核对受影响函数、契约、上下游及独立验收判据。优先复用仍适用的批准记录。设计通过后再制定代码编写计划并实施。没有对应批准时交付待审设计和待决项。仅复现现有基线无需启动编码流程。

## 逐函数核对测试入口

按[逐函数测试设计与接口复用](../../../AGENTS.md#逐函数测试设计与接口复用)在已有契约旁记录。覆盖改动涉及的正式函数和共用者，含文件内与内联函数。简单函数共用规则，测试辅助函数只索引。

| 设计时核对 | 写到能判断什么程度 |
|---|---|
| 正式职责与校验 | 谁保证输入、保证何时失效、哪些判断禁止重复。区分真实独立入口和测试直调。例如 `PE_PATH_UNIT` 供正式独立电机入口使用，不能按名称裁掉。 |
| 单元测试（UT） | 给出输入、初态和独立判据。依次检查直接调用、内部接口、等效上层入口及共用测试入口。确认输入可控、所需分支可达、结果可分辨。独立测试 `PI_Axis_Calc` 可复用内部声明，坏地址和非法参数由 `pe_pi_step` 验证。 |
| 集成测试（IT） | 沿真实上层入口明确事件、实例、观察量与有效时点。先读正式输出、状态、诊断和事件，区分候选与提交。检查上层固定分支或后续限幅是否掩盖偏差。 |
| 复用与缺项 | 逐项关联用例和断言，注明所需编译条件。现有手段不足时写清缺少的输入或观察量、时点、不能复用的原因和最小补充位置，随契约送审。 |

实施时共用唯一算法，先落实批准的正式职责。仅在原源文件增加已批准的轻量 UT 入口或 IT 观察点，专用声明、存储和取数同步条件编译。测试程序准备向量与初态，按独立预期断言。不得为单测增加正式校验、运行时开关或副本，也不得直接包含正式 `.c` 文件、取消 `static` 或改动内联属性。

测试遇到不可控或不可见的量，先查批准的访问路径。确有设计遗漏时提交上述缺项，不临时插入再删除调试分支、全局变量或输出字段。仅实现偏差可在授权内按原判据修正。

## 从正式来源追踪影响

在平台根目录执行 [impact.py](scripts/impact.py)，使用 Python 3.9+ 标准库。默认检查公开 PI、间接调用、C Caller 映射和两级多实例测试。`pi_path` 区分直接调用（`direct`）与共享轴计算（`shared_axis`），按对应路径检查。指定其他 C 标识符时只定位源码与 MATLAB 脚本中的引用。

```powershell
$impact = './.agents/skills/pectrl-edit/scripts/impact.py'
python -B $impact
python -B $impact --symbol pe_current_prepared
```

先读 `review`，存在待复核项时退出码为 1。用 `references` 的 `file`、`line`、`caller` 和 `args` 回查直接调用。PI 专项检查再沿 `call_paths` 和 `call_sites` 核对中间函数，结合 `test_scope` 与 `multi_instance_cases` 选择回归范围。仅筛选 PI 标签会漏掉整机隔离测试。

脚本按源码静态定位，不能推断宏、条件编译、函数指针或二进制模型的实际行为。路径可达只表示找到了调用关系。即使 `review` 为空，仍需按任务区分契约审核、编译和运行验证。

| 改动对象 | 从哪里开始 | 要跟到哪里 |
|---|---|---|
| 通用 PI | [PI_Reg.h](../../../A03_ControlLib/PI_Reg.h)、[PI_Reg.c](../../../A03_ControlLib/PI_Reg.c) | 按 [PI 影响检查](references/pi.md) 区分 `pe_pi_step` 和 `PI_Axis_Calc` 的使用者，追踪状态与复位、多实例、端口和参考波形。 |
| 双三相控制与调度 | [产品入口](../../../A00_Products/DTP/F28335/F28335_Target.c)、[RTE](../../../A05_RTE/Drive_RTE.c)、[ASW](../../../A02_ASW/Drive_Ctrl.c) | 沿实际 ISR 路径核对首拍、分频、读点、状态提交和出口撤权。按影响检查单元、集成、模型和目标编译。 |
| 电机与产品参数 | [Mtr_Param.c](../../../A00_Products/DTP/Mtr_Param.c)、[Product_Cfg.c](../../../A00_Products/DTP/Product_Cfg.c) 和选机入口 | 核对 Motor ID、单位、周期、派生参数和使用者。经[导出器](../../../A09_Tools/Export_Mtr.c)验证对应主机快照，避免手改派生 JSON。 |
| 模型与观测 | [固定顶层](../../../A06_Simulation/Simulink/PeDualHarness.slx)、[物理对象](../../../A06_Simulation/Simulink/PeDualPlant.slx)、[激励](../../../A06_Simulation/Simulink/PeDriveStimulus.m) 和 [ISR 适配器](../../../A06_Simulation/Simulink/Sim_PWM_ISR.c) | 当前整机沿 `Controller/PWM ISR` 的唯一 `pe_sim_pwm_isr` 调用。观测变更由 [C 端口目录](../../../A06_Simulation/PC/PC_PWM_ISR.h) 追到 [PeDriveCatalog](../../../A06_Simulation/Simulink/PeDriveCatalog.m)、Selector 和回放。核对列名、顺序、类型及单位，验证观测不改变控制结果。 |
| 编译单元或工程清单 | [根 CMake](../../../CMakeLists.txt)、[模型子工程](../../../A06_Simulation/Simulink/CMakeLists.txt)、[CCS 链接资源](../../../A00_Products/DTP/F28335/CCS/.project) 和 [构建选项](../../../A00_Products/DTP/F28335/CCS/.cproject) | 追踪各目标的源文件归属、包含路径与测试登记。修改受版本控制的正式来源，生成文件交给已有工具更新。 |

## 实施与交接

1. 缺陷按原条件复现，记录首个差异和预期依据。保留原始判据，不能用当前输出更新预期。仅接口评审时说明哪些行为尚待运行验证。
2. 在批准范围内进行最小修改，沿调用路径同步受影响的声明、实现、调用方、模型映射和用例。核查共用测试入口的所有使用者、参数顺序、状态归属、有效期、故障路径和额外开销。若设计、授权或安全边界冲突，保留现场并指出冲突点。
3. 模型编辑先核实文件实际路径、同名库、运行状态和未保存修改。不要自动保存或关闭用户模型。需要重建时优先在包含本次改动的独立副本验证，避免复用旧库或与其他任务并发写入。
4. 源清单、测试编译条件或配置变化交给 [pectrl-project](../pectrl-project/SKILL.md) 检查。编译、PC 测试和链接用 [pectrl-build](../pectrl-build/SKILL.md)。模型和同输入回放用 [pectrl-mbd-debug](../pectrl-mbd-debug/SKILL.md)。完整 `TestPeDrive()` 已包含 PC 回归，避免重复预跑。环境缺项再查 [pectrl-env](../pectrl-env/SKILL.md)。实测记录交给 [pectrl-hw-debug](../pectrl-hw-debug/SKILL.md)，编辑授权不包含连接设备、下载或运行控制。
5. 对照批准范围检查最终差异。公开用法变化时同步 [README](../../../README.md)，公开架构或接口约定变化时同步[架构说明](../../../A08_Doc/Architecture.md)等相关章节。分别核对涉及的仓库，列出变更文件、调用方、目标、实际检查与结果、未覆盖路径和首个未解决的问题。只读任务明确未改文件。
