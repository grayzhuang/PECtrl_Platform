# PECtrl_Platform 开发约定

## 工程与验证

- 用户文档和代码注释使用中文。代码标识符使用英文。通过 [README](README.md) 了解构建入口，通过 [架构说明](A08_Doc/Architecture.md) 核对接口、单位和离散时序。
- 通用算法采用 C99，由调用方保存状态。控制库不直接访问 MCU 寄存器或 MATLAB 工作区。产品定义采样周期和物理量边界。
- 修改 PI 接口时同时检查 C 调用、Simulink 端口映射和多实例测试。新增板级实现时保留可在 PC 上运行的测试路径。
- 使用 `pwsh -File ./A09_Tools/TestPc.ps1` 验证公开示例。修改 MATLAB 工具时检查工程加载、端口和波形。修改通用 C 时如有 TI 工具链可执行离线编译。
- 不要用硬件烧录、上电或真实功率输出替代仿真测试。

## Skill 调度表

按当前任务需要加载对应的 Skill。每开发完成一个项目级 Skill，在表中补充一行使用时机和入口。

| Skill | 使用时机 | 调用约定 |
|---|---|---|
| [pectrl-dev](.agents/skills/pectrl-dev/SKILL.md) | 统筹跨阶段开发、联调验证或中断恢复，按目标选择所需的阶段和调试分支。 | 复用同轮证据，维护剩余检查项，分开报告仿真与实测。单一阶段可直接调用下表对应 Skill。 |
| [pectrl-env](.agents/skills/pectrl-env/SKILL.md) | 检查、初始化或修复 PC、MATLAB/Simulink、C28x 或 CCS 开发环境，包括换机、移动仓库、切换工具链或 SDK、配置 CCS 路径变量。 | 只检查相关目标。需要访问 CCS IDE 时配合 `ccs-debug`。常规构建和会话查询无需先做完整环境检查。 |
| [pectrl-edit](.agents/skills/pectrl-edit/SKILL.md) | 审阅或修改 C 接口、控制实现、产品参数和模型映射，追踪调用方及受影响的测试。 | 审阅保持只读。用 [impact.py](.agents/skills/pectrl-edit/scripts/impact.py) 定位 C 符号，默认核对 PI 接口、C Caller 端口和多实例测试。实施前按下文核对设计批准范围。 |
| [pectrl-project](.agents/skills/pectrl-project/SKILL.md) | 检查、配置或生成 PC、Simulink 主机和 CCS 工程，核对源文件归属、模型依赖及编译条件。 | 只问能否编译时用 [inspect.ps1](.agents/skills/pectrl-project/scripts/inspect.ps1) 只读检查。按需配置或导入工程，实际编译交给 `pectrl-build`。 |
| [pectrl-build](.agents/skills/pectrl-build/SKILL.md) | 编译 PC 程序、Simulink 主机依赖和 C28x 对象，运行 PC 回归，链接离线探针或构建 CCS RAM 映像。 | 常规构建用 [build.ps1](.agents/skills/pectrl-build/scripts/build.ps1)，CCS RAM 任务用 [ram.ps1](.agents/skills/pectrl-build/scripts/ram.ps1)。只查已有产物用 `check`。构建不加载程序。 |
| [pectrl-mbd-debug](.agents/skills/pectrl-mbd-debug/SKILL.md) | 分析仿真记录，调试 Simulink/Simscape 闭环和虚拟采集，执行 PC 同输入回放或完整模型回归。 | 用 [mbd.ps1](.agents/skills/pectrl-mbd-debug/scripts/mbd.ps1) 按需选择 `inspect`、`replay`、`run` 或 `regression`。完整回归已包含 PC 测试，无需预跑。 |
| [pectrl-hw-debug](.agents/skills/pectrl-hw-debug/SKILL.md) | 分析实际板卡的故障记录和示波器波形，核对已有 CCS 调试会话、内核及目标状态。 | 历史记录用 [trace.py](.agents/skills/pectrl-hw-debug/scripts/trace.py) 分析，按共同触发点用 [align.py](.agents/skills/pectrl-hw-debug/scripts/align.py) 对齐波形。在线观测按授权通过 [observe.ps1](.agents/skills/pectrl-hw-debug/scripts/observe.ps1) 调用 `ccs-debug`，不主动连接设备或下载程序。 |
| [ccs-debug](.agents/skills/ccs-debug/SKILL.md) | 查询、导入或构建 CCS IDE 工程，访问调试会话、TI 串口或 SysConfig。 | 通过 [ccs.ps1](.agents/skills/ccs-debug/scripts/ccs.ps1) 按需调用相应角色。首次配置或切换 CCS 安装时使用 [init.ps1](.agents/skills/ccs-debug/scripts/init.ps1)。只读查询可直接执行，纯离线任务无需连接 CCS。 |

## 开发任务与文档维护

开发前判断影响层级（平台、产品、模块）和阶段（研究、原型、开发、维护）。任务可组合，按影响核对相关需求、设计、上下游接口和测试判据。

若存在配套的 `Private/AGENTS.md`，即使只改公开模块，也先读该文件并按需查阅相关设计。本次任务已读的约定无需重复加载。仅有公开库时，依据公开文档、接口、源码和测试独立开发。

| 开发任务 | 查阅与更新范围 |
|---|---|
| T01 缺陷修复 | 按原判据复现、修复并回归，默认不改设计文档。若设计有误，按影响转入相应任务。 |
| T02 优化与重构 | 保持接口、算法语义和时序约束，默认不改设计文档。性能优化在相同工况下对比。 |
| T03 架构调整 | 先明确职责、依赖和取舍，更新架构设计。按影响同步需求、规范、构建步骤和验收条件。 |
| T04 参数标定与配置 | 查参数来源、范围和依赖，更新正式参数源及配置记录。参数表优先从源导出。 |
| T05 功能设计 | 先明确新行为和判据，更新所属层级的需求、设计和用例。仅产品行为变化时不改平台要求。 |
| T06 详细算法设计 | 研究阶段可先验证原型。工程化时更新模块算法设计文档和测试，接口或行为变化时兼查 T03、T05。 |

- 设计与实现冲突时先查原因，禁止用当前输出改写预期。未定的关键设计或安全边界交用户决定。按影响验证并说明结果和未测项。
- 新增公开功能或改变用法时更新 README。公开架构或接口约定变化时同步 `A08_Doc/` 相关章节。记录设计理由与约束，可提取的细节引用模型、字典、代码或报告。
- 只更新受影响的章节，保留编号和锚点并核对链接。

## 两个仓库的边界

工作区的 `.` 是公开平台。`Private/` 是可选的独立 Git 仓库，由公开仓库的 `.gitignore` 忽略。下表路径相对公开根目录。

| 内容 | 位置与归属 |
|---|---|
| 公开技术说明、接口与编码规范、可复现的报告和演示 | 公开库 `A08_Doc/`。说明验证条件，区分已实现能力与设计提案。 |
| 开发计划、内部决策、任务、开发记录和未公开研究 | 私有库 `Private/Plans/`、`Private/Decisions/`、`Private/Tasks/`、`Private/DevLogs/`、`Private/Research/`。 |
| 公开算法与通用接口 | 公开库 `A03_ControlLib/` 和 `A04_Interface/`。只放可公开且不依赖私有实现的内容。 |
| 私有算法及配套资料 | 实现放在 `Private/ControlLib/`。专用模型、参数、测试向量和结果随实现留在私有库。 |

- 公开模型、构建、示例和测试应能在没有 `Private/` 的检出中运行。由私有工程引用公开接口并选择实现。涉及两边的改动先分清公共接口与私有实现，分别验证。
- 公开提交不得包含私有产品、未公开算法、内部实验记录、本机路径或凭据。第三方安装包、临时缓存和构建产物留在本地。
- 公开展示只选用已获准披露的材料。发布前检查模型引用、数据字典、HTML 链接、图表、生成物和打包清单。不要把工作区整体打包，Git 忽略规则不能替代发布检查。

## 提交与同步

1. 按任务涉及的仓库分别核对工作树根目录、分支、远端和状态。公开库使用 `git status -sb`。操作私有库前，先用 `git -C Private rev-parse --show-toplevel` 确认根目录为 `Private/` 本身，再运行 `git -C Private status -sb`，防止误用父仓库。
2. 按仓库和改动目的分开暂存、审查和提交。检查 `git diff --cached` 及新增文件的内容与元数据。不得强制加入 `Private/`、将它登记为子模块或把私有历史合入公开分支。
3. 仅要求“提交”时保留本地提交。同步 PLAN、内部资料或私有算法时只操作私有库。公开库仅在用户明确授权公开推送后才推送。范围不清时先确认目标，不能从工作区中同时打开两个仓库推断两者均获授权。
4. 推送前核对目标仓库、可见性和目标分支。完成后逐库说明提交号、同步结果与仍未推送的改动。
