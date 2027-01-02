# PECtrl_Platform

面向电机驱动和数字电源的电力电子控制开发平台。用同一份 C99 控制算法运行 PC 闭环示例，并通过 Simulink C Caller 复用该算法。

公开示例覆盖单回路 PI、静止绕组、同步 Buck 和双三相 PMSM。PC 测试可独立运行。Simulink 试验复用主机 C 库。F28335 的 CCS RAM 工程已接入八路电流自动校零、AD2S1210 位置与故障采集、六路 ePWM 引脚复用、强制锁低、自举交接、Trip Zone、eCAN-A 整机命令及本地 Ovrd。当前证据来自 PC 回归、C28x 编译及 RAM 离线链接，板端运行及功率输出尚未实测。

调试双三相驱动时，从 [DTP 配置索引](A00_Products/DTP/README.md) 进入电机参数、控制器整定、故障保护和 CCS 本地 Ovrd。

[PECtrl Monitor](A09_Tools/PeMonitor/README.md) 是独立的 CAN 实验 CLI，默认只读。用 [采集脚本](A09_Tools/PeMonitor/examples/can_smoke.py) 等待目标报文、定时记录并检查出现性、长度、周期与计数器。用 [模拟节点](A09_Tools/PeMonitor/examples/tx_smoke.py) 演练单帧请求、回显判定和离线复核。实际发送需要在隔离台架上显式开通专用会话。基础安装支持 RAW、速率选择、SQLite、CSV 和离线判定，GUI 和 DBC 分别可选。详见 [Agent 入口](A09_Tools/PeMonitor/Agent.md)。常规 C 构建不依赖该工具。

## 相关开源项目

- [PECtrl-Hardware](https://github.com/grayzhuang/PECtrl-Hardware) 提供 F28379D 控制板和三相功率板的原理图、PCB 与物料表。可对照两组绕组的采样和 PWM 接口阅读双三相控制示例。本平台的 [CCS 工程](A00_Products/DTP/F28335/CCS/) 面向 F28335，移植到 F28379D 时需重新映射 ADC、ePWM 和保护信号。
- [ccs-debug-skills](https://github.com/grayzhuang/ccs-debug-skills) 提供独立的 CCS 只读查询工具，可离线检查工程配置，也可查询 IDE 中的工程和已有调试会话。本仓库已包含[项目专用的 CCS 工具](.agents/skills/ccs-debug/SKILL.md)，无需重复安装。

## 第一次运行

准备 CMake 3.20 或更高版本、C 编译器、PowerShell 7 和与测试库位数一致的 Python 3.9+。默认入口需要 pytest。用 Conda 时可执行 `conda create -n pectrl -c conda-forge python=3.12 pytest`。在仓库根目录运行下面的脚本，或从 [VS Code 工作区](PECtrl_Platform.code-workspace) 运行默认测试任务。

工作区列出公开平台和可选的 `Private/` 两个根目录，默认测试任务固定从公开平台运行。仅使用公开平台时，可直接打开仓库根目录并运行下方命令。

```powershell
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1
```

`-PythonExe` 可指定解释器路径。省略时依次使用 `PE_TEST_PYTHON`、本机 Conda 已登记的 `pectrl` 环境和 PATH 中的 `python`。也可先运行 `conda activate pectrl`，供后面的命令行示例使用。

脚本在 `Build/pc` 下构建 `pe_pc_tests`，只编译测试动态库及其依赖。pytest 按 CTest 清单逐例启动独立的 Python 进程，每例只装入一个测试库。默认构建和日常回归均不编译或启动项目 EXE。Windows 下可直接使用 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。

`demo_selfcheck` 验证两个对象连续自检的结果。`winding` 和 `buck` 分别执行带波形的闭环，未筛选的全量回归通过后，脚本从本轮日志生成下表中的两份 CSV。PC 回归直接使用 C 参数库。Simulink 主机构建会单独生成并核验[电机快照](A08_Doc/DualThreePhase.md#选参与标定)。

| 示例 | 给定 | 控制周期 | 时长 | 波形 |
|---|---:|---:|---:|---|
| 静止电机绕组电流环 | 3 A | 100 μs | 120 ms | `winding.csv` |
| 同步 Buck 平均模型电压环 | 12 V | 20 μs | 120 ms | `buck.csv` |

每个 CSV 的第一列是时间（秒），其余三列依次是给定、反馈和控制量。参数、控制时序和判据见 [架构与验证说明](A08_Doc/Architecture.md)。

### 按标签运行测试

[测试清单](A07_Tests/CMakeLists.txt)中的每项用例属于 `Unit` 或 `Integration`，同时标记 `Regression`。含故障注入的用例另加 `FaultInjection`。可按被测对象进一步筛选，例如 `BSW`、`ADC`、`PWM`、`Resolver` 或 `ISR`。

```powershell
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1 -Label Unit
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1 -Label 'Unit,BSW'
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1 -Label 'BSW,FaultInjection'
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1 -Case 'pi,invalid'
pwsh -NoProfile -File ./A09_Tools/TestPc.ps1 -Case 'motion_feedback,timing,asw_limits'
```

旧筛选名 `motion_division` 已改为 `motion_feedback`，用于固定十拍测速和单拍保护。角度预测归入 `timing`。原码启动时序用 `pwm_raw_startup`，独立控制单元的数值边界用 `asw_limits`，整机限矩与撤权用 `dynamic_limits`。`allocation` 检查有限转矩超限、直给的[直轴优先限幅](A08_Doc/DualThreePhase.md#direct-current)和系数边界，`commands` 对照限幅前后的给定、积分及 PWM 许可。

多个标签取交集，`-Case` 接受一个或多个完整登记名，大小写均须匹配。筛选为空或指定名称未全部命中时失败。筛选运行不更新两份 CSV。每轮结果位于 `Build/TestResults/<本轮目录>/`，包含 `summary.json`、`junit.xml` 和 `cases/<用例名>/` 的输出与错误日志。脚本在 `Build/pc/TestResult.json` 保留最近一轮的状态。目录职责见[测试组织](A08_Doc/Architecture.md#测试组织)。

已有构建时可单独运行 pytest。`--pe-profile` 的两位依次表示单元和集成开关。`--pe-case` 可以重复，`--pe-label` 按交集筛选。单独验证调度器时，在默认构建后运行第二条命令。

```sh
python -B -m pytest -q A07_Tests/Framework/test_cases.py --pe-build Build/pc --pe-profile 00 --pe-case pi
python -B -m pytest -q A07_Tests/Framework/test_framework.py
```

### 直接使用 CMake

若 CMake 和 CTest 已在命令搜索路径中，以下命令依次构建工程、列出可选标签并运行全量测试。此方式复用相同的 Python 子进程入口，只需标准库。直接调用 CTest 不生成 pytest 报告或 CSV。切换解释器时在配置命令上指定 `-DPython3_EXECUTABLE=<解释器完整路径>`。

```sh
cmake -S . -B Build/pc
cmake --build Build/pc --config Release --target pe_pc_tests
ctest --test-dir Build/pc -C Release --print-labels
ctest --test-dir Build/pc -C Release --no-tests=error --output-on-failure
```

Visual Studio 生成器首次配置时可能在 `CMakeFiles` 下生成 CMake 自己的 `CompilerIdC.exe`。若需验证空目录中连编译器探测也不产生 EXE，可在装有 Ninja 的 VS x64 开发终端使用下列独立目录。MSVC 的 `/c` 让识别步骤只生成对象文件，其余试编译使用静态库。已有 `Build/pc` 可继续沿用原生成器。

```powershell
$python = (Get-Command python -CommandType Application | Select-Object -First 1).Source
cmake -S . -B Build/pc-libs -G Ninja -DCMAKE_C_COMPILER=cl -DCMAKE_C_FLAGS=/c -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY -DCMAKE_BUILD_TYPE=Release "-DPython3_EXECUTABLE=$python"
cmake --build Build/pc-libs
& $python -B -m pytest -q A07_Tests/Framework/test_cases.py --pe-build Build/pc-libs --pe-profile 00
```

### 专用测试配置

`TestPc.ps1` 固定关闭两个测试开关，`-Label` 和 `-Case` 只筛选用例。需要观察内部量时，在独立的构建目录中分别开启单元测试入口或集成观察点。以下命令适用于上面的 CMake 环境。

```sh
cmake -S . -B Build/ut -DPE_UNIT_TEST=ON -DPE_INTEGRATION_TEST=OFF
cmake --build Build/ut --config Release
python -B -m pytest -q A07_Tests/Framework/test_cases.py --pe-build Build/ut --pe-profile 10

cmake -S . -B Build/it -DPE_UNIT_TEST=OFF -DPE_INTEGRATION_TEST=ON
cmake --build Build/it --config Release
python -B -m pytest -q A07_Tests/Framework/test_cases.py --pe-build Build/it --pe-profile 01

cmake -S . -B Build/ut_it -DPE_UNIT_TEST=ON -DPE_INTEGRATION_TEST=ON
cmake --build Build/ut_it --config Release
python -B -m pytest -q A07_Tests/Framework/test_cases.py --pe-build Build/ut_it --pe-profile 11
```

按 [测试库和场景索引](A08_Doc/Architecture.md#测试组织)查找分派函数及用例实现。四种配置都能运行 `transform`、`current`、`electrical` 和 `host_inputs`。`electrical` 在四种配置下都走正式整拍检查反馈故障，开启单元测试时另用独立实例检查恢复资格。`phase_coefficients` 在四种配置中都通过正式逆变换检查两组旋转系数。单元配置还在 `board_commands`、`board_ovrd` 和 `board_reset` 中核对资格判断前的命令沿。`current` 和 `allocation` 在四种配置下都直接验证正式的引用和范围入口。集成配置在原有时序和原码启动用例中核对电流环观察值，另加 `board_start`、`board_clock_conflict`。这两个用例只使用 PC 寄存器替身。

### PC 工具与分支覆盖

以下步骤会显式构建和运行项目命令行程序，仅用于独立的[工具接口验收](A07_Tests/Integration/ISR/Test_PC_Tools.py)或包含工具的覆盖率统计。日常测试使用上面的 `TestPc.ps1`。验收使用独立目录，检查参数、输入流、输出和退出码。下面以多配置生成器为例，单配置生成器将最后一行目录改为 `Build/cli`。使用 Python 3.9 或更新版本并启用断言。

```sh
cmake -S . -B Build/cli -DBUILD_TESTING=OFF
cmake --build Build/cli --config Release --target pe_demo pe_export_motor pe_replay
python A07_Tests/Integration/ISR/Test_PC_Tools.py Build/cli/Release
```

需要分支记录时，在 VS x64 开发环境中使用同一版本的 clang-cl、llvm-profdata 和 llvm-cov，并确保 CMake、CTest 和 Ninja 可用。以下示例将两种测试开关同时启用。`$records` 指向一轮 `TestPeDrive` 输出目录，包含 31 对原始输入和参考输出。省略 `--replay $records` 可仅运行登记用例和工具用例。每轮使用新的记录目录。

```powershell
$rt = Join-Path (clang-cl /clang:-print-resource-dir) 'lib/windows'
cmake -S . -B Build/llvm -G Ninja -DCMAKE_C_COMPILER=clang-cl -DCMAKE_BUILD_TYPE=Debug -DPE_BUILD_PC=ON -DBUILD_TESTING=ON -DPE_UNIT_TEST=ON -DPE_INTEGRATION_TEST=ON `
  '-DCMAKE_C_FLAGS=/clang:-fprofile-instr-generate /clang:-fcoverage-mapping /utf-8' `
  "-DCMAKE_EXE_LINKER_FLAGS=/LIBPATH:`"$rt`" clang_rt.profile-x86_64.lib" `
  "-DCMAKE_MODULE_LINKER_FLAGS=/LIBPATH:`"$rt`" clang_rt.profile-x86_64.lib"
cmake --build Build/llvm --target pe_pc_tests pe_demo pe_export_motor pe_replay
$run = 'Build/coverage-' + (Get-Date -Format yyyyMMdd-HHmmss)
python A07_Tests/Integration/ISR/Test_PC_Tools.py Build/llvm --profiles $run --replay $records
python A09_Tools/BranchCoverage.py "$run/manifest.json" "$run/report"
```

[统计脚本](A09_Tools/BranchCoverage.py)按工程相对路径、函数、条件起止行列和真假方向合并计数。相同头文件的副本累加，同起点但不同终点的条件分开。分母为这些 PC 映像中可映射的工程分支，排除测试源码和宏展开记录，保留未执行方向。`summary.json` 给出总量，`branches.json` 列出缺口，`bycase.json` 给出用例与计数。复算时保留清单对应的测试动态库、工具映像和源码。

`uncovered.csv` 是每次统计重新生成的待审清单，按源码区间和方向与 JSON 对照。另存归因和证据，区分用例遗漏、上游保证、冗余嫌疑、目标限定及未决。无法命中不直接证明冗余。保留原始分母，不为消除缺口增加正式入口。

## 接入 MATLAB 和 Simulink

在 MATLAB R2025b 中打开 [PECtrl_Platform.prj](PECtrl_Platform.prj)。运行 `PlotPeDemo` 前先执行 PC 脚本。生成 C Caller 库需要 Simulink 和已配置的 C 编译器。

```matlab
PlotPeDemo();
libraryFile = BuildPeLibrary();
open_system(libraryFile);
```

[BuildPeLibrary](A06_Simulation/Simulink/BuildPeLibrary.m) 从 [PI_Reg.h](A03_ControlLib/Common/Regulator/PI_Reg.h) 和 [PI_Reg.c](A03_ControlLib/Common/Regulator/PI_Reg.c) 生成 `PeControlLib.slx`。每次输出到 `Build/Simulink` 下的新目录。重新生成前先保存并关闭同名库。将 `Next_Integral` 通过单精度 Unit Delay 接回 `Integral`，初值设为 0，延迟块周期与控制周期一致。用 `is_Valid` 判断本拍结果是否有效。

### 双三相闭环仿真

在 Windows 上准备 MATLAB R2025b、Simulink、Simscape、Simscape Electrical、PowerShell 7 和 Visual Studio 2022 的 C++ 桌面开发工具及 CMake 组件。

1. 打开 [PECtrl_Platform.prj](PECtrl_Platform.prj)，工程自动打开固定顶层 [PeDualHarness.slx](A06_Simulation/Simulink/PeDualHarness.slx)。加载时由 [BuildPeDrive.ps1](A09_Tools/BuildPeDrive.ps1) 增量构建 控制器静态库和参数导出工具。首次运行时 Simulink 使用已配置的 MSVC 编译 C Caller 仿真目标。
2. 在 Simulink 点击 **运行**。默认使用第一台电机，空载、转矩给定 1.2 N·m。仿真以 F28335 的原始码入口与时序为基准，共 2,603 拍。前 120 ms 等待自检，随后 1,000 拍采集八路电流零偏，校零完成并进入待机后由主机发送启动沿，记录 400 拍 PWM 许可及电机响应。
   打开 `Controller → PWM ISR` 可见唯一的 C Caller。PWM 事件每 100 μs 调用一次 [Sim_PWM_ISR](A06_Simulation/Simulink/Sim_PWM_ISR.c)，速度环分频和四轴电流控制都在 C 中执行。`Controller → Observation` 内的示波器显示转速、转矩、电流、积分、ADC 换算结果、零偏、旋变状态与事件标志。
3. 停仿后双击顶层 `Plant`，在“逆变器模式”中选择 `Switching` 或 `Average`，确认后按 Ctrl+U 更新模型，再运行。两座逆变器同步切换，重新初始化电路。打开 [PeDualPlant.slx](A06_Simulation/Simulink/PeDualPlant.slx) 可查看两种桥路共用的传感器、[电机元件](A06_Simulation/Simulink/PeDualPmsm.ssc)和转轴。

| 模式 | 桥臂和时序 | 默认电路步长 |
|---|---|---|
| `Switching`（默认） | 理想半导体开关与反并联二极管，10 kHz 同步三角载波，互补门极死区 2 μs | 0.25 μs，每周期 400 步 |
| `Average` | 默认与开关模型共用原始码及校零流程，按装载后的占空比驱动 | 5 μs，每周期 20 步 |

两座桥共用一个三相调制函数，各自用本桥实测母线电压换算占空比，每桥一次除法。任一桥跨度饱和时，保持四轴旧积分，下一拍继续调节。两路母线共用 25 V 欠压和 60 V 过压阈值，分别检测和锁存。24 V 仅是调制计算的输入下限。

Plant 的两路直流源由 `plant.Dc_Bus_Volt_Set` 设置，默认均为 48 V。PC 回放在原 11 列之后逐拍追加 ABC、UVW 的母线电压和有效掩码，正常示例追加 `48 48 3`。[回放接口](A08_Doc/DualThreePhase.md#sim-controller)和电机快照已换版，旧记录需要补齐对应的实测列。使用新版本前重新构建并从初态启动。

两个模式均每 100 μs 调用一次 C99 控制器。电流在峰值锁存，50 μs 后过零中断读取旋变和 ADC，新比较值在再过 100 μs 的下一过零点装载。第 7 路控制量 `PWM_PERMIT` 表示本拍软件许可。Plant 的 `PwmPermit` 为零时当拍封锁十二路门极，重新许可要等新命令装载。仿真将虚拟外设的原始帧交给产品采集、校零与控制服务，运行命令由仿真环境提供。死区与每周期步数可以在 `Plant` 参数窗口调整。开关模式下执行 `open_system('PeDualHarness/Plant/Inverters/Switching/PWM/PWM Scope')` 可查看载波、占空比与两桥的代表相门极。详见[双三相算例与验证范围](A08_Doc/DualThreePhase.md#simscape-plant)。

可在 MATLAB 中按[测点名](A08_Doc/DualThreePhase.md#sim-controller)查看内部信号。每一行对应一个 PWM 事件，事件从 0 开始计数。

```matlab
out = sim('PeDualHarness');
[D,E] = PeDriveDiag(out);   % out.Diag 为 77 列 single，out.Event 为 80 列 uint32
E(2200:2205,{'EVENT','MODE','ZERO_COUNT','ZERO_READY','OFFSETS_USED','ACCEPTED'})
plot(double(E.EVENT),[D.I_REF_MQ D.I_FBK_MQ])
xlabel('PWM 事件号')
ylabel('共模交轴电流 (A)')
legend('给定','反馈')
```

执行 `driveFolder = TestPeDrive();` 运行 [自动化测试](A06_Simulation/Simulink/TestPeDrive.m)。脚本运行 PC 测试，在固定模型上临时设置平均和开关工况，逐拍回放控制输出与两组观测量。`raw_default.csv` 可逐拍查看 ADC 原码、八路偏置、旋变位置字和 CMPA，`raw_default.mat` 另存物理子步波形。历史工程量工况用 `InitPeDrive(1,'Ideal')` 单独运行，`speed.csv` 可查速度环取值与转矩来源。单独运行 `referenceFolder = TestPeReferences();` 可检查 1,200 拍绕组和 6,000 拍 Buck。[TestPeReferences](A06_Simulation/Simulink/TestPeReferences.m) 仍使用 C 对象，依赖先前构建的库及两份 CSV。

如果 R2025b 在打开工程时提示源代码管理启动失败，可先用 `git rev-parse --show-object-format` 查看仓库格式。本项目验证时，MATLAB 内置 Git 接口对 `sha256` 返回 `unknown object format`。此时用命令行 Git 管理版本，仍可执行工程检查和生成 C Caller 库。

## 状态审核与调用方迁移

双三相控制入口接收 `In.Drive_Cmd`（整机命令），内部函数 `Drive_Cmd_Edge_Step` 识别使能和复位上升沿。控制器在 `Out.Cur_Cmd` 发布四轴电流给定，`Out.Gate_Req` 保存门极请求。普通 PWM 软件许可还取决于 RTE 和出口复核。ADC 校零状态为 `PE_ADC_CALIB`，参数标定使用 `Param_Calib_*` 系列接口。

升级时按[符号迁移表](A08_Doc/Symbol_Names.csv)中的所属类型或函数区分同名字段，更新调用方并一起重编。仿真脚本按[观测目录](A06_Simulation/PC/PC_PWM_ISR.h)更新列名。例如，电流给定有效位改用 `E.CUR_CMD_VALID`，软件 PWM 请求有效位改用 `E.PWM_REQ_VALID`。`Diag` 与 `Event` 的列序、类型和单位保持不变。

按名称连接 Plant 时，机械角和机械角速度端口分别使用 `Theta_Mech` 和 `Omega_Mech`。单独运行 `PePlantProbe` 时，原工作区变量 `command` 改为 `dutyCmd`，仍传入六相占空比列向量。调用示例见 [TestPeDrive](A06_Simulation/Simulink/TestPeDrive.m)。

双三相 `Struct_Drive_State` 的控制状态保存在 `Ctrl` 子结构中，依次为 `Spd`、`Cur`、`is_Cur_Cmd_Published`。外部直接访问成员的代码需改路径并重编。整拍速度模式首次获准到期时从拍初反馈起步。详见[运行和重建边界](A08_Doc/DualThreePhase.md#入口和所有权)。

修改跨拍状态时运行 `pwsh -File ./A09_Tools/TestPc.ps1 -StateAudit`。此入口需要 Python 3.9+ 和 Clang，执行声明与写入比对、反例和 PC 回归。普通全量回归在工具齐备时自动比对。差异定位与候选文件见[主机状态审核](A08_Doc/Architecture.md#主机状态审核)。

## 复用控制库

**接口迁移**　已删除旧双位命令适配 `Drive_Cmd_Pair_Step`，不再支持旧协议回放。原 `Mtr_Ctrl_Cmd_Step` 与 `Mtr_Ctrl_Finish` 调用方应改用一次 `Mtr_Ctrl_Step`。只计算给定时用 `Cur_Cmd_Step`。原 `Drive_Ctrl_Fbk_Step` 退出公开接口，正式反馈诊断随整拍执行。仅单元测试可通过内部入口 `UT_Drive_Ctrl_Fbk_Step` 直接读取恢复资格。

双三相产品通过构建或受控切版发布参数。调用 ASW 时保持参数及本拍快照只读。整拍回放用 `Drive_Ctrl_Step`，独立电机回放用 `Mtr_Ctrl_Step`。外部四轴输入用控制库 `Cur_Ctrl_By_Ref_Step`，调用方自行处理状态提交。独立给定失败时的斜坡状态及 PWM 量化约束见[双三相接口说明](A08_Doc/DualThreePhase.md)。

双三相速度与转矩给定按零直轴换算并限流，电压限制在调节和调制中处理。`Cur_Cmd_Gen_Range_Step` 已移除母线电压数组形参。`Struct_Bridge` 移除预留电压，给定配置与结果移除候选表、弱磁与投影选项。故障字位 16 留空，其他位号保持。升级时同步调整初始化、调用和故障解码，重新编译全部使用方。见[双三相接口说明](A08_Doc/DualThreePhase.md)。

从旧版升级时，先按[工程文件名迁移对照](A08_Doc/File_Names.md)更新头文件引用和编译清单。例如，PI 模块使用 [PI_Reg.h](A03_ControlLib/Common/Regulator/PI_Reg.h) 和 [PI_Reg.c](A03_ControlLib/Common/Regulator/PI_Reg.c)，仍链接 CMake 目标 `pe_control`。按 [C 符号迁移表](A08_Doc/Symbol_Names.csv)更新函数、类型和成员引用。原 `pe_pi_step` 改为 `PI_Reg_Step`，未保留旧名别名，所有调用方须一起重编。

- 保留 `A03_ControlLib` 作为包含根。跨目录引用写成 `#include "Common/Regulator/PI_Reg.h"`。每个回路独立保存积分状态。
- 一阶低通 [`LPF_Step`](A03_ControlLib/Common/Filter/LPF.h) 使用 `Common/Filter/LPF.h`，手工维护源清单时编入 `Common/Filter/LPF.c`。共享状态类型 `Struct_Fil` 仍在 [Sig_Proc.h](A03_ControlLib/Common/Signal/Sig_Proc.h)。
- 双三相算法可用 [`Cur_Ctrl_By_Ref_Step`](A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.h) 只读传入四轴量，用 [`Cur_Cmd_Gen_Range_Step`](A03_ControlLib/DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h) 单独传入本拍转矩范围。旧入口 `Cur_Ctrl_Step` 和 `Cur_Cmd_Gen_Step` 已删除。原调用方分别改传 `&Ref`、`&Fbk`、`&Integral_Old`，或在给定配置后增加第三个参数 `Cfg.Trq_Lim`，然后与控制库一起重编。
- 双桥调制 [`PWM_Mod_Step`](A03_ControlLib/DTP/DTP_PWM_Mod.h) 使用 `DTP/DTP_PWM_Mod.h`。手工维护源清单时，同时保留 [双三相控制](A03_ControlLib/DTP_PMSM/DTP_PMSM_Ctrl.c)和[双桥调制](A03_ControlLib/DTP/DTP_PWM_Mod.c)两个编译单元。完整清单见 [pe_control](CMakeLists.txt#L15)。
- 运动反馈入口 [`Motion_Fbk_Step`](A02_ASW/Motion_Fbk.h) 由 [Motion_Fbk.c](A02_ASW/Motion_Fbk.c) 实现。原有调用者可继续包含 [Drive_Ctrl.h](A02_ASW/Drive_Ctrl.h)。手工维护源清单的工程需在 `Mtr_Ctrl.c` 之外编入 `Motion_Fbk.c`。
- 双三相控制单元链接 `pe_drive`，带同步虚拟交接的整机入口链接 `pe_drive_rte`。手工维护源文件清单时，整机需同时编入 [Drive_RTE.c](A05_RTE/Drive_RTE.c) 和 [Param_Calib.c](A05_RTE/Param_Calib.c)。配置、端口、仿真参数和验证范围见[双三相示例](A08_Doc/DualThreePhase.md)。本例只使用合成参数。
- 停机重选接口 `Mtr_Select`（旧名 `pe_motor_select`）已移除。旧调用方应在[初始化](A05_RTE/Drive_RTE.h)前设置 `Cfg.e_Mtr` 并重新编译。每个实例只绑定一个型号，使用另一型号须完整初始化新实例。符号迁移表保留历史改名记录。
- [参数更新](A08_Doc/DualThreePhase.md#选参与标定)支持后台准备和按事件整组生效。停机可调电阻、两环 PI 与速度斜率。运行中可单独收紧斜率或在控制拍末无扰调整 PI。见 [CCS 调参](A00_Products/DTP/README.md#ccs-参数标定)。`Struct_Drive_Param` 新增[快环派生量](A08_Doc/DualThreePhase.md#入口和所有权)，升级时重新编译全部调用方并初始化整机状态，旧版二进制状态不能复用。
- [PWM 计数范围](A08_Doc/DualThreePhase.md#pwm-counts)按本实例实际周期初始化。有限占空比和舍入后的计数分别按桥限幅，六路整组交付。任一桥没有可用整数比较值时，初始化返回 `PE_INVALID` 并保持禁止。含 `Struct_PWM` 的旧状态不能跨版本复用。
- [ADC 校正与故障观测](A08_Doc/DualThreePhase.md#adc-calibration)支持零码和倍率分别选择手动或自动。默认全自动，切换后重做八路校零。PC 原始帧、单个 C Caller 与 F28335 共用换算和故障证据。
- [旋变测速](A08_Doc/DualThreePhase.md#motion-feedback)每 100 µs 用固定十拍机械角差分和两级低通更新控制速度，超速保护独立使用单拍差分和一级低通。换算比例在参数构建时确定。升级须重新编译、重建参数并冷启动。工程量帧接入时应在使能前提供连续位置历史。
- 复用整个控制回路时，链接 `pe_rte`，由产品实现 [BSP_Intf.h](A04_Interface/BSP_Intf.h) 的两个函数。配置 `-DPE_BUILD_PC=OFF` 可关闭 PC 驱动、演示与测试。
- 在 Windows 上可用 `pwsh -File ./A09_Tools/TestC28x.ps1 -CompilerRoot <TI编译器根目录>` 做离线编译。编译器根目录应包含 `bin/cl2000.exe` 和 `include`。脚本使用 C28x、FPU32 和 COFF ABI，只生成目标文件。
- 加上 `-C2000WareRoot <C2000Ware根目录>` 会用 F28335 命令文件和 TI 标准 RTS 链接[离线探针](A07_Tests/Target/F28335/Test_DTP_Link.c)，输出 `Build/c28/link_dtp.map`。探针没有设备初始化和 ISR，禁止烧录。
- 私有算法和板卡工程由独立仓库管理。私有工程按需引用本平台的接口与控制库。公开示例可独立运行。

## 构建 F28335 双三相 CCS 工程

直接维护 [PeDtpF28335 原生工程](A00_Products/DTP/F28335/CCS/)，活动配置为 `RAM`，目标配置为 [F28335 + XDS100v3](A00_Products/DTP/F28335/CCS/targetConfigs/F28335XDS100v3.ccxml)。**仅做离线构建，不加载到设备或连接功率级。** [启动与中断说明](A08_Doc/Architecture.md#f28335) 给出通道、定时、保护与验证范围。

[eCAN 邮箱驱动](A01_BSW/Drivers/F28335/F28335_CAN.c)负责配置和收发，[外设采集](A01_BSW/Drivers/F28335/F28335_Drv.c#L332)在 Bus-Off 时取消待发请求。手工维护源清单时，两份驱动都要编入板端工程。

板端默认从上位机收取整机命令。无命令可完成校零并在待机等待。本地选源用 `Target.Drive_Cmd_Ovrd.enb`，整机使能用同一结构中的 `is_Enb`。本地转矩 `Trq_Target`（N·m）与机械转速 `Spd_Target`（r/min）独立保存，主控每 100 μs 按 `e_Src` 直接采样，无需额外提交。配置顺序、换源、心跳断联和故障恢复见[板端命令与通信](A08_Doc/Architecture.md#f28335-command)。两种来源均能在满足条件时启动功率输出。主机寄存器替身用于离线测试。

1. 准备 CCStudio IDE 21.1、TI C2000 CGT 22.6.1.LTS 和 C2000Ware 5.02.00.00。确保 CCS 的进程环境能找到 PowerShell 7.2 或以上版本的 `pwsh`。在 **CCStudio IDE Settings → General → Compilers** 确认编译器已被识别。
2. 在 **File → Import Projects** 选择 `A00_Products/DTP/F28335/CCS`，按 [TI 导入说明](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_getting-started.html#importing-a-ccstudio-ide-project) 保留工程原位置。若工作区仍打开 `Build/ccs` 下的旧同名工程，先将旧工程从工作区移除，保留磁盘文件。
3. 在 **Project Properties → General → Variables** 核对下表。选择 `PeDtpF28335 / RAM`，首次构建或切换 SDK 后执行 **Re-build Project(s)**。平时直接在 CCS 修改工程、保存并构建。
4. 普通构建自动检查代码段、PWM 与 CAN 两个 ISR 的调用路径、数学库及查找表、启动、外设和栈。控制台的 `RAM recorded` 表示新链接结果已登记，`RAM reused` 表示复用原映像和链接时间。可从仓库根目录运行 `pwsh -File ./A09_Tools/TestF28335Image.ps1` 只读复核。

RAM 工程在 `libc.a` 之前链接 TI FastRTS 整库 `rts2800_fpu32_fast_supplement_coff.lib`。CCS 使用 C2000Ware 的 `libraries/math/FPUfastRTS/c28/lib` 搜索路径。链接器按引用抽取成员，单精度除法、开方、指数、正弦和余弦来自 FastRTS，启动代码及其余未覆盖函数由标准 RTS 提供。PC、Simulink 和离线探针的数学库保持各自配置。

| 工程变量 | 默认来源 | 用途 |
|---|---|---|
| `PE_ROOT` | `${PROJECT_ROOT}/../../../..` | 从工程目录回到仓库根目录，定位产品、控制库和构建输出 |
| `C2000WARE_ROOT` | `${CCS_INSTALL_ROOT}/../../c2000/C2000Ware_5_02_00_00` | 从 CCS 安装位置找到 SDK，提供 F2833x 驱动、启动代码、头文件和 FastRTS 库 |
| `CG_TOOL_ROOT` | CCS 为所选编译器提供 | 定位编译器头文件及运行库 |

在 **CCStudio IDE Settings → General → Variables** 选择 **Show both user-defined and system variables** 可查看系统变量。若 SDK 与 CCS 分开安装，可在此定义指向 SDK 的目录变量，在工程属性中用它设置 `C2000WARE_ROOT`。同时核对链接源文件与编译器包含路径，参见 [TI 工程路径变量说明](https://software-dl.ti.com/ccs/esd/documents/ccs_portable-projects.html)。本机绝对路径不要提交到 Git。

### 核对 RAM 映像来源

正式构建固定使用 `Build/ccs/PeDtpF28335/RAM`。首次采用[构建入口](A09_Tools/F28335/Ram.mk)时会重编全部对象。核对 [PeDtpF28335 的构建脚本](A09_Tools/F28335/Build.ps1)生成的 `PeDtpF28335.build.json`，可查看 Git 提交、变更输入、各文件 SHA-256、编译与链接选项、工具版本、链接时间及 ISR 地址。Git 不可用时保留文件摘要，提交号标为 `unavailable`。

归档时将清单与同一轮的 `.out`、`.map`、`_linkInfo.xml` 放在一起。[检查脚本](A09_Tools/TestF28335Image.ps1)只在正式目录核对当前输入。正式目录缺清单、输入变更或产物摘要不符时，在 CCS 重新构建。其他目录按历史结果处理，缺清单时只能检查布局。旧版本仍按当前检查规则判定。

启动与板级接口缺失、地址越界、非法转移和 UT/IT 符号误入固件会阻断验收。内部计算符号消失标为 `REVIEW`，仍需核实内联、替代调用和角色分工，按批准范围修订对应检查。不要为了旧符号增加包装函数。传入编译器后加 `-Verbose` 可追踪跨输入节的转移，静态可达不等于实际执行。

```powershell
# 复核历史目录。传入对应的编译器目录可重新执行反汇编检查。
pwsh -File ./A09_Tools/TestF28335Image.ps1 -RamDir $archive -CompilerRoot $compiler

# 正式构建完成后运行工具回归。省略 -Make 可跳过隔离编译。
pwsh -File ./A07_Tests/Target/F28335/Test_RamImage.ps1 -CompilerRoot $compiler -Make $gmake
```

`$archive` 为历史目录，`$compiler` 为含 `bin/dis2000.exe` 的 CGT 目录，`$gmake` 为 CCS 的 `utils/bin/gmake.exe` 完整路径。工具回归只在临时副本中改动测试输入。

## 通过命令行访问 CCS

[ccs-debug](.agents/skills/ccs-debug/SKILL.md) 随仓库提供 [init.ps1](.agents/skills/ccs-debug/scripts/init.ps1) 和 [ccs.ps1](.agents/skills/ccs-debug/scripts/ccs.ps1)。两者可从 PowerShell 独立运行，使用 CCS 自带的 Node.js 和 TI MCP 代理，无需安装 Codex、系统级 Node.js 或 npm 包。PC 测试和 C28x 离线编译无需启动 CCS。

### CLI 按需调用（推荐）

1. 准备 Windows、PowerShell 7.2 或以上版本和带 TI MCP 代理的 CCStudio IDE。本项目在 CCS 21.1 上验证。
2. 用 CCS 打开仓库根目录，在 **Help → Get Started with AI** 中启用 **Enable CCStudio IDE ecosystem MCP servers**。保持工作区打开，详见 [TI 配置说明](https://software-dl.ti.com/ccs/esd/documents/users_guide_ccs_21.1.0/ccs_ai.html)。
3. 首次配置时在仓库根目录运行初始化脚本。它检查安装并保存本机路径，不启动代理或连接目标板。配置未变时重复运行不会改写文件。

```powershell
./.agents/skills/ccs-debug/scripts/init.ps1
```

之后按需查询。每条命令只启动对应的代理，结束时自动回收。以下查询不会连接目标板或打开串口。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
& $ccs project list       # CCS 工程列表
& $ccs debug sessions     # 已有调试会话
& $ccs serial list        # TI 串口列表
& $ccs sysconfig list     # 工作区的 SysConfig 文件
```

标准输出为 JSON。工程或会话返回 `[]` 表示查询成功、当前无条目。调用失败时脚本向标准错误输出原因并以非零状态退出。`-Verbose` 可显示安装位置的识别方式、代理进程号和耗时。默认超时 15 秒，可用 `-TimeoutSec` 调整。超时后 IDE 可能仍在执行已收到的操作，重试前先核对状态。

在已获准观测的暂停内核上，用 [observe.ps1](.agents/skills/pectrl-hw-debug/SKILL.md#已授权的在线观测) 的 `-Field` 指定多个标量，或用 `-AllFields` 读取完整清单。已加载匹配符号时，可[核实原实例并显式附加](.agents/skills/ccs-debug/references/jtag.md#保留现有调试会话)，用 [`-Mode named`](.agents/skills/pectrl-hw-debug/SKILL.md#直接按名读取静态变量) 通过 TI Scripting 直接按名读取。需要核对 F28335 原始存储字时，用 [`-Mode layout` 和 `-Mode memory`](.agents/skills/pectrl-hw-debug/SKILL.md#合并读取静态变量) 从指定的 `.out` 离线解析地址、合并 L6 RAM 区间再解码。`memory` 默认复用 [`debug batch`](.agents/skills/ccs-debug/references/jtag.md#复用调试代理)，也支持显式附加。

需要边读边决定下一组字段时，在同一 PowerShell 会话中用 [`open`、`-Client` 和 `close` 复用 TI Scripting 客户端](.agents/skills/pectrl-hw-debug/SKILL.md#复用-ti-scripting-客户端)。每次调用独立返回结果，最后在 `finally` 中关闭客户端。若只需按同一清单重复读取并一次取回所有结果，可直接用 `-Repeat`。

### 换电脑或使用多个 CCS 版本

安装位置的优先级为 `-CcsRoot`、环境变量 `CCS_ROOT`、Skill 的 `local/config.json`，最后从运行中的 CCS 和 Windows 安装记录自动匹配。脚本默认访问本 Skill 所在的项目根目录，与终端所在目录无关。可用 `-Workspace` 为本次调用指定其他已打开的工作区。

Git 跟踪脚本和 Skill 说明。Skill 内只忽略 `.agents/skills/ccs-debug/local/config.json`，其中只保存 `ccsRoot`。工作区端口由 CCS 写入仓库根目录下的 `.ccs-temp/`。换电脑后重新运行初始化脚本即可，无需复制这两处本机数据。

缺少本机配置时 CLI 仍可自动发现安装，查询本身不会写入配置。自动发现有歧义时，可指定包含 `ccs` 子目录的安装根目录或 `ccs` 子目录本身。

```powershell
# 只检查，不写入本机配置
./.agents/skills/ccs-debug/scripts/init.ps1 -CheckOnly

# 保存指定的安装位置
./.agents/skills/ccs-debug/scripts/init.ps1 -CcsRoot (Read-Host 'CCS 安装根目录')
```

### 查询工具和传参

先用 `tools` 核对工具及参数，再用 `call` 执行指定操作。部分工具会修改工程或控制硬件。

```powershell
$ccs = './.agents/skills/ccs-debug/scripts/ccs.ps1'
& $ccs debug tools
& $ccs project tools getProjectDescriptors
& $ccs project call getProjectDescriptors -Json '{"properties":["name","activeBuildConfiguration"]}'
```

### 在 Codex 中使用 CCS MCP（可选）

跨阶段任务可用 [`$pectrl-dev`](.agents/skills/pectrl-dev/SKILL.md) 选择步骤、核对结果并从中断处继续。例如，“只读检查 PI 接口和 PC 工程归属，判断现有产物能否证明本次改动已验证”。主控按需使用下列 Skill，单项任务也可直接指定对应入口。

项目级 [`$pectrl-env`](.agents/skills/pectrl-env/SKILL.md) 默认只读检查开发环境。MATLAB 会话不可用时自动转用批处理查询。要求用 `setup` 配置本机时，Skill 会匹配 C28x 编译器、补齐当前用户缺失的 `C2000_CGT_ROOT`，并按需配置 CCS 工程路径变量。

用 [`$pectrl-edit`](.agents/skills/pectrl-edit/SKILL.md) 审阅或修改 C 接口、控制实现、产品参数和模型映射。例如，审阅通用 PI 接口时，可同时核对 C 调用方、Simulink C Caller 端口和多实例测试。只读审阅不会生成模型或触发构建。

用 [`$pectrl-project`](.agents/skills/pectrl-project/SKILL.md) 核对 PC、Simulink 主机和 CCS 工程。默认只读检查源文件归属、已有配置和模型依赖。例如，新增 C 文件后可指定目标和文件名，检查是否漏编。仅要求生成工程时，使用 `configure`，编译与测试由各目标的构建入口执行。

用 [`$pectrl-build`](.agents/skills/pectrl-build/SKILL.md) 编译 PC 程序和 Simulink 主机依赖、运行 PC 回归、编译 C28x 对象或链接离线探针。也可检查已有产物、预检 CCS 构建条件和跟踪 RAM 构建任务。检查历史结果时使用 `check`，不会触发编译或下载。

用 [`$pectrl-mbd-debug`](.agents/skills/pectrl-mbd-debug/SKILL.md) 只读检查已有仿真记录、用相同输入做 PC 回放、复现双三相单工况或运行 `TestPeDrive()` 完整回归。可按 `EVENT` 查看首个差异及相邻拍的四轴 PI、虚拟采集与 PWM 许可。整个过程无需连接目标板。

用 [`$pectrl-hw-debug`](.agents/skills/pectrl-hw-debug/SKILL.md) 规划板端调试，离线分析校零、旋变和跳闸记录，按共同触发点对齐示波器波形。获准在线观测时，先核实固件和符号，再通过现有 CCS 会话读取指定变量。当前 F28335 RAM 示例和离线链接探针均禁止下载到设备。

[项目级 ccs-debug Skill](.agents/skills/ccs-debug/SKILL.md) 让 Codex 根据任务调用同一套 CLI。可直接说“查看当前 CCS 工程和活动调试会话”，也可用 `$ccs-debug` 显式指定。无需在 Codex 的用户级或项目级配置中注册 CCS 服务。加载 Skill 本身不会启动代理。

排查 XDS100v3、查看 CCS 窗口日志或按授权只连接 C28xx 时，见 [Project-less Debug 与 JTAG 排障](.agents/skills/ccs-debug/references/jtag.md)。启动会话后还要核对内核状态。免复位连接需分别核对调试器选项与 GEL 回调。

## 许可证

[Apache License 2.0](LICENSE)
