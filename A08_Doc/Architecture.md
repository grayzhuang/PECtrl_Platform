# 控制链路与验证基准

本页的两组单回路基准继续使用 `pe_tick`。新增的[双三相整机示例](DualThreePhase.md)有独立的调度入口。两条链只共享算法和接口定义，各自保存可写状态。

## 每拍调用关系

[产品入口](../A00_Products/PC/pe_demo.c) 配置周期、控制增益和被控对象。[pe_tick](../A05_RTE/pe_rte.c) 每拍读取一次输入快照，调用应用层，再提交一次输出。PC 示例随后更新对象，下一拍读取更新后的反馈。

| 路径 | 职责 | 移植时的处理 |
|---|---|---|
| `A00_Products` | 装配具体产品和参数 | 每个目标自行确定任务周期、采样时刻及输出生效时刻 |
| `A01_BSW` | 提供板级输入输出 | 当前仅有内存实现，移植时替换 PC 驱动 |
| `A02_ASW` | 管理使能、故障与复位，调用控制算法 | 单回路参考、双三相整机和电流、速度单元 |
| `A03_ControlLib` | 执行 PI、滤波、诊断、转矩换算、坐标变换与调制 | 由 PC、嵌入式应用或 Simulink 适配器调用 |
| `A04_Interface` | 定义快照、输出和板级接口 | 明确单位、有效性和时序约定 |
| `A05_RTE` | 协调一次读取、计算和写入 | 外部调度器决定何时调用 |
| `A06_Simulation` | 提供 PC 被控对象、Simulink 导入和波形工具 | 可独立更换对象 |
| `A07_Tests` | 检查数值、状态和多实例行为 | 与产品闭环自检一起由 CTest 执行 |
| `A09_Tools` | 构建 PC 示例、导出电机快照、编译 C28x 对象和可选链接探针 | 本机安装目录由调用者提供 |

双三相 PC 和板端每拍调用一次 [pe_rte_fast_step](../A05_RTE/pe_drive_rte.c)。固定模型 [PeDualHarness](../A06_Simulation/Simulink/PeDualHarness.slx) 把同一拍拆为虚拟 BSW 读入、RTE 准备、ASW 计算、RTE 提交和虚拟 BSW 交付。两种入口共用状态判据与底层 C 函数，每个控制实例只选择一种调度路径。[控制器分层与测点](DualThreePhase.md#sim-controller) 说明了各阶段的调用条件。

## 离散控制器

用 $k$ 表示采样序号，$T_s$ 为采样周期（s），$r$ 和 $y$ 分别为同量纲的给定与反馈。$e$ 是误差，$z$ 是积分状态，$v$ 是限幅前的控制量，$u$ 是输出。$z$、$v$ 和 $u$ 的单位相同。

$$
\begin{aligned}
e[k] &= r[k] - y[k] \\
v[k] &= K_p e[k] + z[k] \\
u[k] &= \min(u_{\max},\max(u_{\min},v[k])) .
\end{aligned}
$$

[pe_pi_step](../A03_ControlLib/pe_pi.c) 先输出，再用 $K_i T_s e[k]$ 更新积分。正增量最多用到上限的剩余空间，负增量最多用到下限的剩余空间。饱和后，继续加深饱和的积分方向被冻结，反向积分仍然允许。每个实例保存独立的 `integral`，首次调用时置零。

C Caller 的输入顺序为 `error`、`kp`、`ki_ts`、`lower`、`upper`、`integral`，均为单精度。`ki_ts` 只乘一次采样周期。三个输出依次为 `valid`（uint16）、`command` 和 `next_integral`（均为 single）。C 调用方必须传入两个有效且不同的输出地址。参数或数值无效时，返回值为 0，合规的输出地址会收到零。

[应用层](../A02_ASW/pe_loop.c) 在跳闸、采样无效或计算异常时锁存故障，清除积分并输出零。解除锁存需要采样有效、给定和反馈有限、跳闸撤销、使能关闭且复位请求有效。随后重新使能才会运行。PC 的零指令只表示演示状态，板级安全输出、硬件保护和恢复联锁需要在具体产品上独立设计与验证。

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

这里的 `product` 是宿主预先定义的目标，`PE_PLATFORM_ROOT` 指向平台源码目录。复用整条调度链时，产品还需链接 `pe_rte` 并实现 `pe_board_read`、`pe_board_write`。私有 MATLAB 工程应将缓存和代码生成路径指向自己的构建目录。公共仓库仅提交可独立运行的示例及其源码。
