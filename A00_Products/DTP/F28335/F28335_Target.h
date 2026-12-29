/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Target.h
 * @brief F28335 原始采集、ADC 校零和整机 PWM 调度接口。
 */

#ifndef F28335_TARGET_H
#define F28335_TARGET_H

#include "Drive_RTE.h"
#include "DTP_Com.h"
#include "Drivers/F28335/F28335_Drv.h"

/* 30 MHz 输入，PLL 倍频 10、分频 2。ePWM1 不再分频。 */
#define PE_SYSCLK_MHZ 150UL
#define PE_ZERO_SETTLE_US 120000UL
#define PE_ZERO_SAMPLES 1000U
#define PE_STARTUP_LIMIT_US 150000UL

enum {
    PE_ZERO_INPUT = 1, PE_ZERO_MOVING = 2, PE_ZERO_RANGE = 4, PE_ZERO_SPREAD = 8,
    PE_ZERO_EXPIRED = 16, PE_ZERO_INTERRUPTED = 32
};
typedef struct {
    /* 电压单位 V，通道依次为 A、B、C、U、V、W、Idc1、Idc2。 */
    float Offs[8], Sum_Delta[8], Low[8], High[8], Cand[8];
    uint16_t Cnt, Anchor, Bad_Ch_Mask, Reason; /* 样本数、起始机械位置码、异常通道位图及 PE_ZERO_* 原因组合。 */
    bool is_Pending, is_Ready; /* 待出口复核的候选与已提交的工作零点分别标记。 */
} Struct_ADC_Zero;

typedef struct {
    Struct_ADC_Setup Active;
    Struct_ADC_Data Frame; /* 与 In.ADC 同帧，只读至下次采集 */
    Struct_ADC_Quality First; /* 与 First_Data 一并冻结首次 ADC 异常，is_Recorded 为真后有效。 */
    Struct_ADC_Data First_Data;
    bool is_Recorded;
} Struct_Target_ADC;
extern const Struct_ADC_Board F28335_ADC_Board;

/* 低八位保留 AD2S1210 原码，高位为链路和运动诊断。 */
enum {
    PE_RDC_OLD = 0x100, PE_RDC_LATE = 0x200, PE_RDC_OVERFLOW = 0x400,
    PE_RDC_JUMP = 0x1000
};
typedef struct {
    /* 当前原因、累计原因、最近合格码和最近失败的原始字与原因。 */
    uint16_t Flt, Latched, Last_Good, Bad_Word, Bad_Reason;
    int16_t Delta, Bad_Delta; /* 当前及最近失败的有向机械码差。 */
    /* 最近失败事件和中断时刻（μs）、累计与连续失败数、各设备故障位计数。 */
    uint32_t Bad_Evt, Bad_Time, Failed, Consecutive, Device_Cnt[8];
    bool is_History; /* 可用 Last_Good 检查下一次步进，异常后清除。 */
} Struct_RDC_Diag;

/* 仅调试构建及其寄存器替身接入 RAM 编辑区。所有读取 Target 的编译单元须一致。 */
#ifndef PE_CCS_TUNE
#define PE_CCS_TUNE 0
#endif
#if PE_CCS_TUNE
typedef struct {
    Struct_Axes Cur_Kp, Cur_Ki; /* MD、MQ、DD、DQ，V/A 和 V/(A·s) */
    float Spd_Kp, Spd_Ki, Spd_Rate, Rs; /* N·m/(r/min)、每秒积分、(r/min)/s、Ω */
} Struct_Param_Tune_Value;
typedef struct {
    Struct_Param_Tune_Value Edit;
    uint32_t Base_Ver, Req_ID;
    uint16_t Field_Mask, Action;
    uint16_t Submit; /* 最后写 1，待软件清零。2 只撤销尚未采用的在线 PI。 */
} Struct_Param_Tune_Req;
typedef struct {
    uint32_t Req_ID, Active_Ver, Applied_Evt;
    Enum_Param_Calib_Status Status;
    Enum_Tune_Reason Reason;
} Struct_Param_Tune_Ack;
typedef struct {
    Struct_Param_Tune_Req Req;
    Struct_Param_Tune_Ack Ack;
} Struct_Param_Tune;
#endif

typedef struct {
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_In In;
    Struct_DTP_Com Com;
    volatile Struct_Drive_Cmd_Ovrd Drive_Cmd_Ovrd;
#if PE_CCS_TUNE
    volatile Struct_Param_Tune Param_Tune;
#endif
    uint32_t Nominal_Time, Samples; /* 名义控制时刻（μs）和实际取到 ADC 帧的次数。 */
    uint32_t ADC_Misses, SPI_Err;
    Struct_ADC_Zero Zero;
    Struct_Target_ADC ADC;
    bool is_Clk_Started;
    Struct_RDC_Diag RDC;
    uint16_t Trip_Phs_Mask;
    float Dc_Cur[2];            /* A，仅供观测 */
    uint16_t Dc_Cur_Valid_Mask; /* 低两位对应两路直流电流，未置位时忽略对应观测值。 */
    uint16_t TBPRD; /* 上下计数载波的半周期计数上限。 */
    volatile bool is_Busy;
    volatile Enum_Status e_Status;
    volatile uint32_t Entries, Completed, Reentries; /* 入口总数（含重入）、返回 PE_OK 的次数和重入拒绝次数。 */
} Struct_F28335_Target;

#if PE_CCS_TUNE
/**
 * @brief 后台接收 CCS 编辑区的最后提交标志，按请求号异步返回结果。
 *
 * @param[in,out] Target 初始化成功的调试目标
 * @pre 单个编辑者，Submit 非零期间不得改写载荷。只允许请求撤销在线 PI。
 * @post 发布完整终态回执后才清零 Submit。未提交时不读取编辑载荷。
 */
void F28335_Param_Tune_Step(Struct_F28335_Target *Target);
#endif

/**
 * @brief 创建独立的采集、通信与调度实例。
 *
 * @param[out]  Target  目标实例的独立存储区
 * @param[in]   Cfg     产品原始配置
 *
 * @retval PE_OK       目标实例已建立。
 * @retval PE_INVALID  存储区、配置或周期计数无效。
 *
 * @pre 初始化时独占实例，运行时由同一个不可重入的 PWM 事件源调度。
 * @post 成功后软件禁止 PWM，等待首帧。载波寄存器由驱动层另行初始化。
 *       失败时已写入的实例不可继续调度，须重新初始化。
 */
Enum_Status F28335_Target_Init(Struct_F28335_Target *Target, const Struct_Drive_Cfg *Cfg);

/**
 * @brief 在首次启动或停机待机时切换 ADC 工作组。
 *
 * @param[in,out]  Target               本实例的板级采集、通信与控制上下文
 * @param[in]      Cfg                  零码、增益与两者的来源选择
 * @param[in]      Base                 当前 ADC 配置版本
 * @param[in]      Now                  当前时刻，μs
 * @param[in]      is_Triggers_Stopped  已停止采样触发并排空旧转换
 * @param[in]      is_PWM_Inhibited     已确认 PWM 处于禁止状态
 *
 * @retval PE_OK        新工作组已绑定。
 * @retval PE_REJECTED  停机、独占、故障、标定或版本条件不满足。
 * @retval PE_INVALID   实例或换算参数无效。
 *
 * @pre 调用方独占目标，停止触发、排空旧转换并确认 PWM 已禁止。Now 与采集时基同源。
 * @post 成功后从新首帧重新校零，保留控制参数、事件计数和首因。拒绝或失败不替换工作组。
 */
Enum_Status F28335_ADC_Cfg_Apply(Struct_F28335_Target *Target, const Struct_ADC_Cfg *Cfg, uint32_t Base,
                                 uint32_t Now, bool is_Triggers_Stopped, bool is_PWM_Inhibited);

/**
 * @brief 使用外部工程量快照派发一次 PWM 事件。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Now     当前时刻，μs
 * @param[in]      Frame   外部工程量快照，NULL 表示缺帧
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   重入、首帧故障或执行窗口不合格。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @pre Now 从开放触发前的零点起计。快照在调用期间保持只读。
 * @note 调度器分配事件号，快照提供独立采样号。Frame 为 NULL 时按缺帧路径处理。
 *       重入会消耗事件号并增加 Reentries，外层快照和执行状态保持不变。
 */
Enum_Status F28335_Target_PWM_Step(Struct_F28335_Target *Target, uint32_t Now, const Struct_Drive_In *Frame);

/**
 * @brief 从板级原码和当前命令源执行一次 PWM 调度。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Raw     板级原码帧及采集状态
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   重入、首帧故障或执行窗口不合格。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @pre PWM 中断已完成采集，由同一中断独占目标及本拍原码。
 * @post 产生软件请求。调用方按许可处理输出后，须读取出口跳闸并执行一次 F28335_Target_Finish。
 * @see F28335_Drv_Acquire, F28335_Target_Finish
 */
Enum_Status F28335_Target_IO_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw);
#if defined(PE_VIRTUAL_IO)
#if defined(__TMS320C28XX__) || defined(__TI_COMPILER_VERSION__)
#error Virtual drive commands are restricted to the PC simulation
#endif
/**
 * @brief 在主机原码路径注入命令并复用板级调度。
 *
 * @param[in,out]  Target     本实例的板级采集、通信与控制上下文
 * @param[in]      Raw        板级原码帧及采集状态
 * @param[in]      Drive_Cmd  仿真注入的使能、模式和目标值
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   重入、首帧故障或执行窗口不合格。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @pre 仅限 PE_VIRTUAL_IO 主机构建。时标、采样和校零依据来自 Raw。
 * @note 主机调用方同样执行出口跳闸复核。
 * @see F28335_Target_Finish
 */
Enum_Status F28335_Target_Virtual_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw,
                                       const Struct_Drive_Cmd *Drive_Cmd);
#endif
/**
 * @brief 先复核出口跳闸，再按运行状态提交在线 PI 或校零候选。
 *
 * @param[in,out]  Target         本实例的板级采集、通信与控制上下文
 * @param[in]      Trip_Phs_Mask  出口重新读取的 OST 掩码，低六位依次为 ABCUVW
 *
 * @pre 每个工程量或原码调度事件在输出处理后调用一次，传入本次出口重新读取的六相跳闸掩码。
 * @post 新跳闸撤权并拒绝在途就绪候选。合格运行拍迁移 PI，当前请求保留计算版。校零须处于校零态且输出禁止。
 * @warning 此处处理软件状态，硬件锁存和强制禁止由板级路径独立处理。
 */
void F28335_Target_Finish(Struct_F28335_Target *Target, uint16_t Trip_Phs_Mask);

#endif
