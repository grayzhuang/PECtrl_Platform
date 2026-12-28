/* SPDX-License-Identifier: Apache-2.0 */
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
    uint16_t Cnt, Anchor, Bad_Ch_Mask, Reason;
    bool is_Pending, is_Ready;
} Struct_ADC_Zero;

typedef struct {
    Struct_ADC_Setup Active;
    Struct_ADC_Data Frame; /* 与 In.ADC 同帧，只读至下次采集 */
    Struct_ADC_Quality First;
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
    uint16_t Flt, Latched, Last_Good, Bad_Word, Bad_Reason;
    int16_t Delta, Bad_Delta;
    uint32_t Bad_Evt, Bad_Time, Failed, Consecutive, Device_Cnt[8];
    bool is_History;
} Struct_RDC_Diag;

typedef struct {
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_In In;
    Struct_DTP_Com Com;
    volatile Struct_Drive_Cmd_Ovrd Drive_Cmd_Ovrd;
    uint32_t Nominal_Time, Samples;
    uint32_t ADC_Misses, SPI_Err;
    Struct_ADC_Zero Zero;
    Struct_Target_ADC ADC;
    bool is_Clk_Started;
    Struct_RDC_Diag RDC;
    uint16_t Trip_Phs_Mask;
    float Dc_Cur[2];            /* A，仅供观测 */
    uint16_t Dc_Cur_Valid_Mask;
    uint16_t TBPRD;
    volatile bool is_Busy;
    volatile Enum_Status e_Status;
    volatile uint32_t Entries, Completed, Reentries;
} Struct_F28335_Target;

/* 每个实例由一个非嵌套的中断源拥有。 */
Enum_Status F28335_Target_Init(Struct_F28335_Target *Target, const Struct_Drive_Cfg *Cfg);
/* 独占停机入口。调用方须停触发、排空旧转换并确认禁止。成功后从新首帧重新校零。
 * Base 为当前 ADC 配置版，Now 与采集时基相同，旧控制参数和事件号保留。 */
Enum_Status F28335_ADC_Cfg_Apply(Struct_F28335_Target *Target, const Struct_ADC_Cfg *Cfg, uint32_t Base,
                                 uint32_t Now, bool is_Triggers_Stopped, bool is_PWM_Inhibited);
/* Now 从开放触发前的零点起计。调度器给出事件号，快照携带独立采样号。
 * NULL 表示无帧。PE_OK 只代表完成控制调用，输出许可由本拍软件禁止命令决定。 */
Enum_Status F28335_Target_PWM_Step(Struct_F28335_Target *Target, uint32_t Now, const Struct_Drive_In *Frame);
Enum_Status F28335_Target_IO_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw);
#if defined(PE_VIRTUAL_IO)
#if defined(__TMS320C28XX__) || defined(__TI_COMPILER_VERSION__)
#error Virtual drive commands are restricted to the PC simulation
#endif
/* 仅主机编译。虚拟负载只提供命令，测量、校零与时钟全部取自原始帧。 */
Enum_Status F28335_Target_Virtual_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw,
                                       const Struct_Drive_Cmd *Drive_Cmd);
#endif
/* 每次 IO 调度后复核一次，校零候选组只能在此处生效。 */
void F28335_Target_Finish(Struct_F28335_Target *Target, uint16_t Trip_Phs_Mask);

#endif
