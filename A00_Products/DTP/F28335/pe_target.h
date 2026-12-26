/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_TARGET_H
#define PE_TARGET_H

#include "pe_drive_rte.h"
#include "Drivers/F28335/pe_f28335.h"

/* 30 MHz 输入，PLL 倍频 10、分频 2。ePWM1 不再分频。 */
#define PE_SYSCLK_MHZ 150UL
#define PE_ZERO_SETTLE_US 120000UL
#define PE_ZERO_SAMPLES 1000U
#define PE_STARTUP_LIMIT_US 150000UL
#define PE_ISR_WINDOW 100U

enum {
    PE_ZERO_INPUT = 1, PE_ZERO_MOVING = 2, PE_ZERO_RANGE = 4, PE_ZERO_SPREAD = 8,
    PE_ZERO_EXPIRED = 16, PE_ZERO_INTERRUPTED = 32
};
typedef struct {
    /* 电压单位 V，通道依次为 A、B、C、U、V、W、Idc1、Idc2。 */
    float offset[8], sum_delta[8], low[8], high[8], candidate[8];
    uint16_t count, anchor, bad_channels, reason;
    bool pending, ready;
} PeZero;

typedef struct {
    PeAdcSetup active;
    PeAdcData frame; /* 与 input.adc 同帧，只读至下次采集 */
    PeAdcQuality first;
    PeAdcData first_data;
    bool recorded;
} PeTargetAdc;
extern const PeAdcBoard pe_f28335_adc_board;

/* 低八位保留 AD2S1210 原码，高位为链路和运动诊断。 */
enum {
    PE_RDC_OLD = 0x100, PE_RDC_LATE = 0x200, PE_RDC_OVERFLOW = 0x400,
    PE_RDC_GAP = 0x800, PE_RDC_JUMP = 0x1000
};
typedef struct {
    uint16_t fault, latched, last_good, bad_word, bad_reason;
    int16_t delta, bad_delta;
    uint32_t bad_event, bad_us, failed, consecutive, device_count[8];
    bool history;
} PeRdcDiag;

typedef struct {
    uint32_t last_us, min_us, max_us, peak_event, measured, invalid;
    uint32_t sum_us, peak_us, window_peak_us, windows;
    uint16_t count;
    float mean_us, load_percent;
} PeIsrStats;

typedef struct {
    PeDriveRte rte;
    PeDriveOutput output;
    PeDriveInput input;
    PeShadowWrite write;
    uint32_t nominal_us, last_irq_us, samples;
    uint32_t adc_misses, spi_errors;
    PeZero zero;
    PeTargetAdc adc;
    bool clock_started;
    PeRdcDiag rdc;
    PeIsrStats isr;
    uint16_t trip_phases;
    float dc_current[2];            /* A，仅供观测 */
    uint16_t dc_current_valid;
    uint16_t tbprd;
    volatile bool busy;
    volatile PeStatus status;
    volatile uint32_t entries, completed, reentries, overruns;
} PeTarget;

/* 仅用于禁止输出的 RAM 工程。每个实例由一个非嵌套的中断源拥有。 */
PeStatus pe_target_init(PeTarget *target, const PeDriveConfig *config);
/* 独占停机入口。调用方须停触发、排空旧转换并确认禁止。成功后从新首帧重新校零。
 * base 为当前 ADC 配置版，now_us 与采集时基相同，旧控制参数和事件号保留。 */
PeStatus pe_target_adc_configure(PeTarget *target, const PeAdcConfig *config, uint32_t base,
                                 uint32_t now_us, bool triggers_stopped, bool inhibited);
/* now_us 从开放触发前的零点起计。调度器给出事件号，快照携带独立采样号。
 * NULL 表示无帧。PE_OK 只代表完成控制调用，仍需检查故障与受理状态。 */
PeStatus pe_target_pwm_step(PeTarget *target, uint32_t now_us, const PeDriveInput *frame);
PeStatus pe_target_io_step(PeTarget *target, const PeF28335Raw *raw);
#if defined(PE_VIRTUAL_IO)
#if defined(__TMS320C28XX__) || defined(__TI_COMPILER_VERSION__)
#error Virtual drive commands are restricted to the PC simulation
#endif
/* 仅主机编译。虚拟负载只提供命令，测量、校零与时钟全部取自原始帧。 */
PeStatus pe_target_virtual_step(PeTarget *target, const PeF28335Raw *raw, const PeDriveCommand *cmd);
#endif
/* 两次 Timer 2 读数均按递减计数传入。返回超期或计时无效。 */
bool pe_target_record_isr(PeTarget *target, uint32_t begin, uint32_t end);
/* 每次 IO 调度后复核一次，校零候选组只能在此处生效。 */
void pe_target_finish(PeTarget *target, uint16_t trip_phases, bool overrun);

#endif
