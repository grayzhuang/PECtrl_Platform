/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_F28335_H
#define PE_F28335_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { PE_RDC_OK, PE_RDC_STALE, PE_RDC_TIMEOUT, PE_RDC_OVERRUN } PeRdcStatus;
/* AD2S1210 正常模式帧尾。D7..D0 高有效，见 Rev. B 表 26。 */
enum {
    PE_RDC_PARITY = 0x01, PE_RDC_PHASE = 0x02, PE_RDC_RATE = 0x04, PE_RDC_LOT = 0x08,
    PE_RDC_DOS_MISMATCH = 0x10, PE_RDC_DOS_RANGE = 0x20, PE_RDC_LOS = 0x40, PE_RDC_CLIP = 0x80
};
typedef struct {
    uint32_t irq_us;               /* Timer 2 入口实测值，与名义采样时基分开 */
    uint16_t adc[12];              /* ADCRESULT0..11，去掉低四位 */
    uint16_t position_word;        /* 24 位帧的前 16 位 */
    uint16_t rdc_fault;            /* 帧尾 8 位，仅在 PE_RDC_OK 时有效 */
    PeRdcStatus position_status;
    uint16_t trip_phases;          /* 六个 OST 锁存位，顺序 A B C U V W */
    bool adc_ready, inhibited;     /* 仅确认 MCU 内部禁止状态 */
} PeF28335Raw;

/* 两次接收各 12 位，先取位置字，再取低八位故障。 */
static inline void pe_f28335_decode_position(PeF28335Raw *raw, uint16_t high, uint16_t low)
{
    raw->position_word = (uint16_t)((high << 4) | ((low & 0x0fffU) >> 8));
    raw->rdc_fault = low & 0xffU;
}

/* 只在 TBCLKSYNC=0、全局中断关闭时初始化。 */
bool pe_f28335_init(uint16_t top);
void pe_f28335_acquire(PeF28335Raw *raw);
uint16_t pe_f28335_trips(void);
void pe_f28335_inhibit(void);
/* 只写内部影子寄存器。返回故障位，written 记录实际写过的相。 */
uint32_t pe_f28335_write(const uint16_t compare[6], uint16_t *written);

#endif
