/* SPDX-License-Identifier: Apache-2.0 */
#ifndef F28335_DRV_H
#define F28335_DRV_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { PE_RDC_OK, PE_RDC_STALE, PE_RDC_TIMEOUT, PE_RDC_OVERRUN } Enum_RDC_Status;
/* AD2S1210 正常模式帧尾。D7..D0 高有效，见 Rev. B 表 26。 */
enum {
    PE_RDC_PARITY = 0x01, PE_RDC_PHASE = 0x02, PE_RDC_RATE = 0x04, PE_RDC_LOT = 0x08,
    PE_RDC_DOS_MISMATCH = 0x10, PE_RDC_DOS_RANGE = 0x20, PE_RDC_LOS = 0x40, PE_RDC_CLIP = 0x80
};
typedef struct {
    uint32_t IRQ_Time; /* μs */               /* Timer 2 入口实测值，与名义采样时基分开 */
    uint16_t ADC[12];              /* ADCRESULT0..11，去掉低四位 */
    uint16_t Pos_Word;        /* 24 位帧的前 16 位 */
    uint16_t RDC_Flt;            /* 帧尾 8 位，仅在 PE_RDC_OK 时有效 */
    Enum_RDC_Status e_Pos_Status;
    uint16_t Trip_Phs_Mask;          /* 六个 OST 锁存位，顺序 A B C U V W */
    bool is_ADC_Ready, is_PWM_Inhibited;     /* 仅确认 MCU 内部禁止状态 */
} Struct_F28335_Raw;

/* 两次接收各 12 位，先取位置字，再取低八位故障。 */
static inline void F28335_RDC_Decode(Struct_F28335_Raw *Raw, uint16_t High, uint16_t Low)
{
    Raw->Pos_Word = (uint16_t)((High << 4) | ((Low & 0x0fffU) >> 8));
    Raw->RDC_Flt = Low & 0xffU;
}

/* 只在 TBCLKSYNC=0、全局中断关闭时初始化。 */
bool F28335_Drv_Init(uint16_t Top);
void F28335_Drv_Acquire(Struct_F28335_Raw *Raw);
uint16_t F28335_TZ_Read(void);
void F28335_ePWM_Inhibit(void);
/* 六相计数由 ISR 独占。调用后立即检查 OST，跳闸时整组禁止。 */
void ePWM_Cmp_Write(const uint16_t Cmp[6]);

#endif
