/* SPDX-License-Identifier: Apache-2.0 */
#include "DSP28x_Project.h"
#include "F28335_Drv.h"
#include "Drive_IO.h"

static volatile struct EPWM_REGS *const pwm[6] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};

/* 当前装配仅选择两桥 VFO。TZSEL 的 OSHT1、OSHT4 见 SPRUI07 表 3-38。 */
enum { ABC_VFO_OST = 1U << 8, UVW_VFO_OST = 1U << 11 };

static uint32_t timer_us(void)
{
    return UINT32_MAX - CpuTimer2Regs.TIM.all;
}

static void init_adc(void)
{
    /* 保留出厂修调。外部 2.048 V 参考须先于带隙上电选择，见 SPRUI07 第 7 章。 */
    AdcRegs.ADCTRL3.all = 0;
    EALLOW;
    ADC_cal();
    AdcRegs.ADCREFSEL.bit.REF_SEL = 1;
    EDIS;
    AdcRegs.ADCTRL3.all = 0x00e0U;
    DELAY_US(5000L);
    AdcRegs.ADCTRL1.all = 0;
    AdcRegs.ADCTRL2.all = 0;
    AdcRegs.ADCTRL1.bit.CPS = 1;
    AdcRegs.ADCTRL3.bit.ADCCLKPS = 3;
    AdcRegs.ADCTRL1.bit.ACQ_PS = 4;
    AdcRegs.ADCTRL3.bit.SMODE_SEL = 1;
    AdcRegs.ADCTRL1.bit.SEQ_CASC = 1;
    AdcRegs.ADCMAXCONV.all = 5;
    /* 按改线后的 A/B 同步对采样。3: Ib/Ia，1: Iu/Iv，2: Ic/Iw，
     * 0: Vdc1/Idc1，4: Idc2/Vdc2，7: 地/参考。 */
    AdcRegs.ADCCHSELSEQ1.all = 0x0213U;
    AdcRegs.ADCCHSELSEQ2.all = 0x0074U;
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
}

static bool read_adc(uint16_t a[12])
{
    /* 只尝试取本轮结果。尚未完成时保留转换及标志。 */
    if (!EPwm1Regs.ETFLG.bit.SOCA) return false;
    const union ADCST_REG state = AdcRegs.ADCST;
    if (!state.bit.INT_SEQ1 || state.bit.SEQ1_BSY) return false;
    a[0] = AdcRegs.ADCRESULT0 >> 4;
    a[1] = AdcRegs.ADCRESULT1 >> 4;
    a[2] = AdcRegs.ADCRESULT2 >> 4;
    a[3] = AdcRegs.ADCRESULT3 >> 4;
    a[4] = AdcRegs.ADCRESULT4 >> 4;
    a[5] = AdcRegs.ADCRESULT5 >> 4;
    a[6] = AdcRegs.ADCRESULT6 >> 4;
    a[7] = AdcRegs.ADCRESULT7 >> 4;
    a[8] = AdcRegs.ADCRESULT8 >> 4;
    a[9] = AdcRegs.ADCRESULT9 >> 4;
    a[10] = AdcRegs.ADCRESULT10 >> 4;
    a[11] = AdcRegs.ADCRESULT11 >> 4;
    return true;
}

static void init_spi(void)
{
    /* 同一帧发送两个 12 位字符，MSB 先行。上升沿移出、下降沿采入。 */
    SpiaRegs.SPICCR.all = 0;
    SpiaRegs.SPICCR.bit.SPICHAR = 11;
    SpiaRegs.SPICTL.all = 0;
    SpiaRegs.SPICTL.bit.MASTER_SLAVE = 1;
    SpiaRegs.SPICTL.bit.TALK = 1;
    SpiaRegs.SPIFFTX.bit.SPIFFENA = 0;
    SpiaRegs.SPIBRR = 17; /* LSPCLK 37.5 MHz，串行时钟约 2.083 MHz */
    SpiaRegs.SPICCR.bit.SPISWRESET = 1;
}

static void latch_position(void)
{
    /* GPIO48/49 保持位置模式。保留 SAMPLE 到选通的完整延时。 */
    GpioDataRegs.GPBCLEAR.bit.GPIO58 = 1;
    DELAY_US(2L);
}

static uint32_t start_position(void)
{
    const uint32_t start = timer_us();
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;
    SpiaRegs.SPITXBUF = 0xfff0U;
    return start;
}

static PeRdcStatus receive_position(PeF28335Raw *raw, uint32_t start)
{
    uint16_t high = 0;
    bool second = false;
    /* 两字与重叠取数共享 20 µs，512 轮上限覆盖计时器停转。 */
    for (uint16_t i = 0; i < 512U && timer_us() - start < 20U; ++i) {
        const union SPISTS_REG state = SpiaRegs.SPISTS;
        if (state.bit.OVERRUN_FLAG) return PE_RDC_OVERRUN;
        if (!state.bit.INT_FLAG) continue;
        const uint16_t data = SpiaRegs.SPIRXBUF;
        if (second) {
            pe_f28335_decode_position(raw, high, data);
            return PE_RDC_OK;
        }
        high = data;
        second = true;
        SpiaRegs.SPITXBUF = 0xfff0U;
    }
    return PE_RDC_TIMEOUT;
}

static void init_pins(void)
{
    EALLOW;
    /* RAM 离线工程隔离 GPIO0..11，不把内部 ePWM 信号引到功率级。 */
    GpioCtrlRegs.GPADIR.all &= ~0x00000fffUL;
    GpioCtrlRegs.GPAMUX1.all &= ~0x00ffffffUL;
    /* 两路过热电路未焊接，显式恢复为 GPIO 输入，不将其当作温度正常反馈。 */
    GpioCtrlRegs.GPADIR.bit.GPIO13 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO16 = 0;
    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 0;
    GpioCtrlRegs.GPAMUX2.bit.GPIO16 = 0;
    GpioCtrlRegs.GPAQSEL1.bit.GPIO12 = 3;
    GpioCtrlRegs.GPAQSEL1.bit.GPIO15 = 3;
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 1; /* TZ1，ABC VFO */
    GpioCtrlRegs.GPAMUX1.bit.GPIO15 = 1; /* TZ4，UVW VFO */
    GpioDataRegs.GPBCLEAR.bit.GPIO48 = 1;
    GpioDataRegs.GPBCLEAR.bit.GPIO49 = 1;
    GpioDataRegs.GPBSET.bit.GPIO57 = 1;
    GpioDataRegs.GPBSET.bit.GPIO58 = 1;
    /* AD2S1210 表 8、9，A1/A0 均低，RES0=0、RES1=1，12 位。 */
    GpioDataRegs.GPBSET.bit.GPIO59 = 1;
    GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;
    GpioCtrlRegs.GPBMUX2.bit.GPIO48 = 0;
    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;
    GpioCtrlRegs.GPBMUX2.bit.GPIO58 = 0;
    GpioCtrlRegs.GPBMUX2.bit.GPIO59 = 0;
    GpioCtrlRegs.GPBMUX2.bit.GPIO60 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO48 = 1;
    GpioCtrlRegs.GPBDIR.bit.GPIO49 = 1;
    GpioCtrlRegs.GPBDIR.bit.GPIO58 = 1;
    GpioCtrlRegs.GPBDIR.bit.GPIO59 = 1;
    GpioCtrlRegs.GPBDIR.bit.GPIO60 = 1;
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 3;
    GpioCtrlRegs.GPBMUX2.bit.GPIO54 = 1; /* SIMO */
    GpioCtrlRegs.GPBMUX2.bit.GPIO55 = 1; /* SOMI */
    GpioCtrlRegs.GPBMUX2.bit.GPIO56 = 1; /* CLK */
    GpioCtrlRegs.GPBMUX2.bit.GPIO57 = 0; /* 软件控制 WR/FSYNC，字符间不释放 */
    GpioCtrlRegs.GPBDIR.bit.GPIO57 = 1;
    EDIS;
}

uint16_t pe_f28335_trips(void)
{
    /* 各语句分别读一次实时锁存，先读到跳闸也必须采齐其余五相。 */
    uint16_t mask = EPwm1Regs.TZFLG.bit.OST;
    mask |= EPwm2Regs.TZFLG.bit.OST << 1;
    mask |= EPwm3Regs.TZFLG.bit.OST << 2;
    mask |= EPwm4Regs.TZFLG.bit.OST << 3;
    mask |= EPwm5Regs.TZFLG.bit.OST << 4;
    mask |= EPwm6Regs.TZFLG.bit.OST << 5;
    return mask;
}

void pe_f28335_inhibit(void)
{
    /* 普通禁止独立于 OST，不清除已有硬件跳闸，也不制造假的硬件故障。 */
    for (int i = 0; i < 6; ++i) {
        pwm[i]->AQSFRC.bit.RLDCSF = 3; /* 立即强制 */
        pwm[i]->DBCTL.bit.POLSEL = DB_ACTV_HI;
        pwm[i]->AQCSFRC.all = 0x0005U; /* A、B 连续强制低 */
    }
}

static bool pins_isolated(void)
{
    return !(GpioCtrlRegs.GPAMUX1.all & 0x00ffffffUL) &&
           !(GpioCtrlRegs.GPADIR.all & 0x00000fffUL);
}

bool pe_f28335_init(uint16_t top)
{
    if (top != 7500U || SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC) return false;
    EALLOW;
    SysCtrlRegs.HISPCP.all = 1;
    SysCtrlRegs.LOSPCP.all = 2;
    SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1;
    SysCtrlRegs.PCLKCR0.bit.SPIAENCLK = 1;
    SysCtrlRegs.PCLKCR1.all |= 0x003fU;
    EDIS;
    init_pins();
    init_spi();
    init_adc();
    for (int i = 0; i < 6; ++i) {
        volatile struct EPWM_REGS *p = pwm[i];
        p->ETSEL.all = 0;
        p->ETPS.all = 0;
        p->TBCTL.all = 0; /* 不分频 */
        p->TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
        p->TBCTL.bit.SYNCOSEL = i ? TB_SYNC_IN : TB_CTR_ZERO;
        p->TBCTL.bit.PHSEN = i ? TB_ENABLE : TB_DISABLE;
        p->TBCTL.bit.PHSDIR = TB_UP;
        p->TBPHS.all = 0;
        p->TBCTR = 0;
        p->TBCTL.bit.PRDLD = TB_IMMEDIATE;
        p->TBPRD = top;
        p->CMPCTL.all = 0; /* CMPA/B 影子在过零装载 */
        p->CMPA.half.CMPA = top / 2U;
        p->CMPB = top / 2U;
        p->AQCTLA.all = 0;
        p->AQCTLA.bit.CAU = AQ_CLEAR;
        p->AQCTLA.bit.CAD = AQ_SET;
        p->AQCTLB.all = 0;
        p->AQSFRC.bit.RLDCSF = 3;
        p->AQCSFRC.all = 5U;
        p->DBCTL.all = 0;
        p->DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
        p->DBRED = p->DBFED = 300U;
        EALLOW;
        p->TZCTL.bit.TZA = TZ_FORCE_LO;
        p->TZCTL.bit.TZB = TZ_FORCE_LO;
        p->TZEINT.all = 0; /* 硬件动作独立，软件只在 PWM ISR 读取锁存 */
        p->TZSEL.all = i < 3 ? ABC_VFO_OST : UVW_VFO_OST;
        EDIS;
    }
    EPwm1Regs.ETCLR.bit.SOCA = 1;
    EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRD;
    EPwm1Regs.ETPS.bit.SOCAPRD = ET_1ST;
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;
    return pins_isolated() && AdcRegs.ADCREFSEL.bit.REF_SEL == 1;
}

void pe_f28335_acquire(PeF28335Raw *raw)
{
    raw->irq_us = timer_us();
    latch_position();
    const union SPISTS_REG state = SpiaRegs.SPISTS;
    bool taken = false;
    PeRdcStatus status;
    if (state.bit.OVERRUN_FLAG) {
        status = PE_RDC_OVERRUN;
    } else if (state.bit.INT_FLAG || state.bit.BUFFULL_FLAG) {
        status = PE_RDC_STALE;
    } else {
        /* AD2S1210 图 32、35。WR/FSYNC 连续为低，只在首字传输期间取数。 */
        const uint32_t start = start_position();
        taken = read_adc(raw->adc);
        status = receive_position(raw, start);
        GpioDataRegs.GPBSET.bit.GPIO57 = 1;
    }
    GpioDataRegs.GPBSET.bit.GPIO58 = 1;
    if (status != PE_RDC_OK) {
        raw->position_word = raw->rdc_fault = 0;
        init_spi();
    }
    raw->position_status = status;
    /* 早取未完成或未发起 SPI 时保留原取数机会。每拍只收尾一次。 */
    raw->adc_ready = taken || read_adc(raw->adc);
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    EPwm1Regs.ETCLR.bit.SOCA = 1;
    raw->trip_phases = pe_f28335_trips();
    raw->inhibited = pins_isolated();
    /* 离线校零同时要求六路保持连续强制低。这里只能回读 MCU 内部状态。 */
    for (int i = 0; i < 6; ++i)
        if (pwm[i]->AQCSFRC.all != 5U || pwm[i]->DBCTL.bit.POLSEL != DB_ACTV_HI)
            raw->inhibited = false;
}

void pe_f28335_write(const uint16_t compare[6])
{
    if (!pins_isolated() ||
        compare[0] >= EPwm1Regs.TBPRD || compare[1] >= EPwm2Regs.TBPRD ||
        compare[2] >= EPwm3Regs.TBPRD || compare[3] >= EPwm4Regs.TBPRD ||
        compare[4] >= EPwm5Regs.TBPRD || compare[5] >= EPwm6Regs.TBPRD) {
        pe_f28335_inhibit();
        return;
    }
    /* 异步跳闸停止后续访问，锁存留给紧邻的 ISR 出口处理。 */
    if (pe_f28335_trips()) return;
    EPwm1Regs.CMPA.half.CMPA = compare[0];
    if (pe_f28335_trips()) return;
    EPwm2Regs.CMPA.half.CMPA = compare[1];
    if (pe_f28335_trips()) return;
    EPwm3Regs.CMPA.half.CMPA = compare[2];
    if (pe_f28335_trips()) return;
    EPwm4Regs.CMPA.half.CMPA = compare[3];
    if (pe_f28335_trips()) return;
    EPwm5Regs.CMPA.half.CMPA = compare[4];
    if (pe_f28335_trips()) return;
    EPwm6Regs.CMPA.half.CMPA = compare[5];
    /* 仅允许内部波形。比较值与解除连续强制均在零点装载，GPIO 保持隔离。 */
    for (int i = 0; i < 6; ++i) {
        pwm[i]->DBCTL.bit.POLSEL = DB_ACTV_HIC;
        pwm[i]->AQSFRC.bit.RLDCSF = 0;
        pwm[i]->AQCSFRC.all = 0;
    }
}
