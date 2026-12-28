/* SPDX-License-Identifier: Apache-2.0 */
#include "DSP28x_Project.h"
#include "F28335_Drv.h"
#include "Drive_IO.h"

static volatile struct EPWM_REGS *const PWM[6] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};

/* 当前装配仅选择两桥 VFO。TZSEL 的 OSHT1、OSHT4 见 SPRUI07 表 3-38。 */
enum { ABC_VFO_OST = 1U << 8, UVW_VFO_OST = 1U << 11 };

static uint32_t Timer_Read(void)
{
    return UINT32_MAX - CpuTimer2Regs.TIM.all;
}

static void ADC_Init(void)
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

static bool ADC_Read(uint16_t A[12])
{
    /* 只尝试取本轮结果。尚未完成时保留转换及标志。 */
    if (!EPwm1Regs.ETFLG.bit.SOCA) return false;
    const union ADCST_REG State = AdcRegs.ADCST;
    if (!State.bit.INT_SEQ1 || State.bit.SEQ1_BSY) return false;
    A[0] = AdcRegs.ADCRESULT0 >> 4;
    A[1] = AdcRegs.ADCRESULT1 >> 4;
    A[2] = AdcRegs.ADCRESULT2 >> 4;
    A[3] = AdcRegs.ADCRESULT3 >> 4;
    A[4] = AdcRegs.ADCRESULT4 >> 4;
    A[5] = AdcRegs.ADCRESULT5 >> 4;
    A[6] = AdcRegs.ADCRESULT6 >> 4;
    A[7] = AdcRegs.ADCRESULT7 >> 4;
    A[8] = AdcRegs.ADCRESULT8 >> 4;
    A[9] = AdcRegs.ADCRESULT9 >> 4;
    A[10] = AdcRegs.ADCRESULT10 >> 4;
    A[11] = AdcRegs.ADCRESULT11 >> 4;
    return true;
}

static void SPI_Init(void)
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

static void RDC_Pos_Latch(void)
{
    /* GPIO48/49 保持位置模式。保留 SAMPLE 到选通的完整延时。 */
    GpioDataRegs.GPBCLEAR.bit.GPIO58 = 1;
    DELAY_US(2L);
}

static uint32_t RDC_Pos_Begin(void)
{
    const uint32_t Start = Timer_Read();
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;
    SpiaRegs.SPITXBUF = 0xfff0U;
    return Start;
}

static Enum_RDC_Status RDC_Pos_Read(Struct_F28335_Raw *Raw, uint32_t Start)
{
    uint16_t High = 0;
    bool is_Second = false;
    /* 两字与重叠取数共享 20 µs，512 轮上限覆盖计时器停转。 */
    for (uint16_t i = 0; i < 512U && Timer_Read() - Start < 20U; ++i) {
        const union SPISTS_REG State = SpiaRegs.SPISTS;
        if (State.bit.OVERRUN_FLAG) return PE_RDC_OVERRUN;
        if (!State.bit.INT_FLAG) continue;
        const uint16_t Data = SpiaRegs.SPIRXBUF;
        if (is_Second) {
            F28335_RDC_Decode(Raw, High, Data);
            return PE_RDC_OK;
        }
        High = Data;
        is_Second = true;
        SpiaRegs.SPITXBUF = 0xfff0U;
    }
    return PE_RDC_TIMEOUT;
}

static void GPIO_Init(void)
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
    /* 两桥 VFO 均为异步输入。GPIO15 复用 1 时，输出方向会选中 XHOLDA。 */
    GpioCtrlRegs.GPADIR.bit.GPIO12 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO15 = 0;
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

uint16_t F28335_TZ_Read(void)
{
    /* 各语句分别读一次实时锁存，先读到跳闸也必须采齐其余五相。 */
    uint16_t Mask = EPwm1Regs.TZFLG.bit.OST;
    Mask |= EPwm2Regs.TZFLG.bit.OST << 1;
    Mask |= EPwm3Regs.TZFLG.bit.OST << 2;
    Mask |= EPwm4Regs.TZFLG.bit.OST << 3;
    Mask |= EPwm5Regs.TZFLG.bit.OST << 4;
    Mask |= EPwm6Regs.TZFLG.bit.OST << 5;
    return Mask;
}

void F28335_ePWM_Inhibit(void)
{
    /* 普通禁止独立于 OST，不清除已有硬件跳闸，也不制造假的硬件故障。 */
    for (int i = 0; i < 6; ++i) {
        PWM[i]->AQSFRC.bit.RLDCSF = 3; /* 立即强制 */
        PWM[i]->DBCTL.bit.POLSEL = DB_ACTV_HI;
        PWM[i]->AQCSFRC.all = 0x0005U; /* A、B 连续强制低 */
    }
}

static bool GPIO_Isolated(void)
{
    return !(GpioCtrlRegs.GPAMUX1.all & 0x00ffffffUL) &&
           !(GpioCtrlRegs.GPADIR.all & 0x00000fffUL);
}

bool F28335_Drv_Init(uint16_t Top)
{
    if (Top != 7500U || SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC) return false;
    EALLOW;
    SysCtrlRegs.HISPCP.all = 1;
    SysCtrlRegs.LOSPCP.all = 2;
    SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1;
    SysCtrlRegs.PCLKCR0.bit.SPIAENCLK = 1;
    SysCtrlRegs.PCLKCR1.all |= 0x003fU;
    EDIS;
    GPIO_Init();
    SPI_Init();
    ADC_Init();
    for (int i = 0; i < 6; ++i) {
        volatile struct EPWM_REGS *P = PWM[i];
        P->ETSEL.all = 0;
        P->ETPS.all = 0;
        P->TBCTL.all = 0; /* 不分频 */
        P->TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
        P->TBCTL.bit.SYNCOSEL = i ? TB_SYNC_IN : TB_CTR_ZERO;
        P->TBCTL.bit.PHSEN = i ? TB_ENABLE : TB_DISABLE;
        P->TBCTL.bit.PHSDIR = TB_UP;
        P->TBPHS.all = 0;
        P->TBCTR = 0;
        P->TBCTL.bit.PRDLD = TB_IMMEDIATE;
        P->TBPRD = Top;
        P->CMPCTL.all = 0; /* CMPA/B 影子在过零装载 */
        P->CMPA.half.CMPA = Top / 2U;
        P->CMPB = Top / 2U;
        P->AQCTLA.all = 0;
        P->AQCTLA.bit.CAU = AQ_CLEAR;
        P->AQCTLA.bit.CAD = AQ_SET;
        P->AQCTLB.all = 0;
        P->AQSFRC.bit.RLDCSF = 3;
        P->AQCSFRC.all = 5U;
        P->DBCTL.all = 0;
        P->DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
        P->DBRED = P->DBFED = 300U;
        EALLOW;
        P->TZCTL.bit.TZA = TZ_FORCE_LO;
        P->TZCTL.bit.TZB = TZ_FORCE_LO;
        P->TZEINT.all = 0; /* 硬件动作独立，软件只在 PWM ISR 读取锁存 */
        P->TZSEL.all = i < 3 ? ABC_VFO_OST : UVW_VFO_OST;
        EDIS;
    }
    EPwm1Regs.ETCLR.bit.SOCA = 1;
    EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRD;
    EPwm1Regs.ETPS.bit.SOCAPRD = ET_1ST;
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;
    return GPIO_Isolated() && AdcRegs.ADCREFSEL.bit.REF_SEL == 1;
}

void F28335_Drv_Acquire(Struct_F28335_Raw *Raw)
{
    Raw->IRQ_Time = Timer_Read();
    RDC_Pos_Latch();
    const union SPISTS_REG State = SpiaRegs.SPISTS;
    bool is_Taken = false;
    Enum_RDC_Status e_Status;
    if (State.bit.OVERRUN_FLAG) {
        e_Status = PE_RDC_OVERRUN;
    } else if (State.bit.INT_FLAG || State.bit.BUFFULL_FLAG) {
        e_Status = PE_RDC_STALE;
    } else {
        /* AD2S1210 图 32、35。WR/FSYNC 连续为低，只在首字传输期间取数。 */
        const uint32_t Start = RDC_Pos_Begin();
        is_Taken = ADC_Read(Raw->ADC);
        e_Status = RDC_Pos_Read(Raw, Start);
        GpioDataRegs.GPBSET.bit.GPIO57 = 1;
    }
    GpioDataRegs.GPBSET.bit.GPIO58 = 1;
    if (e_Status != PE_RDC_OK) {
        Raw->Pos_Word = Raw->RDC_Flt = 0;
        SPI_Init();
    }
    Raw->e_Pos_Status = e_Status;
    /* 早取未完成或未发起 SPI 时保留原取数机会。每拍只收尾一次。 */
    Raw->is_ADC_Ready = is_Taken || ADC_Read(Raw->ADC);
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    EPwm1Regs.ETCLR.bit.SOCA = 1;
    Raw->Trip_Phs_Mask = F28335_TZ_Read();
    Raw->is_PWM_Inhibited = GPIO_Isolated();
    /* 离线校零同时要求六路保持连续强制低。这里只能回读 MCU 内部状态。 */
    for (int i = 0; i < 6; ++i)
        if (PWM[i]->AQCSFRC.all != 5U || PWM[i]->DBCTL.bit.POLSEL != DB_ACTV_HI)
            Raw->is_PWM_Inhibited = false;
}

void ePWM_Cmp_Write(const uint16_t Cmp[6])
{
    if (!GPIO_Isolated() ||
        Cmp[0] >= EPwm1Regs.TBPRD || Cmp[1] >= EPwm2Regs.TBPRD ||
        Cmp[2] >= EPwm3Regs.TBPRD || Cmp[3] >= EPwm4Regs.TBPRD ||
        Cmp[4] >= EPwm5Regs.TBPRD || Cmp[5] >= EPwm6Regs.TBPRD) {
        F28335_ePWM_Inhibit();
        return;
    }
    /* 异步跳闸停止后续访问，锁存留给紧邻的 ISR 出口处理。 */
    if (F28335_TZ_Read()) return;
    EPwm1Regs.CMPA.half.CMPA = Cmp[0];
    if (F28335_TZ_Read()) return;
    EPwm2Regs.CMPA.half.CMPA = Cmp[1];
    if (F28335_TZ_Read()) return;
    EPwm3Regs.CMPA.half.CMPA = Cmp[2];
    if (F28335_TZ_Read()) return;
    EPwm4Regs.CMPA.half.CMPA = Cmp[3];
    if (F28335_TZ_Read()) return;
    EPwm5Regs.CMPA.half.CMPA = Cmp[4];
    if (F28335_TZ_Read()) return;
    EPwm6Regs.CMPA.half.CMPA = Cmp[5];
    /* 仅允许内部波形。比较值与解除连续强制均在零点装载，GPIO 保持隔离。 */
    for (int i = 0; i < 6; ++i) {
        PWM[i]->DBCTL.bit.POLSEL = DB_ACTV_HIC;
        PWM[i]->AQSFRC.bit.RLDCSF = 0;
        PWM[i]->AQCSFRC.all = 0;
    }
}
