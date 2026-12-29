/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Drv.c
 * @brief F28335 计时、ADC 与旋变采集、六相 ePWM 输出及跳闸读取。
 */

#include "DSP28x_Project.h"
#include "F28335_Drv_Internal.h"
#include "Drive_IO.h"

static volatile struct EPWM_REGS *const PWM[6] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};

/* 当前装配仅选择两桥 VFO。TZSEL 的 OSHT1、OSHT4 见 SPRUI07 表 3-38。 */
enum { ABC_VFO_OST = 1U << 8, UVW_VFO_OST = 1U << 11 };

enum { PWM_FORCE_LOW = 5U, PWM_DB_BYPASS = 0U, PWM_DB_COMPLEMENTARY = 0x000bU };
static uint16_t Boot_Phase; /* 两桥同步轮选的相序号 0～2，驱动初始化时从第 0 相开始。 */

/** @brief 将 Timer 2 的递减值从 32 位满量程中扣除。 */
uint32_t F28335_Timer_Read(void)
{
    return UINT32_MAX - CpuTimer2Regs.TIM.all;
}

/** @brief 配置 ADC 参考源、同步通道对与 ePWM 触发序列。 */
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

/**
 * @brief 检查 SOCA、序列完成和空闲标志，仅读取本轮已完成的 ADC 结果。
 *
 * @param[out]  A  按 ADCRESULT 顺序保存的 12 个右对齐采样码
 *
 * @retval true   已取出全部 12 个结果。
 * @retval false  未触发或转换尚未完成，保留原结果。
 * @note 取数不改变序列和触发标志，统一由 F28335_Drv_Acquire 收尾。
 */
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

/** @brief 设置旋变接口的 SPI 时钟、字符长度和采样边沿。 */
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

/** @brief 驱动 SAMPLE 引脚锁存旋变位置。 */
static void RDC_Pos_Latch(void)
{
    /* GPIO48/49 保持位置模式。保留 SAMPLE 到选通的完整延时。 */
    GpioDataRegs.GPBCLEAR.bit.GPIO58 = 1;
    DELAY_US(2L);
}

/**
 * @brief 发起旋变首字传输并记录整帧等待起点。
 *
 * @return 本次传输开始时刻，μs。
 */
static uint32_t RDC_Pos_Begin(void)
{
    const uint32_t Start = F28335_Timer_Read();
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;
    SpiaRegs.SPITXBUF = 0xfff0U;
    return Start;
}

/**
 * @brief 在共享时限内收齐两段 SPI 数据并解码位置与故障。
 *
 * @param[in,out]  Raw    板级原码帧及采集状态
 * @param[in]      Start  首字传输起点，μs
 *
 * @retval PE_RDC_OK       已完成接收并解码。
 * @retval PE_RDC_OVERRUN  检测到接收溢出。
 * @retval PE_RDC_TIMEOUT  到达时间或轮询上限。
 */
static Enum_RDC_Status RDC_Pos_Read(Struct_F28335_Raw *Raw, uint32_t Start)
{
    uint16_t High = 0;
    bool is_Second = false;
    /* 两字与重叠取数共享 20 µs，512 轮上限覆盖计时器停转。 */
    for (uint16_t i = 0; i < 512U && F28335_Timer_Read() - Start < 20U; ++i) {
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

/** @brief 建立 PWM 引脚低电平初态，配置跳闸输入和旋变接口。 */
static void GPIO_Init(void)
{
    EALLOW;
    /* 时基启动前由普通 GPIO 保持十二路低。先清锁存，再交给输出。 */
    GpioDataRegs.GPACLEAR.all = 0x00000fffUL;
    GpioCtrlRegs.GPAMUX1.all &= ~0x00ffffffUL;
    GpioCtrlRegs.GPADIR.all |= 0x00000fffUL;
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

/** @brief 无论前一相是否跳闸，均读完六路 OST 后再返回掩码。 */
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

/** @brief 覆盖待装载解除请求，立即强制双低后旁路死区并恢复过零装载。 */
void F28335_ePWM_Inhibit(bool is_Normal_Off)
{
    /* 普通禁止独立于 OST，不清除已有硬件跳闸，也不制造假的硬件故障。 */
    for (int i = 0; i < 6; ++i) {
        volatile struct EPWM_REGS *P = PWM[i];
        /* 先覆盖待装载的解除请求，恢复过零装载后仍保持双低。 */
        P->AQCSFRC.all = PWM_FORCE_LOW;
        P->AQSFRC.bit.RLDCSF = 3;
#ifdef PE_TEST_REGISTERS_H
        /* 主机替身用两份存储模拟同一地址的影子与活动寄存器。 */
        const uint16_t Shadow = (uint16_t)P->AQCSFRC.all;
        P->AQCSFRC.all = P->AQ_Active;
#endif
        /* 立即强制在下一 TBCLK 生效，随后才旁路死区，避免露出原始 AQ。 */
        P->AQCSFRC.all = PWM_FORCE_LOW;
#ifdef PE_TEST_REGISTERS_H
        if (P->AQSFRC.bit.RLDCSF == 3) P->AQ_Active = (uint16_t)P->AQCSFRC.all;
#if PE_INTEGRATION_TEST
        P->DB_At_Force = P->DBCTL.all;
#endif
        P->AQCSFRC.all = Shadow;
#endif
        P->DBCTL.all = PWM_DB_BYPASS;
        P->AQSFRC.bit.RLDCSF = 0;
    }
    if (is_Normal_Off) {
        for (int i = 0; i < 6; ++i) {
            if (F28335_TZ_Read()) break;
            PWM[i]->CMPA.half.CMPA = 0;
        }
    }
}

/** @brief 将 GPIO0 至 GPIO11 的复用功能切换为六对 ePWM 输出。 */
void ePWM_GPIO_Init(void)
{
    EALLOW;
    GpioCtrlRegs.GPAMUX1.all = (GpioCtrlRegs.GPAMUX1.all & ~0x00ffffffUL) | 0x00555555UL;
    EDIS;
}

/** @brief 逐通道核对强制影子与活动值，读取活动值后恢复过零装载。 */
bool F28335_ePWM_Is_Inhibited(void)
{
    if (!SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC) return false;
    for (int i = 0; i < 6; ++i) {
        volatile struct EPWM_REGS *P = PWM[i];
        if (P->DBCTL.all != PWM_DB_BYPASS || P->AQSFRC.bit.RLDCSF ||
            P->AQCSFRC.all != PWM_FORCE_LOW) return false;
        /* SPRUI07 表 3-32。只读活动强制值，切回过零装载，不写活动值。 */
        P->AQSFRC.bit.RLDCSF = 3;
#ifdef PE_TEST_REGISTERS_H
        const uint16_t Active = P->AQ_Active;
#else
        const uint16_t Active = P->AQCSFRC.all;
#endif
        P->AQSFRC.bit.RLDCSF = 0;
        if (Active != PWM_FORCE_LOW) return false;
    }
    return true;
}

/** @brief 在载波停钟期间设置引脚和外设，配置六通道同步、影子装载和跳闸。 */
bool F28335_Drv_Init(uint16_t Top)
{
    GPIO_Init();
    if (Top != 7500U || SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC) return false;
    EALLOW;
    SysCtrlRegs.HISPCP.all = 1;
    SysCtrlRegs.LOSPCP.all = 2;
    SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1;
    SysCtrlRegs.PCLKCR0.bit.SPIAENCLK = 1;
    SysCtrlRegs.PCLKCR1.all |= 0x003fU;
    EDIS;
    SPI_Init();
    ADC_Init();
    Boot_Phase = 0;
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
        P->AQCTLB.all = 0x0108U; /* PRD 置高，CBU 清低，仅自举使用 B 的 AQ 输出 */
        P->AQSFRC.all = 0;
        P->AQCSFRC.all = PWM_FORCE_LOW;
        P->DBCTL.all = PWM_DB_BYPASS;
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
    return AdcRegs.ADCREFSEL.bit.REF_SEL == 1;
}

/**
 * @brief 在首段 SPI 等待期间尝试读 ADC，未取到或未发起 SPI 时在出口补读。
 *
 * 释放 WR/FSYNC 和位置锁存信号后汇总采集状态。无论是否读到结果，
 * 每拍只在出口复位一次序列并清除 INT_SEQ1 和 SOCA，再采集跳闸相别。
 */
void F28335_Drv_Acquire(Struct_F28335_Raw *Raw)
{
    Raw->IRQ_Time = F28335_Timer_Read();
    Raw->is_Bus_Off = (ECanaRegs.CANES.all & CAN_BO) != 0;
    if (Raw->is_Bus_Off) ECanaRegs.CANTRR.all = CAN_TX_MASK;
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
    Raw->is_PWM_Inhibited = F28335_ePWM_Is_Inhibited();
}

/** @brief 逐相写入前复核跳闸，将比较值与连续强制解除安排在同一零点。 */
void ePWM_Cmp_Write(const uint16_t Cmp[6])
{
    if (Cmp[0] >= EPwm1Regs.TBPRD || Cmp[1] >= EPwm2Regs.TBPRD ||
        Cmp[2] >= EPwm3Regs.TBPRD || Cmp[3] >= EPwm4Regs.TBPRD ||
        Cmp[4] >= EPwm5Regs.TBPRD || Cmp[5] >= EPwm6Regs.TBPRD) {
        F28335_ePWM_Inhibit(false);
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
    /* 比较值与连续强制解除使用同一零点，死区恢复只在切换时写。 */
    if (EPwm1Regs.DBCTL.all == PWM_DB_COMPLEMENTARY) return;
    for (int i = 0; i < 6; ++i) {
        PWM[i]->DBCTL.all = PWM_DB_COMPLEMENTARY;
        PWM[i]->AQCSFRC.all = 0;
    }
}

/** @brief 预置半周期比较值，每拍只开放两桥同序通道的 B 路动作。 */
void F28335_ePWM_Boot(void)
{
    for (int i = 0; i < 6; ++i) {
        if (PWM[i]->TBPRD != 7500U) {
            F28335_ePWM_Inhibit(false);
            return;
        }
    }
    for (int i = 0; i < 6; ++i) {
        if (F28335_TZ_Read()) return;
        PWM[i]->CMPA.half.CMPA = 3750U;
    }
    for (int i = 0; i < 6; ++i) {
        PWM[i]->DBCTL.all = PWM_DB_BYPASS;
        PWM[i]->AQCSFRC.all = i == Boot_Phase || i == Boot_Phase + 3 ? 1U : PWM_FORCE_LOW;
    }
    if (++Boot_Phase == 3U) Boot_Phase = 0;
}
