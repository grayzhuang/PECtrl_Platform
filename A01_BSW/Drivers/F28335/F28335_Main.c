/* SPDX-License-Identifier: Apache-2.0 */
/* F28335 RAM 入口。先建立双低，再接出 ePWM。 */
#include "DSP28x_Project.h"
#include "F28335_Target.h"

#if !DSP28_28335 || DSP28_PLLCR != 10 || DSP28_DIVSEL != 2 || PE_SYSCLK_MHZ != 150
#error Unexpected F28335 clock configuration
#endif
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
/* 仅 PC 寄存器替身复用启动体。真实 DSP 工程始终核对工具链。 */
#define main IT_Board_Start
#elif __TI_COMPILER_VERSION__ != 22006001 || defined(__TI_EABI__) || !defined(__TMS320C28XX_FPU32__)
#error Expected TI C2000 CGT 22.6.1.LTS, COFF and FPU32
#endif

static Struct_F28335_Target Target;
static Struct_F28335_Raw Raw;
static volatile uint32_t Idle_Cnt;
enum { PWM_START_WAIT_US = 200U };

__interrupt void ePWM_ISR(void)
{
    /* 先清本次事件。计算期间再次置位的事件保留给下一次入口。 */
    EPwm1Regs.ETCLR.bit.INT = 1;
    F28335_Drv_Acquire(&Raw);
    const Enum_Status e_Status = F28335_Target_IO_Step(&Target, &Raw);
    const bool is_Ready = e_Status == PE_OK && !Target.Out.Flt;
    const bool is_PWM = is_Ready && !Target.RTE.PWM.is_Inhibit_Cmd;
    const bool is_Boot = is_Ready && Target.Out.Gate_Req.e_Gate == PE_GATE_BOOT;
    if (is_PWM) ePWM_Cmp_Write(Target.RTE.PWM.Cmp);
    else if (is_Boot) F28335_ePWM_Boot();
    else F28335_ePWM_Inhibit(is_Ready && !Raw.Trip_Phs_Mask);

    /* 写入过程中 OST 可异步置位。两条路径共用出口读取，不清锁存。 */
    const uint16_t Trip_Phs_Mask = F28335_TZ_Read();
    if ((is_PWM || is_Boot) && Trip_Phs_Mask) F28335_ePWM_Inhibit(false);
    F28335_Target_Finish(&Target, Trip_Phs_Mask);
    DTP_Com_Publish(&Target.Com, &Target.In, &Target.Out, &Target.RTE.Drive, Raw.Pos_Word >> 4);
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

__interrupt void eCAN0_ISR(void)
{
    /* 先取本次到达时刻，避免嵌套的主控时长延后心跳截止。 */
    const uint32_t Rx_us = F28335_Timer_Read();
    /* 保持 PIE 第 9 组封锁，仅放行第 3 组。IRET 恢复被打断的 IER、INTM 和寄存器。 */
    IER &= M_INT3;
#ifndef PE_TEST_REGISTERS_H
    __asm(" NOP");
#endif
    EINT;
    F28335_CAN_Read(&Target.Com.Rx, Rx_us);
    DINT;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
}

static void Clk_Init(void)
{
    DisableDog();
    InitPll(DSP28_PLLCR, DSP28_DIVSEL);
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    SysCtrlRegs.PCLKCR3.bit.CPUTIMER2ENCLK = 1;
    EDIS;

    /* CPU Timer 2 仅提供 1 MHz 递减计数，不开 INT14。 */
    CpuTimer2Regs.TCR.bit.TSS = 1;
    CpuTimer2Regs.TCR.bit.TIE = 0;
    CpuTimer2Regs.PRD.all = UINT32_MAX;
    CpuTimer2Regs.TPR.all = PE_SYSCLK_MHZ - 1U;
    CpuTimer2Regs.TPRH.all = 0;
    CpuTimer2Regs.TCR.bit.TRB = 1;
}

static void ePWM_IRQ_Init(void)
{
    EALLOW;
    PieVectTable.EPWM1_INT = &ePWM_ISR;
    PieVectTable.ECAN0INTA = &eCAN0_ISR;
    EDIS;
    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm1Regs.ETPS.bit.INTPRD = ET_1ST;
    EPwm1Regs.ETCLR.bit.INT = 1;
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    PieCtrlRegs.PIEIER9.bit.INTx5 = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
    IER = M_INT3 | M_INT9;
}

static void Background_Step(void)
{
    DTP_Com_Rx_Step(&Target.Com);
    if (Target.RTE.Param_Calib.e_Status == PE_QUEUED) Param_Calib_Idle_Step(&Target.RTE);
    DTP_Com_Pack(&Target.Com);
    Struct_DTP_Tx *Tx = &Target.Com.Tx;
    for (uint16_t i = 0; Tx->Pending && i < PE_CAN_COUNT; ++i) {
        if (Tx->Epoch != Target.Com.Tx_Epoch || (i >= PE_CAN_F0 && !Target.Com.is_Scope)) break;
        if ((Tx->Pending & (1U << i)) && F28335_CAN_Send(i, &Tx->Data[i]))
            Tx->Pending &= (uint16_t)~(1U << i);
    }
    ++Idle_Cnt;
}

int main(void)
{
    DINT;
    Clk_Init();
    InitPieCtrl();
    IER = 0;
    IFR = 0;
    InitPieVectTable();
    Idle_Cnt = 0;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Cfg.is_Bootstrap = true;
    const bool is_Target_Init = F28335_Target_Init(&Target, &Cfg) == PE_OK;
    const bool is_Drv_Init = F28335_Drv_Init(Target.TBPRD) && is_Target_Init;
    bool is_Started = false;
    if (is_Drv_Init) CpuTimer2Regs.TCR.bit.TSS = 0;
    if (is_Drv_Init && F28335_CAN_Init()) {
        ePWM_IRQ_Init();
        const uint32_t Beat_Pre = Target.Entries;
        const uint32_t Start = F28335_Timer_Read();
        EALLOW;
        SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
        EDIS;
        EINT;
        while (F28335_Timer_Read() - Start < PWM_START_WAIT_US) {
            if (Target.Entries == Beat_Pre) continue;
            /* 主函数独占活动值回读及 MUX 写入，ISR 不能在其间切换请求。 */
            DINT;
            if (Target.RTE.PWM.is_Inhibit_Cmd && Target.Out.Gate_Req.e_Gate == PE_GATE_OFF &&
                F28335_ePWM_Is_Inhibited() && F28335_Timer_Read() - Start < PWM_START_WAIT_US) {
                ePWM_GPIO_Init();
                is_Started = true;
            }
            EINT;
            if (is_Started) break;
        }
    }
    if (!is_Started) {
        DINT;
        Target.e_Status = PE_INVALID;
        Drive_RTE_Inhibit(&Target.RTE, &Target.Out, PE_F_CONFIG, 0);
    }
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
    return IT_Board_Valid(&Target, &Idle_Cnt, Background_Step);
#else
    if (!is_Started) for (;;) {}
    for (;;) Background_Step();
#endif
}
