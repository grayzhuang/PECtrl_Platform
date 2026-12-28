/* SPDX-License-Identifier: Apache-2.0 */
/* F28335 RAM 离线入口。采集外设和内部 PWM，功率引脚隔离。 */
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

__interrupt void ePWM_ISR(void)
{
    /* 先清本次事件。计算期间再次置位的事件保留给下一次入口。 */
    EPwm1Regs.ETCLR.bit.INT = 1;
    F28335_Drv_Acquire(&Raw);
    const Enum_Status e_Status = F28335_Target_IO_Step(&Target, &Raw);
    const bool is_Permit = e_Status == PE_OK && !Target.RTE.PWM.is_Inhibit_Cmd;
    if (is_Permit) ePWM_Cmp_Write(Target.RTE.PWM.Cmp);
    else F28335_ePWM_Inhibit();

    /* 写入过程中 OST 可异步置位。两条路径共用出口读取，不清锁存。 */
    const uint16_t Trip_Phs_Mask = F28335_TZ_Read();
    if (is_Permit && Trip_Phs_Mask) F28335_ePWM_Inhibit();
    F28335_Target_Finish(&Target, Trip_Phs_Mask);
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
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
    EDIS;
    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm1Regs.ETPS.bit.INTPRD = ET_1ST;
    EPwm1Regs.ETCLR.bit.INT = 1;
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    IER = M_INT3;
}

static void Background_Step(void)
{
    /* 空闲时准备冻结的请求。无输入源时只读状态，不推进控制。 */
    if (Target.RTE.Param_Calib.e_Status == PE_QUEUED) Param_Calib_Idle_Step(&Target.RTE);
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
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    if (F28335_Target_Init(&Target, &Cfg) == PE_OK && F28335_Drv_Init(Target.TBPRD)) {
        ePWM_IRQ_Init();
        CpuTimer2Regs.TCR.bit.TSS = 0;
        EALLOW;
        SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
        EDIS;
        EINT;
    } else {
        Target.e_Status = PE_INVALID;
        Drive_RTE_Inhibit(&Target.RTE, &Target.Out, PE_F_CONFIG, 0);
    }
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
    return IT_Board_Valid(&Target, &Idle_Cnt, Background_Step);
#else
    for (;;) Background_Step();
#endif
}
