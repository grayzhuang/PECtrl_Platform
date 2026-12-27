/* SPDX-License-Identifier: Apache-2.0 */
/* F28335 RAM 离线入口。采集外设和内部 PWM，功率引脚隔离。 */
#include "DSP28x_Project.h"
#include "F28335_Target.h"

#if !DSP28_28335 || DSP28_PLLCR != 10 || DSP28_DIVSEL != 2 || PE_SYSCLK_MHZ != 150
#error Unexpected F28335 clock configuration
#endif
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
/* 仅 PC 寄存器替身复用启动体。真实 DSP 工程始终核对工具链。 */
#define main IT_board_start
#elif __TI_COMPILER_VERSION__ != 22006001 || defined(__TI_EABI__) || !defined(__TMS320C28XX_FPU32__)
#error Expected TI C2000 CGT 22.6.1.LTS, COFF and FPU32
#endif

static PeTarget target;
static PeF28335Raw raw;
static volatile uint32_t idle_count;

__interrupt void Isr_PwmIsr(void)
{
    /* 先清本次事件。计算期间再次置位的事件保留给下一次入口。 */
    EPwm1Regs.ETCLR.bit.INT = 1;
    pe_f28335_acquire(&raw);
    const PeStatus status = pe_target_io_step(&target, &raw);
    const bool permit = status == PE_OK && !target.rte.pwm.inhibited;
    if (permit) pe_f28335_write(target.rte.pwm.compare);
    else pe_f28335_inhibit();

    /* 写入过程中 OST 可异步置位。两条路径共用出口读取，不清锁存。 */
    const uint16_t trips = pe_f28335_trips();
    if (permit && trips) pe_f28335_inhibit();
    pe_target_finish(&target, trips);
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}

static void init_clocks(void)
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

static void init_pwm_interrupt(void)
{
    EALLOW;
    PieVectTable.EPWM1_INT = &Isr_PwmIsr;
    EDIS;
    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm1Regs.ETPS.bit.INTPRD = ET_1ST;
    EPwm1Regs.ETCLR.bit.INT = 1;
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    IER = M_INT3;
}

static void pe_background_step(void)
{
    /* 空闲时准备冻结的请求。无输入源时只读状态，不推进控制。 */
    if (target.rte.cal.status == PE_QUEUED) pe_cal_idle(&target.rte);
    ++idle_count;
}

int main(void)
{
    DINT;
    init_clocks();
    InitPieCtrl();
    IER = 0;
    IFR = 0;
    InitPieVectTable();
    idle_count = 0;
    const PeDriveConfig config = ProductConfig_Default();
    if (pe_target_init(&target, &config) == PE_OK && pe_f28335_init(target.tbprd)) {
        init_pwm_interrupt();
        CpuTimer2Regs.TCR.bit.TSS = 0;
        EALLOW;
        SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
        EDIS;
        EINT;
    } else {
        target.status = PE_INVALID;
        pe_rte_inhibit(&target.rte, &target.output, PE_F_CONFIG, 0);
    }
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
    return IT_board_check(&target, &idle_count, pe_background_step);
#else
    for (;;) pe_background_step();
#endif
}
