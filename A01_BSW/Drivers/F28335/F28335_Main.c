/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Main.c
 * @brief F28335 RAM 启动、PWM 与 CAN 中断及后台任务。
 */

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
enum { PWM_START_WAIT_US = 200U }; /* 从启动同步计数前开始计时，首拍关断确认与引脚切换共用期限，μs。 */

/**
 * @brief 在 ePWM1 过零事件中完成采集、控制、输出和出口复核。
 *
 * @pre 运行期间本中断独占控制状态、采样缓冲区及六相输出寄存器，可抢占 CAN 接收中断。
 * @post 出口复核完成后冻结通信反馈，再应答 PIE 第 3 组。
 * @warning 普通输出、自举和关断都要读取出口 OST。写入期间到达的跳闸仍须处理。
 */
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

/**
 * @brief 记录命令到达时刻并将邮箱原码交给后台。
 *
 * @note 先读取时标，再仅允许 PWM 中断抢占。接收中断不解析命令，不直接修改执行请求。
 * @see F28335_CAN_Read, DTP_Com_Rx_Step
 */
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

/**
 * @brief 建立系统时钟，保持 ePWM 时基停止并配置 1 MHz 的 CPU Timer 2。
 *
 * @pre 启动阶段全局中断关闭，尚未开放 PWM 引脚。
 * @post Timer 2 已装载但未启动，驱动初始化成功后才开始计时。
 */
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

/**
 * @brief 绑定 PWM 与 CAN 中断向量并开放对应 PIE 和 CPU 中断组。
 *
 * @pre 已完成 PIE、采集和 CAN 初始化，全局中断仍关闭。
 * @note 由启动入口随后开放 TBCLKSYNC 和全局中断，等待首次 PWM 事件。
 */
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

/**
 * @brief 处理一轮命令解码、标定准备与反馈发送。
 *
 * @note 由主循环调用，允许中断抢占。发送前复核发送代次与示波使能，邮箱忙时保留待发位。
 */
static void Background_Step(void)
{
    DTP_Com_Rx_Step(&Target.Com);
#if PE_CCS_TUNE
    F28335_Param_Tune_Step(&Target);
#endif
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

/**
 * @brief 初始化板级资源，确认首拍关断条件后切换引脚并进入后台循环。
 *
 * 在 200 μs 内观察到入口计数变化后，关中断复核软件禁止、关断请求和片内强制双低。
 * 复核时仍在期限内才切换 GPIO 复用，此时尚未授权功率输出。
 *
 * @return 板端常驻运行，寄存器替身构建返回启动验证结果。
 *
 * @post 启动条件未满足时关闭中断，记录配置故障并保持软件禁止。
 * @note 主循环处理通信和标定。PWM 与 CAN 由各自的中断入口调度。
 */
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
