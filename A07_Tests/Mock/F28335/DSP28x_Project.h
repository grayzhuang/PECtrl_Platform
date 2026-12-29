/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DSP28x_Project.h
 * @brief F28335 主机测试用的外设寄存器与中断替身。
 *
 * @note 仅模拟用例显式驱动的寄存器变化。启动验证返回 0 表示断言通过，非零表示失败。
 */

/* 仅供 PC 驱动分支测试。字段独立存放，不模拟寄存器别名、写一清零或硬件时序。 */
#ifndef PE_TEST_REGISTERS_H
#define PE_TEST_REGISTERS_H
#include <stdint.h>
#ifdef __TI_COMPILER_VERSION__
#error PC register fixture must not be linked into firmware
#endif

enum {
    TB_COUNT_UPDOWN = 2, TB_SYNC_IN = 0, TB_CTR_ZERO = 1, TB_ENABLE = 1, TB_DISABLE = 0,
    TB_UP = 1, TB_IMMEDIATE = 1, AQ_CLEAR = 1, AQ_SET = 2, DB_ACTV_HI = 0,
    DB_ACTV_HIC = 2, DB_FULL_ENABLE = 3, TZ_FORCE_LO = 2, ET_CTR_PRD = 2, ET_1ST = 1
};
#define EALLOW ((void)0)
#define EDIS ((void)0)
#define DELAY_US(us) ((void)(us))
#define ADC_cal() ((void)0)

typedef struct {
    uint32_t all;
    struct {
        uint16_t CPUTIMER2ENCLK, TSS, TIE, TRB, INTSEL, INTEN, INTPRD, INTx1;
        uint16_t TBCLKSYNC, ADCENCLK, SPIAENCLK, REF_SEL, CPS, ADCCLKPS, ACQ_PS;
        uint16_t SMODE_SEL, SEQ_CASC, RST_SEQ1, EPWM_SOCA_SEQ1;
        uint16_t SPICHAR, MASTER_SLAVE, TALK, SPIFFENA, SPISWRESET;
        uint16_t GPIO12, GPIO13, GPIO15, GPIO16, GPIO48, GPIO49, GPIO54, GPIO55, GPIO56, GPIO57, GPIO58;
        uint16_t GPIO59, GPIO60;
        uint16_t ECANAENCLK, GPIO30, GPIO31, INTx5;
        uint16_t CTRMODE, SYNCOSEL, PHSEN, PHSDIR, PRDLD, CAU, CAD, RLDCSF, POLSEL, OUT_MODE;
        uint16_t TZA, TZB, OST, SOCA, SOCASEL, SOCAPRD, SOCAEN, SHDWAFULL, CTRDIR, INT;
    } bit;
} TestRegister;

struct EPWM_REGS {
    TestRegister TBCTL, TBPHS, CMPCTL, AQCTLA, AQCTLB, AQSFRC, AQCSFRC;
    union { uint16_t all; struct { uint16_t OUT_MODE:2, POLSEL:2, IN_MODE:2; } bit; } DBCTL;
    TestRegister ETSEL, ETPS, ETFLG, ETCLR, TZCTL, TZEINT, TZSEL, TZFLG, TBSTS;
    uint16_t TBCTR, TBPRD, CMPB, DBRED, DBFED, AQ_Active;
#if PE_INTEGRATION_TEST
    uint16_t DB_At_Force;
#endif
    struct { struct { uint16_t CMPA; } half; } CMPA;
};
union ADCST_REG {
    struct { uint16_t INT_SEQ1, SEQ1_BSY, INT_SEQ1_CLR; } bit;
};
union SPISTS_REG {
    struct { uint16_t OVERRUN_FLAG, INT_FLAG, BUFFULL_FLAG; } bit;
};
typedef struct {
    TestRegister ADCTRL1, ADCTRL2, ADCTRL3, ADCREFSEL, ADCMAXCONV, ADCCHSELSEQ1, ADCCHSELSEQ2;
    union ADCST_REG ADCST;
    uint16_t ADCRESULT0, ADCRESULT1, ADCRESULT2, ADCRESULT3, ADCRESULT4, ADCRESULT5;
    uint16_t ADCRESULT6, ADCRESULT7, ADCRESULT8, ADCRESULT9, ADCRESULT10, ADCRESULT11;
} TestAdc;
typedef struct {
    TestRegister SPICCR, SPICTL, SPIFFTX;
    union SPISTS_REG SPISTS;
    uint16_t SPIBRR, SPITXBUF, SPIRXBUF;
} TestSpi;
typedef struct {
    TestRegister GPADIR, GPAMUX1, GPAMUX2, GPAQSEL1, GPAQSEL2, GPACLEAR, GPAPUD;
    TestRegister GPBCLEAR, GPBSET, GPBMUX2, GPBDIR, GPBQSEL2;
} TestGpio;
typedef struct { TestRegister PCLKCR0, PCLKCR1, PCLKCR3, HISPCP, LOSPCP; } TestClock;
typedef struct { TestRegister TIM, TCR, PRD, TPR, TPRH; } TestTimer;
extern struct EPWM_REGS EPwm1Regs, EPwm2Regs, EPwm3Regs, EPwm4Regs, EPwm5Regs, EPwm6Regs;
extern TestAdc AdcRegs;
extern TestSpi SpiaRegs;
extern TestGpio GpioDataRegs, GpioCtrlRegs;
extern TestClock SysCtrlRegs;
typedef struct { uint32_t all; } TestCanWord;
struct MBOX { TestCanWord MSGID, MSGCTRL, MDL, MDH; };
typedef struct {
    struct MBOX MBOX1, MBOX24, MBOX25, MBOX26, MBOX27, MBOX28, MBOX30, MBOX31;
} TestCanBoxes;
typedef struct {
    TestCanWord CANTIOC, CANRIOC, CANGIM, CANME, CANMC, CANES, CANBTC, CANMD;
    TestCanWord CANTRR, CANTRS, CANTA, CANRMP, CANRML, CANOPC, CANMIL, CANMIM;
} TestCan;
extern TestCanBoxes ECanaMboxes;
extern TestCan ECanaRegs;

/** @brief 按配置请求和失败注入条件模拟 eCAN 握手应答。 */
void Test_CAN_CCE(void);

/** @brief 在读取期间模拟新帧覆盖邮箱并推进到达时刻。 */
void Test_CAN_Overwrite(void);

/**
 * @brief 读取模拟计时器并按轮询计划触发外设事件。
 *
 * @return 计时器寄存器替身地址。
 */
TestTimer *Test_Timer_Read(void);
#define CpuTimer2Regs (*Test_Timer_Read())

#if PE_INTEGRATION_TEST
#include "F28335_Target.h"
#define DSP28_28335 1
#define DSP28_PLLCR 10
#define DSP28_DIVSEL 2
#define __interrupt
enum { ET_CTR_ZERO=1, PIEACK_GROUP3=4, M_INT3=4, M_INT9=256, PIEACK_GROUP9=256 };
typedef struct { TestRegister PIEACK, PIEIER3, PIEIER9; } TestPie;
typedef struct { void (*EPWM1_INT)(void), (*ECAN0INTA)(void); } TestVector;
extern TestPie PieCtrlRegs;
extern TestVector PieVectTable;
extern unsigned IER, IFR, Interrupts, Watchdog, PLL, Divider;
#define DINT (Interrupts=0)
#define EINT IT_Interrupt_Enable()
#define DisableDog() (Watchdog=0)
#define InitPll(m,d) ((void)(PLL=(m)), (void)(Divider=(d)))
/** @brief 初始化 PIE 控制寄存器替身及中断标志。 */
void InitPieCtrl(void);

/** @brief 初始化中断向量替身并按需注入时钟冲突。 */
void InitPieVectTable(void);

/** @brief 模拟开中断时的首拍、启动超时或嵌套抢占。 */
void IT_Interrupt_Enable(void);

/**
 * @brief 在指定接收阶段模拟 PWM 中断抢占 CAN 中断。
 *
 * @param[in]  Stage  1 为读取邮箱后，2 为写完槽后，3 为发布写序号后
 * @param[in]  Write  抢占点处的队列写入位置
 */
void IT_CAN_Preempt(unsigned Stage, unsigned Write);

/** @brief 清本次事件，完成采集、整机调度、输出写入与出口跳闸复核。 */
void ePWM_ISR(void);

/** @brief 在允许 PWM 中断抢占前记录到达时刻，再读取 CAN 命令邮箱。 */
void eCAN0_ISR(void);

/**
 * @brief 通过重命名的板端主函数启动寄存器替身测试。
 *
 * @return 符合本场景预期的启动结果时返回 0，否则返回非零值。
 */
int IT_Board_Start(void);

/**
 * @brief 检查启动配置、首拍和后台运行结果。
 *
 * @param[in,out]  Target      本实例的板级采集、通信与控制上下文
 * @param[in]      Idle        后台任务执行次数
 * @param[in]      Background  板端后台单步回调
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
int IT_Board_Valid(Struct_F28335_Target *Target, const volatile uint32_t *Idle, void (*Background)(void));
#endif
#endif
