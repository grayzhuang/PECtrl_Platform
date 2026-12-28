/* SPDX-License-Identifier: Apache-2.0 */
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
void Test_CAN_CCE(void);
void Test_CAN_Overwrite(void);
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
void InitPieCtrl(void);
void InitPieVectTable(void);
void IT_Interrupt_Enable(void);
void IT_CAN_Preempt(unsigned Stage, unsigned Write);
void ePWM_ISR(void);
void eCAN0_ISR(void);
int IT_Board_Start(void);
int IT_Board_Valid(Struct_F28335_Target *Target, const volatile uint32_t *Idle, void (*Background)(void));
#endif
#endif
