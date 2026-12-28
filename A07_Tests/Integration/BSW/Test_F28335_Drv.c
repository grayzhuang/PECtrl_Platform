/* SPDX-License-Identifier: Apache-2.0 */
#include "DSP28x_Project.h"
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "Test_Intf.h"
#include "F28335_ADC_Vectors.h"
#include <float.h>

static const float Test_Bus[2] = {48,48};

struct EPWM_REGS EPwm1Regs, EPwm2Regs, EPwm3Regs, EPwm4Regs, EPwm5Regs, EPwm6Regs;
static struct EPWM_REGS *const Phs[] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};
TestAdc AdcRegs;
TestSpi SpiaRegs;
TestGpio GpioDataRegs, GpioCtrlRegs;
TestClock SysCtrlRegs;
TestCanBoxes ECanaMboxes;
TestCan ECanaRegs;
static unsigned CCE_Fail, CAN_Overwrite;
void Test_CAN_CCE(void)
{
    if (ECanaRegs.CANMC.all & 0x1000U) {
        if (CCE_Fail != 1) ECanaRegs.CANES.all |= 16U;
    } else if (CCE_Fail != 2) ECanaRegs.CANES.all &= ~16UL;
}

void Test_CAN_Overwrite(void)
{
    if (CAN_Overwrite) {
        --CAN_Overwrite;
        ECanaMboxes.MBOX1.MDL.all = 0xfc180005UL;
        ECanaRegs.CANRMP.all |= 2U;
    }
}
static TestTimer Timer;
static bool is_Freeze;
static uint16_t Rx[2], Replies, Transfers;

static void Test_PWM_Zero_Load(void)
{
    for (int i = 0; i < 6; ++i) Phs[i]->AQ_Active = (uint16_t)Phs[i]->AQCSFRC.all;
}
/* 只在 overlap 中按读计时器的轮次注入外设事件。 */
static struct {
    Struct_F28335_Raw *Raw;
    uint16_t Poll, First, Last, Overflow, Ready;
    bool is_Early, is_Cleared;
} Schedule;

TestTimer *Test_Timer_Read(void)
{
    if (!is_Freeze) --Timer.TIM.all;
    if (Schedule.Raw && (SpiaRegs.SPITXBUF || Transfers)) {
        if (SpiaRegs.SPITXBUF) {
            SpiaRegs.SPITXBUF = 0;
            ++Transfers;
        }
        const uint16_t N = ++Schedule.Poll;
        if (N == 1) {
            Schedule.is_Early = Schedule.Raw->ADC[0] == 2210 && Schedule.Raw->ADC[11] == 2801;
            /* 成功早取后改变替身结果，揭露收尾重复读取。 */
            if (Schedule.is_Early) AdcRegs.ADCRESULT0 = 0;
        }
        if (AdcRegs.ADCTRL2.bit.RST_SEQ1 || AdcRegs.ADCST.bit.INT_SEQ1_CLR ||
            EPwm1Regs.ETCLR.bit.SOCA) Schedule.is_Cleared = true;
        if (N == Schedule.Ready) {
            AdcRegs.ADCST.bit.SEQ1_BSY = 0;
            AdcRegs.ADCST.bit.INT_SEQ1 = 1;
        }
        SpiaRegs.SPISTS.bit.OVERRUN_FLAG = N == Schedule.Overflow;
        SpiaRegs.SPISTS.bit.INT_FLAG = N == (Transfers == 1 ? Schedule.First : Schedule.Last);
        SpiaRegs.SPIRXBUF = Transfers == 1 ? 0xffb9U : 0xfb00U;
        return &Timer;
    }
    if (SpiaRegs.SPITXBUF) {
        SpiaRegs.SPITXBUF = 0;
        SpiaRegs.SPISTS.bit.INT_FLAG = Transfers < Replies;
        if (Transfers < Replies) SpiaRegs.SPIRXBUF = Rx[Transfers];
        ++Transfers;
    }
    return &Timer;
}

static void Test_ADC_Sample(const uint16_t *Codes)
{
    /* 真实驱动读取左对齐寄存器。测试原码与工程量判据分别维护。 */
    AdcRegs.ADCRESULT0 = (uint16_t)(Codes[0] << 4);
    AdcRegs.ADCRESULT1 = (uint16_t)(Codes[1] << 4);
    AdcRegs.ADCRESULT2 = (uint16_t)(Codes[2] << 4);
    AdcRegs.ADCRESULT3 = (uint16_t)(Codes[3] << 4);
    AdcRegs.ADCRESULT4 = (uint16_t)(Codes[4] << 4);
    AdcRegs.ADCRESULT5 = (uint16_t)(Codes[5] << 4);
    AdcRegs.ADCRESULT6 = (uint16_t)(Codes[6] << 4);
    AdcRegs.ADCRESULT7 = (uint16_t)(Codes[7] << 4);
    AdcRegs.ADCRESULT8 = (uint16_t)(Codes[8] << 4);
    AdcRegs.ADCRESULT9 = (uint16_t)(Codes[9] << 4);
    AdcRegs.ADCRESULT10 = (uint16_t)(Codes[10] << 4);
    AdcRegs.ADCRESULT11 = (uint16_t)(Codes[11] << 4);
    AdcRegs.ADCST.bit.INT_SEQ1 = EPwm1Regs.ETFLG.bit.SOCA = 1;
    Rx[0] = 4025;
    Rx[1] = 0xb00; /* 位置字低四位故意非零，帧尾故障字为零。 */
    SpiaRegs.SPITXBUF = 0;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    Transfers = 0;
    Replies = 2;
}

static void Test_Setup_Sample(void)
{
    Test_ADC_Sample(ADC_Vectors[ADC_PHASE_ORDER]);
}

static Struct_F28335_Raw Test_Sample(void)
{
    /* 直接采集用例从已运行时基的零点取样，启动时序由真实 main 的用例覆盖。 */
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    Test_PWM_Zero_Load();
    Test_Setup_Sample();
    Struct_F28335_Raw Raw = {0};
    F28335_Drv_Acquire(&Raw);
    return Raw;
}

static int Test_Overlap(void)
{
    CHECK(F28335_Drv_Init(7500));
    Struct_F28335_Raw Raw = Test_Sample();
    CHECK(Raw.is_ADC_Ready && Raw.ADC[0] == 2210 && Raw.ADC[11] == 2801);
    /* 首字和次字均按同一起点，停表用例改按共同轮次。 */
    static const struct {
        uint16_t First, Last, Overflow, Polls, Sent;
        bool is_Stopped;
        Enum_RDC_Status e_Status;
    } Cases[] = {
        {6, 12, 0, 12, 2, false, PE_RDC_OK},
        {6, 19, 0, 19, 2, false, PE_RDC_OK},
        {6, 20, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {6, 21, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {19, 24, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {0, 0, 0, 20, 1, false, PE_RDC_TIMEOUT},
        {6, 12, 6, 6, 1, false, PE_RDC_OVERRUN},
        {6, 12, 12, 12, 2, false, PE_RDC_OVERRUN},
        {6, 512, 0, 512, 2, true, PE_RDC_OK},
        {6, 513, 0, 512, 2, true, PE_RDC_TIMEOUT}
    };
    for (unsigned i = 0; i < sizeof(Cases)/sizeof(Cases[0]); ++i) {
        for (int ADC = 0; ADC < 6; ++ADC) {
            Raw.ADC[0] = Raw.ADC[11] = Raw.Pos_Word = Raw.RDC_Flt = 0xdeadU;
            AdcRegs.ADCRESULT0 = (2210U << 4) | 15U;
            AdcRegs.ADCST.bit.INT_SEQ1 = ADC != 2 && ADC != 5;
            AdcRegs.ADCST.bit.SEQ1_BSY = ADC == 1 || ADC == 3;
            EPwm1Regs.ETFLG.bit.SOCA = ADC != 4;
            AdcRegs.ADCTRL2.bit.RST_SEQ1 = AdcRegs.ADCST.bit.INT_SEQ1_CLR = 0;
            EPwm1Regs.ETCLR.bit.SOCA = 0;
            GpioDataRegs.GPBSET.bit.GPIO57 = GpioDataRegs.GPBSET.bit.GPIO58 = 0;
            SpiaRegs.SPISTS = (union SPISTS_REG){0};
            SpiaRegs.SPICCR.bit.SPISWRESET = 0;
            Transfers = 0;
            is_Freeze = Cases[i].is_Stopped;
            Timer.TIM.all = 9U; /* 首字后定时器跨零 */
            Schedule.Raw = &Raw;
            Schedule.First = Cases[i].First;
            Schedule.Last = Cases[i].Last;
            Schedule.Overflow = Cases[i].Overflow;
            Schedule.Ready = ADC == 1 || ADC == 2 ? 3 : 0;
            Schedule.Poll = 0;
            Schedule.is_Early = Schedule.is_Cleared = false;
            F28335_Drv_Acquire(&Raw);
            Schedule.Raw = NULL;
            CHECK(Schedule.is_Early == (ADC == 0) && !Schedule.is_Cleared);
            CHECK(Schedule.Poll == Cases[i].Polls && Transfers == Cases[i].Sent);
            CHECK(Raw.e_Pos_Status == Cases[i].e_Status && !Raw.RDC_Flt);
            CHECK(Raw.Pos_Word == (Cases[i].e_Status == PE_RDC_OK ? 0xfb9bU : 0));
            CHECK(SpiaRegs.SPICCR.bit.SPISWRESET == (Cases[i].e_Status != PE_RDC_OK));
            CHECK(GpioDataRegs.GPBSET.bit.GPIO57 && GpioDataRegs.GPBSET.bit.GPIO58);
            CHECK(Raw.is_ADC_Ready == (ADC < 3));
            CHECK(Raw.ADC[0] == (ADC < 3 ? 2210U : 0xdeadU));
            CHECK(AdcRegs.ADCTRL2.bit.RST_SEQ1 && AdcRegs.ADCST.bit.INT_SEQ1_CLR &&
                  EPwm1Regs.ETCLR.bit.SOCA);
        }
    }
    is_Freeze = false;
    AdcRegs.ADCST.bit.INT_SEQ1 = 1;
    SpiaRegs.SPISTS.bit.BUFFULL_FLAG = 1;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 0;
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.is_ADC_Ready && Raw.e_Pos_Status == PE_RDC_STALE && !GpioDataRegs.GPBCLEAR.bit.GPIO57);
    SpiaRegs.SPISTS.bit.OVERRUN_FLAG = SpiaRegs.SPISTS.bit.INT_FLAG = 1;
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.e_Pos_Status == PE_RDC_OVERRUN && !GpioDataRegs.GPBCLEAR.bit.GPIO57);
    SpiaRegs.SPISTS = (union SPISTS_REG){0};
    /* 两个目标交错推进，缺 ADC 和次字超时不能掩盖彼此。 */
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_F28335_Target Target_A, Target_B;
    CHECK(F28335_Target_Init(&Target_A, &Cfg) == PE_OK && F28335_Target_Init(&Target_B, &Cfg) == PE_OK);
    Raw = Test_Sample();
    Raw.IRQ_Time = 100;
    CHECK(F28335_Target_IO_Step(&Target_A, &Raw) == PE_OK && F28335_Target_IO_Step(&Target_B, &Raw) == PE_OK);
    Raw.IRQ_Time = 200;
    Raw.e_Pos_Status = PE_RDC_TIMEOUT;
    Raw.Pos_Word = 0;
    Raw.is_ADC_Ready = false;
    CHECK(F28335_Target_IO_Step(&Target_A, &Raw) == PE_OK);
    CHECK(Target_A.ADC_Misses == 1 && Target_A.ADC.First.Reason == PE_ADC_MISSING);
    CHECK(Target_A.RDC.Bad_Evt == 1 && Target_A.RDC.Bad_Time == 200 && Target_A.RDC.Bad_Reason == PE_RDC_LATE);
    CHECK(!Target_A.RDC.is_History && !Target_A.In.is_Pos_Valid && Target_A.RTE.PWM.is_Inhibit_Cmd);
    CHECK((Target_A.Out.Flt & (PE_F_MOTION | PE_F_FRAME)) == (PE_F_MOTION | PE_F_FRAME));
    Raw = Test_Sample();
    Raw.IRQ_Time = 200;
    CHECK(F28335_Target_IO_Step(&Target_B, &Raw) == PE_OK && !Target_B.RDC.Latched && !Target_B.ADC_Misses);
    Raw.IRQ_Time = 300;
    Raw.Pos_Word = 100U << 4;
    CHECK(F28335_Target_IO_Step(&Target_A, &Raw) == PE_OK && Target_A.RDC.is_History && !Target_A.RDC.Delta);
    CHECK(!Target_A.Out.Motion.is_Spd_Ready && Target_A.RDC.Latched == PE_RDC_LATE && !Target_A.RDC.Flt);
    Raw.IRQ_Time += 100;
    Raw.Pos_Word += 16;
    CHECK(F28335_Target_IO_Step(&Target_A, &Raw) == PE_OK &&
          Target_A.RDC.Delta == 1 && Target_A.RTE.PWM.is_Inhibit_Cmd);
    return 0;
}

static int Test_Acquisition(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_F28335_Target Target;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK && F28335_Drv_Init(Target.TBPRD));
    CHECK(AdcRegs.ADCTRL3.bit.SMODE_SEL && AdcRegs.ADCTRL1.bit.SEQ_CASC);
    CHECK(AdcRegs.ADCMAXCONV.all == 5 && AdcRegs.ADCCHSELSEQ1.all == 0x213 &&
          AdcRegs.ADCCHSELSEQ2.all == 0x74 && AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1);
    CHECK(EPwm1Regs.ETSEL.bit.SOCAEN && EPwm1Regs.ETSEL.bit.SOCASEL == ET_CTR_PRD);
    /* 替身读计数器时递减一次，检查驱动实际取得的首次中断时间。 */
    Timer.TIM.all=UINT32_MAX-99U;
    Struct_F28335_Raw Raw = Test_Sample();
    CHECK(Raw.is_ADC_Ready && Raw.is_PWM_Inhibited && AdcRegs.ADCST.bit.INT_SEQ1_CLR && EPwm1Regs.ETCLR.bit.SOCA);
    CHECK(Raw.IRQ_Time==100);
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.Out.Flt && Target.In.Sample == 1);
    CHECK(Target.In.Cur_Phs_Valid_Mask == 63 && Target.In.Dc_Bus_Volt_Valid_Mask == 3 && Target.Dc_Cur_Valid_Mask == 3);
    const double Scale = 3.0/4095.0 * (2796.0*3.0/4095.0/2.048);
    for (int i = 0; i < 6; ++i)
        CHECK(NEAR(Target.In.Cur_Phs_Meas.X[i], ((2195 + i*10)*Scale - 1.65)*24.99));
    CHECK(NEAR(Target.In.Dc_Bus_Volt_Meas[0], 656*Scale*99.920457) && NEAR(Target.In.Dc_Bus_Volt_Meas[1], 669*Scale*99.920457));
    CHECK(NEAR(Target.Dc_Cur[0], (2255*Scale-1.65)*24.99));
    CHECK(NEAR(Target.Dc_Cur[1], (2265*Scale-1.65)*24.99));
    CHECK(Target.In.Time.Sample_Time[0] == 50 && Target.In.Time.Pos_Time == 100 &&
          Target.In.Time.Load_Time == 200 && Target.In.Time.Center_Time[1] == 250);
    Raw.IRQ_Time = 201;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.In.Now == 200 && !Target.Out.Flt);
    Raw.IRQ_Time = 300;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.Out.e_Mode == PE_INIT && !Target.In.is_Offs_OK);
    CHECK(Target.RTE.Calls == 3 && !Target.In.Drive_Cmd.is_Enb && !Target.Out.Gate_Req.is_Valid);
    AdcRegs.ADCST.bit.SEQ1_BSY = 1;
    Raw = Test_Sample();
    Raw.IRQ_Time = 400;
    CHECK(!Raw.is_ADC_Ready && F28335_Target_IO_Step(&Target, &Raw) == PE_OK);
    CHECK(Target.ADC_Misses == 1 && Target.Samples == 3 &&
          !Target.In.Cur_Phs_Valid_Mask && (Target.Out.Flt & PE_F_FRAME));
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    AdcRegs.ADCST.bit.SEQ1_BSY = 0;
    Raw = Test_Sample();
    CHECK(Raw.is_ADC_Ready && Raw.ADC[0] == 2210 && Raw.ADC[10] == 5);
    Raw.IRQ_Time = 100;
    Raw.ADC[11] = Raw.ADC[10];
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_WAIT &&
          !Target.In.Dc_Bus_Volt_Valid_Mask && !Target.In.Cur_Phs_Valid_Mask);
    Raw.ADC[11] = 2801;
    Raw.ADC[2] = 4095;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_WAIT && Target.In.Cur_Phs_Valid_Mask == 55 && !Target.RTE.Calls);
    EPwm5Regs.DBCTL.bit.POLSEL=DB_ACTV_HIC;
    Raw=Test_Sample();
    CHECK(!Raw.is_PWM_Inhibited && EPwm5Regs.AQCSFRC.all==5);
    F28335_ePWM_Inhibit(false);
    EPwm5Regs.AQCSFRC.all = 0;
    Raw = Test_Sample();
    Raw.IRQ_Time = 300;
    CHECK(!Raw.is_PWM_Inhibited && F28335_Target_IO_Step(&Target,
          &Raw) == PE_WAIT && !Target.Out.Flt && !Target.RTE.Calls);
    F28335_ePWM_Inhibit(false);
    CHECK(EPwm5Regs.AQCSFRC.all == 5);
    return 0;
}

static int Test_Resolver(void)
{
    Struct_F28335_Target Target;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK && F28335_Drv_Init(Target.TBPRD));
    CHECK(GpioCtrlRegs.GPBDIR.bit.GPIO48 && GpioCtrlRegs.GPBDIR.bit.GPIO49 &&
          GpioCtrlRegs.GPBDIR.bit.GPIO58 && SpiaRegs.SPICCR.bit.SPICHAR == 11 && SpiaRegs.SPIBRR == 17);
    CHECK(GpioCtrlRegs.GPBDIR.bit.GPIO57 && !GpioCtrlRegs.GPBMUX2.bit.GPIO57 &&
          GpioDataRegs.GPBSET.bit.GPIO59 && GpioDataRegs.GPBCLEAR.bit.GPIO60);
    Struct_F28335_Raw Raw = Test_Sample();
    CHECK(Raw.e_Pos_Status == PE_RDC_OK && (Raw.Pos_Word & 15U) == 11 && !Raw.RDC_Flt);
    CHECK(Transfers == 2 && GpioDataRegs.GPBCLEAR.bit.GPIO57 && GpioDataRegs.GPBSET.bit.GPIO57);
    Raw.IRQ_Time = 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.In.Theta_Mech == 0);
    Raw.Pos_Word = 4024U << 4;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && NEAR(Target.In.Theta_Mech, PE_TAU_F*4095/4096));
    CHECK(!Target.Out.Flt);
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.e_Pos_Status == PE_RDC_STALE);
    Replies = 1;
    Transfers = 0;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    GpioDataRegs.GPBSET.bit.GPIO58 = 0;
    GpioDataRegs.GPBSET.bit.GPIO57 = 0;
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.e_Pos_Status == PE_RDC_TIMEOUT && GpioDataRegs.GPBSET.bit.GPIO58 &&
          GpioDataRegs.GPBSET.bit.GPIO57 && Transfers == 2 && !Raw.Pos_Word && !Raw.RDC_Flt);
    Raw.IRQ_Time = 300;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && (Target.Out.Flt & PE_F_MOTION));
    CHECK(!Target.In.is_Pos_Valid && Target.SPI_Err == 1 && Target.RDC.Latched == PE_RDC_LATE);
    is_Freeze = true;
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.e_Pos_Status == PE_RDC_TIMEOUT);
    SpiaRegs.SPISTS.bit.OVERRUN_FLAG = 1;
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.e_Pos_Status == PE_RDC_OVERRUN);
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_REJECTED && !Target.RTE.Calls && Target.Out.Flt == PE_F_MOTION);
    return 0;
}

static int Test_RDC_Flt(void)
{
    Struct_F28335_Target Target;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Drv_Init(7500) && F28335_Target_Init(&Target, &Cfg) == PE_OK);
    Struct_F28335_Raw Raw = Test_Sample();
    Raw.IRQ_Time = 100;
    Raw.Pos_Word = 0xfff0U;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.In.is_Pos_Valid);
    Raw.Pos_Word = 0;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.RDC.Delta == 1 && !Target.Out.Flt);
    Raw.Pos_Word = 66U << 4;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.RDC.Flt == PE_RDC_JUMP);
    CHECK(Target.RDC.Bad_Delta == 66 && Target.RDC.Bad_Evt == 2 && Target.RDC.Bad_Time == 300);
    CHECK(!Target.In.is_Pos_Valid && !Target.RTE.Drive.Motion.is_Pos_Seen && Target.Out.Flt == PE_F_MOTION);
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.RDC.Flt && !Target.RDC.Consecutive);
    CHECK(Target.RDC.Latched == PE_RDC_JUMP && Target.In.is_Pos_Valid && !Target.Out.Motion.is_Spd_Ready);
    CHECK(Target.Out.e_Mode == PE_FAILURE && Target.RTE.PWM.is_Inhibit_Cmd);

    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    for (int i = 0; i < 8; ++i) {
        Transfers = 0;
        SpiaRegs.SPISTS.bit.INT_FLAG = 0;
        Rx[1] = (uint16_t)(0xa00U | (1U << i));
        F28335_Drv_Acquire(&Raw);
        Raw.IRQ_Time = (uint32_t)(i + 1) * 100U;
        CHECK(Raw.e_Pos_Status == PE_RDC_OK && Raw.Pos_Word == 0xfb9a && Raw.RDC_Flt == (1U << i));
        CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_REJECTED && Target.Out.Flt == PE_F_MOTION);
        CHECK(Target.RDC.Device_Cnt[i] == 1 && Target.RDC.Flt == (1U << i) && !Target.In.is_Pos_Valid);
    }
    CHECK(!Target.RTE.Calls && !Target.SPI_Err && Target.RDC.Consecutive == 8 && Target.RDC.Latched == 0xff);
    Raw.IRQ_Time += 100;
    Raw.RDC_Flt = PE_RDC_LOS | PE_RDC_LOT;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_REJECTED && Target.RDC.Bad_Reason == 0x48);
    CHECK(Target.RDC.Device_Cnt[6] == 2 && Target.RDC.Device_Cnt[3] == 2);
    Raw.IRQ_Time += 100;
    Raw.e_Pos_Status = PE_RDC_STALE;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_REJECTED && Target.RDC.Flt == PE_RDC_OLD);
    CHECK(Target.RDC.Device_Cnt[3] == 2 && Target.SPI_Err == 1);
    return 0;
}

static int Test_ADC_Zero_Begin(Struct_F28335_Target *Target, Struct_F28335_Raw *Raw)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    CHECK(F28335_Target_Init(Target, &Cfg) == PE_OK && F28335_Drv_Init(Target->TBPRD));
    *Raw = Test_Sample();
    Raw->IRQ_Time = 0;
    for (unsigned i = 0; i <= 1200; ++i) {
        Raw->IRQ_Time += 100;
        CHECK(F28335_Target_IO_Step(Target, Raw) == PE_OK && !Target->Out.Flt);
        F28335_Target_Finish(Target, 0);
        CHECK(Target->Out.e_Mode == (i < 1200 ? PE_INIT : PE_ADC_CALIB));
        CHECK(!Target->In.is_Offs_OK && !Target->Zero.Cnt && Target->RTE.PWM.is_Inhibit_Cmd);
        CHECK(!Target->RTE.Drive.Cur_Phs_Flt[0].is_Release_OK);
    }
    return 0;
}

static int Test_ADC_Zero(void)
{
    Struct_F28335_Target Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_ADC_Zero_Begin(&Target, &Raw));
    Struct_F28335_Target Drift=Target;
    Struct_F28335_Raw Falling=Raw;
    for (int k=0;k<2;++k) {
        Falling.IRQ_Time+=100;
        Falling.ADC[1]=(uint16_t)(2201-k);
        CHECK(F28335_Target_IO_Step(&Drift,&Falling)==PE_OK && !Drift.Out.Flt);
        F28335_Target_Finish(&Drift,0);
    }
    CHECK(Drift.Zero.Low[0]<Drift.Zero.High[0] && !Drift.Zero.is_Ready);
    const double Scale = 3.0/4095.0 * (2796.0*3.0/4095.0/2.048);
    for (int i = 0; i < 1000; ++i) {
        Raw.IRQ_Time += 100;
        Raw.ADC[1] = (uint16_t)(2200 + 2*(i % 2));
        CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.Out.Flt && Target.Out.e_Mode == PE_ADC_CALIB);
        CHECK(!Target.Zero.is_Ready && !Target.In.is_Offs_OK && !Target.Out.Gate_Req.is_Valid);
        CHECK(Target.Zero.is_Pending == (i == 999));
        F28335_Target_Finish(&Target, 0);
    }
    CHECK(Target.Zero.is_Ready && !Target.Zero.is_Pending && Target.Zero.Cnt == 1000);
    for (int i = 0; i < 8; ++i)
        CHECK(NEAR(Target.Zero.Offs[i], (2195 + i*10 + (i == 0))*Scale));
    Raw.IRQ_Time += 100;
    Raw.ADC[1] = 2201;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.In.is_Offs_OK && Target.Out.e_Mode == PE_STANDBY);
    for (int i = 0; i < 6; ++i) CHECK(fabsf(Target.In.Cur_Phs_Meas.X[i]) < 0.0001f);
    CHECK(fabsf(Target.Dc_Cur[0]) < 0.0001f && fabsf(Target.Dc_Cur[1]) < 0.0001f);
    Raw.IRQ_Time += 100;
    Raw.ADC[1] += 100;
    Raw.ADC[8] -= 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.Out.Flt);
    CHECK(fabs(Target.In.Cur_Phs_Meas.X[0] - 100*Scale*24.99) < 0.0001 &&
          fabs(Target.Dc_Cur[1] + 100*Scale*24.99) < 0.0001);
    CHECK(Target.Zero.Cnt == 1000 && Target.RTE.PWM.is_Inhibit_Cmd && !Target.Out.Gate_Req.is_Valid);
    return 0;
}

static int Test_ADC_Zero_Fail(void)
{
    Struct_F28335_Target Start, Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_ADC_Zero_Begin(&Start, &Raw));
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Start, &Raw) == PE_OK && Start.Zero.Cnt == 1);
    F28335_Target_Finish(&Start, 0);
    for (int i = 0; i < 8; ++i) {
        Target = Start;
        Struct_F28335_Raw Bad = Raw;
        Bad.IRQ_Time += 100;
        switch (i) {
        case 0: Bad.ADC[8] = 4095; break; /* Idc2 */
        case 1: Bad.ADC[0] = 2450; break; /* Ib */
        case 2: Bad.ADC[7] += 20; break;  /* Idc1 */
        case 3: Bad.Pos_Word += 3U << 4; break;
        case 4: Bad.is_ADC_Ready = false; break;
        case 5: Bad.is_PWM_Inhibited = false; break;
        case 6: Bad.RDC_Flt = PE_RDC_DOS_RANGE; break;
        case 7: Bad.Pos_Word -= 3U << 4; break;
        }
        CHECK(F28335_Target_IO_Step(&Target, &Bad) == PE_OK && Target.Out.e_Mode == PE_FAILURE);
        F28335_Target_Finish(&Target, 0);
        CHECK((Target.Out.Flt & PE_F_CONFIG) && !Target.Zero.is_Ready && Target.Zero.Cnt == 1);
        CHECK(!Target.In.is_Offs_OK && !Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
        if (i == 0) CHECK(Target.Zero.Bad_Ch_Mask == 128 && (Target.Zero.Reason & PE_ZERO_INPUT));
        if (i == 1) CHECK(Target.Zero.Bad_Ch_Mask == 2 && (Target.Zero.Reason & PE_ZERO_RANGE));
        if (i == 2) CHECK(Target.Zero.Bad_Ch_Mask == 64 && (Target.Zero.Reason & PE_ZERO_SPREAD));
        if (i == 3 || i == 7) CHECK(Target.Zero.Reason & PE_ZERO_MOVING);
        for (int j = 0; j < 8; ++j) CHECK(Target.Zero.Offs[j] == 1.65f);
    }
    Target = Start;
    Struct_F28335_Raw Both = Raw;
    Both.IRQ_Time += 100;
    Both.is_ADC_Ready = false;
    Both.Trip_Phs_Mask = 32;
    CHECK(F28335_Target_IO_Step(&Target,&Both)==PE_OK);
    F28335_Target_Finish(&Target,0);
    CHECK((Target.Out.Flt&(PE_F_TRIP|PE_F_CONFIG))==(PE_F_TRIP|PE_F_CONFIG));
    CHECK(Target.Out.e_Mode==PE_FAILURE && !Target.Zero.is_Ready &&
          !Target.Out.Gate_Req.is_Permit && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.RTE.Drive.First_Cause==Target.Out.Flt && Target.RTE.Drive.First_Evt==Target.In.Evt);
    CHECK(Target.In.ADC.Reason==PE_ADC_MISSING && !Target.In.Sample && !Target.In.ADC.Sample);
    CHECK(!Target.In.ADC.Received_Mask && !Target.In.ADC.Time &&
          !Target.In.Cur_Phs_Valid_Mask && !Target.In.Dc_Bus_Volt_Valid_Mask);
    for (int i=0; i<6; ++i) CHECK(!Target.In.Identity[i] && !Target.In.Cur_Phs_Meas.X[i]);
    Target = Start;
    Target.RTE.Drive.Entered_Time = Raw.IRQ_Time + 100 - PE_STARTUP_LIMIT_US;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && (Target.Out.Flt & PE_F_TIMEOUT));
    CHECK((Target.Zero.Reason & PE_ZERO_EXPIRED) && Target.Zero.Cnt == 1);
    for (int i = 1; i < 1000; ++i) {
        if (i == 999) {
            const Struct_F28335_Raw Clean = Raw;
            Target = Start;
            Raw.is_PWM_Inhibited = false;
            CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK);
            F28335_Target_Finish(&Target,0);
            CHECK(!Target.Zero.is_Ready && !Target.Zero.is_Pending && (Target.Zero.Reason & PE_ZERO_INTERRUPTED));
            Raw = Clean;
        }
        CHECK(F28335_Target_IO_Step(&Start, &Raw) == PE_OK);
        if (i != 999) F28335_Target_Finish(&Start, 0);
        Raw.IRQ_Time += 100;
    }
    CHECK(Start.Zero.is_Pending && Start.Zero.Cnt == PE_ZERO_SAMPLES);
    /* 末拍已完成采样。逐相在出口引入新的真实跳闸。 */
    for (int i=0; i<6; ++i) {
        Target=Start;
        F28335_Target_Finish(&Target,(uint16_t)(1U<<i));
        CHECK(!Target.Zero.is_Ready && !Target.Zero.is_Pending && (Target.Zero.Reason&PE_ZERO_INTERRUPTED));
        CHECK(Target.Out.Flt==PE_F_TRIP && Target.RTE.PWM.is_Inhibit_Cmd);
        for (int j=0; j<8; ++j) CHECK(Target.Zero.Offs[j]==1.65f);
    }
    Target = Start;
    F28335_Target_Finish(&Target, 0);
    CHECK(Target.Zero.is_Ready && !Target.Zero.is_Pending && !Target.Zero.Reason);
    F28335_Target_Finish(&Start, 32);
    CHECK(!Start.Zero.is_Ready && !Start.Zero.is_Pending && Start.Out.e_Mode == PE_FAILURE);
    CHECK(Start.Out.Flt == PE_F_TRIP && (Start.Zero.Reason & PE_ZERO_INTERRUPTED));
    for (int j = 0; j < 8; ++j) CHECK(Start.Zero.Offs[j] == 1.65f);
    return 0;
}

static int Test_PWM(void)
{
    Struct_F28335_Target Target;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    /* 从旧复用和输出方向启动，两路 VFO 恢复输入，未装过热通道退出跳闸源。 */
    GpioCtrlRegs.GPADIR.bit.GPIO12 = GpioCtrlRegs.GPADIR.bit.GPIO15 = 1;
    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 1;
    GpioCtrlRegs.GPAMUX2.bit.GPIO16 = 3;
    GpioCtrlRegs.GPADIR.bit.GPIO13 = GpioCtrlRegs.GPADIR.bit.GPIO16 = 1;
    for (int i = 0; i < 6; ++i) Phs[i]->TZSEL.all = i < 3 ? 0x0300U : 0x1800U;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK && !F28335_Drv_Init(0) && F28335_Drv_Init(7500));
    CHECK((GpioCtrlRegs.GPADIR.all & 0xfffU) == 0xfffU && GpioDataRegs.GPACLEAR.all == 0xfffU);
    CHECK(!GpioCtrlRegs.GPAMUX1.bit.GPIO13 && !GpioCtrlRegs.GPAMUX2.bit.GPIO16 &&
          !GpioCtrlRegs.GPADIR.bit.GPIO13 && !GpioCtrlRegs.GPADIR.bit.GPIO16);
    CHECK(!GpioCtrlRegs.GPADIR.bit.GPIO12 && !GpioCtrlRegs.GPADIR.bit.GPIO15 &&
          GpioCtrlRegs.GPAMUX1.bit.GPIO12 == 1 && GpioCtrlRegs.GPAMUX1.bit.GPIO15 == 1 &&
          GpioCtrlRegs.GPAQSEL1.bit.GPIO12 == 3 && GpioCtrlRegs.GPAQSEL1.bit.GPIO15 == 3);
    for (int i = 0; i < 6; ++i) {
        const struct EPWM_REGS *P = Phs[i];
        CHECK(P->TBPRD == 7500 && P->CMPA.half.CMPA == 3750 && P->DBRED == 300 && P->DBFED == 300);
        CHECK(P->AQCTLB.all == 0x108 && P->CMPB == 3750 && !P->DBCTL.all);
        CHECK(!P->CMPCTL.all && !P->AQSFRC.bit.RLDCSF);
        CHECK(P->AQCTLA.bit.CAU == AQ_CLEAR && P->AQCTLA.bit.CAD == AQ_SET);
        CHECK(P->TZSEL.all == (i < 3 ? 0x0100U : 0x0800U) && P->TZCTL.bit.TZA == TZ_FORCE_LO &&
              P->TZCTL.bit.TZB == TZ_FORCE_LO && P->AQCSFRC.all == 5);
        CHECK(P->ETSEL.bit.SOCAEN == (i == 0));
    }
    CHECK(!F28335_ePWM_Is_Inhibited());
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    CHECK(!F28335_ePWM_Is_Inhibited());
    Test_PWM_Zero_Load();
    CHECK(F28335_ePWM_Is_Inhibited());
    for (int i = 0; i < 6; ++i) {
        Phs[i]->AQ_Active = 1;
        CHECK(!F28335_ePWM_Is_Inhibited() && !Phs[i]->AQSFRC.bit.RLDCSF);
        Phs[i]->AQ_Active = 5;
    }
    GpioCtrlRegs.GPAMUX1.all = 0x41000000UL;
    ePWM_GPIO_Init();
    CHECK(GpioCtrlRegs.GPAMUX1.all == 0x41555555UL);
    /* 方案一。从 OFF 分别以 A/U、B/V、C/W 收尾。未装载时仍是末拍强制。 */
    const uint16_t Half[6] = {3750,3750,3750,3750,3750,3750};
    const uint16_t Last[3][6] = {{1,5,5,1,5,5}, {5,1,5,5,1,5}, {5,5,1,5,5,1}};
    for (int k = 0; k < 3; ++k) {
        CHECK(F28335_ePWM_Is_Inhibited());
        F28335_ePWM_Boot();
        for (int i = 0; i < 6; ++i) {
            CHECK(Phs[i]->AQ_Active == 5 && Phs[i]->AQCSFRC.all == Last[k][i]);
            CHECK(!Phs[i]->DBCTL.all && !Phs[i]->AQSFRC.bit.RLDCSF);
        }
        Test_PWM_Zero_Load();
        ePWM_Cmp_Write(Half);
        for (int i = 0; i < 6; ++i) {
            const struct EPWM_REGS *P = Phs[i];
            CHECK(P->CMPA.half.CMPA == 3750 && P->DBCTL.all == 0xb);
            CHECK(!P->AQSFRC.bit.RLDCSF && !P->AQCSFRC.all && P->AQ_Active == Last[k][i]);
        }
        Test_PWM_Zero_Load();
        for (int i = 0; i < 6; ++i)
            CHECK(!Phs[i]->AQ_Active && Phs[i]->DBCTL.all == 0xb);
        F28335_ePWM_Inhibit(true);
        Test_PWM_Zero_Load();
    }
    /* 持续自举跨过轮换边界，在下一轮 A/U 请求解除后、装载前撤权。 */
    for (int k = 0; k < 4; ++k) {
        F28335_ePWM_Boot();
        for (int i = 0; i < 6; ++i) {
            CHECK(Phs[i]->AQCSFRC.all == (i%3 == k%3 ? 1U : 5U));
            CHECK(Phs[i]->CMPA.half.CMPA == 3750 && Phs[i]->CMPB == 3750 && !Phs[i]->DBCTL.all);
        }
    }
    Test_PWM_Zero_Load();
    ePWM_Cmp_Write(Half);
    for (int i = 0; i < 6; ++i) {
        CHECK(Phs[i]->CMPA.half.CMPA == 3750 && Phs[i]->DBCTL.all == 0xb && !Phs[i]->AQCSFRC.all);
        CHECK(Phs[i]->AQ_Active == Last[0][i]);
    }
    F28335_ePWM_Inhibit(false);
    CHECK(F28335_ePWM_Is_Inhibited());
    Test_PWM_Zero_Load();
    CHECK(F28335_ePWM_Is_Inhibited());
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->CMPA.half.CMPA == 3750);
    ePWM_Cmp_Write(Half);
    Test_PWM_Zero_Load();
    /* RUN 中撤权，不插入零点。活动双低、影子双低与旁路须同时成立。 */
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->AQ_Active == 0);
    F28335_ePWM_Inhibit(true);
    CHECK(F28335_ePWM_Is_Inhibited());
    for (int i = 0; i < 6; ++i) {
        CHECK(!Phs[i]->CMPA.half.CMPA && !Phs[i]->DBCTL.all);
        CHECK(!Phs[i]->AQSFRC.bit.RLDCSF && Phs[i]->AQ_Active == 5 && Phs[i]->AQCSFRC.all == 5);
#if PE_INTEGRATION_TEST
        /* 只看返回值无法区分先旁路和先强制。 */
        CHECK(Phs[i]->DB_At_Force == 0xb);
#endif
    }
    Test_PWM_Zero_Load();
    CHECK(F28335_ePWM_Is_Inhibited());
    /* 待装载的解除必须被撤销。后续零点不能恢复旧请求。 */
    ePWM_Cmp_Write(Half);
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->AQ_Active == 5 && !Phs[i]->AQCSFRC.all);
    F28335_ePWM_Inhibit(false);
    CHECK(F28335_ePWM_Is_Inhibited());
    Test_PWM_Zero_Load();
    CHECK(F28335_ePWM_Is_Inhibited());
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->CMPA.half.CMPA == 3750);
    /* 自举轮换期间锁低，保留真实 OST 和中止前的比较值。 */
    F28335_ePWM_Boot();
    Test_PWM_Zero_Load();
    CHECK(Phs[1]->AQ_Active == 1 && Phs[4]->AQ_Active == 1);
    EPwm4Regs.TZFLG.bit.OST = 1;
    F28335_ePWM_Inhibit(false);
    CHECK(F28335_ePWM_Is_Inhibited() && F28335_TZ_Read() == 8);
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->CMPA.half.CMPA == 3750);
    EPwm4Regs.TZFLG.bit.OST = 0;
    F28335_ePWM_Inhibit(true);
    CHECK(F28335_ePWM_Is_Inhibited());
    Test_PWM_Zero_Load();
    CHECK(F28335_ePWM_Is_Inhibited());
    /* 不同的旧值和目标值能区分漏相、串相与部分写入。 */
    uint16_t Cmp[6] = {1000,2000,3000,4000,5000,6000};
    for (int N = 0; N < 10; ++N) {
        EPwm1Regs.TBSTS.bit.CTRDIR = N == 0;
        EPwm1Regs.ETFLG.bit.INT = N == 2;
        for (int i = 0; i < 6; ++i) {
            Phs[i]->CMPCTL.bit.SHDWAFULL = N == 9 || N == i+3;
            Phs[i]->CMPA.half.CMPA = (uint16_t)(11*(i+1));
        }
        ePWM_Cmp_Write(Cmp);
        CHECK(!F28335_TZ_Read());
        for (int i = 0; i < 6; ++i) {
            CHECK(Phs[i]->CMPA.half.CMPA == Cmp[i]);
            CHECK(Phs[i]->DBCTL.bit.POLSEL == DB_ACTV_HIC && !Phs[i]->AQCSFRC.all);
            CHECK(!Phs[i]->AQSFRC.bit.RLDCSF);
            Phs[i]->CMPCTL.bit.SHDWAFULL = 0;
        }
    }
    for (int j = 0; j < 6; ++j) {
        const uint16_t Saved = Cmp[j];
        for (int N = 0; N < 2; ++N) {
            Cmp[j] = N ? 7499 : 1;
            ePWM_Cmp_Write(Cmp);
            CHECK(!F28335_TZ_Read() && Phs[j]->CMPA.half.CMPA == Cmp[j]);
            Test_PWM_Zero_Load();
            CHECK(Phs[j]->AQ_Active == 0);
            /* 使用合格的计数，实际周期降到或低于该值。 */
            const uint16_t Period = Phs[j]->TBPRD;
            Phs[j]->TBPRD = N ? 7499 : 1;
            for (int i = 0; i < 6; ++i) Phs[i]->CMPA.half.CMPA = (uint16_t)(11*(i+1));
            ePWM_Cmp_Write(Cmp);
            CHECK(!F28335_TZ_Read());
            for (int i = 0; i < 6; ++i) {
                CHECK(Phs[i]->CMPA.half.CMPA == 11*(i+1));
                CHECK(Phs[i]->AQ_Active == 5 && Phs[i]->AQCSFRC.all == 5 &&
                      Phs[i]->DBCTL.bit.POLSEL == DB_ACTV_HI);
                CHECK(!Phs[i]->AQSFRC.bit.RLDCSF && !Phs[i]->DBCTL.all);
            }
            Phs[j]->TBPRD = Period;
        }
        Cmp[j] = Saved;
    }
    for (uint32_t k = 0; k < 5; ++k) {
        Struct_Drive_In In = PC_Frame_Build(&Target.RTE, k, 100*k,Test_Bus,3);
        In.Drive_Cmd.is_Enb = k >= 3;
        CHECK(F28335_Target_PWM_Step(&Target, 100*k, &In) == PE_OK && !Target.Out.Flt);
        if (k == 3) {
            /* 免自举直入 Run，首拍没有普通 PWM 许可。 */
            CHECK(Target.Out.e_Mode == PE_RUN && Target.RTE.PWM.is_Inhibit_Cmd);
            CHECK(!Target.Out.Gate_Req.is_Permit && !Target.Out.is_Cur_Ctrl_Called);
            CHECK(F28335_ePWM_Is_Inhibited());
        }
    }
    CHECK(!Target.RTE.PWM.is_Inhibit_Cmd && Target.Out.Gate_Req.is_Valid);
    CHECK(Target.Out.Gate_Req.is_Permit && Target.Out.is_Cur_Ctrl_Called);
    for (int i = 0; i < 6; ++i) {
        CHECK(Phs[i]->CMPA.half.CMPA == 11*(i+1));
        CHECK(Phs[i]->AQ_Active == 5 && Phs[i]->AQCSFRC.all == 5 && !Phs[i]->DBCTL.all);
    }
    ePWM_Cmp_Write(Target.RTE.PWM.Cmp);
    CHECK(!F28335_TZ_Read() && !Target.RTE.PWM.is_Inhibit_Cmd);
    bool is_Different = false;
    for (int i = 0; i < 6; ++i) {
        if (Target.RTE.PWM.Cmp[i] != 3750) is_Different = true;
        CHECK(Phs[i]->CMPA.half.CMPA == Target.RTE.PWM.Cmp[i] && !Phs[i]->AQCSFRC.all);
        CHECK(Phs[i]->AQ_Active == 5 && Phs[i]->DBCTL.all == 0xb && !Phs[i]->AQSFRC.bit.RLDCSF);
    }
    CHECK(is_Different);
    Test_PWM_Zero_Load();
    for (int i = 0; i < 6; ++i) {
        CHECK(!Phs[i]->AQ_Active && Phs[i]->DBCTL.all == 0xb);
        Phs[i]->CMPA.half.CMPA=(uint16_t)(11*(i+1));
    }
    /* 与 ISR 相同的出口协议。外部调试器可在此调用内注入异步事件。 */
    EPwm3Regs.TZFLG.bit.OST=1;
    ePWM_Cmp_Write(Target.RTE.PWM.Cmp);
    for (int i=0;i<6;++i) CHECK(Phs[i]->CMPA.half.CMPA==11*(i+1));
    EPwm3Regs.TZFLG.bit.OST=0;
    ePWM_Cmp_Write(Target.RTE.PWM.Cmp);
    const uint16_t Trip_Phs_Mask = F28335_TZ_Read();
    if (Trip_Phs_Mask) F28335_ePWM_Inhibit(false);
    F28335_Target_Finish(&Target, Trip_Phs_Mask);
    CHECK(!Trip_Phs_Mask && !Target.Out.Flt && !Target.RTE.PWM.is_Inhibit_Cmd);
    for (int i = 0; i < 6; ++i) CHECK(Phs[i]->CMPA.half.CMPA == Target.RTE.PWM.Cmp[i]);
    return 0;
}

static int Test_Trips(void)
{
    Struct_F28335_Target Target;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Drv_Init(7500));
    for (int i = 0; i < 6; ++i) {
        CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
        Phs[i]->TZFLG.bit.OST = 1;
        Struct_F28335_Raw Raw = Test_Sample();
        CHECK(Raw.Trip_Phs_Mask == (1U << i));
        CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_REJECTED && Target.Out.Flt == PE_F_TRIP);
        CHECK(Target.In.Trip_Bridge_Mask == (i < 3 ? 1 : 2) && !Target.RTE.Calls && !Target.Out.Gate_Req.is_Valid);
        F28335_ePWM_Inhibit(false);
        CHECK(F28335_TZ_Read() == Raw.Trip_Phs_Mask);
        Phs[i]->TZFLG.bit.OST = 0;
    }
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    Phs[0]->TZFLG.bit.OST = Phs[5]->TZFLG.bit.OST = 1;
    F28335_ePWM_Inhibit(false);
    F28335_Target_Finish(&Target, F28335_TZ_Read());
    CHECK(Target.Trip_Phs_Mask == 33 && Target.RTE.Drive.Trip_Bridge_Mask == 3 && Target.Out.Flt == PE_F_TRIP);
    CHECK(Target.RTE.PWM.is_Inhibit_Cmd && F28335_TZ_Read() == 33);
    Phs[0]->TZFLG.bit.OST = Phs[5]->TZFLG.bit.OST = 0;
    return 0;
}

/* 固定信号码 2064、实测地线 16。第三组专门区分乘单精度倒数与直接除法。 */
static int Test_ADC_Sources(void)
{
    static const uint16_t Refs[] = {2816,2800,2766};
    static const float Expected[3][4] = {
        {1.4911648035049438f, 1.5086408853530884f, 1.4853626489639282f, 1.5027706623077393f},
        {1.4911648035049438f, 1.5000201463699341f, 1.4853626489639282f, 1.4941835403442383f},
        {1.4911648035049438f, 1.4817007780075073f, 1.4853626489639282f, 1.475935459136963f}
    };
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    for (int i = 0; i < 4; ++i) {
        Struct_F28335_Target Target;
        SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && F28335_Drv_Init(Target.TBPRD));
        const Struct_ADC_Cfg ADC_Cfg = {i<2 ? PE_ADC_MANUAL : PE_ADC_AUTO,
                                  i%2 ? PE_ADC_AUTO : PE_ADC_MANUAL,8,0.99f};
        CHECK(F28335_ADC_Cfg_Apply(&Target,&ADC_Cfg,1,0,true,true)==PE_OK);
        Struct_F28335_Raw Raw = Test_Sample();
        Raw.ADC[1]=2064;
        Raw.ADC[10]=16;
        for (int N=0; N<3; ++N) {
            Raw.IRQ_Time=(uint32_t)(N+1)*100;
            Raw.ADC[11]=Refs[N];
            CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && !Target.Out.Flt);
            CHECK(Target.In.ADC.Ver==2 && Target.In.ADC.Sample==Target.In.Sample);
            CHECK(Target.ADC.Frame.Manual_Mask==(unsigned)((i<2 ? 1 : 0)+(i%2 ? 0 : 2)));
            CHECK(Target.ADC.Frame.Volt[0]==Expected[N][i]);
            if (N==2 && i%2) CHECK(Target.ADC.Frame.Gain==0.9837167263031006f);
            CHECK(Target.ADC.Frame.Zero_Code==(i<2 ? 8 : 16) && Target.ADC.Frame.Scale>0);
            CHECK(!memcmp(Target.ADC.Frame.Raw,Raw.ADC,sizeof Raw.ADC));
            F28335_Target_Finish(&Target, 0);
        }
        for (int N=0; N<2; ++N) {
            Struct_F28335_Target Bad=Target;
            Raw.IRQ_Time=400;
            Raw.ADC[11]=N ? 4095 : 16;
            Raw.ADC[2]=4095;
            CHECK(F28335_Target_IO_Step(&Bad,&Raw)==PE_OK && Bad.Out.e_Mode==PE_FAILURE);
            CHECK(Bad.In.ADC.Reason==PE_ADC_REFERENCE && Bad.In.ADC.Failed_Mask==255);
            CHECK(Bad.In.ADC.Sat_Mask==8 && !Bad.In.Cur_Phs_Valid_Mask && !Bad.In.Dc_Bus_Volt_Valid_Mask);
            CHECK(!Bad.ADC.Frame.Scale && Bad.ADC.Frame.Manual_Mask==Target.ADC.Frame.Manual_Mask);
            CHECK(!Bad.In.ADC.Low_Mask && !Bad.In.ADC.High_Mask && Bad.ADC.First_Data.Raw[11]==Raw.ADC[11]);
            CHECK((Bad.Out.Flt&(PE_F_SENSOR|PE_F_BUS))==(PE_F_SENSOR|PE_F_BUS));
        }
    }
    Struct_ADC_Setup Setup={0};
    Struct_ADC_Cfg Cfg_A={PE_ADC_AUTO,PE_ADC_MANUAL,0,0.55f};
    CHECK(!ADC_Prepare(NULL,1,&Setup) && !ADC_Prepare(&Cfg_A,1,NULL));
    CHECK(!ADC_Prepare(&Cfg_A,0,&Setup));
    Struct_F28335_Target Board;
    CHECK(F28335_Target_Init(&Board,&Cfg)==PE_OK && F28335_ADC_Cfg_Apply(&Board,&Cfg_A,1,0,true,true)==PE_OK);
    Struct_F28335_Raw Sat=Test_Sample(); Sat.ADC[1]=4095;
    CHECK(F28335_Target_IO_Step(&Board,&Sat)==PE_WAIT && Board.In.ADC.Sat_Mask==1);
    CHECK(!Board.In.ADC.High_Mask && !(Board.In.ADC.Recovery_Mask&1));
    Cfg_A.Gain=nextafterf(0,1);
    CHECK(!ADC_Prepare(&Cfg_A,2,&Setup));
    Cfg_A.Gain=FLT_MAX;
    CHECK(!ADC_Prepare(&Cfg_A,2,&Setup) && !Setup.Ver);
    return 0;
}

/* 用真实的校零调度到达待机，不能靠写 ready 位获得控制资格。 */
static int Test_Standby_ADC(Struct_F28335_Target *Target, Struct_F28335_Raw *Raw)
{
    CHECK(!Test_ADC_Zero_Begin(Target,Raw));
    for (unsigned i=0; i<=PE_ZERO_SAMPLES; ++i) {
        Raw->IRQ_Time+=100;
        CHECK(F28335_Target_IO_Step(Target,Raw)==PE_OK && !Target->Out.Flt);
        F28335_Target_Finish(Target, 0);
    }
    CHECK(Target->RTE.Drive.e_Mode==PE_STANDBY && Target->Zero.is_Ready && Target->In.is_Offs_OK);
    return 0;
}

static int Test_ADC_Switch(void)
{
    Struct_F28335_Target Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_Standby_ADC(&Target,&Raw));
    const Struct_ADC_Cfg Req={PE_ADC_MANUAL,PE_ADC_MANUAL,5,1};
    Struct_F28335_Target Blank={0};
    CHECK(F28335_ADC_Cfg_Apply(NULL,&Req,1,0,true,true)==PE_INVALID);
    CHECK(F28335_ADC_Cfg_Apply(&Blank,&Req,1,0,true,true)==PE_INVALID);
    CHECK(F28335_ADC_Cfg_Apply(&Target,NULL,1,0,true,true)==PE_INVALID);
    Struct_F28335_Target Busy=Target;
    Struct_Param_Calib Edit={1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Req(&Busy.RTE,Edit)==PE_QUEUED);
    CHECK(F28335_ADC_Cfg_Apply(&Busy,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Param_Calib_Idle_Step(&Busy.RTE)==PE_IDLE);
    Edit.e_Action=PE_APPLY; ++Edit.ID;
    CHECK(Param_Calib_Step(&Busy.RTE,Edit)==PE_READY);
    CHECK(F28335_ADC_Cfg_Apply(&Busy,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Busy.RTE.Param_Calib.e_Status==PE_READY && Busy.ADC.Active.Ver==1);
    const uint32_t Now=Raw.IRQ_Time+20000;
    for (int N=0;N<7;++N) {
        Struct_ADC_Cfg Bad=Req;
        if (N==0) Bad.Gain=0;
        if (N==1) Bad.Gain=NAN;
        if (N==2) Bad.Zero_Code=INFINITY;
        if (N==3) Bad.Zero_Code=-1;
        if (N==4) Bad.Zero_Code=4095;
        if (N==5) Bad.e_Gain_Src=(Enum_ADC_Src)8;
        if (N==6) Bad.e_Zero_Src=(Enum_ADC_Src)8;
        CHECK(F28335_ADC_Cfg_Apply(&Target,&Bad,1,Now,true,true)==PE_INVALID);
        CHECK(Target.Zero.is_Ready && Target.ADC.Active.Ver==1 && Target.RTE.is_Acquired);
    }
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,false)==PE_REJECTED);
    CHECK(Target.ADC.Active.Ver==1 && Target.Zero.is_Ready && Target.RTE.is_Acquired);
    Target.In.is_PWM_Inhibited = false;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_REJECTED);
    Target.In.is_PWM_Inhibited = true;
    Target.RTE.PWM.is_Inhibit_Cmd = false;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_REJECTED);
    Target.RTE.PWM.is_Inhibit_Cmd = true;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,false,true)==PE_REJECTED);
    const uint32_t Ctrl_Ver=Target.RTE.Active.Ver;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,2,Now,true,true)==PE_REJECTED);
    Struct_F28335_Target Running=Target;
    Running.RTE.Drive.e_Mode=PE_RUN;
    CHECK(F28335_ADC_Cfg_Apply(&Running,&Req,1,Now,true,true)==PE_REJECTED);
    CHECK(Running.Zero.is_Ready && Running.ADC.Active.Ver==1);
    /* 停机后已有的历史记录只作重建输入，不参与控制或校零。 */
    Target.RTE.Drive.First_Cause=PE_F_TRIP;
    Target.RTE.Drive.First_Evt=7;
    Target.RTE.Drive.Trip_Bridge_Mask=1;
    Target.ADC.is_Recorded=true;
    Target.ADC.First.Evt=9;
    Target.ADC.First_Data.Raw[3]=4095;
    Target.RDC.Failed=2;
    const uint32_t Entries=Target.Entries, Samples=Target.Samples;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_OK);
    CHECK(!Target.RTE.Cnt && !Target.RTE.is_Spd_Due && Target.RTE.Start_Time==Now && Target.RTE.Drive.ADC_Ver==2);
    CHECK(Target.RTE.Drive.First_Cause==PE_F_TRIP &&
          Target.RTE.Drive.First_Evt==7 && !Target.RTE.Drive.Trip_Bridge_Mask);
    CHECK(Target.Entries==Entries && Target.Samples==Samples && Target.RDC.Failed==2 && !Target.RDC.is_History);
    CHECK(Target.ADC.is_Recorded && Target.ADC.First.Evt==9 && Target.ADC.First_Data.Raw[3]==4095);
    CHECK(!Target.Zero.is_Ready && !Target.Zero.Cnt && !Target.RTE.is_Acquired && !Target.In.is_Present);
    CHECK(Target.RTE.Drive.e_Mode==PE_SLEEP && Target.RTE.PWM.is_Inhibit_Cmd && Target.ADC.Active.Ver==2);
    CHECK(Target.RTE.Active.Ver==Ctrl_Ver && Target.RTE.Drive.Param.Ver==Ctrl_Ver);
    CHECK(!Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
    for (int j=0;j<8;++j) CHECK(Target.Zero.Offs[j]==1.65f);
    const uint32_t Calls=Target.RTE.Calls;
    Raw.IRQ_Time=Now;
    Raw.is_ADC_Ready=false;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.RTE.Calls==Calls && Target.In.ADC.Reason==PE_ADC_MISSING);
    Raw.is_ADC_Ready=true;
    for (int k=0;k<2202;++k) {
        Raw.IRQ_Time+=100;
        CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && !Target.Out.Flt && Target.In.ADC.Ver==2);
        CHECK(!Target.Out.Gate_Req.is_Valid && Target.In.is_Offs_OK==(k==2201));
        CHECK(Target.Zero.is_Pending==(k==2200));
        F28335_Target_Finish(&Target, 0);
        CHECK(Target.Zero.is_Ready==(k>=2200));
    }
    CHECK(Target.Out.e_Mode==PE_STANDBY && Target.Zero.Cnt==1000);

    /* 两种入口共用 RTE 时，未经过板级分派也可能已经离开 SLEEP。 */
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_F28335_Target Shared;
    CHECK(F28335_Target_Init(&Shared,&Cfg)==PE_OK);
    Struct_Drive_In Ext=PC_Frame_Build(&Shared.RTE,0,0,Test_Bus,3);
    Struct_Window_State Window=PC_Window_Build(&Ext);
    CHECK(Drive_RTE_Step(&Shared.RTE,&Ext,&Window,&Shared.Out)==PE_OK);
    CHECK(!Shared.Entries && Shared.RTE.Drive.e_Mode==PE_INIT);
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Shared.ADC.Active.Ver==1 && Shared.RTE.Drive.e_Mode==PE_INIT);

    /* 冷启动时按版本构建整组系数，实际切换到末版，再申请一次。 */
    CHECK(F28335_Target_Init(&Shared,&Cfg)==PE_OK);
    CHECK(ADC_Prepare(&Req,UINT32_MAX-1U,&Shared.ADC.Active));
    Shared.RTE.Drive.ADC_Ver=Shared.ADC.Active.Ver;
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,UINT32_MAX-1U,0,true,true)==PE_OK);
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,UINT32_MAX,0,true,true)==PE_REJECTED);
    CHECK(Shared.RTE.Drive.ADC_Ver==UINT32_MAX && Shared.ADC.Active.Ver==UINT32_MAX);
    return 0;
}

static int Test_ADC_Evidence(void)
{
    const float Values[]={nextafterf(0.6f,0),0.6f,nextafterf(0.6f,1),
                          nextafterf(2.8f,0),2.8f,nextafterf(2.8f,3)};
    for (int i=0;i<6;++i) {
        Struct_ADC_Quality ADC_Quality={0};
        CHECK(ADC_Cur_Window_Step(&F28335_ADC_Board,Values[i],8,&ADC_Quality)==(i>=2 && i<=4));
        CHECK(ADC_Quality.Low_Mask==(i<2 ? 8 : 0) && ADC_Quality.High_Mask==(i==5 ? 8 : 0));
        CHECK(!ADC_Quality.Recovery_Mask && !ADC_Quality.Failed_Mask);
    }
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_F28335_Target Target;
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && F28335_Drv_Init(Target.TBPRD));
    Struct_F28335_Raw Raw=Test_Sample();
    Raw.IRQ_Time=100;
    Raw.ADC[2]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && !Target.RTE.Calls && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.In.Cur_Phs_Valid_Mask==0x37 && Target.In.ADC.Sat_Mask==8 && Target.In.ADC.High_Mask==8);
    CHECK(Target.ADC.is_Recorded && Target.ADC.First.Evt==0 && Target.ADC.First_Data.Raw[2]==4095);
    CHECK(Target.ADC.Frame.Volt[3]>2.8f && Target.In.ADC.Time==50 && !Target.In.ADC.Failed_Mask);
    Raw.ADC[2]=4096;
    Raw.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.In.ADC.Failed_Mask==8);
    CHECK(!Target.In.ADC.High_Mask && !Target.In.ADC.Low_Mask && !Target.In.ADC.Sat_Mask);
    CHECK(!Target.ADC.Frame.Volt[3] && Target.ADC.First_Data.Raw[2]==4095);
    Raw.ADC[2]=0;
    Raw.ADC[9]=4095;
    Raw.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.In.ADC.Low_Mask==8);
    CHECK(Target.ADC.Frame.Volt[3]<0 && Target.In.ADC.Bus_Sat_Mask==2 && Target.In.Dc_Bus_Volt_Valid_Mask==1);
    CHECK(!Target.RTE.Calls && Target.ADC.First.Sample==1 && !Target.Out.Gate_Req.is_Valid);

    CHECK(!Test_Standby_ADC(&Target,&Raw));
    Raw.IRQ_Time+=100;
    Raw.ADC[2]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && Target.Out.Flt==PE_F_SENSOR);
    CHECK(Target.In.Cur_Phs_Valid_Mask==0x37 && Target.In.ADC.Sat_Mask==8 && Target.RTE.Drive.Bad_Phs_Mask==8);
    CHECK(Target.Out.e_Mode==PE_FAILURE && !Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK && !Target.RTE.Drive.Cur_Phs_Flt[3].is_Confirm);
    CHECK(Target.ADC.First.Evt==Target.In.Evt && Target.ADC.First_Data.Raw[2]==4095);
    /* 正常就绪帧只改变一个通道，区分坏参考、超量程和负压。 */
    for (int i=0;i<5;++i) {
        Struct_F28335_Raw Raw_X=Test_Sample();
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
        if (i==0) { Raw_X.ADC[11]=Raw_X.ADC[10]; Raw_X.ADC[6]=4095; }
        if (i==1) Raw_X.ADC[6]=4096;
        if (i==2) Raw_X.ADC[6]=4;
        if (i==3) Raw_X.ADC[1]=20;
        if (i==4) Raw_X.ADC[1]=4000;
        CHECK(F28335_Target_IO_Step(&Target,&Raw_X)==PE_WAIT && !Target.RTE.is_Acquired);
        if (i<=2) CHECK(Target.In.ADC.Bus_Failed_Mask && Target.In.ADC.Bus_Sat_Mask==(i==0));
        if (i==3) CHECK(Target.In.ADC.Low_Mask==1);
        if (i==4) CHECK(Target.In.ADC.High_Mask==1);
        F28335_Target_Finish(&Target,0);
    }
    return 0;
}

static int Test_ADC_Concurrent(void)
{
    Struct_F28335_Target Start;
    Struct_F28335_Raw Raw_R;
    CHECK(!Test_Standby_ADC(&Start,&Raw_R));
    Struct_F28335_Target Target=Start;
    /* 原码值不变也可完成下一次转换。只在实际取得并消费新样本时更新历史。 */
    /* 从已校零的待机快照准备切版，质量门只读取本拍原码。 */
    Struct_Param_Calib Param_Calib={1,1,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(Param_Calib_Step(&Target.RTE,Param_Calib)==PE_IDLE);
    Param_Calib.e_Action=PE_APPLY; ++Param_Calib.ID;
    CHECK(Param_Calib_Step(&Target.RTE,Param_Calib)==PE_READY);
    /* 未收到命令不能充当明确禁用。原质量矩阵统一从显式禁用开始。 */
    Struct_F28335_Target Missing=Target;
    CHECK(F28335_Target_IO_Step(&Missing,&Raw_R)==PE_OK);
    F28335_Target_Finish(&Missing,0);
    CHECK(Missing.RTE.Param_Calib.e_Status==PE_DENIED && !Missing.In.Drive_Cmd.is_Valid);
    Target.Drive_Cmd_Ovrd.enb=true; /* 冷建后的本地使能为低 */
    for (int k=0;k<7;++k) {
        Struct_F28335_Target Trial=Target;
        Struct_F28335_Raw Raw_X=Raw_R;
        Raw_X.IRQ_Time+=100;
        if (k==1) Raw_X.ADC[11]=Raw_X.ADC[10];
        if (k==2) Raw_X.ADC[1]=4095;
        if (k==3) Raw_X.ADC[1]=40;
        if (k==4) Raw_X.ADC[1]=4000;
        if (k==5) Raw_X.ADC[1]=4096;
        if (k==6) Raw_X.ADC[6]=4;
        CHECK(F28335_Target_IO_Step(&Trial,&Raw_X)==PE_OK);
        F28335_Target_Finish(&Trial,0);
        CHECK(Trial.RTE.Param_Calib.e_Status==(k?PE_DENIED:PE_APPLIED));
        CHECK(Trial.RTE.Active.Ver==(k?1U:2U) && Trial.RTE.PWM.is_Inhibit_Cmd);
        if (!k) CHECK(Trial.RTE.Param_Calib.Applied_Evt==Trial.In.Evt && !Trial.Out.Flt);
    }
    Target=Start;
    Struct_F28335_Raw Same=Raw_R;
    Same.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Same)==PE_OK && !Target.Out.Flt);
    CHECK(Target.Samples==Start.Samples+1U && Target.RTE.Drive.ADC_Sample==Target.Samples);
    CHECK(Target.RTE.Sample==Target.Samples && Target.ADC_Misses==Start.ADC_Misses);
    Target=Start;
    Struct_F28335_Raw Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.ADC[2]=4095; /* U 不可信 */
    Bad.ADC[1]+=1100; /* A 相有效，超过 18 A */
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Out.e_Mode==PE_FAILURE);
    CHECK(Target.Out.Flt==(PE_F_SENSOR|PE_F_PHASE));
    CHECK(Target.RTE.Drive.Bad_Phs_Mask==8 && Target.RTE.Drive.Over_Phs_Mask==1 && !Target.Out.Gate_Req.is_Valid);
    CHECK(Target.RTE.Drive.Cur_Phs_Flt[0].is_Confirm && !Target.RTE.Drive.Cur_Phs_Flt[3].is_Confirm);
    CHECK(Target.ADC.First_Data.Raw[1]==Bad.ADC[1] && Target.ADC.First.Sat_Mask==8);
    CHECK(!Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK && Target.RTE.PWM.is_Inhibit_Cmd);
    Struct_Drive_In In=Target.In;
    Struct_Window_State Window=PC_Window_Build(&In);
    Struct_Drive_Out Out;
    const uint32_t Calls=Target.RTE.Calls;
    CHECK(Drive_RTE_Step(&Target.RTE,&In,&Window,&Out)==PE_DUPLICATE && Target.RTE.Calls==Calls);
    CHECK(!Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);

    /* 可信电流恢复到安全值，但 BSW 尚未给出 U 的窗口恢复证据。 */
    Struct_Drive_In Good=Start.In;
    for (int k=0;k<4;++k) {
        ++Good.Evt; ++Good.Sample;
        Good.ADC.Evt=Good.Evt;
        Good.ADC.Sample=Good.Sample;
        Good.Time.Sample_Time[0]+=100;
        Good.Time.Sample_Time[1]+=100;
        Good.Time.Pos_Time+=100;
        Good.ADC.Time=Good.Time.Sample_Time[0];
        Good.ADC.Recovery_Mask=k ? 255U : 247U;
        Out=(Struct_Drive_Out){0};
        Drive_Ctrl_Fbk_Step(&Target.RTE.Drive,&Target.RTE.Active,&Good,&Out);
        CHECK(Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK==(k==3));
        CHECK(Target.RTE.Drive.Flt_Latched==(PE_F_PHASE|PE_F_SENSOR));
    }
    for (int j=0;j<7;++j) {
        Target=Start;
        In=Target.In;
        if (j==0) ++In.ADC.Evt;
        if (j==1) ++In.ADC.Sample;
        if (j==2) ++In.ADC.Inst;
        if (j==3) ++In.ADC.Time;
        if (j==4) ++In.ADC.Ver;
        if (j==5) In.ADC.Ver=0;
        if (j==6) { /* 同一个 ADC 样本号，只有事件号增长。 */
            ++In.Evt; ++In.ADC.Evt;
        }
        if (j!=6) Target.RTE.Drive.is_ADC_Seen=false;
        CHECK(Drive_Ctrl_Step(&Target.RTE.Drive,&Target.RTE.Active,&In,false,&Out)==PE_OK);
        CHECK((Out.Flt&(PE_F_FRAME|PE_F_SENSOR))==(PE_F_FRAME|PE_F_SENSOR));
        CHECK(Out.e_Mode==PE_FAILURE && !Out.Gate_Req.is_Valid && !Target.RTE.Drive.Cur_Phs_Flt[0].is_Release_OK);
    }
    Target=Start;
    Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.is_ADC_Ready=false;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && (Target.Out.Flt&PE_F_FRAME));
    CHECK(Target.RTE.PWM.is_Inhibit_Cmd && !Target.Out.Gate_Req.is_Valid && Target.Out.e_Mode==PE_FAILURE);
    CHECK(Target.ADC_Misses==Start.ADC_Misses+1U && Target.Samples==Start.Samples);
    CHECK(Target.RTE.Drive.ADC_Sample==Start.RTE.Drive.ADC_Sample);
    CHECK(Target.In.ADC.Reason==PE_ADC_MISSING && !Target.In.ADC.Received_Mask && !Target.ADC.Frame.Scale);
    CHECK(!Target.In.Sample && !Target.ADC.First_Data.Raw[1] && !Target.In.ADC.Sat_Mask);
    Bad.IRQ_Time+=100;
    Bad.is_ADC_Ready=true;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Out.e_Mode==PE_FAILURE);
    CHECK((Target.Out.Flt&PE_F_FRAME) && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.RTE.Drive.ADC_Sample==Start.Samples+1U && Target.ADC_Misses==Start.ADC_Misses+1U);
    CHECK(!Target.In.ADC.Reason && !Target.Out.Gate_Req.is_Valid && Target.ADC.First.Reason==PE_ADC_MISSING);
    Target=Start;
    Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.ADC[8]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Dc_Cur_Valid_Mask==1);
    CHECK(Target.In.ADC.Sat_Mask==128 && !Target.Out.Flt && Target.In.Cur_Phs_Valid_Mask==63);
    for (int k=0;k<3;++k) {
        Struct_Drive_State Copy=Start.RTE.Drive;
        In=Start.In;
        ++In.Evt; ++In.Sample; In.ADC.Evt=In.Evt; In.ADC.Sample=In.Sample;
        In.Time.Pos_Time+=100;
        if (k==0) In.Inst++;
        if (k==1) In.Time.Sample_Time[1]++;
        if (k==2) In.ADC.Reason=PE_ADC_REFERENCE;
        Out=(Struct_Drive_Out){0};
        CHECK(!Drive_Ctrl_Fbk_Step(&Copy,&Start.RTE.Active,&In,&Out));
        CHECK(Out.Flt&PE_F_SENSOR);
        if (k<2) CHECK((Out.Flt&PE_F_FRAME) && Copy.ADC_Sample==Start.RTE.Drive.ADC_Sample);
        else CHECK(Out.Flt&PE_F_BUS);
    }

    /* 工程帧已接纳后首次切原始采样，未绑定的版本不能直接沿用。 */
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_F28335_Target Mixed;
    CHECK(F28335_Target_Init(&Mixed,&Cfg)==PE_OK);
    Struct_Drive_In Ext=PC_Frame_Build(&Mixed.RTE,0,0,Test_Bus,3);
    CHECK(F28335_Target_PWM_Step(&Mixed,0,&Ext)==PE_OK && !Mixed.Out.Flt);
    Struct_F28335_Raw Raw=Raw_R;
    Raw.IRQ_Time=100;
    CHECK(F28335_Target_IO_Step(&Mixed,&Raw)==PE_OK && (Mixed.Out.Flt&PE_F_FRAME));
    CHECK(!Mixed.Out.Gate_Req.is_Valid && Mixed.RTE.Drive.ADC_Ver==0);
    /* 原始流中插入同版本、下一样本的帧。回到板级流时计数器会给出相同样本号。 */
    Mixed=Start;
    Raw=Raw_R;
    Raw.IRQ_Time+=100;
    Ext=PC_Frame_Build(&Mixed.RTE,Mixed.Entries,Raw.IRQ_Time,Test_Bus,3);
    Ext.Sample=Mixed.Samples+1;
    Ext.ADC=(Struct_ADC_Quality){.Inst=Ext.Inst,.Ver=Mixed.RTE.Drive.ADC_Ver,
        .Evt=Ext.Evt,.Sample=Ext.Sample,.Time=Raw.IRQ_Time,.Received_Mask=255,
        .Recovery_Mask=255,.is_Offs_Ready=true};
    Ext.Theta_Mech=Mixed.In.Theta_Mech;
    CHECK(F28335_Target_PWM_Step(&Mixed,Raw.IRQ_Time,&Ext)==PE_OK && !Mixed.Out.Flt);
    CHECK(Mixed.RTE.Drive.ADC_Sample==Ext.Sample);
    CHECK(F28335_Target_IO_Step(&Mixed,&Raw)==PE_OK && (Mixed.Out.Flt&PE_F_FRAME));
    CHECK(Mixed.Samples==Ext.Sample && !Mixed.Out.Gate_Req.is_Valid);
    return 0;
}

static int Test_CAN(void)
{
    Struct_CAN_FIFO RxQ={0};
    CCE_Fail=1;
    CHECK(!F28335_CAN_Init() && !ECanaRegs.CANME.all && !ECanaRegs.CANGIM.all);
    CCE_Fail=2;
    CHECK(!F28335_CAN_Init() && !ECanaRegs.CANME.all && !ECanaRegs.CANGIM.all);
    CCE_Fail=0;
    CHECK(F28335_CAN_Init());
    CHECK(SysCtrlRegs.PCLKCR0.bit.ECANAENCLK && GpioCtrlRegs.GPAQSEL2.bit.GPIO30==3);
    CHECK(GpioCtrlRegs.GPAMUX2.bit.GPIO30==1 && GpioCtrlRegs.GPAMUX2.bit.GPIO31==1);
    CHECK(ECanaRegs.CANBTC.all==0x4013dUL && ECanaRegs.CANMC.all==0x2480UL);
    CHECK(ECanaRegs.CANME.all==0xdf000002UL && ECanaRegs.CANMIM.all==2 && ECanaRegs.CANMD.all==2);
    CHECK(ECanaRegs.CANGIM.all==1 && ECanaRegs.CANMIL.all==0 && ECanaMboxes.MBOX1.MSGID.all==0x00400000UL);
    CHECK(ECanaMboxes.MBOX31.MSGID.all==(0xe0UL<<18) && ECanaMboxes.MBOX30.MSGCTRL.all==4);
    CHECK(ECanaMboxes.MBOX28.MSGID.all==(0xf0UL<<18) && ECanaMboxes.MBOX24.MSGID.all==(0xf4UL<<18));
    F28335_CAN_Read(&RxQ,100);
    CHECK(!RxQ.Write);
    ECanaRegs.CANRMP.all=ECanaRegs.CANRML.all=6;
    ECanaMboxes.MBOX1.MDL.all=0xff83ff01UL;
    ECanaMboxes.MBOX1.MDH.all=0xdeadbeefUL;
    F28335_CAN_Read(&RxQ,200);
    CHECK(RxQ.Slot[0].Rx_us==200);
    CHECK(RxQ.Write==1 && RxQ.Slot[0].MDL==0xff83ff01UL && RxQ.Lost==1);
    CHECK(ECanaRegs.CANRMP.all==4 && ECanaRegs.CANRML.all==4);
    ECanaRegs.CANRMP.all|=2;
    CAN_Overwrite=1;
    F28335_CAN_Read(&RxQ,300);
    CHECK(RxQ.Write==2 && RxQ.Slot[1].MDL==0xfc180005UL && RxQ.Unstable==1);
    ECanaRegs.CANRMP.all|=2;
    CAN_Overwrite=2;
    F28335_CAN_Read(&RxQ,400);
    CHECK(RxQ.Write==2 && RxQ.Unstable==3 && ECanaRegs.CANRMP.all==6);
    F28335_CAN_Read(&RxQ,500);
    CHECK(RxQ.Overflow==1 && RxQ.Write==2 && RxQ.Slot[0].MDL==0xff83ff01UL);
    Struct_CAN_Data Data={0x41011,0x111000fe};
    CHECK(F28335_CAN_Send(PE_CAN_E0,&Data) && ECanaRegs.CANTRS.all==0x80000000UL);
    Data.MDL=0;
    CHECK(!F28335_CAN_Send(PE_CAN_E0,&Data) && ECanaMboxes.MBOX31.MDL.all==0x41011UL);
    ECanaRegs.CANES.all=0x40000UL;
    CHECK(!F28335_CAN_Send(PE_CAN_E1,&Data));
    return 0;
}

#if PE_INTEGRATION_TEST
TestPie PieCtrlRegs;
TestVector PieVectTable;
unsigned IER, IFR, Interrupts=1, Watchdog=1, PLL, Divider;
static bool is_Clk_Conflict;
static bool is_Startup_Timeout, is_Initial_IRQ;
static unsigned Nested, Break_At, Seen_Write;

void InitPieCtrl(void)
{
    PieCtrlRegs=(TestPie){0};
    IER=IFR=0xffffU;
}

void InitPieVectTable(void)
{
    PieVectTable=(TestVector){0};
    /* 仅模拟外设时钟冲突，不修改目标实例或控制许可。 */
    if (is_Clk_Conflict) SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC=1;
}

void IT_CAN_Preempt(unsigned Stage, unsigned Write)
{
    if (Nested!=1 || Stage!=Break_At || !Interrupts || IER!=M_INT3 || !PieCtrlRegs.PIEIER3.bit.INTx1) return;
    Seen_Write=Write;
    Nested=2;
    Interrupts=0;
    PieVectTable.EPWM1_INT();
    if (!Interrupts && PieCtrlRegs.PIEACK.all==PIEACK_GROUP3 && IER==M_INT3) Nested=3;
    Interrupts=1;
}

void IT_Interrupt_Enable(void)
{
    Interrupts=1;
    if (Nested==1) {
        IT_CAN_Preempt(0,0);
        return;
    }
    if (is_Initial_IRQ || is_Startup_Timeout || !SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC) return;
    is_Initial_IRQ=true;
    Test_Setup_Sample();
    AdcRegs.ADCST.bit.INT_SEQ1=0; /* 首次中断先于 ADC 完整首帧 */
    Test_PWM_Zero_Load();
    PieVectTable.EPWM1_INT();
}

int IT_Board_Valid(Struct_F28335_Target *Target, const volatile uint32_t *Idle, void (*Background)(void))
{
    CHECK(!Watchdog && PLL==10 && Divider==2 && !IFR && *Idle==0);
    CHECK(SysCtrlRegs.PCLKCR3.bit.CPUTIMER2ENCLK==1 && Timer.TCR.bit.TIE==0);
    CHECK(Timer.PRD.all==UINT32_MAX && Timer.TPR.all==149 && !Timer.TPRH.all && Timer.TCR.bit.TRB);
    if (CCE_Fail) {
        CHECK(Target->e_Status==PE_INVALID && Target->RTE.PWM.is_Inhibit_Cmd && (Target->Out.Flt&PE_F_CONFIG));
        CHECK(!IER && !Interrupts && !PieVectTable.ECAN0INTA && !PieVectTable.EPWM1_INT);
        CHECK(!SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC && !(GpioCtrlRegs.GPAMUX1.all&0xffffffUL));
        return 0;
    }
    if (is_Clk_Conflict) {
        CHECK(Target->e_Status==PE_INVALID && Target->RTE.PWM.is_Inhibit_Cmd && (Target->Out.Flt&PE_F_CONFIG));
        CHECK(!IER && !Interrupts && !PieVectTable.EPWM1_INT && Timer.TCR.bit.TSS);
        return 0;
    }
    if (is_Startup_Timeout) {
        CHECK(Target->e_Status==PE_INVALID && (Target->Out.Flt&PE_F_CONFIG) && !Target->Entries);
        CHECK(!Interrupts && !(GpioCtrlRegs.GPAMUX1.all&0xffffffUL));
        CHECK((GpioCtrlRegs.GPADIR.all&0xfffU)==0xfffU);
        return 0;
    }
    CHECK(Target->e_Status==PE_WAIT && Target->RTE.PWM.is_Inhibit_Cmd && Target->TBPRD==7500);
    CHECK(PieVectTable.EPWM1_INT==ePWM_ISR && Interrupts && IER==(M_INT3|M_INT9));
    CHECK(PieVectTable.ECAN0INTA==eCAN0_ISR && PieCtrlRegs.PIEIER9.bit.INTx5);
    CHECK(SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC && !Timer.TCR.bit.TSS);
    CHECK(EPwm1Regs.ETSEL.bit.INTSEL==ET_CTR_ZERO && EPwm1Regs.ETSEL.bit.INTEN);
    CHECK(EPwm1Regs.ETPS.bit.INTPRD==ET_1ST && PieCtrlRegs.PIEIER3.bit.INTx1);
    CHECK(Target->Entries==1 && !Target->Completed && !Target->Samples);
    CHECK((GpioCtrlRegs.GPAMUX1.all&0xffffffUL)==0x555555UL);
    CHECK(Target->RTE.Active.Cfg.is_Bootstrap && Target->RTE.Active.Cfg.Charge_Time==200000U);
    const uint32_t Initial_Time=Target->In.Now;
    Background();
    CHECK(*Idle==1 && Target->Entries==1);
    const Struct_Param_Calib Edit={1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Req(&Target->RTE,Edit)==PE_QUEUED);
    /* 从安装好的中断向量进入。ISR 不处理后台的 QUEUED 请求。 */
    Test_Setup_Sample();
    EPwm1Regs.ETCLR.bit.INT=0;
    PieCtrlRegs.PIEACK.all=0;
    Timer.TIM.all=UINT32_MAX-99U;
    PieVectTable.EPWM1_INT();
    CHECK(Target->In.Now==Initial_Time+100 && Target->Entries==2 && Target->Completed==1 && !Target->In.Drive_Cmd.is_Enb);
    CHECK(Transfers==2 && Target->In.Cur_Phs_Valid_Mask==63 && Target->In.Dc_Bus_Volt_Valid_Mask==3);
    CHECK(Target->RTE.Param_Calib.e_Status==PE_QUEUED && Target->RTE.PWM.is_Inhibit_Cmd && *Idle==1);
    CHECK(EPwm1Regs.ETCLR.bit.INT && PieCtrlRegs.PIEACK.all==PIEACK_GROUP3);
    for (int i=0;i<6;++i) CHECK(Phs[i]->AQCSFRC.all==5 && !Phs[i]->CMPA.half.CMPA);
    Background();
    CHECK(Target->RTE.Param_Calib.e_Status==PE_IDLE && *Idle==2 && Target->RTE.Param_Calib.Pending.Mtr.Rs==0.3f);
    Background();
    CHECK(*Idle==3 && Target->RTE.Active.Ver==1 && Target->RTE.Active.Mtr.Rs==0.1f);
    Test_Setup_Sample();
    EPwm1Regs.ETCLR.bit.INT=0;
    PieCtrlRegs.PIEACK.all=0;
    EPwm6Regs.TZFLG.bit.OST=1;
    Timer.TIM.all=UINT32_MAX-199U;
    PieVectTable.EPWM1_INT();
    CHECK(Transfers==2 && EPwm1Regs.ETCLR.bit.INT && PieCtrlRegs.PIEACK.all==PIEACK_GROUP3);
    CHECK(Target->In.Now==Initial_Time+200 && Target->Entries==3 &&
          Target->Trip_Phs_Mask==32 && Target->RTE.Drive.Trip_Bridge_Mask==2);
    CHECK((Target->Out.Flt&PE_F_TRIP) && Target->RTE.PWM.is_Inhibit_Cmd && EPwm6Regs.TZFLG.bit.OST);
    Struct_Drive_Cfg Rst=Product_Cfg_Default();
    Rst.is_Bootstrap=true;
    CHECK(F28335_Target_Init(Target,&Rst)==PE_OK);
    EPwm6Regs.TZFLG.bit.OST=0;
    Test_Setup_Sample();
    AdcRegs.ADCST.bit.INT_SEQ1=0;
    PieVectTable.EPWM1_INT();
    CHECK(Target->e_Status==PE_WAIT && Target->RTE.PWM.is_Inhibit_Cmd && !Target->Completed);
    /* 两层真实 ISR。模拟硬件在 CAN 入口置 INTM、保存 IER，返回时恢复。 */
    Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
    ECanaMboxes.MBOX1.MDL.all=0x0000fe00UL;
    ECanaRegs.CANRMP.all=2;
    const unsigned Saved=IER;
    Nested=1;
    Interrupts=0;
    PieVectTable.ECAN0INTA();
    CHECK(!Interrupts && Nested==3 && PieCtrlRegs.PIEACK.all==PIEACK_GROUP9);
    CHECK(Target->Entries==2 && Target->Com.Rx.Write==1 && !Target->Com.is_Seen && !Target->In.Drive_Cmd.Owner);
    IER=Saved;
    Interrupts=1;
    Background();
    CHECK(Target->Com.Cmd.is_Ready && !Target->In.Drive_Cmd.Owner);
    /* 在读完邮箱、写完槽、更新索引后分别挂起主控。每次只消费已发布的版本。 */
    for (Break_At=1;Break_At<=3;++Break_At) {
        Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
        ECanaRegs.CANRMP.all=2;
        const uint16_t Write=Target->Com.Rx.Write;
        const uint32_t Entry=Target->Entries;
        Nested=1;
        Interrupts=0;
        PieVectTable.ECAN0INTA();
        CHECK(Nested==3 && !Interrupts && Target->Entries==Entry+1 && PieCtrlRegs.PIEACK.all==PIEACK_GROUP9);
        CHECK(Seen_Write==(unsigned)Write+(Break_At==3?1U:0U) && Target->Com.Rx.Write==Write+1U);
        CHECK(Target->Com.Rx.Read==Write && Target->Com.Last_HB==254);
        IER=Saved;
        Interrupts=1;
        Background();
        CHECK(Target->Com.Rx.Read==Target->Com.Rx.Write && !Target->Com.Cmd.is_Ready);
    }
    for(unsigned k=0;k<2202;++k) {
        Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
        Timer.TIM.all=UINT32_MAX-1000U-100U*k;
        PieVectTable.EPWM1_INT();
        Background();
        ECanaRegs.CANTRS.all=0;
    }
    CHECK(Target->Out.e_Mode==PE_STANDBY && Target->Com.Last_HB==254 && Target->In.Drive_Cmd.Owner==PE_INPUT_CAN);
    ECanaMboxes.MBOX1.MDL.all=0x0064ff01UL;
    ECanaRegs.CANRMP.all=2;
    PieVectTable.ECAN0INTA();
    IER=Saved;
    Interrupts=1;
    Background();
    Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
    PieVectTable.EPWM1_INT();
    CHECK(Target->Out.e_Mode==PE_BOOTSTRAP && Target->In.Drive_Cmd.Target==1 && !Target->Out.Flt);
    /* 真实后台供给 10 ms 心跳。满 200 ms 的同拍恢复死区和 50% PWM。 */
    const uint32_t Begin=Target->Com.Now;
    for (unsigned k=1;k<=2000;++k) {
        Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
        Timer.TIM.all=UINT32_MAX-Begin-100U*k;
        if (!(k%100)) {
            ECanaMboxes.MBOX1.MDL.all=0x00640009UL|((k/100U-1U)<<8);
            ECanaRegs.CANRMP.all=2;
            PieVectTable.ECAN0INTA();
            IER=Saved;
            Interrupts=1;
            Background();
        }
        Test_PWM_Zero_Load();
        PieVectTable.EPWM1_INT();
        CHECK(!Target->Out.Flt && Target->Out.e_Mode==(k<2000?PE_BOOTSTRAP:PE_RUN));
        for (unsigned i=0;i<6;++i) {
            CHECK(Phs[i]->CMPA.half.CMPA==3750);
            if (k<2000) CHECK(Phs[i]->AQCSFRC.all==(i%3==k%3?1U:5U) && !Phs[i]->DBCTL.all);
            else {
                /* 第 2000 个自举请求选中 B/V。ISR 已切 DB，旧强制须保留到下一零点。 */
                CHECK(Phs[i]->AQ_Active == ((i==1 || i==4) ? 1U : 5U));
                CHECK(!Phs[i]->AQCSFRC.all && Phs[i]->DBCTL.all==11U && !Phs[i]->AQSFRC.bit.RLDCSF);
                CHECK(Target->Out.Gate_Req.Duty.X[i]==0.5f);
            }
        }
        Background();
        if(k>100 && !(Target->Com.Ticks%10)) CHECK((ECanaRegs.CANTRS.all&0x1f000000UL)==0x1f000000UL);
        ECanaRegs.CANTRS.all=0;
    }
    CHECK(!Target->Out.is_Cur_Ctrl_Called && Target->Out.Gate_Req.is_Permit);
    CHECK(Target->Out.Gate_Req.e_Gate==PE_GATE_PWM && Target->Out.Gate_Req.is_Valid);
    CHECK(!Target->RTE.PWM.is_Inhibit_Cmd && Target->Out.Gate_Req.Load_ID==Target->In.Time.Load_ID);
    /* 寄存器替身只模拟零点装载，不能证明引脚翻转时刻。 */
    Test_PWM_Zero_Load();
    for (int i=0;i<6;++i) CHECK(!Phs[i]->AQ_Active && Phs[i]->DBCTL.all==0xb);
    /* 新心跳改变模式，收回使能。保持高电平不能再次启动。 */
    ECanaMboxes.MBOX1.MDL.all=0x02581405UL;
    ECanaRegs.CANRMP.all=2;
    PieVectTable.ECAN0INTA();
    IER=Saved;
    Interrupts=1;
    Background();
    do {
        Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
        PieVectTable.EPWM1_INT();
        CHECK(Target->Out.e_Mode==PE_STANDBY && Target->RTE.PWM.is_Inhibit_Cmd && !Target->Com.is_Scope);
        /* 直接核对 ISR 出口，不借下一次零点补做封波。 */
        CHECK(F28335_ePWM_Is_Inhibited());
        Background();
        CHECK(!(ECanaRegs.CANTRS.all&0x1f000000UL));
        ECanaRegs.CANTRS.all=0;
    } while (Target->Com.Ticks!=99);
    /* 在业务组到期的同一出口叠加 F16 和 UVW OST。 */
    Test_ADC_Sample(ADC_Vectors[ADC_ZERO_STARTUP]);
    Timer.TIM.all=UINT32_MAX-Target->Com.Last_us-199999U;
    EPwm6Regs.TZFLG.bit.OST=1;
    PieVectTable.EPWM1_INT();
    CHECK(Target->Out.e_Mode==PE_FAILURE && Target->RTE.PWM.is_Inhibit_Cmd);
    CHECK((Target->Out.Flt&(PE_F_TRIP|PE_F_LINK))==(PE_F_TRIP|PE_F_LINK));
    Background();
    CHECK(ECanaMboxes.MBOX31.MDL.all==5U && !(ECanaMboxes.MBOX31.MDH.all&0xff00U));
    CHECK(ECanaRegs.CANTRS.all & 0x80000000UL);
    EPwm6Regs.TZFLG.bit.OST=0;
    /* 重新走真实启动体，模拟首个中断在等待上限内没有到达。 */
    CCE_Fail=1;
    CHECK(!IT_Board_Start());
    CCE_Fail=2;
    CHECK(!IT_Board_Start());
    CCE_Fail=0;
    is_Startup_Timeout=true;
    CHECK(!IT_Board_Start());
    return 0;
}
#endif

int Test_Case_Step(const char *Case_Name)
{
#if PE_INTEGRATION_TEST
    if (!strcmp(Case_Name, "board") || !strcmp(Case_Name, "clock_conflict")) {
        is_Clk_Conflict = !strcmp(Case_Name, "clock_conflict");
        return IT_Board_Start();
    }
#endif
    if (!strcmp(Case_Name, "can")) return Test_CAN();
    if (!strcmp(Case_Name, "adc_sources")) return Test_ADC_Sources();
    if (!strcmp(Case_Name, "adc_switch")) return Test_ADC_Switch();
    if (!strcmp(Case_Name, "adc_evidence")) return Test_ADC_Evidence();
    if (!strcmp(Case_Name, "adc_concurrent")) return Test_ADC_Concurrent();
    if (!strcmp(Case_Name, "acquisition")) return Test_Acquisition();
    if (!strcmp(Case_Name, "overlap")) return Test_Overlap();
    if (!strcmp(Case_Name, "resolver")) return Test_Resolver();
    if (!strcmp(Case_Name, "rdc_faults")) return Test_RDC_Flt();
    if (!strcmp(Case_Name, "zero")) return Test_ADC_Zero();
    if (!strcmp(Case_Name, "zero_fail")) return Test_ADC_Zero_Fail();
    if (!strcmp(Case_Name, "pwm")) return Test_PWM();
    if (!strcmp(Case_Name, "trips")) return Test_Trips();
    return 2;
}
