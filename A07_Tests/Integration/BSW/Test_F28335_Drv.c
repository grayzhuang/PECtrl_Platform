/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_F28335_Drv.c
 * @brief F28335 寄存器替身、采集与启动中断集成测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_F28335_Drv_Internal.h"
#include "Test_Intf.h"
#include "F28335_ADC_Vectors.h"

const float Test_Bus[2] = {48,48};

struct EPWM_REGS EPwm1Regs, EPwm2Regs, EPwm3Regs, EPwm4Regs, EPwm5Regs, EPwm6Regs;
struct EPWM_REGS *const Phs[] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};
TestAdc AdcRegs;
TestSpi SpiaRegs;
TestGpio GpioDataRegs, GpioCtrlRegs;
TestClock SysCtrlRegs;
TestCanBoxes ECanaMboxes;
TestCan ECanaRegs;
static TestTimer Timer;
static unsigned CCE_Fail, CAN_Overwrite;

/** @brief 分别阻止 CCE 置位或清零，让初始化在进入或退出配置模式时超时。 */
void Test_CAN_CCE(void)
{
    if (ECanaRegs.CANMC.all & 0x1000U) {
        if (CCE_Fail != 1) ECanaRegs.CANES.all |= 16U;
    } else if (CCE_Fail != 2) ECanaRegs.CANES.all &= ~16UL;
}

/** @brief 将模拟时钟推进 90 μs 后改写邮箱并重置待收位，用于识别新数据沿用旧时标。 */
void Test_CAN_Overwrite(void)
{
    if (CAN_Overwrite) {
        --CAN_Overwrite;
        Timer.TIM.all -= 90U; /* 第二帧覆盖邮箱时，模拟 Timer 2 又走过 90 μs。 */
        ECanaMboxes.MBOX1.MDL.all = 0xfc180005UL;
        ECanaRegs.CANRMP.all |= 2U;
    }
}
static bool is_Freeze;
static uint16_t Rx[2], Replies, Transfers;

/** @brief 仅在测试触发过零时复制六路强制影子值，以区分待装载命令和当前生效值。 */
void Test_PWM_Zero_Load(void)
{
    for (int i = 0; i < 6; ++i) Phs[i]->AQ_Active = (uint16_t)Phs[i]->AQCSFRC.all;
}
/* 只在 overlap 中按读计时器的轮次注入外设事件。 */
static struct {
    Struct_F28335_Raw *Raw;
    uint16_t Poll, First, Last, Overflow, Ready;
    bool is_Early, is_Cleared;
} Schedule;

/** @brief 按轮询次数驱动 ADC 就绪与 SPI 应答或溢出，停表时仍推进轮次以检验次数上限。 */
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

/**
 * @brief 将独立的模拟采样码装入 ADC 寄存器替身。
 *
 * @param[in]  Codes  按 ADCRESULT 顺序排列的 12 个采样码
 */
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

/** @brief 准备板级采集所需的 ADC 和 SPI 寄存器替身。 */
static void Test_Setup_Sample(void)
{
    Test_ADC_Sample(ADC_Vectors[ADC_PHASE_ORDER]);
}

/** @brief 先模拟过零装载并准备采样寄存器，再由正式采集入口填充原码帧。 */
Struct_F28335_Raw Test_Sample(void)
{
    /* 直接采集用例从已运行时基的零点取样，启动时序由真实 main 的用例覆盖。 */
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    Test_PWM_Zero_Load();
    Test_Setup_Sample();
    Struct_F28335_Raw Raw = {0};
    F28335_Drv_Acquire(&Raw);
    return Raw;
}

/** @brief 早取后改写 ADC 替身结果，配合延迟就绪与缺帧场景检查出口是否漏读或重复读取。 */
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

/** @brief 检查原码采集、就绪标志和异常路径。 */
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

/** @brief 验证旋变位置帧拼接与读数状态。 */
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

/** @brief 检查旋变故障字和异常位置的诊断证据。 */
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

/** @brief 检查 eCAN 邮箱配置、接收覆盖和发送条件。 */
static int Test_CAN(void)
{
    Struct_CAN_FIFO RxQ={0};
    CHECK(F28335_Drv_Init(7500));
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
    /* 只在邮箱覆盖时推进时标，重读的数据和时标必须属于同一帧。 */
    Timer.TIM.all=UINT32_MAX-300U;
    is_Freeze=true;
    CAN_Overwrite=1;
    F28335_CAN_Read(&RxQ,300);
    is_Freeze=false;
    CHECK(RxQ.Write==2 && RxQ.Slot[1].MDL==0xfc180005UL && RxQ.Unstable==1);
    CHECK(RxQ.Slot[1].Rx_us==390U && RxQ.Slot[0].Rx_us==200U);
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
    /* 用未分配的邮箱 29 覆盖初始化写值，区分漏写、误写和掩码错误。 */
    ECanaRegs.CANTRR.all=0x20000000UL;
    ECanaRegs.CANES.all=0;
    Struct_F28335_Raw Raw={0};
    Raw.is_Bus_Off=true;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC=1;
    Test_PWM_Zero_Load();
    Test_Setup_Sample();
    F28335_Drv_Acquire(&Raw);
    CHECK(!Raw.is_Bus_Off && ECanaRegs.CANTRR.all==0x20000000UL);
    ECanaRegs.CANES.all=0x40000UL;
    CHECK(!F28335_CAN_Send(PE_CAN_E1,&Data));
    Test_Setup_Sample();
    F28335_Drv_Acquire(&Raw);
    CHECK(Raw.is_Bus_Off && ECanaRegs.CANTRR.all==0xdf000000UL);
    return 0;
}

#if PE_INTEGRATION_TEST
TestPie PieCtrlRegs;
TestVector PieVectTable;
unsigned IER, IFR, Interrupts=1, Watchdog=1, PLL, Divider;
static bool is_Clk_Conflict;
static bool is_Startup_Timeout, is_Initial_IRQ;
static unsigned Nested, Break_At, Seen_Write;

/** @brief 清空 PIE 替身并预置非零 IER、IFR，使启动代码遗漏清理时可被检测。 */
void InitPieCtrl(void)
{
    PieCtrlRegs=(TestPie){0};
    IER=IFR=0xffffU;
}

/** @brief 清空向量表，可提前开启 TBCLKSYNC 触发驱动启动冲突。 */
void InitPieVectTable(void)
{
    PieVectTable=(TestVector){0};
    /* 仅模拟外设时钟冲突，不修改目标实例或控制许可。 */
    if (is_Clk_Conflict) SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC=1;
}

/** @brief 在邮箱复制、队列写入或索引发布处插入 PWM 中断，记录抢占时可见的写序号。 */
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

/** @brief 在开中断钩子内触发嵌套抢占，或按启动条件注入 ADC 尚未就绪的首拍。 */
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

/** @brief 从已安装向量驱动中断和后台，核对启动放行、抢占顺序、自举交接与跳闸撤权。 */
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
    CHECK(Param_Active_Get(&Target->RTE)->Cfg.is_Bootstrap && Param_Active_Get(&Target->RTE)->Cfg.Charge_Time==200000U);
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
    CHECK(Target->RTE.Param_Calib.e_Status==PE_IDLE && *Idle==2 && Target->RTE.Param_Bank.Param[Target->RTE.Param_Bank.Active_Idx ^ 1U].Mtr.Rs==0.3f);
    Background();
    CHECK(*Idle==3 && Param_Active_Get(&Target->RTE)->Ver==1 && Param_Active_Get(&Target->RTE)->Mtr.Rs==0.1f);
#if PE_CCS_TUNE
    volatile Struct_Param_Tune *Tune=&Target->Param_Tune;
    Tune->Req.Req_ID=2;
    Tune->Req.Action=PE_DISCARD;
    Tune->Req.Field_Mask=0;
    Tune->Req.Submit=1;
    Background();
    CHECK(Tune->Ack.Status==PE_QUEUED && Target->RTE.Param_Calib.e_Status==PE_IDLE);
    Background();
    CHECK(!Tune->Req.Submit && Tune->Ack.Status==PE_IDLE && Tune->Ack.Req_ID==2);
    CHECK(Target->RTE.Param_Bank.Param[1].Mtr.Rs==0.1f && Tune->Ack.Active_Ver==1);
#endif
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

/** @brief 按场景名选择采集、旋变、CAN 或启动中断测试，未知名称返回 2。 */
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
