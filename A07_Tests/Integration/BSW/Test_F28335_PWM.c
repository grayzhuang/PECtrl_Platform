/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_F28335_PWM.c
 * @brief 六相 PWM 强制、充电、运行交接与异步跳闸测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_F28335_Drv_Internal.h"

/** @brief 在过零前后分别检查强制影子值、活动值和死区配置，确认撤权可取消待装载的解除请求。 */
int Test_PWM(void)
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

/** @brief 逐相置 OST 再同时置 A、W 两相，核对相位图、桥别、软件禁止和硬件证据保留。 */
int Test_Trips(void)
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
