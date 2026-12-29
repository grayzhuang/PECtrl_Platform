/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Timing.c
 * @brief 采样与作用时刻预测、事件轨迹及调度时序测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"
#if PE_INTEGRATION_TEST
#include "Drive_Ctrl_Internal.h"
#endif

/** @brief 在两次调节间重放同一事件，核对调用次数、比较计数和积分保持，再检查下一拍递推。 */
int Test_Trace(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,4),&Out)==PE_OK &&
          Out.is_Cur_Ctrl_Called && !Out.is_Spd_Ctrl_Called && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(Out.Cur_Cmd.Point.Cur.X[1],2) && NEAR(Out.Cur_Reg.Volt_Cmd.X[1],2));
    CHECK(NEAR(RTE.Drive.Ctrl.Cur.Integral.X[1],0.2));
    const double Duty[] = {0.5,0.5+sqrt(3.0)/48,0.5-sqrt(3.0)/48,
                           0.5+1.5/48,0.5+1.5/48,0.5-1.5/48};
    for (int i=0; i<6; ++i) CHECK(NEAR(Out.Gate_Req.Duty.X[i],Duty[i]));
    Struct_Drive_RTE Copy = RTE;
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,4),&Out)==PE_DUPLICATE && RTE.Calls==5 && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(!memcmp(RTE.PWM.Cmp,Copy.PWM.Cmp,sizeof RTE.PWM.Cmp));
    CHECK(NEAR(RTE.Drive.Ctrl.Cur.Integral.X[1],0.2));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,5),&Out)==PE_OK && NEAR(Out.Cur_Reg.Volt_Cmd.X[1],2.2));
    CHECK(NEAR(RTE.Drive.Ctrl.Cur.Integral.X[1],0.4));
    Struct_Drive_In In = Test_Frame(&Copy,5);
    In.Cur_Phs_Valid_Mask = 31;
    CHECK(Test_Step(&Copy,In,&Out)==PE_OK && Out.Flt==PE_F_SENSOR && !Out.is_Cur_Ctrl_Called);
    CHECK(!Out.Gate_Req.is_Valid && Copy.Drive.Ctrl.Cur.Integral.X[1]==0 && Copy.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(RTE.Drive.Ctrl.Cur.Integral.X[1],0.4));
    In = Test_Frame(&RTE,6);
    In.Drive_Cmd.Target = 0;
    RTE.Drive.Ctrl.Cur.Integral = (Struct_Axes){{0}};
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Gate_Req.is_Valid && Out.Gate_Req.Duty.X[5]==0.5f);
    In = Test_Frame(&RTE,7); In.Drive_Cmd.e_Src = PE_DIRECT; In.Drive_Cmd.is_Direct_Authorized = true;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid && !RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    return 0;
}

/**
 * @brief 核对两桥采样角与作用中心角的预测值。
 *
 * 独立预测入口。时刻单位为 µs，原点 50，默认错时上限 20、预测窗 250。
 *
 * @param[in]  Param  已构建的整机参数组
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Phs_Ang_Pred(const Struct_Drive_Param *Param)
{
    const Struct_Motion Motion={0,0,100,true};
    const Struct_Timing Timing={50,{50,60},200,{250,260},1,1};
    Struct_Phs_Ang Ang_A;
    CHECK(Phs_Ang_Step(Param,&Timing,Motion,&Ang_A));
    CHECK(NEAR(Ang_A.Theta_Sample[0],0) && NEAR(Ang_A.Theta_Sample[1],PE_TAU_F+0.001-PE_PI_F/6));
    CHECK(NEAR(Ang_A.Theta_Center[0],0.020) && NEAR(Ang_A.Theta_Center[1],PE_TAU_F+0.021-PE_PI_F/6));
    Struct_Timing Wrapped=Timing;
    Wrapped.Pos_Time-=100U;
    Wrapped.Load_Time-=100U;
    for (int j=0;j<2;++j) {
        Wrapped.Sample_Time[j]-=100U;
        Wrapped.Center_Time[j]-=100U;
    }
    Struct_Phs_Ang Across;
    CHECK(Phs_Ang_Step(Param,&Wrapped,Motion,&Across));
    CHECK(!memcmp(&Across,&Ang_A,sizeof Ang_A));
    CHECK(!Phs_Ang_Step(NULL,&Timing,Motion,&Ang_A) && !Phs_Ang_Step(Param,NULL,Motion,&Ang_A));
    CHECK(!Phs_Ang_Step(Param,&Timing,Motion,NULL) && !Phs_Ang_Step(Param,&Timing,(Struct_Motion){0},&Ang_A));

    /* 两种错时方向、相对装载超窗、相对位置的负时差超窗、采样或中心角规约失败。 */
    const uint32_t Early=50U-251U;
    const struct { Struct_Timing Time; float Omega_Elec; } Rejected[]={
        {{50,{50,71},200,{250,260},1,1},100},
        {{50,{50,29},200,{250,260},1,1},100},
        {{50,{50,60},200,{250,451},1,1},100},
        {{50,{Early,Early},200,{250,260},1,1},100},
        {{50,{50,60},Early,{Early,Early},1,1},100},
        {{50,{150,150},200,{250,260},1,1},1e7f},
        {Timing,1e7f}
    };
    for (unsigned i=0;i<sizeof Rejected/sizeof Rejected[0];++i) {
        Struct_Motion In=Motion;
        In.Omega_Elec=Rejected[i].Omega_Elec;
        Ang_A=(Struct_Phs_Ang){{9,8},{9,7}};
        CHECK(!Phs_Ang_Step(Param,&Rejected[i].Time,In,&Ang_A));
        CHECK(Ang_A.Theta_Sample[0]==9 && Ang_A.Theta_Center[0]==9 &&
              Ang_A.Theta_Sample[1]==8 && Ang_A.Theta_Center[1]==7);
    }
    Struct_Timing Before=Timing;
    Before.Sample_Time[1]=49;
    CHECK(Phs_Ang_Step(Param,&Before,Motion,&Ang_A));
    CHECK(NEAR(Ang_A.Theta_Sample[1],Ang_Wrap(-1e-4f-Param->Wdg_Shift)));
    Before=Timing;
    Before.Load_Time=Before.Center_Time[0]=Before.Center_Time[1]=49;
    CHECK(Phs_Ang_Step(Param,&Before,Motion,&Ang_A));
    CHECK(NEAR(Ang_A.Theta_Center[0],Ang_Wrap(-1e-4f)));

    Struct_Drive_Cfg Cfg=Param->Cfg;
    Struct_Drive_Param Standalone;
    Cfg.Pred_Time=205;
    CHECK(ASW_Param_Build(&Cfg,1,&Standalone));
    CHECK(!Phs_Ang_Step(&Standalone,&Timing,Motion,&Ang_A));
    /* 极宽窗把提前 50 µs 解释成正向回绕，扣掉相移才越界。默认窗接受同一输入。 */
    Cfg.Pred_Time=UINT32_MAX;
    CHECK(ASW_Param_Build(&Cfg,1,&Standalone));
    const Struct_Motion Slow={.Omega_Elec=-0.1872f,.is_Spd_Ready=true};
    const Struct_Timing Lead={100,{50,50},200,{250,250},1,1};
    const float Sample=Slow.Theta_Elec+Slow.Omega_Elec*Standalone.Sample_Time_Offs;
    CHECK(isfinite(Ang_Wrap(Sample)) && !isfinite(Ang_Wrap(Sample-Standalone.Wdg_Shift)));
    CHECK(!Phs_Ang_Step(&Standalone,&Lead,Slow,&Ang_A));
    CHECK(Phs_Ang_Step(Param,&Lead,Slow,&Ang_A));
    return 0;
}

/** @brief 分别改变两桥采样和作用中心时差，用独立角数组核对旋转结果及超窗后的请求撤销。 */
int Test_Timing(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,0);
    Struct_Drive_RTE First = RTE;
    Struct_Window_State Mismatch = PC_Window_Build(&In);
    ++Mismatch.Load_ID;
    CHECK(Drive_RTE_Step(&First,&In,&Mismatch,&Out)==PE_REJECTED && !Out.Flt);
    CHECK(!First.is_Acquired && !First.Calls && First.PWM.is_Inhibit_Cmd);
    CHECK(Test_Step(&First,In,&Out)==PE_OK && First.is_Acquired && First.Calls==1 && !Out.Flt);
    CHECK(Test_Step(&First,In,&Out)==PE_DUPLICATE && First.Calls==1);
    In.is_Present = false;
    CHECK(Test_Step(&RTE,In,&Out)==PE_WAIT && !RTE.Calls);
    In = PC_Frame_Build(&RTE,1,Cfg.Timeout,Test_Bus,3);
    CHECK(Test_Step(&RTE,In,&Out)==PE_REJECTED && Out.Flt==PE_F_FRAME && !RTE.Calls);
    In = PC_Frame_Build(&RTE,2,Cfg.Timeout+100,Test_Bus,3);
    CHECK(Test_Step(&RTE,In,&Out)==PE_REJECTED && !RTE.Calls);
    In = PC_Frame_Build(&RTE,3,Cfg.Timeout+200,Test_Bus,3);
    In.Drive_Cmd.is_Rst = In.is_Rst_Authorized = true;
    CHECK(Test_Step(&RTE,In,&Out)==PE_WAIT && !RTE.Calls && !RTE.Drive.Flt_Latched);
    CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,4,Cfg.Timeout+300,Test_Bus,3),&Out)==PE_OK && Out.e_Mode==PE_INIT);
    CHECK(!Test_Startup(&RTE,&Out,1));
    const Struct_Drive_RTE Started=RTE;
    Struct_Drive_RTE Copy=Started;
    In = Test_Frame(&RTE,4); In.Sample = 3;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && (Out.Flt&PE_F_FRAME) && !Out.Gate_Req.is_Valid);
    In = Test_Frame(&Copy,4); In.Time.Load_ID++;
    Struct_Window_State Window = PC_Window_Build(&In); Window.Load_ID--;
    CHECK(Drive_RTE_Step(&Copy,&In,&Window,&Out)==PE_REJECTED && !Out.Flt);
    CHECK(Copy.PWM.is_Inhibit_Cmd && Copy.Calls==4 && !Copy.Drive.Flt_Latched);
    In = Test_Frame(&Copy,4);
    Window = PC_Window_Build(&In);
    ++Window.Clk;
    CHECK(Drive_RTE_Step(&Copy,&In,&Window,&Out)==PE_REJECTED && !Out.Flt && Copy.Calls==4);
    /* 作用中心超出外推域时，不能用无效角度继续调制。 */
    In.Time.Center_Time[1] = In.Now + Param_Active_Get(&Copy)->Cfg.Pred_Time + 1;
    CHECK(Test_Step(&Copy,In,&Out)==PE_OK && !Out.Flt && !Out.Gate_Req.is_Valid && Copy.PWM.is_Inhibit_Cmd);
    CHECK(!Test_Phs_Ang_Pred(Param_Active_Get(&Started)));
    /* 采样、作用中心分别同刻或错开，和独立角数组变换交叉核对。 */
    for (int j=0; j<4; ++j) {
        Struct_Drive_RTE Trial=Started;
        Struct_Phs_Ang Ang_A;
        Struct_Drive_In In_V=Test_Frame(&Trial,4);
        In_V.Theta_Mech=0.0025f;
        In_V.Cur_Phs_Meas=(Struct_Phs){{1,-2,1,-1,0.5f,0.5f}};
        In_V.Time.Sample_Time[0]-=20;
        In_V.Time.Sample_Time[1]-=(j&1) ? 10 : 20;
        if (j&2) In_V.Time.Center_Time[1]+=10;
#if PE_INTEGRATION_TEST
        /* 四次试验共用实例号和事件号，调用前使上一条观察记录失效。 */
        IT_Cur.Inst=0;
#endif
        CHECK(Test_Step(&Trial,In_V,&Out)==PE_OK && Out.Gate_Req.is_Valid && !Out.Flt);
        CHECK(Phs_Ang_Step(Param_Active_Get(&Trial),&In_V.Time,Out.Motion,&Ang_A));
        Struct_Axes Expected;
        Struct_Phs Phs;
        Struct_Mod Mod;
        CHECK(Phs_To_Axes(&In_V.Cur_Phs_Meas,Ang_A.Theta_Sample,&Expected));
        CHECK(Axes_To_Phs(&Out.Cur_Reg.Volt_Cmd,Ang_A.Theta_Center,&Phs));
#if PE_INTEGRATION_TEST
        CHECK(IT_Cur.Inst==In_V.Inst && IT_Cur.Evt==In_V.Evt);
        CHECK(IT_Cur.is_Transformed);
        CHECK(IT_Cur.is_Same_Sample==!(j&1) && IT_Cur.is_Same_Center==!(j&2));
        CHECK(IT_Cur.Theta_Sample==Ang_A.Theta_Sample[0] && IT_Cur.Theta_Center==Ang_A.Theta_Center[0]);
        for (int i=0;i<6;++i) CHECK(NEAR(IT_Cur.Volt_Phs_Cmd.X[i],Phs.X[i]));
#endif
        CHECK(PWM_Mod_Step(&Phs,Cfg.Bridge,In_V.Dc_Bus_Volt_Meas,Cfg.Mod.Dc_Bus_Volt_Min,&Mod));
        for (int i=0;i<4;++i) CHECK(NEAR(Out.Cur_Fbk.X[i],Expected.X[i]));
        for (int i=0;i<6;++i) CHECK(NEAR(Out.Gate_Req.Duty.X[i],Mod.Duty.X[i]));
        if (j&1) CHECK(!memcmp(&Out.Cur_Fbk,&Expected,sizeof Expected));
        if (j&2) CHECK(!memcmp(&Out.Gate_Req.Duty,&Mod.Duty,sizeof Mod.Duty));
    }
    return 0;
}
