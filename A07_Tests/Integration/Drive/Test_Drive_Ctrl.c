/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_PC.h"
#if PE_INTEGRATION_TEST
#include "Drive_Ctrl_Internal.h"
#endif
#include "Test_Intf.h"
#include "StateZero.h"
#include <float.h>

static const float Test_Bus[2] = {48,48};

static Struct_Drive_In Test_Frame(const Struct_Drive_RTE *RTE, uint32_t k)
{
    Struct_Drive_In In = PC_Frame_Build(RTE,k,k*100U,Test_Bus,3);
    In.Drive_Cmd.is_Enb = k >= 3;
    return In;
}

static Enum_Status Test_Step(Struct_Drive_RTE *RTE, Struct_Drive_In In, Struct_Drive_Out *Out)
{
    const Struct_Window_State Window = PC_Window_Build(&In);
    return Drive_RTE_Step(RTE,&In,&Window,Out);
}

/* 零初角工程量帧已给出自检和偏置许可。原码启动时刻由 pwm_raw_startup 核对。 */
static int Test_Startup(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Inst)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(RTE,&Cfg,Inst,0,1)==PE_OK);
    for (uint32_t k=0; k<4; ++k) {
        CHECK(Test_Step(RTE,Test_Frame(RTE,k),Out)==PE_OK && !Out->Flt && !Out->is_Cur_Ctrl_Called);
        CHECK(!Out->Gate_Req.is_Valid && Out->Gate_Req.e_Gate==PE_GATE_OFF);
    }
    CHECK(Out->e_Mode==PE_RUN && RTE->Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    return 0;
}

/* 同一套阈值，两个独立采样时钟、方向、首发事件和锁存来源。 */
static int Test_Bus_Protection(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Param;
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Cfg.Common_Flt.Dc_Bus_Under_Volt==25 && Cfg.Common_Flt.Dc_Bus_Over_Volt==60);
    CHECK(!Cfg.Common_Flt.On_Time && !Cfg.Common_Flt.Off_Time && Cfg.Mod.Dc_Bus_Volt_Min==24);
    const float Bad[][3]={{0,60,24},{25,25,24},{61,60,24},{NAN,60,24},
                          {25,INFINITY,24},{25,60,0},{25,60,NAN},{25,60,INFINITY}};
    for (unsigned i=0;i<sizeof Bad/sizeof Bad[0];++i) {
        Struct_Drive_Cfg Cfg_B=Cfg;
        Cfg_B.Common_Flt.Dc_Bus_Under_Volt=Bad[i][0];
        Cfg_B.Common_Flt.Dc_Bus_Over_Volt=Bad[i][1];
        Cfg_B.Mod.Dc_Bus_Volt_Min=Bad[i][2];
        CHECK(!ASW_Param_Build(&Cfg_B,1,&Param));
    }
    /* 初始化的零与实测的零由采样质量区分。 */
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    const float Zero[2]={0,0};
    CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,0,0,Zero,0),&Out)==PE_WAIT && !RTE.is_Acquired && !RTE.Drive.Flt_Latched);
    CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,1,100,Zero,3),&Out)==PE_OK && RTE.is_Acquired);
    CHECK(Out.Flt==PE_F_UNDER && RTE.Drive.Bus_Latched==0x28 && RTE.PWM.is_Inhibit_Cmd);

    const float Boundary[]={0,10,24,24.5f,nextafterf(25,0),25,nextafterf(25,INFINITY),
                            nextafterf(60,0),60,nextafterf(60,INFINITY)};
    for (unsigned j=0;j<2;++j) {
        for (unsigned i=0;i<sizeof Boundary/sizeof Boundary[0];++i) {
            CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
            float V[2]={30,30};
            V[j]=Boundary[i];
            const uint32_t Reason=i<6 ? PE_F_UNDER : i>=8 ? PE_F_OVER : 0;
            const unsigned Src=i<6 ? (8U<<(2*j)) : i>=8 ? (16U<<(2*j)) : 0;
            CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,0,0,V,3),&Out)==PE_OK && Out.Flt==Reason);
            CHECK(RTE.Drive.Bus_Latched==Src && RTE.PWM.is_Inhibit_Cmd);
        }
    }
    const float Pair[][2]={{23,23},{61,61},{23,61},{61,23}};
    const unsigned Bits[]={0x28,0x50,0x48,0x30};
    for (int i=0;i<4;++i) for (int j=0;j<2;++j) {
        CHECK(!Test_Startup(&RTE,&Out,1));
        CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,4,400,Pair[i],3),&Out)==PE_OK);
        CHECK(RTE.Drive.Bus_Latched==Bits[i] && RTE.PWM.is_Inhibit_Cmd && !Out.Gate_Req.is_Valid);
        for (int B=0;B<2;++B) {
            const Struct_Bus_Flt *Fbk=&RTE.Drive.Bus[B];
            CHECK((Pair[i][B]<25 ? Fbk->First_Under_Evt : Fbk->First_Over_Evt)==4);
        }
        float Partial[]={Pair[i][0],Pair[i][1]};
        Partial[j]=48;
        CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,5,500,Partial,3),&Out)==PE_OK);
        CHECK(RTE.Drive.Bus[j].Under.is_Release_OK && RTE.Drive.Bus[j].Over.is_Release_OK);
        CHECK(!(RTE.Drive.Bus[1-j].Under.is_Release_OK && RTE.Drive.Bus[1-j].Over.is_Release_OK));
        CHECK(RTE.Drive.Bus_Latched==Bits[i] && RTE.PWM.is_Inhibit_Cmd);
        for (uint32_t k=6;k<=9;++k) {
            Struct_Drive_In In_V=PC_Frame_Build(&RTE,k,k*100,Test_Bus,3);
            In_V.Drive_Cmd.is_Rst=k==7 || k==9;
            In_V.is_Rst_Authorized=k==9;
            CHECK(Test_Step(&RTE,In_V,&Out)==PE_OK && RTE.PWM.is_Inhibit_Cmd);
            CHECK(RTE.Drive.Bus_Latched==(k<9 ? Bits[i] : 0));
        }
        CHECK(!RTE.Drive.Flt_Latched && Out.e_Mode==PE_INIT);
    }
    /* 只在此项启用 200 µs 确认时间。错开一拍后再交换两桥。 */
    Cfg.Common_Flt.On_Time=Cfg.Common_Flt.Off_Time=200;
    for (int High=0;High<2;++High) for (int j=0;j<2;++j) {
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
        const float Trip=High ? 61.0f : 23.0f;
        for (uint32_t k=0;k<=3;++k) {
            float V[2]={30,30};
            if (k<2) V[1-j]=Trip;
            if (k>=1) V[j]=Trip;
            Struct_Drive_In In=PC_Frame_Build(&RTE,k,k*100,V,3);
            CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
            CHECK(RTE.Drive.Bus_Latched==(k<3 ? 0 : (8U<<(2*j+High))));
            CHECK(Out.Flt==(k<3 ? 0 : High ? PE_F_OVER : PE_F_UNDER));
            if (k==1) {
                Struct_Bus_Flt Copy[2];
                memcpy(Copy,RTE.Drive.Bus,sizeof Copy);
                CHECK(Test_Step(&RTE,In,&Out)==PE_DUPLICATE && !memcmp(Copy,RTE.Drive.Bus,sizeof Copy));
            }
        }
        const Struct_Bus_Flt *Bus_Flt=&RTE.Drive.Bus[j];
        const Struct_Flt_Confirm *State=High ? &Bus_Flt->Over : &Bus_Flt->Under;
        CHECK((High ? Bus_Flt->First_Over_Evt : Bus_Flt->First_Under_Evt)==3);
        for (uint32_t k=4;k<=8;++k) {
            Struct_Drive_In In=PC_Frame_Build(&RTE,k,k*100,Test_Bus,3);
            if (k==5) In.Dc_Bus_Volt_Valid_Mask=(uint16_t)(1U<<(1-j));
            CHECK(Test_Step(&RTE,In,&Out)==PE_OK && RTE.PWM.is_Inhibit_Cmd);
            CHECK(State->is_Release_OK==(k==8) && State->is_Confirm==(k<8));
        }
    }
    Struct_Drive_RTE Second;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK && Drive_RTE_Init(&Second,&Cfg,2,0,1)==PE_OK);
    for (uint32_t k=0;k<=3;++k) {
        Struct_Drive_In In=PC_Frame_Build(&RTE,k,k*100,Pair[2],3);
        if (k==1) In.Dc_Bus_Volt_Valid_Mask=2;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        if (k>=1) CHECK(Out.Flt & PE_F_BUS);
        CHECK(RTE.Drive.Bus_Latched==(k>=2 ? 0x40 : 0));
        CHECK(Test_Step(&Second,PC_Frame_Build(&Second,k,k*100,Test_Bus,3),&Out)==PE_OK);
        CHECK(!Out.Flt && !Second.Drive.Bus_Latched);
    }
    CHECK(RTE.Drive.Bus[1].First_Over_Evt==2);
    return 0;
}

static int Test_Trace(void)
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

/* 独立预测入口。时刻单位为 µs，原点 50，默认错时上限 20、预测窗 250。 */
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

static int Test_Timing(void)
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
    In.Time.Center_Time[1] = In.Now + Copy.Active.Cfg.Pred_Time + 1;
    CHECK(Test_Step(&Copy,In,&Out)==PE_OK && !Out.Flt && !Out.Gate_Req.is_Valid && Copy.PWM.is_Inhibit_Cmd);
    CHECK(!Test_Phs_Ang_Pred(&Started.Active));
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
        CHECK(Test_Step(&Trial,In_V,&Out)==PE_OK && Out.Gate_Req.is_Valid && !Out.Flt);
        CHECK(Phs_Ang_Step(&Trial.Active,&In_V.Time,Out.Motion,&Ang_A));
        Struct_Axes Expected;
        Struct_Phs Phs;
        Struct_Mod Mod;
        CHECK(Phs_To_Axes(&In_V.Cur_Phs_Meas,Ang_A.Theta_Sample,&Expected));
        CHECK(Axes_To_Phs(&Out.Cur_Reg.Volt_Cmd,Ang_A.Theta_Center,&Phs));
#if PE_INTEGRATION_TEST
        CHECK(IT_Cur.Inst==In_V.Inst && IT_Cur.Evt==In_V.Evt);
        CHECK(IT_Cur.is_Sampled && IT_Cur.is_Transformed);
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

static int Test_Admission_Edges(void)
{
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_RTE Blank={0}, RTE;
    Struct_Drive_Out Out_O={0};
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In Good=Test_Frame(&RTE,0), Prepared;
    const Struct_Window_State Window_W=PC_Window_Build(&Good);
    for (int i=0;i<5;++i) {
        Struct_Drive_RTE *Target=i==0?NULL:i==1?&Blank:&RTE;
        const Struct_Drive_In *In_F=i==2?NULL:&Good;
        const Struct_Window_State *Window=i==3?NULL:&Window_W;
        Struct_Drive_Out *Out=i==4?NULL:&Out_O;
        CHECK(Drive_RTE_Begin(Target,In_F,Window,Out,&Prepared)==PE_INVALID);
        CHECK(Drive_RTE_Step(Target,In_F,Window,Out)==PE_INVALID);
        CHECK(!RTE.Calls && RTE.PWM.is_Inhibit_Cmd && !Out_O.Flt);
    }
    Drive_RTE_Inhibit(NULL,&Out_O,PE_F_TRIP,0);
    Drive_RTE_Inhibit(&RTE,NULL,PE_F_TRIP,0);
    CHECK(!RTE.Drive.Flt_Latched && !Out_O.Flt);
    for (int k=0;k<11;++k) {
        Struct_Drive_In In=Good;
        switch (k) {
        case 0: In.ADC.Ver=1; break;
        case 1: In.is_Pos_Valid=false; break;
        case 2: In.Theta_Mech=-0.1f; break;
        case 3: In.Theta_Mech=PE_TAU_F; break;
        case 4: case 5: In.Dc_Bus_Volt_Meas[k-4]=NAN; break;
        case 6: In.Identity[5]=0; break;
        case 7: In.Cur_Phs_Meas.X[3]=NAN; break;
        case 8: In.Time.Pos_Time-=Cfg.PWM_Period; break;
        default: In.Time.Sample_Time[k-9]-=Cfg.PWM_Period; break;
        }
        CHECK(Test_Step(&RTE,In,&Out_O)==PE_WAIT && !RTE.is_Acquired && !RTE.Calls && !Out_O.Flt);
    }
    /* 首帧前的低电平资格与新序复位，逐项只破坏一个外部前提。 */
    for (int k=0;k<12;++k) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Good;
        if (!k) In.is_Service_Released=false;
        else In.Trip_Bridge_Mask=1;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED && RTE_X.Drive.Flt_Latched);
        In=Test_Frame(&RTE_X,1);
        if (k==1) In.is_Present=false;
        if (k==2) In.Drive_Cmd.is_Valid=false;
        if (k==3) In.Drive_Cmd.Owner=0;
        if (k==4) In.Drive_Cmd.is_Enb=true;
        if (k==5) In.Drive_Cmd.Time-=Cfg.Cmd_Time;
        if (k!=7) CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED);
        CHECK(RTE_X.Drive.Drive_Cmd_Edge.is_Low_Rst==(k>=6 && k!=7));
        In=Test_Frame(&RTE_X,2);
        In.Drive_Cmd.is_Rst=true; In.is_Rst_Authorized=k!=6;
        if (k==8) In.Drive_Cmd.Owner++;
        if (k==9) In.Drive_Cmd.Sequence=1;
        if (k==10) In.Drive_Cmd.Sequence=0x80000001U;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==(k==11?PE_WAIT:PE_REJECTED));
        CHECK(!RTE_X.Calls && !RTE_X.Drive.Drive_Cmd_Edge.is_Low_Rst && (RTE_X.Drive.Flt_Latched!=0)==(k!=11));
    }
    CHECK(Test_Step(&RTE,Good,&Out_O)==PE_OK);
    for (int i=0;i<3;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Test_Frame(&RTE_X,1);
        In.Time.Load_Time=In.Now+(i?Cfg.Pred_Time+1:0);
        if (i==2) In.Trip_Bridge_Mask=1;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED && RTE_X.Calls==1 && RTE_X.PWM.is_Inhibit_Cmd);
        CHECK(Out_O.Flt==(i==2?PE_F_TRIP:0));
    }
    Good.Trip_Bridge_Mask=1;
    CHECK(Test_Step(&RTE,Good,&Out_O)==PE_DUPLICATE && Out_O.Flt==PE_F_TRIP && RTE.Calls==1);
    return 0;
}

static int Test_Fbk_Edges(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    Struct_Drive_State Missing={.Param={.is_Valid=true}};
    CHECK(!Drive_Ctrl_Param_Matches(&Missing,&RTE.Active));
    Struct_Drive_In Good=Test_Frame(&RTE,4);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,NULL,&Good,false,&Out)==PE_INVALID);
    const uint32_t Cause[]={PE_F_FRAME|PE_F_BUS|PE_F_SENSOR,PE_F_SERVICE,PE_F_FRAME|PE_F_BUS|PE_F_SENSOR|PE_F_MOTION,
        PE_F_BUS,PE_F_SENSOR,PE_F_SENSOR,PE_F_SPEED};
    for (int j=0;j<7;++j) {
        Struct_Drive_State State=RTE.Drive;
        Struct_Drive_In In=Good;
        if (j==0) { In.ADC.Ver=1; In.ADC.is_Offs_Ready=true; }
        if (j==1) In.is_Service_Released=false;
        if (j==2) In.is_Present=false;
        if (j==3) In.Dc_Bus_Volt_Meas[1]=NAN;
        if (j==4) In.Cur_Phs_Valid_Mask=127;
        if (j==5) In.Cur_Phs_Meas.X[3]=INFINITY;
        if (j==6) In.Theta_Mech=0.099f;
        Drive_Ctrl_Fbk_Step(&State,&RTE.Active,&In,&Out);
        CHECK(Out.Flt==Cause[j]);
        if (j==5) CHECK(State.Bad_Phs_Mask==8);
        if (j==6) CHECK(State.Motion.Spd_Prot>3000 && Out.Motion.Spd<10);
    }
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<5;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        In.is_Offs_OK=k==3;
        In.Drive_Cmd.is_Enb=false;
        CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&In,false,&Out)==PE_OK && !Out.Flt);
        CHECK(Out.e_Mode==(k==0 ? PE_INIT : k<3 ? PE_ADC_CALIB : PE_STANDBY));
    }
    /* 绑定原始采集版本后，运行、预充及待机都不能再接受未校零的反馈。 */
    const Enum_Drive_Mode e_Mode[]={PE_RUN,PE_BOOTSTRAP,PE_STANDBY};
    for (int j=0;j<3;++j) {
        Cfg.is_Bootstrap=j==1;
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
        RTE.Drive.ADC_Ver=1;
        for (uint32_t k=0;k<=4;++k) {
            Struct_Drive_In In=Test_Frame(&RTE,k);
            In.Drive_Cmd.is_Enb=j!=2 && k>=3;
            In.ADC=(Struct_ADC_Quality){.Inst=1,.Ver=1,.Evt=k,.Sample=k,.Time=In.Now,
                .Received_Mask=255,.Recovery_Mask=255,.is_Offs_Ready=k<4};
            CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&In,false,&Out)==PE_OK);
            if (k==3) CHECK(Out.e_Mode==e_Mode[j] && !Out.Flt);
        }
        CHECK(Out.Flt==PE_F_CONFIG && !Out.Gate_Req.is_Valid);
    }
    return 0;
}
static int Test_Admission(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    for (uint16_t Mask=0; Mask<64; ++Mask) {
        Struct_Drive_RTE RTE_A = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_A,4);
        In.Cur_Phs_Valid_Mask = Mask;
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && Out.Gate_Req.is_Valid==(Mask==63));
        CHECK(RTE_A.Drive.Bad_Phs_Mask==(63U^Mask));
    }
    for (int i=0; i<6; ++i) {
        Struct_Drive_RTE RTE_A = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_A,4);
        In.Cur_Phs_Meas.X[i] = -18;
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid && Out.Flt==PE_F_PHASE);
        CHECK(RTE_A.Drive.Over_Phs_Mask==(1U<<i));
        RTE_A = RTE; In = Test_Frame(&RTE_A,4); In.Identity[i]=(uint16_t)((i+1)%6);
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid && Out.Flt==PE_F_SENSOR);
    }
    Struct_Drive_In In = Test_Frame(&RTE,4);
    In.Trip_Bridge_Mask = 2;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Flt==PE_F_TRIP);
    for (uint32_t k=5; k<8; ++k) {
        In = Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb = false;
        if (k==7) {
            for (int i=0;i<3;++i) {
                Struct_Drive_RTE Copy=RTE;
                Struct_Drive_In Rst=In;
                Rst.Drive_Cmd.is_Rst=Rst.is_Rst_Authorized=true;
                if (!i) Rst.Drive_Cmd.is_Enb=true;
                if (i==1) Rst.is_PWM_Inhibited=false;
                if (i==2) Rst.Drive_Cmd.Owner=0;
                CHECK(Test_Step(&Copy,Rst,&Out)==PE_OK && Out.e_Mode==PE_FAILURE && (Out.Flt&PE_F_TRIP));
            }
        }
        In.Drive_Cmd.is_Rst = k==7;
        In.is_Rst_Authorized = true;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    }
    CHECK(Out.e_Mode==PE_INIT && !RTE.Drive.Flt_Latched && RTE.Drive.First_Cause==PE_F_TRIP);
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,8),&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    CHECK(!Test_Admission_Edges());
    CHECK(!Test_Fbk_Edges());
    return 0;
}


static int Test_Drive_Cmd_Edge(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        if (k) {
            Struct_Drive_RTE Blocked=RTE;
            In.is_PWM_Inhibited=false;
            CHECK(Test_Step(&Blocked,In,&Out)==PE_OK && Out.e_Mode==RTE.Drive.e_Mode && !Out.Flt);
        }
        CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK && !Out.Flt);
    }
    Struct_Drive_In Launch=Test_Frame(&RTE,3);
    Launch.Drive_Cmd.e_Src=PE_DIRECT;
    Launch.Drive_Cmd.is_Direct_Authorized=true;
    Launch.Drive_Cmd.Direct=(Struct_Dq){-1,0};
    for (int j=0;j<10;++j) {
        Struct_Drive_RTE RTE_A=RTE;
        Struct_Drive_In In=Launch;
        if (j==1) In.Drive_Cmd.Direct=(Struct_Dq){0,1};
        if (j==2) In.Drive_Cmd.Direct.Dx=0;
        if (j==3) In.Drive_Cmd.is_Direct_Authorized=false;
        if (j==4) In.Drive_Cmd.Direct.Dx=NAN;
        if (j==5) In.Drive_Cmd.Direct.Qx=NAN;
        if (j==6) In.Drive_Cmd.e_Src=(Enum_Drive_Cmd_Src)99;
        if (j==7) In.Drive_Cmd.is_Rst=true;
        if (j==8) In.is_PWM_Inhibited=false;
        if (j==9) In.Drive_Cmd.Owner=0;
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && !Out.Flt);
        CHECK(Out.e_Mode==(j<2 ? PE_RUN : PE_STANDBY) && Out.Cur_Cmd.is_Valid==(j<2));
    }
    /* 首令和持续越界都按新鲜命令发布。首次调节仍需前拍反馈资格。 */
    Struct_Drive_RTE Sustained=RTE;
    for (uint32_t k=3;k<=57;++k) {
        Struct_Drive_In In=Test_Frame(&Sustained,k);
        In.Drive_Cmd.e_Src=PE_DIRECT;
        In.Drive_Cmd.is_Direct_Authorized=true;
        In.Drive_Cmd.Direct.Qx=3.1f;
        if (k==57) In.Trip_Bridge_Mask=1;
        CHECK(Test_Step(&Sustained,In,&Out)==PE_OK);
        if (k==57) {
            CHECK(Out.Flt==PE_F_TRIP && !Out.Gate_Req.is_Permit && Sustained.PWM.is_Inhibit_Cmd);
            continue;
        }
        CHECK(Out.e_Mode==PE_RUN && !Out.Flt && Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Evt==k);
        CHECK(Out.Cur_Cmd.Point.is_Derated && Out.Cur_Cmd.Point.Cur.X[PE_MQ]==3 && Out.is_Ctrl_Limited);
        CHECK(Out.is_Cur_Ctrl_Called==(k>3) && Out.Gate_Req.is_Permit==(k>3));
    }
    CHECK(Test_Step(&RTE,Launch,&Out)==PE_OK && Out.e_Mode==PE_RUN);
    /* 同一前态，第 5 拍限幅和直接请求 3 A 应得到完全相同的调节结果。 */
    Struct_Drive_RTE Trial=RTE, Ref=RTE;
    for (uint32_t k=4;k<=7;++k) {
        Struct_Drive_In In=Test_Frame(&Trial,k);
        In.Drive_Cmd.e_Src=PE_DIRECT;
        In.Drive_Cmd.is_Direct_Authorized=true;
        In.Drive_Cmd.Direct.Qx=k==5 ? 3.1f : 1;
        CHECK(Test_Step(&Trial,In,&Out)==PE_OK && Out.e_Mode==PE_RUN);
        CHECK(!Out.Flt && !Trial.Drive.Flt_Latched && !Trial.Drive.First_Cause);
        CHECK(Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Evt==k && Trial.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
        CHECK(Out.is_Cur_Ctrl_Called && Out.Gate_Req.is_Valid && Out.Gate_Req.is_Permit && !Trial.PWM.is_Inhibit_Cmd);
        CHECK(Out.Cur_Cmd.Point.is_Derated==(k==5) && Out.is_Ctrl_Limited==(k==5));
        const float Qx=k==5 ? 3.0f : 1.0f;
        CHECK(Out.Cur_Cmd.Point.Cur.X[PE_MQ]==Qx && NEAR(Out.Cur_Cmd.Point.Trq_Est,0.6*Qx));
        In.Drive_Cmd.Direct.Qx=Qx;
        Struct_Drive_Out Expected;
        CHECK(Test_Step(&Ref,In,&Expected)==PE_OK && !Expected.Cur_Cmd.Point.is_Derated && Expected.Gate_Req.is_Permit);
        CHECK(!memcmp(Trial.Drive.Ctrl.Cur.Integral.X,Ref.Drive.Ctrl.Cur.Integral.X,sizeof Ref.Drive.Ctrl.Cur.Integral.X));
        CHECK(!memcmp(Out.Gate_Req.Duty.X,Expected.Gate_Req.Duty.X,sizeof Expected.Gate_Req.Duty.X));
        CHECK(!memcmp(Trial.PWM.Cmp,Ref.PWM.Cmp,sizeof Ref.PWM.Cmp));
        if (k==5) CHECK(NEAR(Out.Cur_Integral_Old.X[PE_MQ],0.1) && NEAR(Trial.Drive.Ctrl.Cur.Integral.X[PE_MQ],0.4));
        if (k==6) CHECK(NEAR(Out.Cur_Integral_Old.X[PE_MQ],0.4));
    }
    /* 新命令撤销直给授权，或带错活动版本时，即使幅值相同也不能继续调节。 */
    for (int j=0;j<2;++j) {
        Struct_Drive_RTE Running=Trial;
        Struct_Drive_In In=Test_Frame(&Running,8);
        In.Drive_Cmd.e_Src=PE_DIRECT;
        In.Drive_Cmd.is_Direct_Authorized=j!=0;
        In.Drive_Cmd.Direct.Qx=3.1f;
        if (j) ++In.Ver;
        CHECK(Test_Step(&Running,In,&Out)==PE_OK && Out.Flt==(j ? PE_F_FRAME : 0));
        CHECK(!Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Permit && Running.PWM.is_Inhibit_Cmd);
        CHECK(Out.e_Mode==(j ? PE_FAILURE : PE_STANDBY));
    }
    /* 时间戳和序号相同，逐字段检查重发内容。半周序号差单独检查。 */
    for (int j=0;j<10;++j) {
        Struct_Drive_RTE RTE_A=RTE;
        Struct_Drive_In In=Test_Frame(&RTE_A,4);
        In.Drive_Cmd=Launch.Drive_Cmd;
        if (j==1) In.Drive_Cmd.is_Enb=false;
        if (j==2) In.Drive_Cmd.is_Rst=true;
        if (j==3) In.Drive_Cmd.e_Src=PE_TORQUE;
        if (j==4) In.Drive_Cmd.Trq_Lim.Low=-2;
        if (j==5) In.Drive_Cmd.Trq_Lim.High=2;
        if (j==6) In.Drive_Cmd.is_Direct_Authorized=false;
        if (j==7) In.Drive_Cmd.Direct.Dx=0;
        if (j==8) In.Drive_Cmd.Direct.Qx=1;
        if (j==9) In.Drive_Cmd.Sequence+=UINT32_C(0x80000000);
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && Out.Gate_Req.is_Valid==(j==0));
        CHECK(Out.Flt==(j ? PE_F_LINK : 0));
    }
    return 0;
}
static int Test_Drive_Cmd(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    Struct_Drive_In In = Test_Frame(&RTE,4);
    In.Drive_Cmd.Sequence = 3;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Flt==PE_F_LINK && !Out.Gate_Req.is_Valid);
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    const uint16_t Levels[] = {0,0,0,1,3,0,3,3};
    for (uint32_t k = 0; k<8; ++k) {
        In = Test_Frame(&RTE,k);
        CHECK(Drive_Cmd_Pair_Step(Levels[k],0,true,&In.Drive_Cmd)==(k!=3));
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Gate_Req.is_Valid==(k==7));
        if (k==4) CHECK(Out.e_Mode==PE_STANDBY);
    }
    CHECK(!Drive_Cmd_Pair_Step(3,3,true,&In.Drive_Cmd) && !In.Drive_Cmd.is_Valid);
    In = Test_Frame(&RTE,8);
    CHECK(!Drive_Cmd_Pair_Step(3,0,false,&In.Drive_Cmd));
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Flt==PE_F_LINK);
    In = Test_Frame(&RTE,9);
    In.Drive_Cmd.is_Enb = false;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Flt);
    In = Test_Frame(&RTE,10);
    In.Drive_Cmd.is_Enb = false;
    In.Drive_Cmd.is_Rst = In.is_Rst_Authorized = true;
    In.Sample--;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && (Out.Flt & PE_F_FRAME) && (Out.Flt & PE_F_LINK));
    CHECK(!Drive_Cmd_Pair_Step(0,0,true,NULL));
    for (int i=0;i<8;++i) {
        Struct_Drive_Cmd Drive_Cmd=Test_Frame(&RTE,11).Drive_Cmd;
        if (i==0) Drive_Cmd.is_Valid=false;
        if (i==2) Drive_Cmd.e_Src=PE_SPEED;
        if (i==3) Drive_Cmd.e_Src=PE_DIRECT;
        if (i==4) Drive_Cmd.Target=NAN;
        if (i==5) Drive_Cmd.Trq_Lim.High=-1;
        if (i==6) Drive_Cmd.Trq_Lim=(Struct_Range){0,0};
        CHECK(Drive_Cmd_Pair_Step(i==6?3:0,i==1?1:i==7?3:0,true,&Drive_Cmd)==(i==2 || i==7));
        CHECK(!Drive_Cmd.is_Enb && Drive_Cmd.is_Rst==(i==7));
    }
    CHECK(!Test_Drive_Cmd_Edge());
    return 0;
}

/* C、U 同时达到持续过流阈值，两桥时间不同，确认边沿相差一拍。 */
static int Test_Phs_Evidence(void)
{
    Struct_Drive_RTE RTE;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_Out Out = {0};
    Struct_Drive_In In = Test_Frame(&RTE,0);
    In.is_Offs_OK = false;
    In.Cur_Phs_Valid_Mask = 55;
    In.Cur_Phs_Meas.X[2] = Cfg.Instant;
    CHECK(!Drive_Ctrl_Fbk_Step(&RTE.Drive,&RTE.Active,&In,&Out) && Out.Flt==PE_F_SENSOR);
    CHECK(RTE.Drive.Bad_Phs_Mask==8 && !RTE.Drive.Over_Phs_Mask);
    for (int i=0; i<6; ++i) CHECK(RTE.Drive.Cur_Phs_Flt[i].e_Timer==PE_TIMER_IDLE);

    RTE.Drive.e_Mode = PE_STANDBY;
    for (uint32_t k=1; k<=4; ++k) {
        In = Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb = false;
        In.Time.Sample_Time[0] = 100*k - 20;
        In.Time.Sample_Time[1] = 100*k - (k==3 ? 11 : 10);
        In.Cur_Phs_Meas.X[2] = Cfg.Sustained;
        In.Cur_Phs_Meas.X[3] = -Cfg.Sustained;
        CHECK(!Drive_Ctrl_Fbk_Step(&RTE.Drive,&RTE.Active,&In,&Out));
        if (k==1) {
            for (int i=0; i<6; ++i) {
                CHECK(RTE.Drive.Cur_Phs_Flt[i].Start == (i<3 ? 80U : 90U));
                CHECK(RTE.Drive.Cur_Phs_Flt[i].e_Timer == (i==2 || i==3 ? PE_TIMER_ON : PE_TIMER_OFF));
            }
        }
        CHECK(Out.Flt == (k<3 ? 0 : PE_F_PHASE));
        CHECK(RTE.Drive.Over_Phs_Mask == (k<3 ? 0 : k==3 ? 4 : 12));
    }
    for (int i=0;i<6;++i) {
        const uint16_t Bit=(uint16_t)(1U<<i);
        const float Values[] = {nextafterf(Cfg.Release,0),Cfg.Release,nextafterf(Cfg.Sustained,0),
                                Cfg.Sustained,nextafterf(Cfg.Instant,0),Cfg.Instant};
        for (int N=0;N<6;++N) {
            Struct_Drive_State State;
            CHECK(Drive_Ctrl_Init(&State,1,&RTE.Active)==PE_OK);
            State.e_Mode=PE_STANDBY;
            for (uint32_t k=0;k<3;++k) {
                In=Test_Frame(&RTE,k);
                In.Cur_Phs_Meas.X[i]=Values[N];
                Drive_Ctrl_Fbk_Step(&State,&RTE.Active,&In,&Out);
                const bool is_Trip=N==5 || (N>=3 && k==2);
                CHECK(State.Over_Phs_Mask==(is_Trip ? Bit : 0) && State.Cur_Phs_Flt[i].is_Confirm==is_Trip);
                CHECK(State.Cur_Phs_Flt[i].is_Release_OK==(N==0 && k==2));
            }
        }
        Struct_Drive_State Missing;
        CHECK(Drive_Ctrl_Init(&Missing,1,&RTE.Active)==PE_OK);
        In=Test_Frame(&RTE,0);
        In.Cur_Phs_Valid_Mask^=Bit;
        CHECK(!Drive_Ctrl_Fbk_Step(&Missing,&RTE.Active,&In,&Out) && Out.Flt==PE_F_SENSOR);
        CHECK(Missing.Bad_Phs_Mask==Bit && !Missing.Cur_Phs_Flt[i].is_Release_OK);
    }
    /* 环绕计时后稳定健康，再经历回差、失效、瞬时动作和恢复。 */
    Struct_Flt_Confirm Ref[10]={0};
    Struct_Drive_State State;
    CHECK(Drive_Ctrl_Init(&State,1,&RTE.Active)==PE_OK);
    State.e_Mode=PE_STANDBY;
    for (uint32_t k=0; k<30; ++k) {
        In=Test_Frame(&RTE,k);
        In.Time.Sample_Time[0]=In.Time.Sample_Time[1]=k*100U-150U;
        if (k==6) In.Cur_Phs_Valid_Mask=62;
        if (k==7) In.Dc_Bus_Volt_Valid_Mask=1;
        if (k==8) In.Cur_Phs_Meas.X[1]=Cfg.Release;
        if (k==9) In.Cur_Phs_Meas.X[2]=Cfg.Instant;
        if (k>=10 && k<13) In.Cur_Phs_Meas.X[3]=-Cfg.Sustained;
        if (k==13) In.Dc_Bus_Volt_Meas[0]=25;
        if (k==14) In.Dc_Bus_Volt_Meas[1]=60;
        Drive_Ctrl_Fbk_Step(&State,&RTE.Active,&In,&Out);
        for (int i=0;i<10;++i) {
            const bool is_Phs=i<6;
            const int j=is_Phs ? i/3 : (i-6)/2;
            const bool is_Valid=is_Phs ? (In.Cur_Phs_Valid_Mask & (1U<<i)) : (In.Dc_Bus_Volt_Valid_Mask & (1U<<j));
            const float X=is_Phs ? fabsf(In.Cur_Phs_Meas.X[i]) : In.Dc_Bus_Volt_Meas[j];
            const bool is_Trip=is_Phs ? X>=Cfg.Sustained : (i%2 ? X>=60 : X<=25);
            Struct_Flt_Evidence In_E={.e_Kind=is_Valid ? PE_NEW : PE_BREAK,.Tick=In.Time.Sample_Time[j],
                .is_Trip=is_Valid && is_Trip,.is_Healthy=is_Valid && (is_Phs ? X<Cfg.Release : !is_Trip),
                .is_Detect=true,.is_Recover=true,.is_Force_Trip=is_Valid && is_Phs && X>=Cfg.Instant};
            CHECK(Flt_Confirm_Step(&Ref[i],In_E,is_Phs ? Cfg.On_Time : 0,is_Phs ? Cfg.Off_Time : 0)==is_Valid);
            const Struct_Flt_Confirm *Actual=is_Phs ? &State.Cur_Phs_Flt[i] :
                (i%2 ? &State.Bus[j].Over : &State.Bus[j].Under);
            CHECK(Actual->e_Timer==Ref[i].e_Timer && Actual->Start==Ref[i].Start);
            CHECK(Actual->is_Confirm==Ref[i].is_Confirm && Actual->is_Release_OK==Ref[i].is_Release_OK);
        }
    }
    return 0;
}

/* 拍初、候选与清零值互异。四个桥掩码逐一判定提交或保持。 */
static int Test_Commit_Paths(void)
{
    const Struct_Drive_In In={.Time={.Load_ID=41,.Clk=7}};
    const Struct_Axes Old={{1,2,3,4}}, Next={{-1,-2,-3,-4}};
    for (int k=0;k<7;++k) {
        Struct_Cur_Ctrl_State State={.is_Fbk_Pre_Valid=true,.Integral=Old};
        Struct_Drive_Out Out={0};
        Out.is_Cur_Ctrl_Called=k<4;
        Out.PWM_Mod.Span_Lim_Mask=k<4 ? (uint16_t)k : 0;
        Out.PWM_Mod.Duty=(Struct_Phs){{0.2f,0.3f,0.4f,0.5f,0.6f,0.7f}};
        Out.Cur_Reg.Integral_Cand=Next;
        if (k==5) Out.Flt=PE_F_TRIP;
        Cur_Ctrl_Commit(&State,&In,k==6 ? PE_GATE_OFF : PE_GATE_PWM,false,&Out);
        CHECK(State.is_Fbk_Pre_Valid==(k<5) && Out.Gate_Req.is_Valid==(k<4) && Out.Gate_Req.is_Permit==(k<4));
        CHECK(Out.is_Ctrl_Limited==(k>0 && k<4));
        for (int j=0;j<4;++j)
            CHECK(State.Integral.X[j]==(k==0 ? Next.X[j] : k<4 ? Old.X[j] : 0));
        if (k<4) {
            CHECK(Out.Gate_Req.e_Gate==PE_GATE_PWM && Out.Gate_Req.Load_ID==41 && Out.Gate_Req.Clk==7);
            for (int j=0;j<6;++j) CHECK(Out.Gate_Req.Duty.X[j]==Out.PWM_Mod.Duty.X[j]);
        }
    }
    return 0;
}

static int Test_Elec(void)
{
    CHECK(!Test_Commit_Paths());
    CHECK(!Test_Phs_Evidence());
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    float Value;
    CHECK(ADC_Convert(2000,(Struct_ADC){4095,2048,-0.125f},&Value) && Value==6);
    CHECK(!ADC_Convert(4096,(Struct_ADC){4095,2048,1},&Value));
    Struct_Drive_RTE Missing = RTE;
    Struct_Drive_In In = Test_Frame(&Missing,4);
    Struct_Window_State Window = PC_Window_Build(&In);
    Window.PWM_Available_Mask = 31;
    CHECK(Drive_RTE_Step(&Missing,&In,&Window,&Out)==PE_OK && Out.Gate_Req.is_Valid && Missing.PWM.is_Inhibit_Cmd);
    CHECK(!Out.Flt && !Missing.Drive.Flt_Latched && !Missing.Drive.First_Cause);
    CHECK(!memcmp(RTE.PWM.Cmp,Missing.PWM.Cmp,sizeof RTE.PWM.Cmp));
    CHECK(Test_Step(&Missing,Test_Frame(&Missing,5),&Out)==PE_OK &&
          Out.Gate_Req.is_Valid && !Missing.PWM.is_Inhibit_Cmd);
    Struct_Drive_RTE RTE_A;
    /* 在真实发布点对照独立电机和整拍的给定与六相请求。 */
    Struct_Drive_In Good = Test_Frame(&RTE,4);
    Struct_Drive_Out Generated = {0};
    Generated.Motion.is_Spd_Ready=true;
    Struct_Drive_State Unit=RTE.Drive;
    Mtr_Ctrl_Step(&Unit,&RTE.Active,&Good,false,0,&Generated);
    CHECK(Generated.is_Cur_Ctrl_Called && Generated.Gate_Req.is_Valid && Generated.Cur_Cmd.is_Valid && !Generated.Flt);
    Struct_Drive_RTE Normal=RTE;
    CHECK(Test_Step(&Normal,Good,&Out)==PE_OK && !Out.Flt && Out.is_Cur_Ctrl_Called && Out.Gate_Req.is_Permit);
    CHECK(Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Inst==Good.Inst && Out.Cur_Cmd.Evt==Good.Evt);
    CHECK(Out.Cur_Cmd.Ver==Good.Ver && Good.Ver==RTE.Active.Ver);
    CHECK(Generated.Cur_Cmd.Inst==Good.Inst && Generated.Cur_Cmd.Ver==Good.Ver);
    CHECK(Generated.Cur_Cmd.Evt==Good.Evt && Generated.Gate_Req.is_Permit && Out.Gate_Req.is_Valid);
    for (int j=0;j<PE_AXES;++j) {
        CHECK(isfinite(Out.Cur_Cmd.Point.Cur.X[j]));
        CHECK(Out.Cur_Cmd.Point.Cur.X[j]==Generated.Cur_Cmd.Point.Cur.X[j]);
    }
    CHECK(!memcmp(&Generated.Gate_Req.Duty,&Out.Gate_Req.Duty,sizeof Out.Gate_Req.Duty));
    CHECK(Test_Step(&Normal,Good,&Out)==PE_DUPLICATE && !Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid);
    CHECK(Normal.Calls==RTE.Calls+1 && !Normal.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(Normal.Drive.Ctrl.Cur.Integral.X[1],0.2));
    /* 只在外部帧注入错误。命令链路失效与载荷错误分别归因。 */
    for (int j=0;j<4;++j) {
        Struct_Drive_RTE Bad=RTE;
        Struct_Drive_In In_V=Good;
        if (j==0) ++In_V.Inst;
        if (j==1) ++In_V.Ver;
        if (j==2) In_V.Drive_Cmd.is_Valid=false;
        if (j==3) In_V.Drive_Cmd.Target=NAN;
        CHECK(Test_Step(&Bad,In_V,&Out)==PE_OK);
        if (j==3) CHECK(Out.e_Mode==PE_STANDBY && !Bad.Drive.Flt_Latched);
        CHECK(Out.Flt==(j<2 ? PE_F_FRAME : j==2 ? PE_F_LINK : 0) && Bad.Drive.First_Cause==Out.Flt);
        CHECK(!Out.Cur_Cmd.is_Valid && !Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid && !Out.Gate_Req.is_Permit);
        CHECK(!Bad.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && Bad.PWM.is_Inhibit_Cmd);
    }
    for (int j=0;j<4;++j) {
        Struct_Drive_State State=RTE.Drive;
        Struct_Drive_In In_V=Good;
        State.ADC_Ver=1;
        In_V.ADC=(Struct_ADC_Quality){.Inst=In_V.Inst,.Ver=1,.Evt=In_V.Evt,
            .Sample=In_V.Sample,.Time=In_V.Time.Sample_Time[0],.Received_Mask=255,.is_Offs_Ready=true};
        if (!j) In_V.Cur_Phs_Valid_Mask=0x13f;
        else {
            In_V.Dc_Bus_Volt_Valid_Mask=7;
            In_V.ADC.Bus_Failed_Mask=4;
            if (j==2) In_V.Drive_Cmd.is_Enb=false;
            if (j==3) In_V.Trip_Bridge_Mask=1;
        }
        const uint32_t Expected[]={PE_F_SENSOR,PE_F_BUS,PE_F_BUS,PE_F_BUS|PE_F_TRIP};
        CHECK(Drive_Ctrl_Step(&State,&RTE.Active,&In_V,false,&Out)==PE_OK);
        CHECK(Out.Flt==Expected[j] && State.First_Cause==Expected[j]);
        CHECK(!Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid);
    }
    /* 单独换算不消费母线，整拍电机仍须拒绝错误掩码。另测未就绪运动量。 */
    Unit=RTE.Drive;
    Good.Dc_Bus_Volt_Valid_Mask=7;
    Mtr_Ctrl_Cmd_Step(&Unit,&RTE.Active,&Good,PE_GATE_PWM,&Generated);
    CHECK(!Generated.Flt && Generated.Cur_Cmd.is_Valid && Generated.Cur_Cmd.Evt==Good.Evt);
    Mtr_Ctrl_Step(&Unit,&RTE.Active,&Good,false,0,&Generated);
    CHECK(Generated.Flt==PE_F_BUS && !Generated.Gate_Req.is_Valid && !Generated.Cur_Cmd.is_Valid);
    Good=Test_Frame(&RTE,4);
    Unit=RTE.Drive;
    Unit.Motion=(Struct_Motion_State){0};
    CHECK(Drive_Ctrl_Step(&Unit,&RTE.Active,&Good,false,&Out)==PE_OK && !Out.Flt);
    CHECK(Out.e_Mode==PE_RUN && !Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Permit && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
    Unit=RTE.Drive;
    Unit.Motion=(Struct_Motion_State){0};
    Unit.Ctrl.is_Cur_Cmd_Published=false;
    Unit.e_Src=Good.Drive_Cmd.e_Src=PE_SPEED;
    CHECK(Drive_Ctrl_Step(&Unit,&RTE.Active,&Good,false,&Out)==PE_OK && !Out.Flt && Out.is_Waiting);
    CHECK(!Out.Gate_Req.is_Valid && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Cfg.Kp.X[1] = NAN;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_INVALID && (RTE_A.Drive.Flt_Latched&PE_F_CONFIG));
    /* 合法有限增益与 2 A 误差的乘积溢出。 */
    Cfg.Kp.X[1] = FLT_MAX;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<4;++k) CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,k),&Out)==PE_OK && !Out.Flt);
    CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,4),&Out)==PE_OK && Out.Flt==PE_F_CONTROL && !Out.Gate_Req.is_Valid);
    CHECK(Out.is_Cur_Ctrl_Called && Out.e_Mode==PE_FAILURE && RTE_A.Drive.e_Mode==PE_FAILURE);
    CHECK(!RTE_A.Drive.Ctrl.is_Cur_Cmd_Published && !RTE_A.Drive.Ctrl.Cur.is_Fbk_Pre_Valid &&
          !Out.Cur_Cmd.is_Valid && !RTE_A.Drive.Drive_Cmd_Edge.is_Low_Rst);
    for (int i=0;i<4;++i) CHECK(RTE_A.Drive.Ctrl.Cur.Integral.X[i]==0);
    /* 受限桥收窄到 20% 占空跨度。小给定先建立积分，再连续两拍饱和。 */
    for (unsigned Mask=1; Mask<=3; ++Mask) {
        Cfg=Product_Cfg_Default();
        Cfg.Kp.X[1]=4;
        for (int j=0;j<2;++j)
            if (Mask&(1U<<j)) Cfg.Bridge[j].Duty=(Struct_Range){0.4f,0.6f};
        CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_OK);
        for (uint32_t k=0;k<=4;++k) {
            Struct_Drive_In In_V=Test_Frame(&RTE_A,k);
            In_V.Drive_Cmd.Target=0.3f;
            if (k==4) {
                In_V.Cur_Phs_Meas.X[0]=0.12f;
                In_V.Cur_Phs_Meas.X[1]=-0.02f;
                In_V.Cur_Phs_Meas.X[2]=-0.10f;
            }
            CHECK(Test_Step(&RTE_A,In_V,&Out)==PE_OK && !Out.Flt && !Out.PWM_Mod.Span_Lim_Mask);
        }
        Struct_Axes Old=RTE_A.Drive.Ctrl.Cur.Integral;
        for (int j=0;j<4;++j) CHECK(Old.X[j]!=0);
        for (uint32_t k=5;k<=6;++k) {
            CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,k),&Out)==PE_OK && !Out.Flt && Out.is_Cur_Ctrl_Called);
            CHECK(Out.Gate_Req.is_Valid && Out.is_Ctrl_Limited && Out.PWM_Mod.Span_Lim_Mask==Mask);
            CHECK(!memcmp(&Old,&RTE_A.Drive.Ctrl.Cur.Integral,sizeof Old));
            CHECK(NEAR(Out.Cur_Reg.Integral_Cand.X[1],Old.X[1]+0.2));
            for (int j=0;j<2;++j) CHECK((Out.PWM_Mod.Scale[j]<1)==!!(Mask&(1U<<j)));
        }
        Struct_Drive_In In_V=Test_Frame(&RTE_A,7);
        In_V.Drive_Cmd.Target=0.3f;
        CHECK(Test_Step(&RTE_A,In_V,&Out)==PE_OK && !Out.Flt && Out.Gate_Req.is_Valid && !Out.PWM_Mod.Span_Lim_Mask);
        CHECK(NEAR(RTE_A.Drive.Ctrl.Cur.Integral.X[1],Old.X[1]+0.05));
        CHECK(!memcmp(&Out.Cur_Reg.Integral_Cand,&RTE_A.Drive.Ctrl.Cur.Integral,sizeof Old));
    }
    return 0;
}

/* 工程量帧。120 ms 后给出自检完成，再经历两个速度到期拍。 */
enum { Moving_Init=1200, Moving_Stop=Moving_Init+20 };

/* 从停机前一拍的同一提交状态分叉。正常停机保留反馈，失样复位后重新等待。 */
static int Test_Moving_Restart(const Struct_Drive_RTE *Running, double Ang, float Sign,
                               float First, bool is_Flt)
{
    const uint32_t Stop=Moving_Stop, Resume=Stop+(is_Flt ? Moving_Init : 0);
    const double Tau=6.283185307179586;
    Struct_Drive_RTE RTE=*Running;
    Struct_Drive_Out Out;
    for (uint32_t k=Stop;k<=Resume+10;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        Ang+=Sign*0.002;
        In.Theta_Mech=(float)(Ang-floor(Ang/Tau)*Tau);
        In.is_Self_Test_OK=!is_Flt || k<=Stop+2 || k>=Resume+2;
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=-Sign*1000;
        In.Drive_Cmd.is_Enb=k>=Resume+(is_Flt ? 5U : 1U);
        if (is_Flt) {
            In.is_Pos_Valid=k!=Stop;
            In.Drive_Cmd.is_Rst=In.is_Rst_Authorized=k==Stop+2;
        }
        const float Old=RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value;
        const float Old_Prot=RTE.Drive.Motion.Spd_Prot;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        const Struct_Spd_State *State=&RTE.Drive.Ctrl.Spd;
        CHECK(Out.is_Spd_Ctrl_Called==(k==Resume+9));
        if (k<Resume+9) {
            CHECK(!State->is_Valid && !State->Spd_Ramp && !State->Integral && !RTE.Drive.Ctrl.is_Cur_Cmd_Published);
            CHECK(!Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid);
            if (!is_Flt) continue;
            if (k>=Stop+2 && k<Resume+2) CHECK(Out.e_Mode==PE_INIT && !Out.Flt);
            if (k==Stop) {
                CHECK(Out.e_Mode==PE_FAILURE && Out.Flt==PE_F_MOTION);
                CHECK(!RTE.Drive.Motion.is_Pos_Seen && !RTE.Drive.Motion.Index && !RTE.Drive.Motion.Time);
                CHECK(!RTE.Drive.Motion.Spd_Prot && !RTE.Drive.Motion.Spd_Ctrl_Fil_1 &&
                      !RTE.Drive.Motion.Spd_Ctrl_Fil_2.is_Valid && !RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value);
                for (int i=0;i<10;++i) CHECK(!RTE.Drive.Motion.Theta_Mech[i]);
            }
            if (k==Stop+1) CHECK(!Out.Motion.is_Spd_Ready && !Out.Motion.Spd && !Out.Motion.Omega_Elec);
            if (k==Stop+2) CHECK(Out.Motion.is_Spd_Ready && fabsf(RTE.Drive.Motion.Spd_Prot-Sign*190.98593f)<0.04f);
        } else if (k==Resume+9) {
            CHECK(Out.Spd_Fbk==Old && Out.Gate_Req.is_Valid && !Out.Flt);
            CHECK(fabsf(Old)>100 && fabsf(Old_Prot-First)>250 && State->Spd_Ramp==Old-Sign*10);
            CHECK(fabsf(Old-Sign*(is_Flt ? 190.98593f : 554.51755f))<0.02f);
            CHECK(NEAR(State->Integral,-Sign*0.01f));
        } else CHECK(State->is_Valid && State->Evt==Resume+9 && Out.Gate_Req.is_Valid);
    }
    return 0;
}

static int Test_Moving_Start(float Sign)
{
    const uint32_t Init=Moving_Init;
    const double Tau=6.283185307179586;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.Startup_Timeout=150000;
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    double Ang=2;
    float First=0;
    for (uint32_t k=0;k<Moving_Stop;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        Ang+=Sign*(k<Init+9 ? Tau/1000 : 0.004);
        In.Theta_Mech=(float)(Ang-floor(Ang/Tau)*Tau);
        In.is_Self_Test_OK=k>=Init;
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=Sign*1000;
        In.Drive_Cmd.is_Enb=k>=Init+3;
        const float Old=RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value;
        const float Old_Prot=RTE.Drive.Motion.Spd_Prot;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        const Struct_Spd_State *State=&RTE.Drive.Ctrl.Spd;
        CHECK(Out.is_Spd_Ctrl_Called==(k==Init+9 || k==Init+19));
        if (Out.is_Spd_Ctrl_Called) CHECK(Out.Spd_Fbk==Old && Out.Gate_Req.is_Valid && !Out.Flt);
        if (k<Init+9) {
            CHECK(!State->is_Valid && !State->Spd_Ramp && !State->Integral && !RTE.Drive.Ctrl.is_Cur_Cmd_Published);
            CHECK(!Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid);
            if (k<Init) CHECK(Out.e_Mode==PE_INIT && !Out.Flt);
        } else if (k==Init+9) {
            /* 分段恒速下，十拍输入用两段各自所占间隔数加权，再独立递推两级低通。 */
            CHECK(fabsf(Old-Sign*600)<0.02f && fabsf(Out.Motion.Spd-Sign*599.95163f)<0.02f);
            CHECK(fabsf(RTE.Drive.Motion.Spd_Prot-Old_Prot)>50);
            First=Old+Sign*10;
            CHECK(State->Spd_Ramp==First && NEAR(State->Integral,Sign*0.01f));
        } else if (k<Init+19) CHECK(State->Spd_Ramp==First && State->Evt==Init+9);
        else {
            CHECK(State->Spd_Ramp==First+Sign*10 && fabsf(Old_Prot-First)>100);
            CHECK(fabsf(Old-Sign*591.37729f)<0.02f && fabsf(Out.Motion.Spd-Sign*589.09139f)<0.02f);
        }
    }
    CHECK(!Test_Moving_Restart(&RTE,Ang,Sign,First,false));
    CHECK(!Test_Moving_Restart(&RTE,Ang,Sign,First,true));
    return 0;
}

/* 带速与复位走完整等待。零初角短序列只核速度调度、保持及入口限幅。 */
static int Test_Spd(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(!Test_Moving_Start(1) && !Test_Moving_Start(-1));
    Cfg.Spd_Rate = 200000;
    Cfg.Trq_Rate = 10000;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,0);
    Struct_Spd_State State = {0};
    In.Drive_Cmd.Target = 120;
    CHECK(Spd_Ctrl_Step(&State,&RTE.Active,&In,Cfg.Cur_Cmd_Cfg.Trq_Lim,100) && NEAR(State.Trq_Cmd,1));
    CHECK(NEAR(State.Integral,0.02) && State.Spd_Ramp==120);
    CHECK(Spd_Ctrl_Step(&State,&RTE.Active,&In,(Struct_Range){0,0},100));
    CHECK(State.Trq_Cmd==0 && State.is_Limited && NEAR(State.Integral,0.02));
    CHECK(!Spd_Ctrl_Step(&State,&RTE.Active,&In,Cfg.Cur_Cmd_Cfg.Trq_Lim,NAN) && State.Spd_Ramp==120);
    State.Trq_Ramp = 6;
    float Trq;
    CHECK(Trq_Cmd_Step(&State,&RTE.Active,Cfg.Cur_Cmd_Cfg.Trq_Lim,6,&Trq) && Trq==3);
    CHECK(!Trq_Cmd_Step(&State,&RTE.Active,(Struct_Range){1,3},2,&Trq));
    for (uint32_t k=0; k<=20; ++k) {
        In = Test_Frame(&RTE,k); In.Drive_Cmd.e_Src = PE_SPEED; In.Drive_Cmd.Target = 10;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt);
        CHECK(Out.is_Spd_Ctrl_Called==(k==9 || k==19));
        CHECK(Out.Gate_Req.is_Valid==(k>=9));
        if (k>=19) CHECK(Out.Cur_Cmd.Origin==19 && Out.Cur_Cmd.Evt==k);
    }
    return 0;
}

static int Test_Bootstrap(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out={.Flt=PE_F_CONFIG};
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Cfg.Charge_Time == 200000U);
    Cfg.is_Bootstrap = true;
    /* 入态在第 3 拍。三组速度向量的到时拍余数依次为 0、8、9。 */
    const uint32_t Duration[] = {200000, 1001, 500, 600, 700};
    const uint32_t Run[] = {2003, 14, 8, 9, 10};
    const uint32_t Closed[] = {2004, 15, 9, 10, 19};
    for (unsigned j=0; j<5; ++j) {
        Cfg.Charge_Time = Duration[j];
        const uint32_t Base = j == 1 ? UINT32_MAX-850U : 0;
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,Base,1)==PE_OK);
        for (uint32_t k=0; k<=Closed[j]; ++k) {
            Struct_Drive_In In=PC_Frame_Build(&RTE,k,Base+k*100U,Test_Bus,3);
            In.Drive_Cmd.is_Enb=k>=3;
            if (j>=2) {
                In.Drive_Cmd.e_Src=PE_SPEED;
                In.Drive_Cmd.Target=10;
            }
            CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt);
            CHECK(Out.is_Cur_Ctrl_Called==(k==Closed[j]));
            CHECK(RTE.PWM.is_Inhibit_Cmd==(k<Run[j]));
            CHECK(RTE.Drive.is_Boot_Run_Pending==(k>=Run[j] && k<Closed[j]));
            if (k>=3 && k<Run[j]) {
                CHECK(Out.e_Mode==PE_BOOTSTRAP && Out.Gate_Req.e_Gate==PE_GATE_BOOT);
                CHECK(Out.Gate_Req.is_Valid && !Out.is_Spd_Ctrl_Called && !Out.Cur_Cmd.is_Valid);
            } else if (k>=Run[j]) {
                CHECK(Out.e_Mode==PE_RUN && Out.Gate_Req.e_Gate==PE_GATE_PWM && Out.Gate_Req.is_Permit);
                if (k<Closed[j]) for (int i=0; i<6; ++i)
                    CHECK(Out.Gate_Req.Duty.X[i]==0.5f && RTE.PWM.Cmp[i]==5000U);
            }
        }
    }
    Cfg.Charge_Time=700;
    for (unsigned j=0; j<5; ++j) {
        Cfg.Timeout=j==3 ? 500 : 5000;
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
        const uint32_t Last=j==0 ? 12 : j==1 ? 10 : j==2 ? 13 : j==3 ? 15 : 13;
        for (uint32_t k=0; k<=Last; ++k) {
            Struct_Drive_In In=Test_Frame(&RTE,k);
            In.Drive_Cmd.e_Src=PE_SPEED;
            In.Drive_Cmd.Target=10;
            if (j==0 && k==10) In.Drive_Cmd.is_Enb=false;
            if (j==1 && k==10) In.Trip_Bridge_Mask=2;
            if (j==2 && k==12) In.Drive_Cmd.is_Enb=false;
            Struct_Window_State Window=PC_Window_Build(&In);
            if (j==4 && k==12) Window.PWM_Available_Mask=0x1f;
            CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_OK);
            if (k==10 && j==0) CHECK(Out.e_Mode==PE_STANDBY && RTE.PWM.is_Inhibit_Cmd);
            if (j==3 && k>=10 && k<15) CHECK(Out.Gate_Req.Duty.X[0]==0.5f);
            if (j==4 && k>=12) CHECK(!RTE.Drive.is_Boot_Run_Pending && RTE.PWM.is_Inhibit_Cmd);
        }
        CHECK(RTE.PWM.is_Inhibit_Cmd);
        if (j==0 || j==2) CHECK(Out.e_Mode==PE_BOOTSTRAP && !Out.Flt && Out.Gate_Req.e_Gate==PE_GATE_BOOT);
        else if (j<4) CHECK(Out.e_Mode==PE_FAILURE && Out.Flt==(j==1 ? PE_F_TRIP : PE_F_TIMEOUT));
        else CHECK(Out.e_Mode==PE_RUN && !Out.Flt && !Out.Gate_Req.is_Valid);
    }
    return 0;
}

static int Test_Param_Calib_Edges(void)
{
    Struct_Drive_RTE RTE={0};
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    const Enum_Mtr_ID e_Mtr_ID=MTR_DTPPMSM_02;
    Struct_Param_Calib Edit={1,2,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(Param_Calib_Req(NULL,Edit)==PE_DENIED && Param_Calib_Req(&RTE,Edit)==PE_DENIED);
    CHECK(Mtr_Select(NULL,e_Mtr_ID,0,true,true)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,0,true,true)==PE_REJECTED);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,0,true,true)==PE_REJECTED);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,false)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,MTR_NONE,300,true,true)==PE_INVALID);
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Param_Calib Bad=Edit;
        Bad.Kp.X[i]=-1;
        CHECK(Param_Calib_Step(&RTE_X,Bad)==PE_DENIED && RTE_X.Active.Ver==1);
    }
    Struct_Param_Calib Rate={.Inst=1,.ID=3,.Base=1,.is_Authorized=true,.e_Action=PE_SPEED_RATE,.Spd_Rate=5000};
    for (int i=0;i<3;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        if (i) {
            Struct_Drive_In In=Test_Frame(&RTE_X,3);
            if (i==2) In.Trip_Bridge_Mask=1;
            CHECK(Test_Step(&RTE_X,In,&Out)==PE_OK && Out.e_Mode==(i==1?PE_RUN:PE_FAILURE));
        }
        CHECK(Param_Calib_Step(&RTE_X,Rate)==PE_DENIED);
        if (i==2) CHECK(Mtr_Select(&RTE_X,e_Mtr_ID,400,true,true)==PE_REJECTED);
    }
    Struct_Param_Calib Other=Edit;
    Other.e_Action=(Enum_Param_Calib_Action)99;
    CHECK(Param_Calib_Step(&RTE,Other)==PE_DENIED);
    --Other.ID;
    CHECK(Param_Calib_Req(&RTE,Other)==PE_DENIED && RTE.Param_Calib.ID==2);
    Other=Edit; Other.Base++;
    CHECK(Param_Calib_Req(&RTE,Other)==PE_DENIED);
    Edit.ID=3;
    CHECK(Param_Calib_Step(&RTE,Edit)==PE_IDLE);
    Struct_Param_Calib Apply=Edit;
    Apply.ID++; Apply.e_Action=PE_APPLY;
    CHECK(Param_Calib_Req(&RTE,Apply)==PE_QUEUED);
    for (int i=0;i<8;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Test_Frame(&RTE_X,3);
        if (i<=1) {
            if (i) In.Trip_Bridge_Mask=1;
            CHECK(Test_Step(&RTE_X,In,&Out)==PE_OK);
            CHECK(Param_Calib_Idle_Step(&RTE_X)==PE_DENIED && RTE_X.Active.Ver==1);
            continue;
        }
        CHECK(Param_Calib_Idle_Step(&RTE_X)==PE_READY);
        In.Drive_Cmd.is_Enb=false;
        if (i==2) Drive_RTE_Inhibit(&RTE_X,&Out,PE_F_TRIP,2);
        if (i==3) In.Drive_Cmd.is_Valid=false;
        if (i==4) In.Drive_Cmd.Owner=0;
        if (i==5) { In.Evt=2; In.Trip_Bridge_Mask=1; }
        if (i==6) In.is_PWM_Inhibited=false;
        if (i==7) In.Drive_Cmd.is_Enb=true;
        CHECK(Test_Step(&RTE_X,In,&Out)==(i==5?PE_DUPLICATE:PE_OK));
        CHECK(RTE_X.Param_Calib.e_Status==PE_DENIED && RTE_X.Active.Ver==1);
        if (i==5) CHECK(RTE_X.Calls==3 && Out.Flt==PE_F_TRIP);
        if (i==6) {
            Struct_Param_Calib Retry=Apply;
            ++Retry.ID;
            CHECK(Param_Calib_Step(&RTE_X,Retry)==PE_DENIED && RTE_X.Param_Calib.ID==Retry.ID);
        }
    }
    /* 02 号机零点系数合格，+3 A 时仅 0.5325 N·m/A。失败不能改动原活动组和控制状态。 */
    Cfg=Product_Cfg_Default();
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min=0.55f;
    Cfg.e_Mtr=e_Mtr_ID;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID);
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Drive_RTE Old;
    memcpy(&Old,&RTE,sizeof Old);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,true)==PE_INVALID && !memcmp(&RTE,&Old,sizeof Old));
    /* 两种机器的首点因子相差一个单精度间隔。 */
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min=0.5999999642372131f;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,true)==PE_INVALID && RTE.Active.Ver==1);
    CHECK(RTE.Active.Cfg.e_Mtr==MTR_DTPPMSM_01);
    return 0;
}
static int Test_Param_Calib(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Cfg.e_Mtr = (Enum_Mtr_ID)99;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID && RTE.PWM.is_Inhibit_Cmd);
    Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Param_Calib = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE && RTE.Active.Mtr.Rs==0.1f);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && RTE.Active.Ver==1);
    Struct_Drive_RTE Interrupted = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,3); In.Drive_Cmd.is_Enb=false;
    Struct_Drive_RTE Staged = RTE;
    Struct_Drive_In Prepared;
    const Struct_Window_State Window = PC_Window_Build(&In);
    CHECK(Drive_RTE_Begin(&Staged,&In,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==2);
    CHECK(Drive_Ctrl_Step(&Staged.Drive,&Staged.Active,&Prepared,Staged.is_Spd_Due,&Out)==PE_OK);
    CHECK(Drive_RTE_Finish(&Staged,&Prepared,&Window,&Out,PE_OK)==PE_OK && Out.Gate_Req.Ver==2);
    CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED && RTE.Active.Ver==2);
    CHECK(In.Ver==1 && !Out.Flt && RTE.Calls==Staged.Calls);
    CHECK(RTE.Param_Calib.Applied_Evt==3 && RTE.Active.Mtr.Rs==0.3f && Out.Gate_Req.Ver==2);
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_APPLIED && RTE.Active.Ver==2);
    CHECK(Staged.Param_Calib.Applied_Evt==3 && Staged.Active.Mtr.Rs==0.3f);
    CHECK(Staged.Active.Gain.Kp.X[0]==2 && Staged.Cnt==RTE.Cnt);
    Struct_Drive_RTE Scratch = RTE;
    Struct_Param_Calib Edit = {.Inst=1,.ID=3,.Base=2,.is_Authorized=true,.e_Action=PE_DEFAULTS};
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Calib.Pending.Mtr.Rs==0.1f);
    CHECK(Scratch.Param_Calib.Pending.Gain.Kp.X[0]==1 && Scratch.Active.Gain.Kp.X[0]==2);
    Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Calib.Pending.Mtr.Rs==0.3f);
    Edit.ID++; Edit.e_Action=PE_SAVE;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_UNSUPPORTED && Scratch.Active.Ver==2);
    for (int i=0;i<3;++i) {
        Edit.ID++; Edit.e_Action=PE_EDIT;
        Edit.Rs=i==0 ? 0 : (i==1 ? -1 : NAN);
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED);
        Edit.ID++; Edit.e_Action=PE_APPLY;
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED && Scratch.Active.Ver==2);
    }
    /* 独立初始化的末版夹具，进入事务前已绑定，无拍中写入。 */
    Struct_Drive_RTE Last;
    CHECK(Drive_RTE_Init(&Last,&Cfg,1,0,1)==PE_OK);
    CHECK(ASW_Param_Build(&Cfg,UINT32_MAX,&Last.Active));
    CHECK(Drive_Ctrl_Init(&Last.Drive,1,&Last.Active)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&Last,Test_Frame(&Last,k),&Out)==PE_OK);
    Edit.Base=UINT32_MAX; Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_IDLE);
    Edit.ID++; Edit.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Last.Active.Ver==UINT32_MAX);
    Edit.ID++; Edit.e_Action=PE_SPEED_RATE; Edit.Spd_Rate=5000;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Last.Active.Ver==UINT32_MAX);
    CHECK(Mtr_Select(&Last,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
    In.Trip_Bridge_Mask = 1;
    CHECK(Test_Step(&Interrupted,In,&Out)==PE_OK && Interrupted.Param_Calib.e_Status==PE_DENIED);
    CHECK(Interrupted.Active.Ver==1 && Interrupted.Active.Mtr.Rs==0.1f);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,400,false,true)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,400,true,true)==PE_OK && !RTE.is_Acquired);
    CHECK(NEAR(RTE.Active.Mtr.Inductance.X[0],0.0025) && NEAR(RTE.Active.Mtr.Inductance.X[3],0.002));
    for (uint32_t k=4;k<7;++k) {
        In=Test_Frame(&RTE,k); In.Drive_Cmd.is_Enb=false;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    }
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_01,700,true,true)==PE_OK);
    CHECK(RTE.Active.Mtr.Rs==0.1f && RTE.Active.Ver==4);
    /* 已清锁后换机，保留首因对，清本轮桥别和接管历史。 */
    for (uint32_t k=7;k<=14;++k) {
        In=Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb=k==10;
        In.Trip_Bridge_Mask=k==10 ? 2 : 0;
        In.Drive_Cmd.is_Rst=In.is_Rst_Authorized=k==12;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
    }
    CHECK(RTE.Drive.e_Mode==PE_STANDBY && RTE.Drive.Trip_Bridge_Mask==2 && RTE.Cnt && RTE.is_Acquired);
    const uint32_t Calls=RTE.Calls;
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,1500,true,true)==PE_OK);
    CHECK(!RTE.Cnt && !RTE.is_Acquired && !RTE.is_Spd_Due && RTE.Start_Time==1500 && RTE.Calls==Calls);
    CHECK(RTE.Drive.First_Evt==10 && RTE.Drive.First_Cause==PE_F_TRIP && !RTE.Drive.Trip_Bridge_Mask);
    CHECK(!RTE.Drive.Motion.is_Pos_Seen && Drive_Ctrl_Param_Matches(&RTE.Drive,&RTE.Active));
    CHECK(RTE.Param_Calib.Pending.Ver==RTE.Active.Ver && RTE.Active.Ver==5);
    CHECK(!Test_Param_Calib_Edges());
    return 0;
}

/* 用有效旧请求和非零诊断预填输出，检查各独立入口和提前返回。 */
static const Struct_Drive_Out Stale = {
    .Gate_Req = {.e_Gate=PE_GATE_PWM, .is_Valid=true, .is_Permit=true, .Duty={{1,2,3,4,5,6}}},
    .Cur_Cmd = {.is_Valid=true, .Evt=99}, .is_Cur_Ctrl_Called=true, .is_Spd_Ctrl_Called=true,
    .Flt=PE_F_BUS, .is_Ctrl_Limited=true, .PWM_Mod.Span_Lim_Mask=3
};

static bool Test_Cleared(const Struct_Drive_Out *Out)
{
    for (int i=0; i<6; ++i) if (Out->Gate_Req.Duty.X[i]!=0) return false;
    return !Out->Gate_Req.is_Valid && !Out->Gate_Req.is_Permit && Out->Gate_Req.e_Gate==PE_GATE_OFF &&
           !Out->Cur_Cmd.is_Valid && !Out->Cur_Cmd.Evt && !Out->is_Cur_Ctrl_Called && !Out->is_Spd_Ctrl_Called &&
           !Out->is_Ctrl_Limited && !Out->PWM_Mod.Span_Lim_Mask;
}

static int Test_Snapshot(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out = Stale;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,0), Prepared = {.Evt=77};
    Struct_Window_State Window = PC_Window_Build(&In);
    In.is_Present = false;
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_WAIT);
    CHECK(Out.is_Waiting && Test_Cleared(&Out) && !Out.Flt && Prepared.Evt==77 && !RTE.Calls);
    Out = Stale;
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,NULL,false,&Out)==PE_INVALID && Test_Cleared(&Out) && !Out.Flt);
    CHECK(!Test_Startup(&RTE,&Out,1));
    Out = Stale;
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,3),&Out)==PE_DUPLICATE && Test_Cleared(&Out) && !Out.Flt && RTE.Calls==4);
    In = Test_Frame(&RTE,4);
    Window = PC_Window_Build(&In);
    Struct_Drive_RTE Bad = RTE;
    Out = Stale;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,NULL)==PE_INVALID &&
          Test_Cleared(&Out) && !Out.Flt && Bad.PWM.is_Inhibit_Cmd);
    Bad = RTE;
    CHECK(Drive_RTE_Step(&Bad,&In,&Window,NULL)==PE_INVALID && !Bad.Drive.Flt_Latched);
    CHECK(!Bad.Drive.First_Cause && Bad.PWM.is_Inhibit_Cmd);
    Bad = RTE;
    In.is_Rst_Authorized = true;
    Window.Flt = PE_F_TRIP;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,&Prepared)==PE_OK && !Prepared.is_Rst_Authorized);
    CHECK(In.is_Rst_Authorized && Bad.Drive.Flt_Latched==PE_F_TRIP);
    Struct_Drive_RTE No_Ramp=RTE;
    No_Ramp.Drive.Ctrl.is_Cur_Cmd_Published=false;
    No_Ramp.Drive.Ctrl.Spd.Trq_Ramp=2;
    Struct_Drive_In Off=Test_Frame(&No_Ramp,4);
    Off.Drive_Cmd.is_Enb=false;
    CHECK(Test_Step(&No_Ramp,Off,&Out)==PE_OK && !Out.Flt && Out.e_Mode==PE_STANDBY);
    CHECK(!No_Ramp.Drive.Ctrl.Spd.Trq_Ramp && !Out.Gate_Req.is_Permit && !Out.is_Cur_Ctrl_Called);
    Bad = RTE;
    CHECK(Drive_RTE_Step(&Bad,&In,&Window,&Out)==PE_OK && In.is_Rst_Authorized);
    CHECK(Out.Flt==PE_F_TRIP && !Out.Gate_Req.is_Valid);
    Bad = RTE;
    Window.Flt = 0;
    In.Ver++;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==In.Ver);
    CHECK(Bad.Drive.Flt_Latched==PE_F_FRAME && !Prepared.is_Rst_Authorized);
    In = Test_Frame(&RTE,4);
    Out = Stale;
    Window.PWM_Available_Mask = 0;
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_OK && Test_Cleared(&Out) && !Out.Flt);
    In.Drive_Cmd.Target = 0;
    CHECK(Prepared.Drive_Cmd.Target==1.2f && Prepared.Evt==4);
    Out = Stale;
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&Prepared,RTE.is_Spd_Due,&Out)==PE_OK);
    CHECK(!Out.Flt && Out.Gate_Req.is_Valid && Out.is_Cur_Ctrl_Called && !Out.is_Spd_Ctrl_Called);
    CHECK(NEAR(Out.Cur_Cmd.Point.Cur.X[1],2));
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window,&Out,PE_OK)==PE_OK);
    CHECK(Out.e_Mode==PE_RUN && !Out.Flt && RTE.PWM.is_Inhibit_Cmd);
    CHECK(Out.Gate_Req.is_Valid && Out.Gate_Req.Evt==4 && !RTE.Drive.First_Cause);
    for (int i=0; i<PE_AXES; ++i) CHECK(RTE.Drive.Ctrl.Cur.Integral.X[i]==Out.Cur_Reg.Integral_Cand.X[i]);
    /* 本拍仅禁止普通 PWM，已提交的积分保留。 */
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,5),&Out)==PE_OK && Out.Gate_Req.is_Valid && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(Out.Cur_Reg.Volt_Cmd.X[1],2.2));
    Struct_Spd_State Spd_State = {0};
    Struct_Motion Motion = {.is_Spd_Ready=true};
    Out = Stale;
    In.Drive_Cmd.e_Src = PE_DIRECT;
    In.Drive_Cmd.is_Direct_Authorized = true;
    In.Drive_Cmd.Direct = (Struct_Dq){0,2};
    In.Drive_Cmd.Trq_Lim = (Struct_Range){-1,1};
    CHECK(Cur_Cmd_Step(&RTE.Active,&In,Motion,&Spd_State,&Out.Cur_Cmd));
    CHECK(Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Evt==In.Evt && Out.Cur_Cmd.Point.is_Derated);
    CHECK(NEAR(Out.Cur_Cmd.Point.Trq_Est,1) && NEAR(Out.Cur_Cmd.Point.Cur.X[PE_MQ],5.0/3));
    CHECK(RTE.Active.Cfg.Cur_Cmd_Cfg.Trq_Lim.High==Cfg.Cur_Cmd_Cfg.Trq_Lim.High);
    In = Test_Frame(&RTE,6);
    In.Drive_Cmd.is_Enb = false;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt && Out.e_Mode==PE_STANDBY);
    CHECK(!Out.is_Cur_Ctrl_Called && !Out.Cur_Cmd.is_Valid &&
          !RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && RTE.PWM.is_Inhibit_Cmd);
    for (int i=0;i<PE_AXES;++i) CHECK(RTE.Drive.Ctrl.Cur.Integral.X[i]==0);
    CHECK(Out.Gate_Req.e_Gate==PE_GATE_OFF && !Out.Gate_Req.is_Permit && !Out.Gate_Req.is_Valid);
    return 0;
}

/* A 故障后单独复位，B 的速度到期相位和四轴提交应与单独运行完全相同。 */
static int Test_Isolation(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE_A, RTE_B, Solo;
    Struct_Drive_Out Out_X, Out_Y, Expected;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,11,0,1)==PE_OK);
    CHECK(Drive_RTE_Init(&RTE_B,&Cfg,22,0,1)==PE_OK);
    Solo = RTE_B;
    for (uint32_t k=0; k<=20; ++k) {
        Struct_Drive_In Cur_A = Test_Frame(&RTE_A,k), Cur_B = Test_Frame(&RTE_B,k);
        Cur_B.Drive_Cmd.e_Src = PE_SPEED;
        Cur_B.Drive_Cmd.Target = 10;
        if (k==4) Cur_A.Trip_Bridge_Mask = 1;
        if (k>=5 && k<=8) {
            Cur_A.Drive_Cmd.is_Enb = false;
            Cur_A.is_Rst_Authorized = true;
            Cur_A.Drive_Cmd.is_Rst = k==7;
        }
        Out_X = Out_Y = Stale;
        CHECK(Test_Step(&Solo,Cur_B,&Expected)==PE_OK);
        CHECK(Test_Step(&RTE_A,Cur_A,&Out_X)==PE_OK && Test_Step(&RTE_B,Cur_B,&Out_Y)==PE_OK);
        if (k==4) CHECK(Out_X.Flt==PE_F_TRIP && !Out_X.Gate_Req.is_Valid);
        if (k==7) CHECK(Out_X.e_Mode==PE_INIT && !RTE_A.Drive.Flt_Latched && RTE_A.Drive.First_Cause==PE_F_TRIP);
        CHECK(!Out_Y.Flt && !RTE_B.Drive.First_Cause && Out_Y.Gate_Req.Inst==22 && Out_X.Gate_Req.Inst==11);
        CHECK(Out_Y.is_Spd_Ctrl_Called==(k==9 || k==19) && Out_Y.Gate_Req.is_Valid==(k>=9));
        if (Out_Y.is_Spd_Ctrl_Called) CHECK(Out_Y.Cur_Cmd.Origin==k &&
            Out_Y.Cur_Cmd.Trq_Read==RTE_B.Drive.Ctrl.Spd.Trq_Cmd);
        CHECK(!memcmp(RTE_B.PWM.Cmp,Solo.PWM.Cmp,sizeof RTE_B.PWM.Cmp));
        CHECK(RTE_B.Calls==k+1 && RTE_B.Cnt==Solo.Cnt && RTE_B.PWM.is_Inhibit_Cmd==Solo.PWM.is_Inhibit_Cmd);
        for (int i=0; i<6; ++i) CHECK(Out_Y.Gate_Req.Duty.X[i]==Expected.Gate_Req.Duty.X[i]);
        for (int i=0; i<PE_AXES; ++i)
            CHECK(RTE_B.Drive.Ctrl.Cur.Integral.X[i]==Solo.Drive.Ctrl.Cur.Integral.X[i]);
    }
    return 0;
}

/* 每次从同一有效组出发，失败时保留原先发布的派生组。 */
static int Test_Cfg_Edge(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Active;
    Struct_Drive_RTE RTE;
    CHECK(ASW_Param_Build(&Cfg,7,&Active));
    CHECK(!ASW_Param_Build(NULL,8,&Active) && !ASW_Param_Build(&Cfg,8,NULL));
    CHECK(!ASW_Param_Build(&Cfg,0,&Active) && Active.Ver==7);
    CHECK(Drive_RTE_Init(NULL,&Cfg,1,0,1)==PE_INVALID);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,0)==PE_INVALID && !RTE.is_Init && RTE.PWM.is_Inhibit_Cmd);
    const Struct_Mtr_Param *First=Mtr_Param_Find(MTR_DTPPMSM_01);
    Struct_Mtr Saved=Active.Mtr;
    CHECK(!Mtr_Param_Convert(First,NULL));
    for (int i=0;i<11;++i) {
        Struct_Mtr_Param Record=*First;
        switch (i) {
        case 0: Record.Ver=0; break;
        case 1: Record.Name=NULL; break;
        case 2: Record.e_ID=MTR_NONE; break;
        case 3: Record.Wdg_Shift=0; break;
        case 4: Record.J=NAN; break;
        case 5: Record.J=0; break;
        case 6: Record.e_Basis=(Enum_Mtr_Basis)9; break;
        case 7: Record.Self_Dx=1; break;
        case 8: Record.Self_Qx=1; break;
        case 9: Record.Mutual_Dx=1; break;
        default: Record=*Mtr_Param_Find(MTR_DTPPMSM_02); Record.Self_Dx=Record.Mutual_Dx; break;
        }
        CHECK(!Mtr_Param_Convert(&Record,&Saved) && Saved.Np==Active.Mtr.Np);
    }
    for (int N=0;N<33;++N) {
        Struct_Drive_Cfg Bad=Cfg;
        switch (N) {
        case 0: Bad.Timeout=Bad.PWM_Period; break;
        case 1: Bad.Spd_Div=0; break;
        case 2: Bad.Startup_Timeout=Bad.PWM_Period; break;
        case 3: Bad.Spd_Phase=Bad.Spd_Div; break;
        case 4: Bad.Cmd_Time=Bad.PWM_Period*Bad.Spd_Div-1; break;
        case 5: Bad.Pred_Time=0; break;
        case 6: Bad.Skew_Time=Bad.Pred_Time+1; break;
        case 7: Bad.Theta_Elec_Offs=129*PE_TAU_F; break;
        case 8: Bad.Theta_Mech_Step_Max=0; break;
        case 9: Bad.Theta_Mech_Step_Max=PE_PI_F; break;
        case 10: Bad.Spd_Rate=0; break;
        case 11: Bad.Spd_Max=0; break;
        case 12: Bad.Cur_PI_Volt_Max=0; break;
        case 13: case 14: Bad.Spd_Kp=N==13?NAN:-1; break;
        case 15: case 16: Bad.Spd_Ki=N==15?NAN:-1; break;
        case 17: case 18: Bad.Trq_Rate=N==17?NAN:-1; break;
        case 19: Bad.Release=0; break;
        case 20: Bad.Release=Bad.Sustained; break;
        case 21: Bad.Instant=Bad.Sustained; break;
        case 22: Bad.Instant=INFINITY; break;
        case 23: Bad.is_Bootstrap=true; Bad.Charge_Time=0; break;
        case 24: Bad.is_Bootstrap=true; Bad.Bridge[0].Duty.Low=0.6f; break;
        case 25: Bad.is_Bootstrap=true; Bad.Bridge[1].Duty.High=0.4f; break;
        case 26: Bad.Bridge[0].Cur_Peak_Max=Bad.Sustained; break;
        case 27: Bad.Bridge[1].Cur_Peak_Max=2e18f; Bad.Sustained=3e18f; Bad.Instant=4e18f; break;
        case 28: Bad.Cur_Cmd_Cfg.Trq_Factor_Min=0.7f; break;
        case 29: Bad.Spd_Prot_Fil_Tau=FLT_MAX; break;
        case 30: case 31: case 32:
            Bad.PWM_Period=2000000; Bad.Cmd_Time=20000000; Bad.Timeout=3000000;
            if (N==30) Bad.Spd_Ki=FLT_MAX;
            if (N==31) Bad.Trq_Rate=FLT_MAX;
            if (N==32) Bad.Ki.X[1]=FLT_MAX;
            break;
        }
        CHECK(!ASW_Param_Build(&Bad,8,&Active) && Active.Ver==7 && Active.Derived_Ver==7);
    }
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_Cfg Bad=Cfg;
        Bad.Kp.X[i]=-1;
        CHECK(!ASW_Param_Build(&Bad,8,&Active));
        Bad=Cfg; Bad.Ki.X[i]=-1;
        CHECK(!ASW_Param_Build(&Bad,8,&Active) && Active.Ver==7);
    }
    Cfg.Bridge[0].Cur_Peak_Max=2; Cfg.PWM_Period=1;
    CHECK(ASW_Param_Build(&Cfg,9,&Active) && Active.Sample_Time_Offs==0 && Active.Base.Cur_Peak_Max==2);
    return 0;
}
static int Test_Qualification(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_Param Param;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Derived_Ver==7);
    /* 两种参数基准的映射及拒绝混填。 */
    CHECK(!Mtr_Param_Find(MTR_NONE));
    const Struct_Mtr_Param *Second=Mtr_Param_Find(MTR_DTPPMSM_02);
    Struct_Mtr Mtr;
    CHECK(Second && Mtr_Param_Convert(Second,&Mtr) && Mtr.Np==5);
    const double Modal[4]={0.0025,0.004,0.0015,0.002};
    for (int i=0;i<4;++i) CHECK(NEAR(Mtr.Inductance.X[i],Modal[i]));
    Struct_Mtr_Param Mixed=*Second;
    Mixed.Modal.X[3]=1;
    CHECK(!Mtr_Param_Convert(&Mixed,&Mtr) && NEAR(Mtr.Inductance.X[3],0.002));
    Mixed=*Mtr_Param_Find(MTR_DTPPMSM_01);
    Mixed.Mutual_Qx=0.002f;
    CHECK(!Mtr_Param_Convert(&Mixed,&Mtr) && Mtr.Np==5);
    CHECK(NEAR(Param.Base.Trq_Factor_Zero_Dx,0.6) && Param.Base.Cur_Peak_Max==3);
    CHECK(Param.Base.Duty[1].Mid==0.5f && Param.Base.Duty[0].Width==Cfg.Bridge[0].Duty.High-Cfg.Bridge[0].Duty.Low);
    Struct_Drive_Cfg Odd=Cfg;
    Odd.PWM_Period=101;
    Struct_Drive_Param Offs;
    CHECK(ASW_Param_Build(&Odd,1,&Offs));
    CHECK(Offs.Sample_Time_Offs==-50*1e-6f && Offs.Center_Time_Offs==151*1e-6f);
    CHECK(fabs(Param.Spd_Ctrl_Scale-9549.2965855)<0.002 && fabs(Param.Spd_Ctrl_Fil_Coff-0.0471)<1e-8);
    CHECK(fabs(Offs.Spd_Ctrl_Scale-9549.2965855/1.01)<0.002 && fabs(Offs.Spd_Ctrl_Fil_Coff-0.047571)<1e-8);
    CHECK(fabs(Param.Spd_Prot_Scale-95492.965855)<0.01 && fabs(Param.Omega_Elec_Scale-0.41887902048)<1e-7);
    CHECK(fabs(Offs.Spd_Prot_Scale-95492.965855/1.01)<0.01);
    /* 十拍最大位移必须严格小于半周，拒绝后不得覆盖上一份完整参数。 */
    Odd.Theta_Mech_Step_Max=PE_PI_F/10;
    CHECK(!ASW_Param_Build(&Odd,2,&Offs) && Offs.Ver==1 && Offs.Derived_Ver==1);
    Odd.Theta_Mech_Step_Max=3;
    CHECK(!ASW_Param_Build(&Odd,2,&Offs) && Offs.Cfg.Theta_Mech_Step_Max==Cfg.Theta_Mech_Step_Max);
    Odd.Theta_Mech_Step_Max=nextafterf(PE_PI_F/10,0);
    CHECK(ASW_Param_Build(&Odd,2,&Offs) && Offs.Ver==2);
    Odd.PWM_Period=2500; Odd.Spd_Div=1; Odd.Spd_Phase=0;
    CHECK(ASW_Param_Build(&Odd,1,&Offs) && Offs.Spd_Ctrl_Fil_Coff==1);
    CHECK(fabsf(Param.Spd_Prot_Fil_Coff-0.39346934f)<1e-6f);
    Cfg.Spd_Prot_Fil_Tau=100e-6f/18.0f;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Spd_Prot_Fil_Coff==1.0f);
    Cfg.Spd_Prot_Fil_Tau=1e-6f;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Spd_Prot_Fil_Coff==1.0f);
    Cfg.Spd_Prot_Fil_Tau=0;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param) && Param.Ver==7);
    Cfg=Product_Cfg_Default();
    Cfg.Bridge[1].Duty = (Struct_Range){0.6f,0.5f};
    CHECK(!ASW_Param_Build(&Cfg,8,&Param) && Param.Ver==7 && Param.Derived_Ver==7);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID && (RTE.Drive.Flt_Latched&PE_F_CONFIG));
    CHECK(!RTE.is_Init && !RTE.Drive.Param.is_Valid && RTE.PWM.is_Inhibit_Cmd);
    Cfg = Product_Cfg_Default();
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min = 0.6f;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    Cfg.PWM_Period = 2000000;
    Cfg.Timeout = 6000000;
    Cfg.Cmd_Time = 30000000;
    Cfg.Spd_Rate = FLT_MAX;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    Cfg.Ki.X[3] = INFINITY;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,0,0,1)==PE_INVALID && !RTE.is_Init);
    CHECK(RTE.PWM.is_Inhibit_Cmd && RTE.Drive.Flt_Latched==PE_F_CONFIG);
    CHECK(!Test_Startup(&RTE,&Out,1));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,4),&Out)==PE_OK && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Drive_Ctrl_Param_Matches(NULL,&Param) && !Drive_Ctrl_Param_Matches(&RTE.Drive,NULL));
    CHECK(Drive_Ctrl_Init(NULL,1,&Param)==PE_INVALID);
    /* 独立初始化失败时旧许可不可继续使用。 */
    for (int k=0;k<4;++k) {
        Struct_Drive_State Copy=RTE.Drive;
        Struct_Drive_Param Arg=RTE.Active;
        if (k==2) Arg.Ver=0;
        if (k==3) ++Arg.Derived_Ver;
        CHECK(Drive_Ctrl_Init(&Copy,k==0 ? 0U : 1U,k==1 ? NULL : &Arg)==PE_INVALID);
        CHECK(Copy.Flt_Latched==PE_F_CONFIG && !Copy.Param.is_Valid && !Copy.Inst);
    }
    for (int N=0; N<6; ++N) {
        /* 独立入口分别接收状态与参数。保持运行实例只读。 */
        Struct_Drive_State State = RTE.Drive;
        Struct_Drive_Param Group = RTE.Active;
        Struct_Drive_In Sample = Test_Frame(&RTE,5);
        if (N==0 || N==5) State.Param.is_Valid = false;
        if (N==1) State.Param.Inst++;
        if (N==2) State.Param.e_Mtr = MTR_DTPPMSM_02;
        if (N==3) State.Param.Ver++;
        if (N==4) Group.Derived_Ver++;
        if (N==5) Sample.Trip_Bridge_Mask = 1;
        CHECK(!Drive_Ctrl_Param_Matches(&State,&Group));
        Out = Stale;
        CHECK(Drive_Ctrl_Step(&State,&Group,&Sample,false,&Out)==PE_OK && Out.e_Mode==PE_FAILURE);
        CHECK(Out.Flt==(PE_F_CONFIG|(N==5 ? PE_F_TRIP : 0)));
        CHECK(!Out.Gate_Req.is_Valid && !Out.Gate_Req.is_Permit && Out.Gate_Req.e_Gate==PE_GATE_OFF);
        CHECK(!State.Ctrl.Cur.is_Fbk_Pre_Valid && State.First_Evt==5 && State.First_Cause==Out.Flt);
        Sample = Test_Frame(&RTE,6);
        Sample.Drive_Cmd.is_Enb = false;
        Sample.Drive_Cmd.is_Rst = Sample.is_Rst_Authorized = true;
        CHECK(Drive_Ctrl_Step(&State,&RTE.Active,&Sample,false,&Out)==PE_OK && (Out.Flt&PE_F_CONFIG));
    }
    Struct_Drive_RTE Other;
    CHECK(!Test_Startup(&Other,&Out,2));
    CHECK(Drive_Ctrl_Param_Matches(&RTE.Drive,&Other.Active));
    Struct_Drive_In Wrong = Test_Frame(&Other,5);
    CHECK(Test_Step(&RTE,Wrong,&Out)==PE_OK && (Out.Flt&PE_F_FRAME) && RTE.PWM.is_Inhibit_Cmd);
    Struct_Drive_State Invalid = {0};
    CHECK(Drive_Ctrl_Step(&Invalid,&Param,&Wrong,false,&Out)==PE_INVALID && Test_Cleared(&Out));
    Struct_Drive_Param Zero = {0};
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&Zero,&Wrong,false,&Out)==PE_INVALID && Test_Cleared(&Out));
    Cfg = Product_Cfg_Default();
    Cfg.is_Bootstrap = true;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,3);
    Struct_Drive_State Unbound = RTE.Drive;
    Unbound.Param.is_Valid = false;
    CHECK(Drive_Ctrl_Step(&Unbound,&RTE.Active,&In,false,&Out)==PE_OK);
    CHECK(Out.Flt==PE_F_CONFIG && Out.e_Mode==PE_FAILURE && Out.Gate_Req.e_Gate==PE_GATE_OFF);
    CHECK(!Test_Startup(&RTE,&Out,1));
    In = Test_Frame(&RTE,4);
    Struct_Drive_In Prepared;
    Struct_Window_State Window = PC_Window_Build(&In);
    Struct_Drive_RTE Fast = RTE;
    Struct_Drive_Out Ref;
    CHECK(Test_Step(&Fast,In,&Ref)==PE_OK);
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_OK);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&Prepared,RTE.is_Spd_Due,&Out)==PE_OK && Out.Gate_Req.is_Valid);
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window,&Out,PE_OK)==PE_OK);
    CHECK(!Out.Flt && Out.Gate_Req.is_Valid && !RTE.PWM.is_Inhibit_Cmd && RTE.Calls==Fast.Calls);
    CHECK(!memcmp(RTE.PWM.Cmp,Fast.PWM.Cmp,sizeof RTE.PWM.Cmp));
    CHECK(!memcmp(&Out.Gate_Req.Duty,&Ref.Gate_Req.Duty,sizeof Out.Gate_Req.Duty));
    CHECK(!memcmp(&RTE.Drive.Ctrl.Cur.Integral,&Fast.Drive.Ctrl.Cur.Integral,sizeof RTE.Drive.Ctrl.Cur.Integral));
    /* 错配来自外部帧或窗口。中间的 ASW 请求保持只读。 */
    for (int i=0;i<9;++i) {
        Struct_Drive_RTE RTE_B = RTE;
        In = Test_Frame(&RTE_B,5); Window = PC_Window_Build(&In);
        if (i==0) In.Drive_Cmd.is_Valid=false;
        if (i==1) Window.PWM_Available_Mask=31;
        if (i==2) In.Drive_Cmd.is_Enb=false;
        if (i==3) ++In.Inst;
        if (i==4) ++Window.Clk;
        if (i==5) In.Evt=RTE_B.Evt;
        if (i==6) ++In.Ver;
        if (i==7) ++Window.Load_ID;
        if (i==8) In.Drive_Cmd.Target=NAN;
        Enum_Status e_Status=Drive_RTE_Begin(&RTE_B,&In,&Window,&Out,&Prepared);
        if (i==5) {
            CHECK(e_Status==PE_DUPLICATE && RTE_B.Calls==RTE.Calls);
            continue;
        }
        if (i==4 || i==7) {
            CHECK(e_Status==PE_REJECTED && RTE_B.PWM.is_Inhibit_Cmd && !Out.Flt);
            continue;
        }
        CHECK(e_Status==PE_OK);
        CHECK(Drive_Ctrl_Step(&RTE_B.Drive,&RTE_B.Active,&Prepared,RTE_B.is_Spd_Due,&Out)==PE_OK);
        CHECK(Drive_RTE_Finish(&RTE_B,&Prepared,&Window,&Out,PE_OK)==PE_OK && RTE_B.PWM.is_Inhibit_Cmd);
        CHECK(Out.Flt==(i==0 ? PE_F_LINK : i==3 || i==6 ? PE_F_FRAME : 0));
        CHECK(Out.Gate_Req.is_Valid==(i==1));
        CHECK(!memcmp(RTE.PWM.Cmp,RTE_B.PWM.Cmp,sizeof RTE.PWM.Cmp));
    }
    CHECK(!Test_Cfg_Edge());
    return 0;
}

static int Test_Publication(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Param_Calib = {2,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.Inst=1; Param_Calib.is_Authorized=false;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.is_Authorized=true; Param_Calib.ID=0;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID=1; Param_Calib.Base=2;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.Base=1; Param_Calib.Kp.X[3]=NAN;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED && Drive_Ctrl_Param_Matches(&RTE.Drive,&RTE.Active));
    Param_Calib.ID++; Param_Calib.e_Action=PE_EDIT; Param_Calib.Kp.X[3]=2;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_QUEUED);
    Param_Calib.Kp.X[3]=9;
    Param_Calib.ID++;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
    for (uint32_t k=3; k<6; ++k) {
        CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,k,k*100,Test_Bus,3),&Out)==PE_OK && Out.e_Mode==PE_STANDBY);
        CHECK(RTE.Active.Ver==1 && RTE.Calls==k+1 && RTE.Param_Calib.e_Status==PE_QUEUED);
    }
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_IDLE && RTE.Param_Calib.Pending.Gain.Kp.X[3]==2);
    Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && RTE.Active.Ver==1 && RTE.Drive.Param.Ver==1);
    CHECK(RTE.Param_Calib.Pending.Ver==2 && RTE.Param_Calib.Pending.Derived_Ver==2);
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_READY);
    Struct_Param_Calib Conflict=Param_Calib;
    Conflict.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    --Conflict.ID;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,600,true,true)==PE_REJECTED);
    CHECK(RTE.Param_Calib.Pending.Cfg.e_Mtr==Cfg.e_Mtr && RTE.Param_Calib.Pending.Cfg.Kp.X[3]==2);
    for (int i=0;i<11;++i) {
        Struct_Drive_RTE RTE_B=RTE;
        Struct_Drive_In In=PC_Frame_Build(&RTE_B,6,600,Test_Bus,3);
        if (i>=7) {
            const int j=(i-7)%2;
            In.Dc_Bus_Volt_Meas[j]=i<9 ? Cfg.Common_Flt.Dc_Bus_Under_Volt :
                                         Cfg.Common_Flt.Dc_Bus_Over_Volt;
        }
        if (i==0) In.Trip_Bridge_Mask=1;
        if (i==1) In.is_Service_Released=false;
        if (i==2) In.is_PWM_Inhibited=false;
        if (i==3) In.Drive_Cmd.is_Enb=true;
        if (i==4) In.Cur_Phs_Meas.X[5]=Cfg.Release;
        if (i==5) In.Dc_Bus_Volt_Meas[1]=Cfg.Common_Flt.Dc_Bus_Over_Volt;
        if (i==6) In.Cur_Phs_Valid_Mask=31;
        CHECK(Test_Step(&RTE_B,In,&Out)==PE_OK && RTE_B.Param_Calib.e_Status==PE_DENIED);
        CHECK(RTE_B.Active.Ver==1 && Drive_Ctrl_Param_Matches(&RTE_B.Drive,&RTE_B.Active) && RTE_B.PWM.is_Inhibit_Cmd);
        if (i==0) CHECK(Out.Flt==PE_F_TRIP && !Out.Gate_Req.is_Permit);
        if (i==1) {
            CHECK(Out.Flt==PE_F_SERVICE);
            CHECK(Test_Step(&RTE_B,PC_Frame_Build(&RTE_B,7,700,Test_Bus,3),&Out)==PE_OK);
            Struct_Drive_In Rst=PC_Frame_Build(&RTE_B,8,800,Test_Bus,3);
            Rst.Drive_Cmd.is_Rst=Rst.is_Rst_Authorized=true;
            CHECK(Test_Step(&RTE_B,Rst,&Out)==PE_OK && Out.Flt==PE_F_SERVICE && RTE_B.PWM.is_Inhibit_Cmd);
        }
    }
    CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,6,600,Test_Bus,3),&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED);
    CHECK(RTE.Active.Mtr.Rs==0.3f && RTE.Active.Gain.Kp.X[3]==2 && Out.Gate_Req.Ver==2);
    CHECK(RTE.Param_Calib.Applied_Evt==6 && RTE.Drive.Param.Ver==2 && RTE.Active.Derived_Ver==2);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,700,true,true)==PE_OK);
    CHECK(RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_02 && RTE.Drive.Param.Ver==3 && !RTE.is_Acquired);
    return 0;
}

static int Test_Rate_Update(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<9; ++k) {
        Struct_Drive_In In = Test_Frame(&RTE,k);
        In.Drive_Cmd.e_Src = PE_SPEED;
        In.Drive_Cmd.Target = 120;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.is_Spd_Ctrl_Called);
    }
    Struct_Param_Calib Param_Calib = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.e_Action=PE_SPEED_RATE; Param_Calib.Spd_Rate=5000;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib = (Struct_Param_Calib){.Inst=1,.ID=4,.Base=1,.is_Authorized=true,
                        .e_Action=PE_SPEED_RATE,.Spd_Rate=20000};
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_RTE Test=RTE;
        Struct_Param_Calib Trial=Param_Calib;
        Trial.Spd_Rate=5000;
        Trial.Kp.X[i]=1;
        CHECK(Param_Calib_Step(&Test,Trial)==PE_DENIED && Test.Active.Ver==1);
    }
    const float Rates[]={0,-1,NAN,INFINITY,nextafterf(Cfg.Spd_Rate,INFINITY),
                         nextafterf(0,1),Cfg.Spd_Rate};
    for (int j=0;j<7;++j) {
        Struct_Drive_RTE Test=RTE;
        Struct_Param_Calib Trial=Param_Calib;
        Trial.ID++;
        Trial.Spd_Rate=Rates[j];
        CHECK(Param_Calib_Step(&Test,Trial)==(j==6 ? PE_READY : PE_DENIED));
    }
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.Spd_Rate=5000;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_QUEUED);
    Struct_Drive_RTE Late = RTE;
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_READY && RTE.Active.Ver==1);
    Struct_Drive_RTE Pre = RTE, After = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,9);
    In.Drive_Cmd.e_Src = PE_SPEED;
    In.Drive_Cmd.Target = 120;
    Struct_Window_State Window = PC_Window_Build(&In);
    Window.Flt = PE_F_TRIP;
    CHECK(Drive_RTE_Step(&Pre,&In,&Window,&Out)==PE_OK && Out.Flt==PE_F_TRIP);
    CHECK(Pre.Param_Calib.e_Status==PE_DENIED && Pre.Active.Ver==1 && !Out.Gate_Req.is_Valid);
    Window.Flt = 0; Window.PWM_Available_Mask = 0;
    CHECK(Drive_RTE_Step(&After,&In,&Window,&Out)==PE_OK && !Out.Flt);
    CHECK(After.Active.Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    Drive_RTE_Inhibit(&After,&Out,PE_F_TRIP,9);
    CHECK(After.Active.Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    CHECK(Out.Flt==PE_F_TRIP && Out.e_Mode==PE_FAILURE);
    CHECK(Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.is_Valid &&
          !After.Drive.Ctrl.Spd.is_Valid && !After.Drive.Ctrl.is_Cur_Cmd_Published);
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.Origin==9);
    CHECK(RTE.Param_Calib.Applied_Evt==9 && Out.Cur_Cmd.Ver==2 && Out.Gate_Req.Ver==2);
    CHECK(NEAR(RTE.Drive.Ctrl.Spd.Spd_Ramp,5) && RTE.Calls==10 && RTE.Active.Gain.Kp.X[0]==1);
    CHECK(RTE.Active.Mtr.Rs==0.1f && RTE.Active.Cfg.Spd_Rate==5000);
    CHECK(RTE.Active.Spd_Inc==5000*RTE.Active.Spd_Ts);
    CHECK(Test_Step(&Late,In,&Out)==PE_OK && Out.is_Spd_Ctrl_Called && NEAR(Late.Drive.Ctrl.Spd.Spd_Ramp,10));
    CHECK(Param_Calib_Idle_Step(&Late)==PE_READY);
    for (int i=0;i<11;++i) {
        Struct_Drive_RTE Wait=Late;
        Struct_Drive_In Changed=Test_Frame(&Wait,10);
        Changed.Drive_Cmd.e_Src=PE_SPEED;
        Changed.Drive_Cmd.Target=120;
        if (i==0) Changed.Drive_Cmd.e_Src=PE_TORQUE;
        if (i==1) Changed.Drive_Cmd.is_Enb=false;
        if (i==2) Changed.Drive_Cmd.is_Rst=true;
        if (i==3) Changed.Drive_Cmd.Time-=Cfg.Cmd_Time;
        if (i==4) Changed.Drive_Cmd.Owner++;
        if (i==5) Changed.is_Service_Released=false;
        if (i==6) Changed.Cur_Phs_Valid_Mask=31;
        if (i==7) Changed.Time.Pos_Time-=Cfg.PWM_Period;
        if (i==8) Changed.Drive_Cmd.Target=NAN;
        if (i==9 || i==10) Changed.Drive_Cmd.Trq_Lim.Low=1;
        if (i==10) Changed.Drive_Cmd.Time-=Cfg.Cmd_Time;
        CHECK(Test_Step(&Wait,Changed,&Out)==PE_OK && Wait.Param_Calib.e_Status==PE_DENIED);
        CHECK(Wait.Active.Ver==1 && !Out.is_Spd_Ctrl_Called);
        if (i==3) CHECK(Out.Flt==PE_F_LINK);
        if (i>=8) CHECK(Out.Flt==(i==10 ? PE_F_LINK : 0) &&
                        !Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid && Wait.PWM.is_Inhibit_Cmd);
    }
    for (uint32_t k=10; k<=19; ++k) {
        In = Test_Frame(&Late,k);
        In.Drive_Cmd.e_Src = PE_SPEED;
        In.Drive_Cmd.Target = 120;
        CHECK(Test_Step(&Late,In,&Out)==PE_OK && !Out.Flt && Out.is_Spd_Ctrl_Called==(k==19));
        CHECK(Late.Calls==k+1 && Out.Gate_Req.Ver==(k==19 ? 2U : 1U));
    }
    CHECK(Late.Param_Calib.Applied_Evt==19 && Late.Param_Calib.e_Status==PE_APPLIED);
    CHECK(NEAR(Late.Drive.Ctrl.Spd.Spd_Ramp,15) && Out.Cur_Cmd.Origin==19 && Out.Cur_Cmd.Ver==2);
    return 0;
}


static int Test_Drive_Cmd_Lim(const Struct_Drive_RTE *RTE, Struct_Motion Motion)
{
    const Struct_Range Unit={-1,1}, Bad={1,2};
    Struct_Drive_In In=Test_Frame(RTE,4);
    const Struct_Drive_Param *Param=&RTE->Active;
    Struct_Spd_State Spd={0};
    float Trq=5;
    CHECK(!Spd_Ctrl_Step(NULL,Param,&In,Unit,0) && !Spd_Ctrl_Step(&Spd,NULL,&In,Unit,0));
    CHECK(!Spd_Ctrl_Step(&Spd,Param,NULL,Unit,0) && !Spd_Ctrl_Step(&Spd,Param,&In,Bad,0));
    In.Drive_Cmd.Target=NAN;
    CHECK(!Spd_Ctrl_Step(&Spd,Param,&In,Unit,0) && !Spd.is_Valid);
    In.Drive_Cmd.Target=1;
    CHECK(Spd_Ctrl_Step(&Spd,Param,&In,(Struct_Range){-0.01f,0.01f},0));
    CHECK(Spd.is_Limited && Spd.Trq_Cmd==0.01f && Spd.Spd_Ramp==1);
    CHECK(!Trq_Cmd_Step(NULL,Param,Unit,1,&Trq) && !Trq_Cmd_Step(&Spd,NULL,Unit,1,&Trq));
    CHECK(!Trq_Cmd_Step(&Spd,Param,Unit,1,NULL) && !Trq_Cmd_Step(&Spd,Param,Unit,NAN,&Trq));
    CHECK(Trq==5 && Spd.Trq_Ramp==0);
    Struct_Cur_Cmd Out;
    CHECK(!Cur_Cmd_Step(Param,NULL,Motion,&Spd,&Out) && !Cur_Cmd_Step(Param,&In,Motion,NULL,&Out));
    In.Dc_Bus_Volt_Valid_Mask=0;
    CHECK(Cur_Cmd_Step(Param,&In,Motion,&Spd,&Out) && Out.is_Valid);
    In.Dc_Bus_Volt_Valid_Mask=3;
    for (int j=1;j<10;++j) {
        Struct_Drive_In In_V=In;
        Struct_Spd_State Idle={0};
        if (j==1) In_V.Drive_Cmd.is_Valid=false;
        if (j==2) In_V.Inst=0;
        if (j==3) In_V.Drive_Cmd.Owner=0;
        if (j==4) ++In_V.Ver;
        if (j==5) In_V.Drive_Cmd.Time-=Param->Cfg.Cmd_Time;
        if (j==6) In_V.Drive_Cmd.Trq_Lim=Bad;
        if (j==7) In_V.Drive_Cmd.e_Src=PE_SPEED;
        if (j==8) In_V.Drive_Cmd.e_Src=(Enum_Drive_Cmd_Src)99;
        if (j==9) In_V.Drive_Cmd.Target=NAN;
        CHECK(!Cur_Cmd_Step(Param,&In_V,Motion,&Idle,&Out) && !Out.is_Valid && !Idle.Trq_Ramp);
    }
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Ramp;
    Cfg.Trq_Rate=1000;
    Spd.Trq_Ramp=-3;
    CHECK(ASW_Param_Build(&Cfg,1,&Ramp) && Trq_Cmd_Step(&Spd,&Ramp,Unit,0,&Trq) && Trq==-1);
    return 0;
}

static int Test_Mtr_Lim(const Struct_Drive_RTE *RTE, Struct_Motion Motion)
{
    Struct_Drive_Out Out;
    const Struct_Drive_Param *Param_P=&RTE->Active;
    /* 独立整拍尊重调用者的 40 r/min 起点，反馈 20 仅供 PI 计算。 */
    Struct_Drive_State Standalone=RTE->Drive;
    Standalone.Ctrl=(Struct_Mtr_Ctrl_State){.Spd={.Spd_Ramp=40}};
    Struct_Drive_In First=Test_Frame(RTE,4);
    First.Drive_Cmd.e_Src=Standalone.e_Src=PE_SPEED;
    First.Drive_Cmd.Target=80;
    Out=(Struct_Drive_Out){.Motion=Motion};
    Mtr_Ctrl_Step(&Standalone,Param_P,&First,true,20,&Out);
    CHECK(!Out.Flt && Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.is_Valid && Standalone.Ctrl.is_Cur_Cmd_Published);
    CHECK(Standalone.Ctrl.Spd.Spd_Ramp==50 && NEAR(Standalone.Ctrl.Spd.Integral,0.03));
    for (int j=0;j<4;++j) {
        Struct_Drive_State Unit=RTE->Drive;
        Struct_Drive_In In=Test_Frame(RTE,4);
        In.Drive_Cmd.e_Src=Unit.e_Src=PE_SPEED;
        Out=(Struct_Drive_Out){.Motion=Motion};
        if (j==1) In.Drive_Cmd.Trq_Lim=(Struct_Range){1,2};
        if (j==2) {
            Struct_Drive_In Pre=Test_Frame(RTE,3);
            Pre.Drive_Cmd.e_Src=PE_SPEED;
            CHECK(Spd_Ctrl_Step(&Unit.Ctrl.Spd,Param_P,&Pre,Pre.Drive_Cmd.Trq_Lim,0));
            Unit.Ctrl.is_Cur_Cmd_Published=false;
        }
        if (j==3) In.Trip_Bridge_Mask=1;
        Mtr_Ctrl_Step(&Unit,Param_P,&In,j!=2,0,&Out);
        CHECK(Out.Flt==(j==3 ? PE_F_TRIP : 0));
        CHECK(Out.Gate_Req.is_Valid==!(j%2) && Out.is_Spd_Ctrl_Called==(j!=2));
        if (j==2) CHECK(!Out.is_Waiting && Out.Cur_Cmd.Origin==3 && Unit.Ctrl.Spd.Evt==3);
    }
    for (int j=0;j<2;++j) {
        Struct_Drive_State Unit=RTE->Drive;
        Struct_Drive_In In=Test_Frame(RTE,4);
        In.Dc_Bus_Volt_Valid_Mask=1;
        Out=(Struct_Drive_Out){.Flt=j ? 0 : PE_F_BUS,.is_Waiting=j!=0};
        Mtr_Ctrl_Cmd_Step(&Unit,Param_P,&In,PE_GATE_PWM,&Out);
        CHECK(Out.Flt==(j ? 0 : PE_F_BUS) && !Out.Cur_Cmd.is_Valid);
    }
    return 0;
}

static int Test_Dynamic_Lim(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    /* 同一启动快照只读复用，单元各自准备可写状态。 */
    CHECK(!Test_Drive_Cmd_Lim(&RTE,Out.Motion));
    CHECK(!Test_Mtr_Lim(&RTE,Out.Motion));
    for (int i=0; i<8; ++i) {
        Struct_Drive_RTE RTE_B = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_B,4);
        In.Drive_Cmd.Trq_Lim = (Struct_Range){-0.3f,0.6f};
        if (i==1) In.Drive_Cmd.Target=-1.2f;
        if (i==2) In.Drive_Cmd.Trq_Lim=(Struct_Range){0,0};
        if (i==3) In.Drive_Cmd.Trq_Lim.Low=NAN;
        if (i==4) In.Drive_Cmd.Trq_Lim.High=INFINITY;
        if (i==5) In.Drive_Cmd.Target=NAN;
        if (i==6) In.Drive_Cmd.Trq_Lim=(Struct_Range){1,-1};
        if (i==7) In.Dc_Bus_Volt_Meas[1]=RTE_B.Active.Cfg.Common_Flt.Dc_Bus_Under_Volt;
        CHECK(Test_Step(&RTE_B,In,&Out)==PE_OK);
        if (i<3) {
            CHECK(!Out.Flt && Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Point.is_Derated && Out.is_Ctrl_Limited);
            CHECK(NEAR(Out.Cur_Cmd.Point.Trq_Est,i==0 ? 0.6 : i==1 ? -0.3 : 0));
        } else {
            CHECK(Out.Flt==(i==7 ? PE_F_UNDER : 0));
            if (i<7) CHECK(Out.e_Mode==PE_STANDBY && !RTE_B.Drive.Flt_Latched && !RTE_B.Drive.First_Cause);
            CHECK(!Out.Gate_Req.is_Valid && RTE_B.PWM.is_Inhibit_Cmd);
        }
    }
    /* 同一已绑定参数组。切换电压和原电压边界两侧的转速均不改变基波指令。 */
    Struct_Drive_Param Param=RTE.Active;
    Struct_Motion Motion={.is_Spd_Ready=true};
    Struct_Spd_State Src={0};
    Struct_Cur_Cmd Given={0};
    for (int j=0;j<3;++j) {
        Struct_Drive_In In_V=Test_Frame(&RTE,4);
        if (j) In_V.Dc_Bus_Volt_Meas[j-1]=30;
        Motion.Omega_Elec=j==0 ? 438.25f : j==1 ? 438.34738f : 500;
        CHECK(Cur_Cmd_Step(&Param,&In_V,Motion,&Src,&Given));
        CHECK(Given.is_Valid && Given.Point.Cur.X[PE_MD]==0 && NEAR(Given.Point.Cur.X[PE_MQ],2));
        CHECK(NEAR(Given.Point.Trq_Est,1.2) && !Given.Point.is_Derated);
    }
    Motion.Omega_Elec=0;
    /* 错误载荷在运行中触发退运。恢复目标本身不能代替新使能沿。 */
    Struct_Drive_RTE Restart=RTE;
    for (uint32_t k=4;k<=9;++k) {
        Struct_Drive_In In=Test_Frame(&Restart,k);
        if (k==5) In.Drive_Cmd.Target=NAN;
        if (k==7) In.Drive_Cmd.is_Enb=false;
        CHECK(Test_Step(&Restart,In,&Out)==PE_OK && !Out.Flt && !Restart.Drive.Flt_Latched);
        CHECK(Out.e_Mode==((k==4 || k>=8) ? PE_RUN : PE_STANDBY));
        CHECK(Out.Gate_Req.is_Permit==(k==4 || k==9) && Restart.PWM.is_Inhibit_Cmd==!Out.Gate_Req.is_Permit);
        if (k==5) CHECK(!Restart.Drive.Ctrl.is_Cur_Cmd_Published && !Restart.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    }
    /* 独立给定在斜坡更新后拒绝坏运动量，电机单元收尾清状态。 */
    Struct_Drive_Cfg Ramp_Cfg=Product_Cfg_Default();
    Ramp_Cfg.Trq_Rate=10000;
    Struct_Drive_Param Ramp;
    CHECK(ASW_Param_Build(&Ramp_Cfg,RTE.Active.Ver,&Ramp));
    /* 独立分段调用仍由 Finish 处理速度保持和发布资格。 */
    Struct_Drive_State Staged=RTE.Drive;
    Struct_Drive_In Req=Test_Frame(&RTE,4);
    Struct_Drive_Out Ready={.Motion=Motion};
    Mtr_Ctrl_Cmd_Step(&Staged,&Ramp,&Req,PE_GATE_PWM,&Ready);
    Mtr_Ctrl_Finish(&Staged,PE_GATE_PWM,&Ready);
    CHECK(Ready.Cur_Cmd.is_Valid && Staged.Ctrl.is_Cur_Cmd_Published && Staged.Ctrl.Spd.Trq_Ramp==1);
    Struct_Drive_Out Off={0};
    Mtr_Ctrl_Finish(&Staged,PE_GATE_OFF,&Off);
    CHECK(!Off.Cur_Cmd.is_Valid && !Staged.Ctrl.is_Cur_Cmd_Published && !Staged.Ctrl.Spd.Trq_Ramp);
    Req.Drive_Cmd.Target=2;
    Struct_Drive_In Next=Req;
    ++Next.Evt;
    Next.Now+=100;
    for (int j=0;j<2;++j) {
        Struct_Motion Bad=Motion;
        if (j) Bad.Theta_Elec=nextafterf(128*PE_TAU_F,INFINITY);
        else Bad.Omega_Elec=NAN;
        Struct_Spd_State Spd_Sp={0};
        CHECK(!Cur_Cmd_Step(&Ramp,&Req,Bad,&Spd_Sp,&Given) && !Given.is_Valid);
        CHECK(Spd_Sp.Trq_Ramp==1);
        CHECK(Cur_Cmd_Step(&Ramp,&Next,Motion,&Spd_Sp,&Given) && Spd_Sp.Trq_Ramp==2);
        Struct_Drive_State Unit=RTE.Drive;
        Struct_Drive_Out Out_Y={.Motion=Bad};
        Mtr_Ctrl_Cmd_Step(&Unit,&Ramp,&Next,PE_GATE_PWM,&Out_Y);
        CHECK(!Out_Y.Flt && !Out_Y.Cur_Cmd.is_Valid && Unit.Ctrl.Spd.Trq_Ramp==1);
        Mtr_Ctrl_Finish(&Unit,PE_GATE_PWM,&Out_Y);
        CHECK(Unit.Ctrl.Spd.Trq_Ramp==0);
        Unit=RTE.Drive;
        Out_Y=(Struct_Drive_Out){.Motion=Bad};
        Mtr_Ctrl_Step(&Unit,&Ramp,&Next,false,0,&Out_Y);
        CHECK(!Out_Y.Flt && !Out_Y.Gate_Req.is_Permit && !Out_Y.is_Cur_Ctrl_Called && Unit.Ctrl.Spd.Trq_Ramp==0);
        /* 独立速度拍仍接收外部旧速度和目标。已配置限幅不能掩盖无穷输入。 */
        Unit=RTE.Drive;
        Struct_Drive_In In_V=Next;
        Unit.e_Src=In_V.Drive_Cmd.e_Src=PE_SPEED;
        if (j) In_V.Drive_Cmd.Target=INFINITY;
        Out_Y=(Struct_Drive_Out){.Motion=Motion};
        Mtr_Ctrl_Step(&Unit,&Ramp,&In_V,true,j ? 0 : INFINITY,&Out_Y);
        CHECK(Out_Y.is_Spd_Ctrl_Called && !Out_Y.Flt && !Out_Y.Cur_Cmd.is_Valid && !Unit.Ctrl.Spd.is_Valid);
        Spd_Sp=(Struct_Spd_State){0};
        Bad.is_Spd_Ready=false;
        CHECK(!Cur_Cmd_Step(&Ramp,&Next,Bad,&Spd_Sp,&Given) && Spd_Sp.Trq_Ramp==0);
    }
    /* 直给使用已就绪的运动量，与上面两种坏运动量无关。 */
    Struct_Drive_In Direct=Next;
    Direct.Drive_Cmd.e_Src=PE_DIRECT;
    Struct_Spd_State Idle={0};
    CHECK(!Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && !Given.is_Valid && Idle.Trq_Ramp==0);
    Direct.Drive_Cmd.is_Direct_Authorized=true;
    Direct.Drive_Cmd.Target=NAN;
    Direct.Drive_Cmd.Direct=(Struct_Dq){0,3.1f};
    CHECK(Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && Given.is_Valid && Given.Point.is_Derated);
    CHECK(Given.Point.Cur.X[PE_MQ]==3 && Idle.Trq_Ramp==0);
    const Struct_Dq Bad_Direct[]={{NAN,1},{0,NAN},{INFINITY,1},{0,-INFINITY}};
    for (int j=0;j<4;++j) {
        Direct.Drive_Cmd.Direct=Bad_Direct[j];
        CHECK(!Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && !Given.is_Valid && !Given.Evt && !Given.Point.Trq_Est);
    }
    /* 独立单元校验外来保持时效。整拍内部按分频保持，仅实际命令受通信时限约束。 */
    for (int j=0;j<3;++j) {
        Struct_Drive_In In_V=Test_Frame(&RTE,4);
        In_V.Drive_Cmd.e_Src=PE_SPEED;
        Src=(Struct_Spd_State){.is_Valid=true,.Evt=2,.Time=In_V.Now-(Param.Cfg.Cmd_Time-1U+(uint32_t)j)};
        CHECK(Cur_Cmd_Step(&Param,&In_V,Motion,&Src,&Given)==(j==0));
        if (!j) CHECK(Given.Origin==2 && Given.Evt==4);
        else CHECK(!Given.is_Valid);
        Struct_Drive_RTE Held=RTE;
        Held.Drive.e_Src=PE_SPEED;
        Held.Drive.Ctrl.Spd=Src;
        CHECK(Test_Step(&Held,In_V,&Out)==PE_OK && !Out.is_Spd_Ctrl_Called);
        CHECK(!Out.Flt && Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Origin==2 && Out.Gate_Req.is_Permit);
        Held=RTE;
        In_V=Test_Frame(&Held,4);
        In_V.Drive_Cmd.Time=In_V.Now-(Param.Cfg.Cmd_Time-1U+(uint32_t)j);
        CHECK(Test_Step(&Held,In_V,&Out)==PE_OK && Out.Flt==(j ? PE_F_LINK : 0));
    }
    Struct_Spd_State Spd = {.Integral=0.5f};
    Struct_Drive_In In = Test_Frame(&RTE,4);
    CHECK(Spd_Ctrl_Step(&Spd,&RTE.Active,&In,(Struct_Range){0,0},0));
    CHECK(Spd.Trq_Cmd==0 && Spd.is_Limited && Spd.Integral==0.5f);
    return 0;
}

/* 独立量化接收外来请求。分段收尾只消费该拍 ASW 原始结果。 */
static int Test_PWM_Permission(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    const uint16_t Old[6]={11,22,33,44,55,66};
    Struct_Drive_In In=Test_Frame(&RTE,4), Prepared;
    Struct_Window_State Window_W=PC_Window_Build(&In);
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window_W,&Out,&Prepared)==PE_OK);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&Prepared,RTE.is_Spd_Due,&Out)==PE_OK);
    CHECK(Out.Gate_Req.e_Gate==PE_GATE_PWM && Out.Gate_Req.is_Valid && Out.Gate_Req.is_Permit);
    const uint16_t Expected[6]={5000,5361,4639,5313,5313,4688};
    for (int i=0; i<27; ++i) {
        if (i>=4 && i<9) {
            Struct_Drive_RTE RTE_B;
            Struct_Drive_Out Other;
            CHECK(!Test_Startup(&RTE_B,&Other,1));
            Struct_Drive_In In_V=Test_Frame(&RTE_B,4);
            Struct_Window_State Window=PC_Window_Build(&In_V);
            if (i==4) ++In_V.Time.Clk;
            if (i==5) ++In_V.Time.Load_ID;
            if (i==6) In_V.Evt=RTE_B.Evt;
            if (i==7) ++In_V.Ver;
            if (i==8) ++In_V.Inst;
            const Enum_Status e_St=Drive_RTE_Step(&RTE_B,&In_V,&Window,&Other);
            CHECK(e_St==(i<6 ? PE_REJECTED : i==6 ? PE_DUPLICATE : PE_OK));
            CHECK(RTE_B.PWM.is_Inhibit_Cmd && Other.Flt==(i>6 ? PE_F_FRAME : 0));
            continue;
        }
        Struct_Actuation Req_A={.is_Valid=true,.is_Permit=true,.e_Gate=PE_GATE_PWM,
                       .Duty={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}}};
        if (i==0) Req_A.is_Valid=false;
        else if (i==1) Req_A.is_Permit=false;
        else if (i==2) Req_A.e_Gate=PE_GATE_OFF;
        else if (i==3) Req_A.e_Gate=PE_GATE_BOOT;
        else if (i<15) Req_A.Duty.X[i-9]=nextafterf(0.1f,0);
        else if (i<21) Req_A.Duty.X[i-15]=nextafterf(0.9f,1);
        else Req_A.Duty.X[i-21]=NAN;
        uint16_t Cnt[6];
        memcpy(Cnt,Old,sizeof Old);
        CHECK(PWM_Cmp_Step(&Req_A,RTE.Active.Cfg.Bridge,10000,Cnt)==(i>=9 && i<21));
        if (i>=9 && i<21) {
            for (int k=0; k<6; ++k)
                CHECK(Cnt[k]==(k==(i-9)%6 ? (i<15 ? 1000 : 9000) : 5000));
        } else CHECK(!memcmp(Cnt,Old,sizeof Old));
    }
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window_W,&Out,PE_OK)==PE_OK && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(!memcmp(RTE.PWM.Cmp,Expected,sizeof Expected));
    CHECK(Drive_Ctrl_Step(NULL,&RTE.Active,&In,false,&Out)==PE_INVALID && !Out.Gate_Req.is_Valid);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&RTE.Active,&In,false,NULL)==PE_INVALID);
    CHECK(!Cur_Cmd_Step(NULL,&In,Out.Motion,&RTE.Drive.Ctrl.Spd,&Out.Cur_Cmd) && !Out.Cur_Cmd.is_Valid);
    CHECK(!Cur_Cmd_Step(&RTE.Active,&In,Out.Motion,&RTE.Drive.Ctrl.Spd,NULL));
    return 0;
}

/* 双精度连续机械角提供独立十拍端点。只在负下标处用零角，保护始终取真实相邻样本。 */
static int Test_Motion_Window(void)
{
    const double Tau=6.283185307179586;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Param[2];
    CHECK(ASW_Param_Build(&Cfg,1,&Param[0]));
    Cfg.e_Mtr=MTR_DTPPMSM_02;
    CHECK(ASW_Param_Build(&Cfg,2,&Param[1]));
    Struct_Motion_State S[2]={0};
    double Pos[2][181], First[2]={0}, Second[2]={0};
    for (uint32_t k=0;k<=180;++k) {
        for (int j=0;j<2;++j) {
            const double Step=j ? -0.09 : 0.024;
            Pos[j][k]=k ? Pos[j][k-1]+(k<=4 ? 0 : k<=75 ? Step : -Step) : j ? 0.01 : Tau-0.01;
            const float Mech=(float)(Pos[j][k]-floor(Pos[j][k]/Tau)*Tau);
            Struct_Motion M;
            CHECK(Motion_Fbk_Step(&S[j],&Param[j],Mech,k*100U,&M));
            CHECK(M.is_Spd_Ready==(k!=0));
            CHECK(fabs(M.Theta_Elec-fmod((4+j)*(double)Mech,Tau))<5e-6);
            if (k<=4) CHECK(!S[j].Spd_Prot);
            if (!k) { CHECK(!M.Spd && !M.Omega_Elec); continue; }
            const double Gap=k<10 ? atan2(sin(Pos[j][k]),cos(Pos[j][k])) : Pos[j][k]-Pos[j][k-10];
            const double Input=Gap*60000/Tau;
            First[j]=0.9529*First[j]+0.0471*Input;
            Second[j]=0.9529*Second[j]+0.0471*First[j];
            CHECK(fabs(M.Spd-Second[j])<0.005);
            CHECK(fabs(M.Omega_Elec-Second[j]*(4+j)*Tau/60)<0.003);
            if (k==60 || k==120) {
                Struct_Motion_State Before;
                memcpy(&Before,&S[j],sizeof Before);
                Struct_Motion Bad={-1,-2,-3,false};
                CHECK(!Motion_Fbk_Step(&S[j],&Param[j],Mech,k*100U+200U,&Bad));
                CHECK(!Motion_Fbk_Step(&S[j],&Param[j],(float)fmod(Mech+3.1,Tau),k*100U+100U,&Bad));
                CHECK(!memcmp(&Before,&S[j],sizeof Before));
                CHECK(Bad.Theta_Elec==-1 && Bad.Spd==-2 && Bad.Omega_Elec==-3 && !Bad.is_Spd_Ready);
            }
        }
    }
    return 0;
}

/* 17 码阶跃检验物理量、固定窗、时标回绕和独立保护。 */
static int Test_Motion_Feedback(void)
{
    CHECK(!Test_Motion_Window());
    const Struct_Drive_Cfg Cfg_C=Product_Cfg_Default();
    Struct_Drive_Param Param;
    CHECK(ASW_Param_Build(&Cfg_C,1,&Param));
    const float Gap=17.0f*(PE_TAU_F/4096.0f);
    for (int Sign=-1; Sign<=1; Sign+=2) {
        Struct_Motion_State History={0};
        Struct_Motion Motion;
        const float Start=Sign>0 ? 0 : Gap, End=Sign>0 ? Gap : 0;
        CHECK(Motion_Fbk_Step(&History,&Param,Start,UINT32_MAX-49U,&Motion) && !Motion.is_Spd_Ready);
        CHECK(Motion_Fbk_Step(&History,&Param,End,50,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(History.Spd_Prot-Sign*2490.234375)<0.001);
        /* 正阶跃从本拍进入滑窗。反向用例的非零首角到第十拍才成为差分端点。 */
        const double First=Sign>0 ? 0.552436084 : 0;
        CHECK(fabs(Motion.Spd-First)<0.00001 && fabs(Motion.Omega_Elec-First*4*0.10471975512)<0.00001);
        CHECK(!Motion_Fbk_Step(&History,&Param,End,50,&Motion));
        CHECK(Motion_Fbk_Step(&History,&Param,End,150,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(Motion.Spd-(Sign>0 ? 1.605268773 : 0))<0.00001);
        CHECK(fabs(History.Spd_Prot-Sign*2490.234375*exp(-0.5))<0.001);
        if (Sign<0) {
            for (uint32_t k=3;k<=10;++k) {
                CHECK(Motion_Fbk_Step(&History,&Param,End,k*100U-50U,&Motion));
                CHECK(fabs(Motion.Spd-(k==10 ? -0.552436084 : 0))<0.00001);
            }
        }
    }

    Struct_Motion_State State={0};
    Struct_Motion Motion={0};
    CHECK(!Motion_Fbk_Step(&State,&Param,-0.001f,0,&Motion) && !Motion_Fbk_Step(&State,&Param,PE_TAU_F,0,&Motion));
    Struct_Drive_Cfg Cfg=Cfg_C;
    Cfg.Theta_Elec_Offs=128*PE_TAU_F;
    CHECK(ASW_Param_Build(&Cfg,1,&Param) && !Motion_Fbk_Step(&State,&Param,1,0,&Motion) && !State.is_Pos_Seen);
    Cfg.Theta_Elec_Offs=0;
    Cfg.Spd_Prot_Fil_Tau=1e-7f;
    CHECK(ASW_Param_Build(&Cfg,1,&Param) && Param.Spd_Prot_Fil_Coff==1);
    CHECK(Motion_Fbk_Step(&State,&Param,0,0,&Motion) && Motion_Fbk_Step(&State,&Param,0.01f,100,&Motion));
    CHECK(Motion_Fbk_Step(&State,&Param,0.01f,200,&Motion) && Motion.is_Spd_Ready && State.Spd_Prot==0);
    CHECK(fabs(Motion.Spd-0.615572083)<0.00001);

    /* 1 ms 的正反跨零只核相邻真实位置、保护首值及拒绝条件。 */
    Cfg = Product_Cfg_Default();
    Cfg.PWM_Period = 1000; Cfg.Spd_Div = 1; Cfg.Spd_Phase = 0;
    CHECK(ASW_Param_Build(&Cfg,1,&Param));
    for (int Sign=-1; Sign<=1; Sign+=2) {
        Struct_Motion_State Across={0};
        const float A=359*PE_PI_F/180, B=PE_PI_F/180;
        const float Start=Sign>0 ? A : B, End=Sign>0 ? B : A;
        CHECK(Motion_Fbk_Step(&Across,&Param,Start,0,&Motion) && !Motion.is_Spd_Ready);
        CHECK(Motion_Fbk_Step(&Across,&Param,End,1000,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(Across.Spd_Prot-Sign*333.333333)<0.01);
        CHECK(!Motion_Fbk_Step(&Across,&Param,End,1000,&Motion));
        CHECK(!Motion_Fbk_Step(&Across,&Param,Start>End ? End+PE_PI_F : End-PE_PI_F,2000,&Motion));
    }
    return 0;
}

/* 从速度到期拍的真实提交值分叉，分别验证准入、调节后故障和出口跳闸。 */
static int Test_Reg_Rst(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.Trq_Rate=10000;
    Struct_Drive_RTE Run;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&Run,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<=9;++k) {
        Struct_Drive_In In=Test_Frame(&Run,k);
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=120;
        In.Cur_Phs_Meas=(Struct_Phs){{0.3f,-0.1f,-0.2f,0,0,0}};
        CHECK(Test_Step(&Run,In,&Out)==PE_OK && !Out.Flt);
    }
    CHECK(Out.Gate_Req.is_Permit && !Test_Run_State(&Run.Drive));
    const Struct_Drive_Out Issued=Out;
    Struct_Drive_In In=Test_Frame(&Run,10);
    In.Drive_Cmd.e_Src=PE_SPEED;
    In.Drive_Cmd.Target=120;
    Struct_Window_State Window=PC_Window_Build(&In);
    ++Window.Load_ID;
    Struct_Drive_RTE RTE=Run;
    CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_REJECTED && RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Out.Flt && RTE.Drive.e_Mode==PE_RUN && RTE.Calls==Run.Calls);
    CHECK(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && RTE.Drive.Ctrl.Spd.is_Valid);
    for (int Split=0;Split<2;++Split) {
        RTE=Run;
        Struct_Drive_In Missing=In, Prepared;
        Missing.is_Present=false;
        const Enum_Status e_Result=Split ? Drive_RTE_Begin(&RTE,&Missing,&Window,&Out,&Prepared) :
                                      Drive_RTE_Step(&RTE,&Missing,&Window,&Out);
        CHECK(e_Result==PE_REJECTED && RTE.Calls==Run.Calls && RTE.Sample==Run.Sample);
        CHECK(RTE.PWM.is_Inhibit_Cmd && !Out.Gate_Req.is_Permit && !Out.Cur_Cmd.is_Valid && Out.Flt==PE_F_FRAME);
        CHECK(RTE.Drive.e_Mode==PE_FAILURE && RTE.Drive.First_Evt==10 && Test_Stopped(&RTE.Drive));
        CHECK(RTE.Drive.Motion.Time==Run.Drive.Motion.Time && RTE.Drive.Motion.Spd_Ctrl_Fil_2.is_Valid);
        CHECK(Drive_Ctrl_Param_Matches(&RTE.Drive,&RTE.Active));
        Drive_RTE_Inhibit(&RTE,&Out,PE_F_TRIP,11);
        CHECK(Out.Flt==(PE_F_FRAME|PE_F_TRIP) && RTE.Drive.First_Cause==PE_F_FRAME);
        CHECK(RTE.Drive.First_Evt==10 && Test_Stopped(&RTE.Drive));
    }
    RTE=Run;
    Struct_Drive_In Dup=Test_Frame(&RTE,9);
    CHECK(Test_Step(&RTE,Dup,&Out)==PE_DUPLICATE && !RTE.PWM.is_Inhibit_Cmd && RTE.Drive.Ctrl.Spd.is_Valid);
    Dup.Trip_Bridge_Mask=1;
    CHECK(Test_Step(&RTE,Dup,&Out)==PE_DUPLICATE && RTE.PWM.is_Inhibit_Cmd && Test_Stopped(&RTE.Drive));
    CHECK(Out.Flt==PE_F_TRIP && RTE.Calls==Run.Calls);

    RTE=Run;
    Struct_Drive_In Off=In;
    Off.Drive_Cmd.is_Enb=false;
    CHECK(Test_Step(&RTE,Off,&Out)==PE_OK && Out.e_Mode==PE_STANDBY && !Out.Flt && Test_Stopped(&RTE.Drive));
    CHECK(Out.Cur_Integral_Old.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ]);
    RTE=Run;
    Struct_Drive_In Late=In;
    Late.Time.Center_Time[0]+=Cfg.Pred_Time;
    CHECK(Test_Step(&RTE,Late,&Out)==PE_OK && !Out.Flt &&
          !Out.Gate_Req.is_Permit && !RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    CHECK(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]==0 &&
          RTE.Drive.Ctrl.Spd.is_Valid && RTE.Drive.Ctrl.is_Cur_Cmd_Published);

    RTE=Run;
    Struct_Drive_In Trip=In;
    Trip.Trip_Bridge_Mask=2;
    CHECK(Test_Step(&RTE,Trip,&Out)==PE_OK && Out.Flt==PE_F_TRIP && RTE.Drive.Trip_Bridge_Mask==2);
    CHECK(Out.Cur_Integral_Old.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && Test_Stopped(&RTE.Drive));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,11),&Out)==PE_OK && Out.e_Mode==PE_FAILURE && Test_Stopped(&RTE.Drive));
    CHECK(RTE.Drive.Entered_Time==Trip.Now && RTE.Drive.Motion.Time==1100);

    RTE=Run;
    Out=Issued;
    Drive_RTE_Inhibit(&RTE,&Out,PE_F_TRIP,9);
    CHECK(Out.Gate_Req.is_Permit && Out.Gate_Req.is_Valid &&
          Out.Cur_Cmd.is_Valid && Out.is_Cur_Ctrl_Called && RTE.PWM.is_Inhibit_Cmd);
    CHECK(Out.Cur_Reg.Integral_Cand.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && Test_Stopped(&RTE.Drive));
    CHECK(RTE.Drive.e_Mode==PE_FAILURE && !RTE.Drive.Drive_Cmd_Edge.is_Low_Rst && RTE.Drive.First_Evt==9);
    for (uint32_t k=10;k<=15;++k) {
        Struct_Drive_In In_X=Test_Frame(&RTE,k);
        In_X.Drive_Cmd.is_Enb=k>=14;
        In_X.Drive_Cmd.is_Rst=In_X.is_Rst_Authorized=k==11;
        CHECK(Test_Step(&RTE,In_X,&Out)==PE_OK && RTE.Drive.First_Cause==PE_F_TRIP);
        CHECK(Out.Cur_Integral_Old.X[PE_MQ]==0 && Out.Gate_Req.is_Permit==(k==15));
        if (k<14) CHECK(Test_Stopped(&RTE.Drive));
        if (k==10) CHECK(Out.e_Mode==PE_FAILURE && RTE.Drive.Drive_Cmd_Edge.is_Low_Rst);
        if (k==11) CHECK(Out.e_Mode==PE_INIT && !RTE.Drive.Flt_Latched);
        if (k==14) CHECK(Out.e_Mode==PE_RUN && RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && !Out.is_Cur_Ctrl_Called);
    }
    return 0;
}

int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "bus_protection")) return Test_Bus_Protection();
    if (!strcmp(Case_Name, "trace")) return Test_Trace();
    if (!strcmp(Case_Name, "timing")) return Test_Timing();
    if (!strcmp(Case_Name, "motion_feedback")) return Test_Motion_Feedback();
    if (!strcmp(Case_Name, "pwm_permission")) return Test_PWM_Permission();
    if (!strcmp(Case_Name, "admission")) return Test_Admission() || Test_Reg_Rst();
    if (!strcmp(Case_Name, "commands")) return Test_Drive_Cmd();
    if (!strcmp(Case_Name, "electrical")) return Test_Elec();
    if (!strcmp(Case_Name, "speed")) return Test_Spd();
    if (!strcmp(Case_Name, "bootstrap")) return Test_Bootstrap();
    if (!strcmp(Case_Name, "calibration")) return Test_Param_Calib();
    if (!strcmp(Case_Name, "snapshot")) return Test_Snapshot();
    if (!strcmp(Case_Name, "isolation")) return Test_Isolation();
    if (!strcmp(Case_Name, "qualification")) return Test_Qualification();
    if (!strcmp(Case_Name, "publication")) return Test_Publication();
    if (!strcmp(Case_Name, "rate_update")) return Test_Rate_Update();
    if (!strcmp(Case_Name, "dynamic_limits")) return Test_Dynamic_Lim();
    return 2;
}
