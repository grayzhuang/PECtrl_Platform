/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Flt.c
 * @brief 两桥母线保护、输出许可与故障撤权测试。
 */

#include "Test_Drive_Internal.h"

/**
 * @brief 让两桥越限时刻相差一拍并互换桥别，按各自采样时刻核对动作方向、首发事件与恢复。
 *
 * 同一套阈值，两个独立采样时钟、方向、首发事件和锁存来源。
 */
int Test_Bus_Protection(void)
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

/**
 * @brief 分开改变外来请求和收尾窗口，核对量化是否成功、软件禁止命令及最终比较值。
 *
 * 独立量化接收外来请求。分段收尾只消费该拍 ASW 原始结果。
 */
int Test_PWM_Permission(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    const uint16_t Old[6]={11,22,33,44,55,66};
    Struct_Drive_In In=Test_Frame(&RTE,4), Prepared;
    Struct_Window_State Window_W=PC_Window_Build(&In);
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window_W,&Out,&Prepared)==PE_OK);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&Prepared,RTE.is_Spd_Due,&Out)==PE_OK);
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
        CHECK(PWM_Cmp_Step(&Req_A,Param_Active_Get(&RTE)->Cfg.Bridge,10000,Cnt)==(i>=9 && i<21));
        if (i>=9 && i<21) {
            for (int k=0; k<6; ++k)
                CHECK(Cnt[k]==(k==(i-9)%6 ? (i<15 ? 1000 : 9000) : 5000));
        } else CHECK(!memcmp(Cnt,Old,sizeof Old));
    }
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window_W,&Out,PE_OK)==PE_OK && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(!memcmp(RTE.PWM.Cmp,Expected,sizeof Expected));
    CHECK(Drive_Ctrl_Step(NULL,Param_Active_Get(&RTE),&In,false,&Out)==PE_INVALID && !Out.Gate_Req.is_Valid);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,false,NULL)==PE_INVALID);
    CHECK(!Cur_Cmd_Step(NULL,&In,Out.Motion,&RTE.Drive.Ctrl.Spd,&Out.Cur_Cmd) && !Out.Cur_Cmd.is_Valid);
    CHECK(!Cur_Cmd_Step(Param_Active_Get(&RTE),&In,Out.Motion,&RTE.Drive.Ctrl.Spd,NULL));
    return 0;
}
