/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Drive_Internal.h"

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
int Test_Drive_Cmd(void)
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

int Test_Bootstrap(void)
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
