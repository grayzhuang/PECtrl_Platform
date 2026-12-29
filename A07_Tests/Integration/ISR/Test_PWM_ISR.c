/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_PWM_ISR.c
 * @brief 主机虚拟采集、PWM 中断入口与观测映射测试。
 */

#include "Sim_PWM_ISR.h"
#if PE_INTEGRATION_TEST
#include "Drive_Ctrl_Internal.h"
#endif
#include "PC_PWM_ISR.h"
#include <float.h>
#include "Test_Intf.h"
#include "F28335_ADC_Vectors.h"

typedef struct {
    double Out[19];
    float Diag[PE_ISR_DIAG];
    uint32_t Evt[PE_ISR_EVENT];
    uint8_t State[PE_ISR_STATE];
    uint16_t is_OK;
} Struct_Test_Frame;

static const Struct_ISR_Opt Raw_Opt={.is_Board_Timing=true,.is_Raw_IO=true,.Exit_Trip_At=-1,
    .ADC_Miss_At=-1,.RDC_Timeout_At=-1,.RDC_Flt_At=-1,.Bad_Zero_At=-1};

/**
 * @brief 从原码逐拍检查稳定等待、事件 2200 的零点提交、下一拍首次使用以及门极放行时刻。
 *
 * 参考向量由引脚电压独立量化。相电流为零，八路传感器具有不同的偏置。
 */
static int Test_Raw_Startup(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_F28335_Target Board, Host;
    CHECK(F28335_Target_Init(&Board,&Cfg) == PE_OK && F28335_Target_Init(&Host,&Cfg) == PE_OK);
    Struct_F28335_Raw Raw = {.is_PWM_Inhibited=true, .is_ADC_Ready=true, .Pos_Word=4025U<<4};
    memcpy(Raw.ADC, ADC_Vectors[ADC_ZERO_STARTUP], sizeof Raw.ADC);
    const Struct_ISR_Opt Opt=Raw_Opt;
    double U[PE_REPLAY_INPUTS] = {0,0,0,0,0,0,0,0,0,63,0,48,48,3};
    Struct_Test_Frame Frame;
    for (uint32_t k = 0; k < 2202; ++k) {
        Raw.IRQ_Time = (k+1)*100;
        CHECK(F28335_Target_IO_Step(&Board,&Raw)==PE_OK);
        F28335_Target_Finish(&Board,0);
        CHECK(PC_PWM_ISR(&Host,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
        for (int i=0; i<12; ++i) CHECK(Frame.Evt[PE_EVT_ADC0+i]==Raw.ADC[i]);
        CHECK(Host.In.Sample==k+1 && Host.In.Sample==Board.In.Sample);
        CHECK(Host.Out.e_Mode==Board.Out.e_Mode && !Host.Out.Flt && !Board.Out.Flt);
        CHECK(Host.Zero.Cnt==Board.Zero.Cnt && Host.Zero.is_Ready==Board.Zero.is_Ready);
        /* 首拍为 0。第 1200 拍切入校零，1201～2200 各收一个样本。 */
        CHECK(Host.Out.e_Mode==(k<1200 ? PE_INIT : k<=2200 ? PE_ADC_CALIB : PE_STANDBY));
        CHECK(Host.Zero.Cnt==(k<=1200 ? 0U : k<=2200 ? k-1200 : 1000U));
        CHECK(Host.Zero.is_Ready==(k>=2200) && Frame.Evt[PE_EVT_OFFSETS_USED]==(uint32_t)(k>=2201));
        CHECK(!memcmp(Host.Zero.Offs,Board.Zero.Offs,sizeof Host.Zero.Offs));
        CHECK(!memcmp(&Host.In.Cur_Phs_Meas,&Board.In.Cur_Phs_Meas,sizeof Host.In.Cur_Phs_Meas));
        CHECK(Host.RTE.Calls==Board.RTE.Calls && Host.RTE.is_Spd_Due==Board.RTE.is_Spd_Due);
        CHECK(Host.RTE.PWM.is_Inhibit_Cmd && !Frame.Out[6] &&
              Board.RTE.PWM.is_Inhibit_Cmd && !Board.Out.Gate_Req.is_Valid);
    }
    /* 非零初角静止。零历史会产生控制暂态，保护必须只看真实位置，INIT 结束时速度已稳定。 */
    Struct_F28335_Target Still;
    CHECK(F28335_Target_Init(&Still,&Cfg)==PE_OK);
    double Fixed[PE_REPLAY_INPUTS]={0,0,0,0,0,0,2.5,1.2,0,63,0,48,48,3};
    for (int k=0;k<2204;++k) {
        Fixed[8]=k>=2202;
        CHECK(PC_PWM_ISR(&Still,&Opt,Fixed,Frame.Out,Frame.Diag,Frame.Evt));
        CHECK(!Still.Out.Flt && !Still.RTE.Drive.Motion.Spd_Prot && Frame.Out[6]==(k==2203));
        if (k==25) CHECK(Still.Out.e_Mode==PE_INIT && Still.Out.Motion.Spd>3000);
        if (k>=1200) CHECK(fabsf(Still.Out.Motion.Spd)<0.01f && fabsf(Still.Out.Motion.Omega_Elec)<0.005f);
        if (k==1200) CHECK(Still.Out.e_Mode==PE_ADC_CALIB);
        if (k==2201) CHECK(Still.Out.e_Mode==PE_STANDBY);
        if (k==2202) CHECK(Frame.Evt[PE_EVT_DRIVE_ENABLE] && Still.Out.e_Mode==PE_RUN && Still.RTE.PWM.is_Inhibit_Cmd);
    }
    /* 完成原码启动后，在两个中断之间只改积分增益，正式出口必须保持当拍计算版。 */
    Struct_Param_Calib Req={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_PI_TUNE,
                            .Field_Mask=0x20,.Ki={{0,750}}};
    CHECK(Param_Calib_Step(&Still.RTE,Req)==PE_READY);
    CHECK(PC_PWM_ISR(&Still,&Opt,Fixed,Frame.Out,Frame.Diag,Frame.Evt) && !Still.Out.Flt);
    CHECK(Still.RTE.Param_Calib.Applied_Evt==2204 && Frame.Evt[PE_EVT_VERSION]==1 && Frame.Out[16]==1);
    CHECK(NEAR(Param_Active_Get(&Still.RTE)->Gain.Ki_Ts.X[PE_MQ],0.075));
    CHECK(PC_PWM_ISR(&Still,&Opt,Fixed,Frame.Out,Frame.Diag,Frame.Evt) && Frame.Out[16]==2);
    /* 相邻原码的超速边界。首个真实间隔在 INIT 内，控制速度尚未越限。 */
    const int Codes[]={20,-20,21,-21};
    for (unsigned i=0;i<sizeof Codes/sizeof Codes[0];++i) {
        Struct_F28335_Target Trial;
        CHECK(F28335_Target_Init(&Trial,&Cfg)==PE_OK);
        double Step[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,0,0,63,0,48,48,3};
        CHECK(PC_PWM_ISR(&Trial,&Opt,Step,Frame.Out,Frame.Diag,Frame.Evt) && !Trial.Out.Flt);
        Step[6]=Codes[i]*(6.283185307179586/4096);
        CHECK(PC_PWM_ISR(&Trial,&Opt,Step,Frame.Out,Frame.Diag,Frame.Evt));
        const uint32_t Expected=Codes[i]==20 || Codes[i]==-20 ? 0 : PE_F_SPEED;
        CHECK(Trial.RDC.Delta==Codes[i] && Trial.Out.Flt==Expected);
        CHECK(!Trial.Out.Gate_Req.is_Valid && Trial.RTE.PWM.is_Inhibit_Cmd);
    }
    /* 12 位原码。1040 r/min 的量化序列每 1875 拍重复，1100 r/min 确实越过电压边界。 */
    for (int Run=0; Run<2; ++Run) {
        Struct_F28335_Target Trial=Host;
        const double Rpm=Run ? 1100 : 1040;
        double Sequence[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,1.2,0,63,0,48,48,3};
        float Low=FLT_MAX, High=-FLT_MAX;
        for (int k=1; k<=600+(Run ? 2 : 1875); ++k) {
            Sequence[6]=fmod(k*Rpm/600000.0,1.0)*6.283185307179586;
            Sequence[8]=k>600;
            CHECK(PC_PWM_ISR(&Trial,&Opt,Sequence,Frame.Out,Frame.Diag,Frame.Evt));
            CHECK(!Trial.Out.Flt && Frame.Out[6]==(k>601));
            if (k>600) {
                CHECK(Trial.Out.Cur_Cmd.is_Valid && !Trial.Out.Cur_Cmd.Point.is_Derated);
                CHECK(Trial.Out.Cur_Cmd.Point.Cur.X[PE_MD]==0 && fabsf(Trial.Out.Cur_Cmd.Point.Cur.X[PE_MQ]-2)<1e-6f);
            }
            if (k<=600 || Run) continue;
            const Struct_Motion M=Trial.Out.Motion;
            CHECK(fabs(M.Omega_Elec*60/(4*6.283185307179586)-M.Spd)<0.0002);
            if (M.Spd<Low) Low=M.Spd;
            if (M.Spd>High) High=M.Spd;
        }
        if (!Run) CHECK(Low>1039.75f && High<1040.08f && High-Low<0.30f);
    }
    /* 沿用本次真实校零历史，分别考察低有效掩码和错误启动命令。 */
    for (int k=0;k<3;++k) {
        Struct_F28335_Target Trial=Host;
        Struct_Drive_Cmd Drive_Cmd={.e_Src=k==0?PE_DIRECT:PE_TORQUE,.Target=k==1?NAN:0,.is_Enb=true};
        CHECK(F28335_Target_Virtual_Step(&Trial,&Raw,&Drive_Cmd)==PE_OK);
        F28335_Target_Finish(&Trial,0);
        CHECK(Trial.RTE.Drive.e_Mode==PE_STANDBY && !Trial.Out.Gate_Req.is_Valid);
        CHECK(F28335_ADC_Cfg_Apply(&Trial,&Host.ADC.Active.Cfg,1,0,true,true)==PE_REJECTED);
    }
    Struct_F28335_Target Partial=Host;
    U[9]=62; U[13]=1;
    CHECK(PC_PWM_ISR(&Partial,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
    CHECK(Frame.Evt[PE_EVT_ADC_READY] && !Frame.Evt[PE_EVT_OFFSETS_USED]);
    CHECK(Frame.Evt[PE_EVT_ADC1]==4095 && Frame.Evt[PE_EVT_ADC9]==4095 && !Frame.Out[6]);
    U[9]=63; U[13]=3;
    CHECK(Board.Out.e_Mode==PE_STANDBY && Board.Zero.Cnt==1000);
    /* 从同一初态预填旧诊断，逐拍核对等待、调节、停机、再启动与故障。 */
    for (int Spd=0; Spd<2; ++Spd) {
        Struct_F28335_Target Clean=Host, Dirty=Host;
        Struct_ISR_Opt Test=Opt;
        Test.is_Spd_Mode=Spd!=0;
        Test.RDC_Timeout_At=2234;
        double Sequence[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,Spd ? 12 : 1.2,0,63,0,48,48,3};
        for (int k=2202; k<=2235; ++k) {
            Sequence[8]=k<2214 || k>=2217;
            Dirty.Out=(Struct_Drive_Out){
                .e_Mode=PE_RUN,.Flt=PE_F_TRIP,.Spd_Fbk=999,.is_Ctrl_Limited=true,
                .is_Spd_Ctrl_Called=true,.is_Cur_Ctrl_Called=true,.is_Waiting=true,.Cur_Integral_Old={{1,2,3,4}},
                .Gate_Req={.is_Valid=true,.is_Permit=true,.e_Gate=PE_GATE_PWM,.Load_ID=99,.Duty={{1,1,1,1,1,1}}},
                .Cur_Cmd={.is_Valid=true,.Evt=99,.Point={.Trq_Est=1}},.Motion={1,2,3,true},
                .Cur_Fbk={{1,2,3,4}},.Cur_Reg={.PI_Lim_Mask=15,.Integral_Cand={{1,2,3,4}}},
                .PWM_Mod={.Span_Lim_Mask=3,.Scale={1,1},.Duty={{1,1,1,1,1,1}}}};
            Clean.Out=(Struct_Drive_Out){0};
            Struct_Test_Frame Ref;
            CHECK(PC_PWM_ISR(&Clean,&Test,Sequence,Ref.Out,Ref.Diag,Ref.Evt));
#if PE_INTEGRATION_TEST
            /* Clean 与 Dirty 的实例号、事件号相同，禁止沿用 Clean 的记录。 */
            IT_Cur.Inst=0;
#endif
            CHECK(PC_PWM_ISR(&Dirty,&Test,Sequence,Frame.Out,Frame.Diag,Frame.Evt));
            CHECK(!memcmp(Ref.Out,Frame.Out,sizeof Frame.Out) && !memcmp(Ref.Diag,Frame.Diag,sizeof Frame.Diag));
            CHECK(!memcmp(Ref.Evt,Frame.Evt,sizeof Frame.Evt));
#if PE_INTEGRATION_TEST
            CHECK(IT_Cur.Evt==Dirty.In.Evt && IT_Cur.Inst==Dirty.In.Inst);
            CHECK(IT_Cur.is_Transformed==Dirty.Out.is_Cur_Ctrl_Called);
            if (IT_Cur.is_Transformed) {
                Struct_Phs_Ang Ang_A;
                CHECK(IT_Cur.is_Same_Sample && IT_Cur.is_Same_Center);
                CHECK(Phs_Ang_Step(Param_Active_Get(&Dirty.RTE),&Dirty.In.Time,Dirty.Out.Motion,&Ang_A));
                CHECK(IT_Cur.Theta_Sample==Ang_A.Theta_Sample[0] && IT_Cur.Theta_Center==Ang_A.Theta_Center[0]);
            }
#endif
            CHECK(Dirty.Out.Cur_Cmd.Evt==Clean.Out.Cur_Cmd.Evt);
            CHECK(Dirty.Out.Gate_Req.Load_ID==Clean.Out.Gate_Req.Load_ID);
            CHECK(!memcmp(&Dirty.Out.Gate_Req.Duty,&Clean.Out.Gate_Req.Duty,sizeof(Struct_Phs)));
            if (k>=2214 && k<2217) CHECK(Dirty.Out.e_Mode==PE_STANDBY && !Dirty.Out.Gate_Req.is_Permit);
            if (k==2233) CHECK(Dirty.Out.Gate_Req.is_Permit && Dirty.Out.is_Cur_Ctrl_Called);
            if (k==2234) CHECK(Dirty.Out.Flt==PE_F_MOTION && !Dirty.Out.Gate_Req.is_Permit);
        }
    }
    Struct_F28335_Target Damaged=Board;
    Struct_F28335_Raw Bad=Raw;
    Bad.ADC[1]=4095;
    Bad.ADC[6]=4095;
    CHECK(F28335_Target_IO_Step(&Damaged,&Bad)==PE_OK);
    CHECK(!(Damaged.In.Cur_Phs_Valid_Mask&1) && Damaged.In.Cur_Phs_Meas.X[0]==0);
    CHECK(!(Damaged.In.Dc_Bus_Volt_Valid_Mask&1) &&
          !Damaged.In.Dc_Bus_Volt_Meas[0] && Damaged.In.Dc_Bus_Volt_Meas[1]>0);
    CHECK(Damaged.In.ADC.Sat_Mask&1);
    CHECK(Damaged.In.ADC.Bus_Sat_Mask&1);
    CHECK(Damaged.RTE.PWM.is_Inhibit_Cmd && !Damaged.Out.Gate_Req.is_Valid);
    /* 只改变原码入口电压及质量。无效通道不得沿用上次读数或掩盖另一桥欠压。 */
    Struct_F28335_Target Missing=Host;
    U[11]=30; U[12]=10; U[13]=2;
    CHECK(PC_PWM_ISR(&Missing,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
    CHECK(Frame.Evt[PE_EVT_BUS_VOLTAGE_VALID_MASK]==2 && Frame.Evt[PE_EVT_BUS_LATCHED]==PE_BUS_UVW_UNDER);
    CHECK((Frame.Evt[PE_EVT_FAULTS]&(PE_F_BUS|PE_F_UNDER))==(PE_F_BUS|PE_F_UNDER));
    CHECK(Frame.Diag[PE_DIAG_ADC_V_DC1]==0 && Frame.Evt[PE_EVT_ADC9]==142 && !Frame.Out[6]);
    /* 从校零完成的同一初态开始。先建积分，再让 ABC 连续两拍跨度饱和。 */
    Struct_F28335_Target Limited=Host;
    double Stimulus[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,1.2,1,63,0,30,48,3};
    double Old[4]={0};
    for (int k=2202;k<=2206;++k) {
        const bool is_Held=k==2204 || k==2205;
        Stimulus[0]=is_Held ? -11.5 : 0;
        Stimulus[1]=Stimulus[2]=is_Held ? 5.75 : 0;
        CHECK(PC_PWM_ISR(&Limited,&Opt,Stimulus,Frame.Out,Frame.Diag,Frame.Evt));
        CHECK(Frame.Evt[PE_EVT_EVENT]==(uint32_t)k && !Frame.Evt[PE_EVT_FAULTS]);
        if (k==2202) continue;
        CHECK(Frame.Evt[PE_EVT_PWM_REQ_VALID] && Frame.Out[6] && Frame.Evt[PE_EVT_MOD_LIMIT_MASK]==(uint32_t)is_Held);
        CHECK(Frame.Evt[PE_EVT_CUR_INT_COMMIT]==(uint32_t)!is_Held && Frame.Diag[PE_DIAG_SCALE_UVW]==1);
        CHECK((Frame.Diag[PE_DIAG_SCALE_ABC]<1)==is_Held);
        if (k==2203) memcpy(Old,Frame.Out+11,sizeof Old);
        if (is_Held) CHECK(!memcmp(Old,Frame.Out+11,sizeof Old));
    }
    CHECK(NEAR(Old[1],0.2) && NEAR(Frame.Out[12],0.4));
    U[11]=U[12]=48; U[13]=3;
    /* 校零以后，只有测试路径接收给定，固件入口继续保持禁用。 */
    for (int i=0; i<3; ++i) {
        Raw.IRQ_Time += 100;
        CHECK(F28335_Target_IO_Step(&Board,&Raw)==PE_OK && !Board.In.Drive_Cmd.is_Enb);
        F28335_Target_Finish(&Board,0);
        U[7]=1.2;
        U[8]=1;
        CHECK(PC_PWM_ISR(&Host,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
        CHECK(Frame.Out[6]==(i!=0) && Board.RTE.PWM.is_Inhibit_Cmd && !Board.Out.Gate_Req.is_Valid);
    }
    /* 后两拍经过编码器机械零点，两侧有效码的最短差为正两码。 */
    U[6]=-0.0015;
    CHECK(PC_PWM_ISR(&Host,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt) && Host.RDC.Last_Good==4024);
    U[6]=0.0015;
    CHECK(PC_PWM_ISR(&Host,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt) && Host.RDC.Delta==2);
    CHECK(Host.In.is_Pos_Valid && !Host.RDC.Flt);
    return 0;
}

/**
 * @brief 核对主机 ISR 入口异常输入和边界。
 *
 * 主机接口、原码校正和诊断缓冲区的边界。
 */
static int Test_Host_Edges(void)
{
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_F28335_Target Target={0};
    Struct_Test_Frame Frame;
    Struct_ISR_Opt Opt=Raw_Opt;
    double U[14]={0,0,0,0,0,0,0,0,0,63,0,48,48,3};
    const double Auto[]={0,0,0,1};
    CHECK(!PC_ADC_Init(NULL,Auto) && !PC_ADC_Init(&Target,Auto));
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,Frame.Out,NULL,NULL));
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
    Struct_Drive_Cmd Drive_Cmd={0};
    Struct_F28335_Raw Raw={0};
    CHECK(F28335_Target_Virtual_Step(&Target,NULL,&Drive_Cmd)==PE_INVALID);
    CHECK(F28335_Target_Virtual_Step(&Target,&Raw,NULL)==PE_INVALID && !Target.Entries);
    CHECK(!PC_ADC_Init(&Target,NULL));
    CHECK(!PC_ADC_Init(&Target,(double[]){0,0,-1,1}));
    CHECK(!PC_ADC_Init(&Target,(double[]){0,0,0,1e40}));
    CHECK(PC_ADC_Init(&Target,(double[]){0,0,2,1}) && Target.ADC.Active.Ver==2);
    CHECK(PC_ADC_Init(&Target,(double[]){0,0,0,1.01}) && Target.ADC.Active.Ver==3);
    CHECK(PC_ADC_Init(&Target,Auto) && Target.ADC.Active.Ver==4);
    CHECK(!PC_PWM_ISR(NULL,&Opt,U,Frame.Out,NULL,NULL));
    CHECK(!PC_PWM_ISR(&Target,NULL,U,Frame.Out,NULL,NULL));
    CHECK(!PC_PWM_ISR(&Target,&Opt,NULL,Frame.Out,NULL,NULL));
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,NULL,NULL,NULL));
    Opt.is_Board_Timing=false;
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,Frame.Out,NULL,NULL));
    Opt.is_Board_Timing=true; U[10]=0.3;
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,Frame.Out,NULL,NULL));
    U[10]=0; U[9]=64;
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,Frame.Out,NULL,NULL));
    Opt.is_Raw_IO=false;
    CHECK(!PC_PWM_ISR(&Target,&Opt,U,Frame.Out,NULL,NULL) && !Target.Entries);
    U[9]=63; Opt.is_Raw_IO=true; Opt.ADC_Miss_At=0;
    CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
    CHECK(Target.e_Status==PE_WAIT && !Frame.Evt[PE_EVT_SPEED_DUE]);
    Opt.ADC_Miss_At=-1;
    U[0]=NAN; U[1]=-100; U[2]=100; U[6]=NAN;
    CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
    CHECK(Frame.Evt[PE_EVT_ADC1]==4095 && !Frame.Evt[PE_EVT_ADC0] && Frame.Evt[PE_EVT_ADC4]==4095);
    CHECK(Frame.Evt[PE_EVT_RDC_STATUS]==PE_RDC_TIMEOUT && !Frame.Evt[PE_EVT_POSITION_VALID]);
    U[0]=U[1]=U[2]=U[6]=0;
    Frame.Diag[0]=123;
    CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,NULL) && Frame.Diag[0]==123);
    return 0;
}

/**
 * @brief 检查扩大预测范围时的角度与控制结果。
 *
 * 极宽窗的数学边界。一码阶跃经两级低通，第 5、6 个间隔分处规约边界两侧。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Opt     主机时序、命令模式与故障注入选项
 * @param[in,out]  U       供各拍修改的 14 列主机输入
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Wide_Prediction(Struct_F28335_Target *Target, const Struct_ISR_Opt *Opt,
                                double U[PE_REPLAY_INPUTS])
{
    const double Tau=6.283185307179586;
    Struct_Test_Frame Frame;
    U[6]=0.001534;
    for (int N=1;N<=6;++N) {
        CHECK(PC_PWM_ISR(Target,Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
        const double Omega_Elec=Tau*4/4.096*(1-(1+N*0.0471)*pow(0.9529,N));
        const double Sample=Tau*4/4096+Omega_Elec*(4294967296.0-50)*1e-6;
        CHECK(fabs(Target->Out.Motion.Omega_Elec-Omega_Elec)<1e-6);
        CHECK((Sample<128*Tau)==(N<=5));
        /* 第 6 拍回到调用方核对撤权，与作用中心超窗共用出口断言。 */
        if (N<=5) CHECK(!Target->Out.Flt && Target->RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid &&
                        Target->Out.Gate_Req.is_Valid==(N>1));
    }
    return 0;
}

/**
 * @brief 验证主机适配层的输入范围与处理结果。
 *
 * 原码冷启动各用自己的配置。装载、作用中心、规约和两级调节失败的观察拍不同。
 */
static int Test_Host_Limits(void)
{
    enum { Load, Center, Wide, Speed, Current };
    for (int k=Load;k<=Current;++k) {
        Struct_Drive_Cfg Cfg=Product_Cfg_Default();
        if (k==Load) Cfg.Pred_Time=80;
        if (k==Center) Cfg.Pred_Time=120;
        if (k==Wide) Cfg.Pred_Time=UINT32_MAX;
        if (k==Speed) Cfg.Spd_Kp=FLT_MAX;
        if (k==Current) Cfg.Kp.X[PE_MQ]=FLT_MAX;
        Struct_F28335_Target Target;
        Struct_Test_Frame Frame;
        Struct_ISR_Opt Opt=Raw_Opt;
        Opt.is_Spd_Mode=k==Speed;
        double U[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,k==Speed ? 20 : 1.2,0,63,0,48,48,3};
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
        if (k==Load) {
            CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
            CHECK(Target.e_Status==PE_REJECTED && !Target.RTE.is_Acquired);
        } else {
            for (int j=0;j<2202;++j) {
                CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
                CHECK(!Target.Out.Flt && !Frame.Out[6]);
            }
            CHECK(Target.Out.e_Mode==PE_STANDBY);
            U[8]=1;
            if (k==Wide) CHECK(!Test_Wide_Prediction(&Target,&Opt,U));
            else {
                const int Last=k==Center ? 2202 : k==Speed ? 2209 : 2203;
                for (int j=2202;j<=Last;++j) {
                    CHECK(PC_PWM_ISR(&Target,&Opt,U,Frame.Out,Frame.Diag,Frame.Evt));
                    if (j<Last) CHECK(!Target.Out.Flt && !Frame.Out[6]);
                }
            }
        }
        CHECK(!Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
        if (k==Center || k==Wide)
            CHECK(Target.Out.e_Mode==PE_RUN && !Target.Out.Flt && !Target.RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
        if (k==Speed) CHECK(!Target.Out.Flt && Target.Out.e_Mode==PE_RUN && Frame.Evt[PE_EVT_SPEED_CALLED] &&
                            !Frame.Evt[PE_EVT_SPEED_CTRL_VALID] && !Frame.Evt[PE_EVT_CUR_LOOP_CALLED]);
        if (k==Current) CHECK(Target.Out.Flt==PE_F_CONTROL && Frame.Evt[PE_EVT_CUR_LOOP_CALLED] &&
                              !Frame.Evt[PE_EVT_CUR_INT_COMMIT] && !Frame.Evt[PE_EVT_PWM_REQ_VALID]);
    }
    return 0;
}

/**
 * @brief 验证主机 ISR 启动选项、输入字段及错误处理。
 *
 * 工程量帧和 C Caller 入口。
 */
static int Test_Host_In(void)
{
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    double U[14]={0,0,0,0,0,0,0,0,0,63,0,48,30,3};
    const uint8_t Initial[PE_ISR_STATE]={0};
    Struct_Test_Frame Frame;
    Struct_F28335_Target Target;
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
    const double Invalid[][4]={{2,0,0,1},{0,-1,0,1},{1,0,4095,1},{0,1,0,0},{0,1,0,NAN}};
    for (unsigned j=0;j<sizeof Invalid/sizeof Invalid[0];++j)
        CHECK(!PC_ADC_Init(&Target,Invalid[j]) && Target.ADC.Active.Ver==1 && !Target.Entries);
    for (int Mode=0;Mode<4;++Mode) {
        const double Opt[12]={0,1,-1,1,-1,-1,-1,-1,Mode&1,Mode>>1,Mode?4:0,Mode?0.999:1};
        Sim_PWM_ISR(U,1,Opt,Initial,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
        CHECK(Frame.is_OK && Frame.Evt[PE_EVT_ADC_MANUAL]==(unsigned)Mode);
        CHECK(Frame.Evt[PE_EVT_ADC_VERSION]==(Mode?2U:1U) && Frame.Evt[PE_EVT_ADC_READY]);
        CHECK(Frame.Diag[PE_DIAG_ADC_ZERO_CODE]==(Mode&1 ? 4 : 5));
        if (Mode&2) CHECK(NEAR(Frame.Diag[PE_DIAG_ADC_GAIN],0.999));
        memcpy(&Target,Frame.State,sizeof Target);
        CHECK(Target.Entries==1 && !PC_ADC_Init(&Target,Opt+8));
    }
    /* 用有效工程量帧单独改变续拍型号，拒绝时不能吞掉原机型的下一事件。 */
    const double Opt_ID[12]={0,0,-1};
    Struct_Test_Frame Prior;
    Sim_PWM_ISR(U,1,Opt_ID,Initial,Prior.Out,Prior.Diag,Prior.Evt,Prior.State,&Prior.is_OK);
    CHECK(Prior.is_OK && Prior.Evt[PE_EVT_EVENT]==0);
    Sim_PWM_ISR(U,1,Opt_ID,Prior.State,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
    CHECK(Frame.is_OK && Frame.Evt[PE_EVT_EVENT]==1);
    memcpy(Prior.State,Frame.State,sizeof Prior.State);
    Sim_PWM_ISR(U,2,Opt_ID,Prior.State,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
    CHECK(!Frame.is_OK && !memcmp(Prior.State,Frame.State,sizeof Prior.State));
    for (int i=0;i<19;++i) CHECK(Frame.Out[i]==0);
    for (int i=0;i<PE_ISR_DIAG;++i) CHECK(Frame.Diag[i]==0);
    for (int i=0;i<PE_ISR_EVENT;++i) CHECK(!Frame.Evt[i]);
    Sim_PWM_ISR(U,1,Opt_ID,Frame.State,Prior.Out,Prior.Diag,Prior.Evt,Prior.State,&Prior.is_OK);
    CHECK(Prior.is_OK && Prior.Evt[PE_EVT_EVENT]==2 && Prior.Evt[PE_EVT_ASW_CALLS]==3);
    Sim_PWM_ISR(U,2,Opt_ID,Initial,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
    memcpy(&Target,Frame.State,sizeof Target);
    CHECK(Frame.is_OK && Frame.Evt[PE_EVT_EVENT]==0 && Param_Active_Get(&Target.RTE)->Cfg.e_Mtr==MTR_DTPPMSM_02);
    const double Bad[12]={0,1,-1,1,-1,-1,-1,-1,1,1,4,0};
    Sim_PWM_ISR(U,1,Bad,Initial,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
    CHECK(!Frame.is_OK);
    for (int i=0;i<19;++i) CHECK(Frame.Out[i]==0);
    for (int i=0;i<PE_ISR_DIAG;++i) CHECK(Frame.Diag[i]==0);
    for (int i=0;i<PE_ISR_EVENT;++i) CHECK(!Frame.Evt[i]);
    CHECK(Replay_Status_Valid(PE_WAIT) && Replay_Status_Valid(PE_REJECTED));
    CHECK(Replay_Status_Valid(PE_OK) && !Replay_Status_Valid(PE_INVALID));
    Struct_Drive_RTE RTE;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    const double Wrong[][2]={{8,2},{9,-1},{9,64},{9,0.5},{13,4},{13,-1},{13,1.5}};
    for (unsigned j=0;j<sizeof Wrong/sizeof Wrong[0];++j) {
        int Col=(int)Wrong[j][0];
        double Saved=U[Col];
        U[Col]=Wrong[j][1];
        CHECK(!Drive_Replay_Step(&RTE,0,U,Frame.Out) && !RTE.is_Acquired);
        U[Col]=Saved;
    }
    for (uint32_t k=0;k<3;++k) CHECK(Drive_Replay_Step(&RTE,k,U,Frame.Out) && !Frame.Out[6]);
    CHECK(Frame.Out[16]==1 && Frame.Out[17]==PE_STANDBY && NEAR(Frame.Out[18],0.1));
    U[10]=0.3;
    CHECK(Drive_Replay_Step(&RTE,3,U,Frame.Out) && Frame.Out[16]==2 && NEAR(Frame.Out[18],0.3));
    U[8]=1;
    CHECK(!Drive_Replay_Step(&RTE,4,U,Frame.Out) && Param_Active_Get(&RTE)->Ver==2);
    CHECK(!Test_Host_Edges());
    CHECK(!Test_Host_Limits());
    Sim_PWM_ISR(U,3,Bad,Initial,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
    CHECK(!Frame.is_OK && !Frame.Out[6] && !Frame.Evt[PE_EVT_VERSION]);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    U[8]=0;
    CHECK(!Drive_Replay_Step(&RTE,2147483647U,U,Frame.Out) && !RTE.Param_Calib.ID);
    CHECK(!Drive_Replay_Step(&RTE,0,U,Frame.Out) &&
          RTE.Param_Calib.e_Status==PE_IDLE && RTE.Param_Calib.ID==1 && Param_Active_Get(&RTE)->Ver==1);
    U[10]=-1;
    CHECK(!Drive_Replay_Step(&RTE,1,U,Frame.Out) && RTE.Param_Calib.e_Status==PE_DENIED);
    U[10]=0;
    CHECK(Drive_Replay_Step(&RTE,2,U,Frame.Out) && !Drive_Replay_Step(&RTE,2,U,Frame.Out) && RTE.Calls==1);
    return 0;
}

/**
 * @brief 在 C Caller 的两次调用间注入一次正式请求，逐拍核对两种电机的状态副本、计算版和活动版。
 *
 * 先停机标定 Rs，再在 MQ 误差从 2 A 变为 1 A 前换增益，验证比例响应与连续积分分离。
 */
static int Test_Sim_Tune(void)
{
    const double Opt[12]={0,0,-1};
    for (int id=1;id<=2;++id) {
        uint8_t History[PE_ISR_STATE]={0};
        Struct_Test_Frame Frame;
        Struct_F28335_Target Target;
        for (uint32_t k=0;k<=6;++k) {
            const double In[14]={0,0,0,0,0,0,0,k==6 ? 0.6 : 1.2,k>=4,63,k==3 ? 0.35 : 0,48,48,3};
            if (k==5) {
                Struct_Param_Calib Req={.Inst=1,.ID=9,.Base=2,.is_Authorized=true,.e_Action=PE_PI_TUNE,
                    .Field_Mask=PE_TUNE_CUR,.Kp={{1.1f,1.2f,2.1f,2.2f}},.Ki={{500,600,700,800}}};
                CHECK(Param_Calib_Step(&Target.RTE,Req)==PE_READY);
                memcpy(History,&Target,sizeof Target);
            }
            Sim_PWM_ISR(In,id,Opt,History,Frame.Out,Frame.Diag,Frame.Evt,Frame.State,&Frame.is_OK);
            CHECK(Frame.is_OK && !Frame.Evt[PE_EVT_FAULTS]);
            memcpy(History,Frame.State,sizeof History);
            memcpy(&Target,History,sizeof Target);
            CHECK(Frame.Out[16]==(k<3 ? 1 : k<=5 ? 2 : 3) && Frame.Evt[PE_EVT_VERSION]==Frame.Out[16]);
            if (k>=3) CHECK(NEAR(Frame.Out[18],0.35));
            if (k<5) continue;
            const Struct_Drive_Param *Param=Param_Active_Get(&Target.RTE);
            CHECK(Param->Ver==3 && Param->Derived_Ver==3 && Param->Cfg.e_Mtr==(Enum_Mtr_ID)id);
            CHECK(Target.RTE.Param_Calib.Applied_Evt==5 && Target.RTE.Param_Bank.Active_Idx==0);
            for (int i=0;i<4;++i) CHECK(NEAR(Param->Gain.Ki_Ts.X[i],0.05+0.01*i));
            if (id==1) {
                CHECK(NEAR(Frame.Diag[PE_DIAG_U_PI_PRE_SAT_MD+PE_MQ],k==5 ? 2 : 1));
                CHECK(NEAR(Frame.Out[11+PE_MQ],k==5 ? -0.2 : -0.14));
            }
        }
    }
    return 0;
}

/**
 * @brief 校验虚拟 PWM 中断的观测映射与多实例隔离。
 *
 * 交错推进两个实例。带观测的模型入口和不采集诊断的连续 C 服务逐拍比较。
 */
int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "raw")) return Test_Raw_Startup();
    if (!strcmp(Case_Name, "host")) return Test_Host_In();
    if (strcmp(Case_Name, "pwm_isr") != 0) return 2;
    CHECK(!Test_Sim_Tune());
    float Last[2][4]={{0}};
    uint8_t History[2][PE_ISR_STATE] = {{0}};
    Struct_F28335_Target Ref[2];
    for (int i = 0; i < 2; ++i) {
        Struct_Drive_Cfg Cfg = Product_Cfg_Default();
        Cfg.e_Mtr = i ? MTR_DTPPMSM_02 : MTR_DTPPMSM_01;
        CHECK(F28335_Target_Init(&Ref[i], &Cfg) == PE_OK);
    }
    for (uint32_t k = 0; k < 42; ++k) {
        for (int i = 0; i < 2; ++i) {
            const double In[PE_REPLAY_INPUTS] = {0,0,0,0,0,0,0,i ? 12 : 0.3,k>=3,63,0,
                                                    (k+i)%2 ? 30 : 48,(k+i)%2 ? 48 : 30,3};
            const double Opt[12] = {i,i,i ? -1 : 32};
            const Struct_ISR_Opt Opt_Opt = {.is_Spd_Mode=i!=0,.is_Board_Timing=i!=0,
                .Exit_Trip_At=Opt[2]};
            Struct_Test_Frame Frame_A, Frame_B;
            double Y[19];
            Sim_PWM_ISR(In,i+1,Opt,History[i],Frame_A.Out,Frame_A.Diag,Frame_A.Evt,Frame_A.State,&Frame_A.is_OK);
            Sim_PWM_ISR(In,i+1,Opt,History[i],Frame_B.Out,Frame_B.Diag,Frame_B.Evt,Frame_B.State,&Frame_B.is_OK);
            CHECK(Frame_A.is_OK && Frame_B.is_OK && !memcmp(Frame_A.Out,Frame_B.Out,sizeof Frame_A.Out));
            CHECK(!memcmp(Frame_A.Diag,Frame_B.Diag,sizeof Frame_A.Diag) && !memcmp(Frame_A.Evt,Frame_B.Evt,sizeof Frame_A.Evt));
            CHECK(PC_PWM_ISR(&Ref[i],&Opt_Opt,In,Y,NULL,NULL) && !memcmp(Y,Frame_A.Out,sizeof Y));
            CHECK(Frame_A.Diag[PE_DIAG_ADC_V_DC1]==In[11] && Frame_A.Diag[PE_DIAG_ADC_V_DC2]==In[12]);
            CHECK(Frame_A.Evt[PE_EVT_BUS_VOLTAGE_VALID_MASK]==3 && !Frame_A.Evt[PE_EVT_BUS_LATCHED]);
            CHECK(Frame_A.Evt[PE_EVT_EVENT] == k && Frame_A.Evt[PE_EVT_ASW_CALLS] == k+1);
            const uint32_t Spd_Due = (uint32_t)(k%10==9);
            CHECK(Frame_A.Evt[PE_EVT_SPEED_DUE] == Spd_Due);
            /* 零速、零反馈。此处给定保持在线性区，按本实例上一拍的提交值核对。 */
            if (Frame_A.Evt[PE_EVT_CUR_LOOP_CALLED]) {
                for (int Axis=0;Axis<4;++Axis) {
                    const double Set=Frame_A.Diag[PE_DIAG_I_REF_MD+Axis];
                    const double Old=Last[i][Axis];
                    const double Raw=Old+(Axis<2 ? 1 : 2)*Set;
                    const double Next=Old+(Axis<2 ? 0.1 : 0.2)*Set;
                    CHECK(Frame_A.Diag[PE_DIAG_I_FBK_MD+Axis]==0 && Frame_A.Diag[PE_DIAG_U_FF_MD+Axis]==0);
                    CHECK(Frame_A.Diag[PE_DIAG_INT_OLD_MD+Axis]==Old);
                    CHECK(NEAR(Frame_A.Diag[PE_DIAG_U_PI_PRE_SAT_MD+Axis],Raw) &&
                          NEAR(Frame_A.Diag[PE_DIAG_U_CMD_MD+Axis],Raw));
                    CHECK(NEAR(Frame_A.Diag[PE_DIAG_INT_CAND_MD+Axis],Next));
                    const bool is_Trip=!i && k==32U;
                    const double Final=is_Trip ? 0 : Frame_A.Evt[PE_EVT_MOD_LIMIT_MASK] ? Old : Next;
                    CHECK(NEAR(Frame_A.Diag[PE_DIAG_INT_STATE_MD+Axis],Final));
                    CHECK(Frame_A.Out[11+Axis]==Frame_A.Diag[PE_DIAG_INT_STATE_MD+Axis]);
                    Last[i][Axis]=Frame_A.Diag[PE_DIAG_INT_STATE_MD+Axis];
                }
            }
            if (i && k >= 9) {
                CHECK(Frame_A.Evt[PE_EVT_SPEED_UPDATED] == Spd_Due);
                CHECK(Frame_A.Evt[PE_EVT_TORQUE_ORIGIN] == k-(k+1)%10);
                CHECK(Frame_A.Diag[PE_DIAG_TORQUE_READ] == Frame_A.Diag[PE_DIAG_TORQUE_HOLD]);
            }
            if (!i && k >= 32U) {
                CHECK(Frame_A.Evt[PE_EVT_FAULTS] == PE_F_TRIP && Y[6] == 0);
                CHECK(Frame_A.Evt[PE_EVT_EXIT_TRIP_PHASE_MASK] == (uint32_t)(k == 32U));
                CHECK(Frame_A.Evt[PE_EVT_PWM_REQ_VALID] == (uint32_t)(k == 32U));
                CHECK(Frame_A.Evt[PE_EVT_CUR_INT_COMMIT] == (uint32_t)(k == 32U));
                if (k==32U) CHECK(Frame_A.Diag[PE_DIAG_INT_CAND_MQ]!=0);
                if (k==33U) CHECK(Frame_A.Diag[PE_DIAG_INT_OLD_MQ]==0);
            } else if (i && k >= 10U) {
                CHECK(!Frame_A.Evt[PE_EVT_FAULTS] && Y[6] == 1);
            }
            for (size_t j=sizeof(Struct_F28335_Target); j<PE_ISR_STATE; ++j) CHECK(!Frame_A.State[j]);
            memcpy(History[i],Frame_A.State,sizeof Frame_A.State);
        }
    }
    return 0;
}
