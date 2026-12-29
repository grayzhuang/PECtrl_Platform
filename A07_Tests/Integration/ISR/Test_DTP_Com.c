/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_DTP_Com.c
 * @brief 板端 CAN 命令、心跳、本地接管与反馈编码测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

/* B 由本地独立字段或 CAN 候选驱动，A 用固定总线字独立验证解包与心跳。 */
#include "F28335_Target.h"
#include "F28335_ADC_Vectors.h"
#include "Test_Intf.h"
#if PE_UNIT_TEST
#include "Drive_Ctrl_Internal.h"
#endif

typedef struct {
    Struct_F28335_Target T;
    Struct_F28335_Raw Raw;
} Fixture;

/**
 * @brief 构建通信测试实例并检查本地覆盖与 CAN 初态。
 *
 * @param[out]  F    目标实例及其模拟采集帧
 * @param[in]   Cfg  产品原始配置
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Init(Fixture *F, Struct_Drive_Cfg Cfg)
{
    memset(&F->T, 0xa5, sizeof F->T);
    CHECK(F28335_Target_Init(&F->T,&Cfg)==PE_OK);
    const volatile Struct_Drive_Cmd_Ovrd *Ovrd=&F->T.Drive_Cmd_Ovrd;
    CHECK(!Ovrd->enb && !Ovrd->is_Enb && !Ovrd->is_Rst && Ovrd->e_Src==PE_TORQUE);
    CHECK(Ovrd->Trq_Target==0 && Ovrd->Spd_Target==0);
    CHECK(!F->T.In.Drive_Cmd.Owner && !F->T.Com.is_Seen && !F->T.Com.Cmd.is_Ready && !F->T.Com.Tx.Pending);
    F->Raw=(Struct_F28335_Raw){.is_PWM_Inhibited=true,.is_ADC_Ready=true,.Pos_Word=4025U<<4};
    memcpy(F->Raw.ADC,ADC_Vectors[ADC_ZERO_STARTUP],sizeof F->Raw.ADC);
    return 0;
}

/**
 * @brief 推进 100 μs 并完成一次原码调度与出口复核。
 *
 * @param[in,out]  F  目标实例及其模拟采集帧
 *
 * @return 该拍原码入口的调度状态。
 */
static Enum_Status Tick(Fixture *F)
{
    F->Raw.IRQ_Time+=100U;
    const Enum_Status Status=F28335_Target_IO_Step(&F->T,&F->Raw);
    F28335_Target_Finish(&F->T,0);
    return Status;
}

/**
 * @brief 使用零电流原码完成校零并验证待机条件。
 *
 * @param[out]  F    目标实例及其模拟采集帧
 * @param[in]   Cfg  产品原始配置
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Standby(Fixture *F, Struct_Drive_Cfg Cfg)
{
    CHECK(!Init(F,Cfg));
    for (int k=0;k<2202;++k) CHECK(Tick(F)==PE_OK);
    CHECK(F->T.Out.e_Mode==PE_STANDBY && F->T.Com.is_Calibrated && !F->T.In.Drive_Cmd.is_Valid);
    CHECK(F->T.Com.Calib_us==220100U);
    return 0;
}

/**
 * @brief 按来源写入本地覆盖字段或构造下一拍 CAN 命令候选。
 *
 * @param[in,out]  F       目标实例及其模拟采集帧
 * @param[in]      Local   为 true 时选择本地覆盖，否则使用 CAN
 * @param[in]      Enable  使能请求
 * @param[in]      Reset   复位请求
 * @param[in]      Src     转矩或速度命令模式
 * @param[in]      Target  目标转矩或速度，N·m 或 r/min
 */
static void Candidate(Fixture *F, bool Local, bool Enable, bool Reset, Enum_Drive_Cmd_Src Src, float Target)
{
    volatile Struct_Drive_Cmd_Ovrd *Ovrd=&F->T.Drive_Cmd_Ovrd;
    Ovrd->enb=Local;
    if (Local) {
        Ovrd->e_Src=Src;
        if (Src==PE_TORQUE) Ovrd->Trq_Target=Target;
        else Ovrd->Spd_Target=Target;
        Ovrd->is_Rst=Reset;
        Ovrd->is_Enb=Enable;
    } else {
        const Struct_DTP_Request Req={Target,Src,Enable,Reset};
        F->T.Com.Cmd=(Struct_CAN_Cmd){Req,F->Raw.IRQ_Time+100U,(uint16_t)(F->T.Com.Last_HB+1U),false,true};
    }
}

/**
 * @brief 将固定 CAN 数据字和接收时刻加入模拟队列。
 *
 * @param[in,out]  F     目标实例及其模拟采集帧
 * @param[in]      Word  模拟命令帧的低 32 位数据字
 * @param[in]      Time  模拟帧到达时刻，μs
 */
static void Queue(Fixture *F, uint32_t Word, uint32_t Time)
{
    volatile Struct_CAN_FIFO *Rx=&F->T.Com.Rx;
    Rx->Slot[Rx->Write&1U]=(Struct_CAN_Rx){0x00400000UL,4U,Word,Time};
    ++Rx->Write;
}

/**
 * @brief 入队一帧命令并调用一次后台解码。
 *
 * @param[in,out]  F     目标实例及其模拟采集帧
 * @param[in]      Word  模拟命令帧的低 32 位数据字
 * @param[in]      Time  模拟帧到达时刻，μs
 */
static void Receive(Fixture *F, uint32_t Word, uint32_t Time)
{
    Queue(F,Word,Time);
    DTP_Com_Rx_Step(&F->T.Com);
}

/** @brief 核对本地与 CAN 两种来源的速度和转矩命令序列。 */
static int Commands(void)
{
    Fixture F;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    for (int Local=0;Local<2;++Local) for (int Speed=0;Speed<2;++Speed) {
        const Enum_Drive_Cmd_Src Src=Speed?PE_SPEED:PE_TORQUE;
        CHECK(!Standby(&F,Cfg));
        const bool Enb[]={false,true,true,false,true};
        for (unsigned k=0;k<6;++k) {
            if (k<5) Candidate(&F,Local,Enb[k],false,Src,k<2?0:(Speed?500.0f:2.0f));
            CHECK(Tick(&F)==PE_OK && !F.T.Out.Flt);
            CHECK(F.T.In.is_Drive_Cmd_New==(Local || k<5));
            CHECK(F.T.In.Drive_Cmd.Owner==(Local?PE_INPUT_OVRD:PE_INPUT_CAN));
            CHECK(F.T.Out.e_Mode==(k<4?PE_STANDBY:PE_RUN));
#if PE_UNIT_TEST
            CHECK(UT_Cmd_Edge.Inst==F.T.In.Inst && UT_Cmd_Edge.Evt==F.T.In.Evt);
            CHECK(UT_Cmd_Edge.is_Start==(k==1 || k==4) && !UT_Cmd_Edge.is_Rst);
#endif
        }
        const uint32_t Time=F.T.In.Drive_Cmd.Time;
        for (int i=0;i<102;++i) CHECK(Tick(&F)==PE_OK && !F.T.Out.Flt && F.T.Out.e_Mode==PE_RUN);
        CHECK(F.T.In.Drive_Cmd.Time==(Local?Time+10200U:Time) && !F.T.RTE.PWM.is_Inhibit_Cmd);
        Candidate(&F,Local,true,true,Src,1);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
        Candidate(&F,Local,true,false,Src,1);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY);
        Candidate(&F,Local,false,false,Src,1);
        CHECK(Tick(&F)==PE_OK);
        Candidate(&F,Local,true,false,Src,1);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_RUN);
        Candidate(&F,Local,true,false,Speed?PE_TORQUE:PE_SPEED,1);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
    }
    /* 6 A 峰值使电流能力覆盖 3 N·m，独立考察本地限矩。 */
    Cfg.Bridge[0].Cur_Peak_Max=Cfg.Bridge[1].Cur_Peak_Max=6;
    for (int Local=0;Local<2;++Local) for (int Narrow=0;Narrow<2;++Narrow) {
        Cfg.Cur_Cmd_Cfg.Trq_Lim=Narrow?(Struct_Range){-1.2f,2.5f}:(Struct_Range){-3,3};
        CHECK(!Standby(&F,Cfg));
        Candidate(&F,Local,false,false,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK);
        Candidate(&F,Local,true,false,PE_TORQUE,-2);
        CHECK(Tick(&F)==PE_OK && Tick(&F)==PE_OK && Tick(&F)==PE_OK);
        CHECK(F.T.Out.Cur_Cmd.is_Valid && NEAR(F.T.Out.Cur_Cmd.Point.Trq_Est,Narrow?-1.2:-2));
        Candidate(&F,Local,true,false,PE_TORQUE,3);
        CHECK(Tick(&F)==PE_OK && F.T.Out.Cur_Cmd.is_Valid && NEAR(F.T.Out.Cur_Cmd.Point.Trq_Est,Narrow?2.5:3));
        Candidate(&F,!Local,true,false,PE_SPEED,-600);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
        CHECK(F.T.In.Drive_Cmd.Target==-600 && F.T.In.Drive_Cmd.e_Src==PE_SPEED);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY);
    }
    CHECK(!Standby(&F,Cfg));
    Candidate(&F,true,false,false,PE_TORQUE,1);
    CHECK(Tick(&F)==PE_OK);
    F.T.Drive_Cmd_Ovrd.Spd_Target=-600;
    Receive(&F,0x00640001UL,F.Raw.IRQ_Time);
    CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.Target==1 && F.T.In.Drive_Cmd.e_Src==PE_TORQUE);
    F.T.Drive_Cmd_Ovrd.e_Src=PE_SPEED;
    CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.Target==-600 && F.T.In.Drive_Cmd.e_Src==PE_SPEED);
    F.T.Drive_Cmd_Ovrd.enb=false;
    CHECK(Tick(&F)==PE_OK && !F.T.In.Drive_Cmd.is_Valid && !F.T.RTE.Drive.Drive_Cmd_Edge.is_Low_Enb);
    Candidate(&F,false,true,false,PE_TORQUE,1);
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY);
    return 0;
}

/**
 * @brief 核对本地覆盖字段在不同模式下的采样行为。
 *
 * B07。各次编辑之间真正执行一拍，独立观察命令、控制结果和两桥许可。
 */
static int Ovrd_Sample(void)
{
    Fixture F;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.Spd_Rate=1000000; /* 1 ms 可走 1000 r/min，便于区分给定采样和速度调节 */
    Cfg.Bridge[0].Cur_Peak_Max=Cfg.Bridge[1].Cur_Peak_Max=6;
    CHECK(!Standby(&F,Cfg));
    volatile Struct_Drive_Cmd_Ovrd *O=&F.T.Drive_Cmd_Ovrd;
    const Struct_Drive_Cmd *Cmd=&F.T.In.Drive_Cmd;
    Receive(&F,0x00640100UL,F.Raw.IRQ_Time); /* CAN 禁用，+1 N·m */
    CHECK(Tick(&F)==PE_OK && Cmd->Owner==PE_INPUT_CAN && Cmd->Target==1);
    const uint32_t Rx=Cmd->Time;
    O->Spd_Target=-600;
    O->e_Src=PE_SPEED;
    O->is_Enb=true;
    O->is_Rst=true;
    CHECK(Tick(&F)==PE_OK && !F.T.In.is_Drive_Cmd_New && Cmd->Time==Rx);
    CHECK(!Cmd->is_Enb && !Cmd->is_Rst && Cmd->e_Src==PE_TORQUE && Cmd->Target==1);
    O->is_Rst=false;
    O->enb=true;
    CHECK(Tick(&F)==PE_OK && Cmd->Owner==PE_INPUT_OVRD && Cmd->is_Enb && !Cmd->is_Rst);
    CHECK(Cmd->e_Src==PE_SPEED && Cmd->Target==-600 && F.T.Out.e_Mode==PE_STANDBY);
    O->is_Enb=false;
    CHECK(Tick(&F)==PE_OK && !Cmd->is_Enb);
    O->is_Enb=true; /* 先给使能沿，按已保存的非零给定启动 */
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_RUN && Cmd->Target==-600);
    for (int k=0;k<10;++k) {
        if (F.T.Out.is_Spd_Ctrl_Called) break;
        CHECK(Tick(&F)==PE_OK);
    }
    CHECK(F.T.Out.is_Spd_Ctrl_Called && F.T.RTE.Cnt==0 && F.T.RTE.Drive.Ctrl.Spd.Spd_Ramp==-600);
    O->Spd_Target=-300;
    O->Trq_Target=NAN;
    Receive(&F,0x00640202UL,F.Raw.IRQ_Time); /* 远程复位只更新心跳 */
    for (int k=0;k<10;++k) {
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_RUN && !F.T.Out.Flt);
        CHECK(F.T.In.is_Drive_Cmd_New && Cmd->Time==F.Raw.IRQ_Time && Cmd->is_Valid);
        CHECK(Cmd->Target==-300 && !Cmd->is_Rst && Cmd->e_Src==PE_SPEED && Cmd->Owner==PE_INPUT_OVRD);
        CHECK(F.T.Out.is_Spd_Ctrl_Called==(k==9));
        CHECK(F.T.RTE.Drive.Ctrl.Spd.Spd_Ramp==(k==9?-300:-600));
#if PE_UNIT_TEST
        CHECK(UT_Cmd_Edge.Inst==F.T.In.Inst && UT_Cmd_Edge.Evt==F.T.In.Evt);
        CHECK(!UT_Cmd_Edge.is_Start && !UT_Cmd_Edge.is_Rst);
#endif
    }
    CHECK(F.T.Com.Last_HB==2 && !F.T.Com.Cmd.is_Ready && !F.T.RTE.PWM.is_Inhibit_Cmd);
    Fixture Bad_Speed=F;
    Bad_Speed.T.Drive_Cmd_Ovrd.Spd_Target=INFINITY;
    CHECK(Tick(&Bad_Speed)==PE_OK && !Bad_Speed.T.In.Drive_Cmd.is_Valid);
    CHECK(Bad_Speed.T.Out.e_Mode==PE_STANDBY && Bad_Speed.T.RTE.PWM.is_Inhibit_Cmd);
    O->Trq_Target=1;
    CHECK(Tick(&F)==PE_OK && Cmd->Target==-300 && F.T.Out.e_Mode==PE_RUN);
    O->e_Src=PE_TORQUE;
    CHECK(Tick(&F)==PE_OK && Cmd->Target==1 && Cmd->e_Src==PE_TORQUE);
    CHECK(F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && O->is_Enb);
    O->is_Enb=false;
    CHECK(Tick(&F)==PE_OK);
    O->is_Enb=true;
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_RUN);
    O->Spd_Target=INFINITY;
    CHECK(Tick(&F)==PE_OK && Tick(&F)==PE_OK && Cmd->Target==1);
    CHECK(F.T.Out.Cur_Cmd.is_Valid && NEAR(F.T.Out.Cur_Cmd.Point.Trq_Est,1));
    O->Trq_Target=2;
    CHECK(Tick(&F)==PE_OK && Cmd->Target==2 && F.T.Out.Cur_Cmd.is_Valid);
    CHECK(NEAR(F.T.Out.Cur_Cmd.Point.Trq_Est,2) && !F.T.RTE.PWM.is_Inhibit_Cmd);
    /* 同一运行前态分别破坏模式和当前给定，不能沿用旧命令或伪造低沿。 */
    for (int k=0;k<2;++k) {
        Fixture Bad=F;
        if (k) Bad.T.Drive_Cmd_Ovrd.e_Src=PE_DIRECT;
        else Bad.T.Drive_Cmd_Ovrd.Trq_Target=NAN;
        CHECK(Tick(&Bad)==PE_OK && Bad.T.In.is_Drive_Cmd_New && !Bad.T.In.Drive_Cmd.is_Valid);
        CHECK(Bad.T.Out.e_Mode==PE_STANDBY && Bad.T.RTE.PWM.is_Inhibit_Cmd);
        CHECK(!Bad.T.RTE.Drive.Drive_Cmd_Edge.Owner && !Bad.T.RTE.Drive.Drive_Cmd_Edge.is_Low_Enb);
        Bad.T.Drive_Cmd_Ovrd.e_Src=PE_TORQUE;
        Bad.T.Drive_Cmd_Ovrd.Trq_Target=1;
        CHECK(Tick(&Bad)==PE_OK && Bad.T.In.Drive_Cmd.is_Valid && Bad.T.Out.e_Mode==PE_STANDBY);
    }
    CHECK(F.T.Out.e_Mode==PE_RUN && O->Trq_Target==2);
    Fixture Rst=F;
    Rst.T.Drive_Cmd_Ovrd.is_Rst=true;
    CHECK(Tick(&Rst)==PE_OK && Rst.T.In.Drive_Cmd.is_Rst && Rst.T.In.Drive_Cmd.is_Enb);
    CHECK(Rst.T.Out.e_Mode==PE_STANDBY && Rst.T.RTE.PWM.is_Inhibit_Cmd);
    Rst.T.Drive_Cmd_Ovrd.is_Rst=false;
    CHECK(Tick(&Rst)==PE_OK && Rst.T.Out.e_Mode==PE_STANDBY);
    O->is_Enb=false;
    CHECK(Tick(&F)==PE_OK && !Cmd->is_Enb && Cmd->Target==2 && F.T.Out.e_Mode==PE_STANDBY);
    CHECK(F.T.RTE.PWM.is_Inhibit_Cmd && F.T.Out.Gate_Req.e_Gate==PE_GATE_OFF);
    O->e_Src=PE_SPEED;
    CHECK(Tick(&F)==PE_OK && !Cmd->is_Valid && !F.T.RTE.Drive.Drive_Cmd_Edge.is_Low_Enb);
    /* 校零期间给高不能补启动。待机重新见低高，进入自举后仅改使能即退运。 */
    Cfg.is_Bootstrap=true;
    CHECK(!Init(&F,Cfg));
    O->enb=true;
    O->Trq_Target=1;
    for (int k=0;k<2202;++k) {
        if (k==1700) O->is_Enb=true;
        CHECK(Tick(&F)==PE_OK);
    }
    CHECK(F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
    O->is_Enb=false;
    CHECK(Tick(&F)==PE_OK);
    O->is_Enb=true;
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_BOOTSTRAP && F.T.Out.Gate_Req.e_Gate==PE_GATE_BOOT);
    O->is_Enb=false;
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && F.T.RTE.PWM.is_Inhibit_Cmd);
    CHECK(F.T.Out.Gate_Req.e_Gate==PE_GATE_OFF && Cmd->Target==1 && !F.T.Out.Flt);
    return 0;
}

/** @brief 验证命令源切换时旧请求的失效与新命令接收。 */
static int Handoff(void)
{
    Fixture A,B;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.is_Bootstrap=true;
    Cfg.Charge_Time=700;
    Cfg.Cur_Cmd_Cfg.Trq_Lim.High=0.6f;
    for (int Local=0;Local<2;++Local) {
        CHECK(!Standby(&A,Cfg));
        Candidate(&A,Local,false,false,PE_SPEED,600);
        CHECK(Tick(&A)==PE_OK);
        Candidate(&A,Local,true,false,PE_SPEED,600);
        CHECK(Tick(&A)==PE_OK && A.T.Out.e_Mode==PE_BOOTSTRAP);
        B=A;
        Candidate(&B,!Local,true,false,PE_TORQUE,1);
        CHECK(Tick(&B)==PE_OK && B.T.Out.e_Mode==PE_STANDBY && B.T.RTE.PWM.is_Inhibit_Cmd);
        CHECK(B.T.Out.Gate_Req.e_Gate==PE_GATE_OFF && A.T.Out.e_Mode==PE_BOOTSTRAP);
        for(unsigned k=1;k<=7;++k) {
            CHECK(Tick(&A)==PE_OK && !A.T.Out.Flt);
            if (k<7) CHECK(A.T.Out.Gate_Req.e_Gate==PE_GATE_BOOT);
        }
        CHECK(A.T.Out.e_Mode==PE_RUN && A.T.Out.Gate_Req.is_Permit && !A.T.Out.is_Cur_Ctrl_Called);
        for(int i=0;i<6;++i) CHECK(A.T.RTE.PWM.Cmp[i]==3750);
        bool Limited=false;
        for(unsigned k=0;k<60;++k) {
            CHECK(Tick(&A)==PE_OK && !A.T.Out.Flt && A.T.Out.Gate_Req.is_Permit);
            CHECK(A.T.Out.is_Spd_Ctrl_Called==A.T.RTE.is_Spd_Due);
            if (A.T.Out.Cur_Cmd.is_Valid) CHECK(A.T.Out.Cur_Cmd.Trq_Read<=0.600001f);
            if (A.T.Out.is_Spd_Ctrl_Called && NEAR(A.T.RTE.Drive.Ctrl.Spd.Trq_Cmd,0.6)) Limited=true;
        }
        CHECK(Limited);
        /* 速度命令已保持超过 3 ms。READY 按本拍通信事实决定是否采用。 */
        Struct_Param_Calib Rate={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_SPEED_RATE,.Spd_Rate=5000};
        CHECK(Param_Calib_Step(&A.T.RTE,Rate)==PE_READY);
        /* 已执行 2 271 拍，下一拍为相位 1。保持 8 拍后才到速度相位 9。 */
        CHECK(A.T.RTE.Cnt==1);
        for(unsigned p=1;p<9;++p) {
            CHECK(Tick(&A)==PE_OK && !A.T.Out.is_Spd_Ctrl_Called && Param_Active_Get(&A.T.RTE)->Ver==1);
            CHECK(A.T.RTE.Param_Calib.e_Status==PE_READY);
        }
        B=A;
        CHECK(Tick(&A)==PE_OK && A.T.RTE.Param_Calib.e_Status==PE_APPLIED && Param_Active_Get(&A.T.RTE)->Ver==2);
        if (!Local) {
            B.Raw.IRQ_Time=B.T.Com.Last_us+200000U;
            B.Raw.Trip_Phs_Mask=1;
            CHECK(F28335_Target_IO_Step(&B.T,&B.Raw)==PE_OK);
            CHECK(B.T.RTE.Param_Calib.e_Status==PE_DENIED && Param_Active_Get(&B.T.RTE)->Ver==1);
            F28335_Target_Finish(&B.T,8);
            CHECK(B.T.Out.Flt==(PE_F_TRIP|PE_F_LINK) && B.T.RTE.Drive.Trip_Bridge_Mask==3);
            CHECK(B.T.Out.e_Mode==PE_FAILURE && B.T.RTE.PWM.is_Inhibit_Cmd && A.T.Out.e_Mode==PE_RUN);
        }
        CHECK(!Init(&B,Cfg) && !B.T.Com.is_Seen && A.T.Out.e_Mode==PE_RUN);
    }
    CHECK(!Standby(&A,Cfg));
    Candidate(&A,false,false,false,PE_TORQUE,1);
    CHECK(Tick(&A)==PE_OK);
    for(int k=0;k<100;++k) CHECK(Tick(&A)==PE_OK);
    const Struct_ADC_Cfg Req={PE_ADC_MANUAL,PE_ADC_MANUAL,5,1};
    CHECK(F28335_ADC_Cfg_Apply(&A.T,&Req,1,A.Raw.IRQ_Time,true,true)==PE_OK);
    CHECK(A.T.In.Drive_Cmd.is_Valid && !A.T.In.Drive_Cmd.is_Enb && !A.T.In.is_Drive_Cmd_New);
    CHECK(!A.T.RTE.Drive.Drive_Cmd_Edge.Owner);
    return 0;
}

/** @brief 检查复位请求的来源权限与边沿。 */
static int Reset(void)
{
    Fixture F;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    for (unsigned Local=0;Local<2;++Local) {
        Cfg.is_CAN_Rst_Authorized=true;
        CHECK(!Init(&F,Cfg));
        F.Raw.is_ADC_Ready=false;
        F.Raw.IRQ_Time=6000;
        CHECK(Tick(&F)==PE_REJECTED && F.T.RTE.Drive.Flt_Latched);
        F.Raw.is_ADC_Ready=true;
        Candidate(&F,Local,true,false,PE_TORQUE,1);
        CHECK(Tick(&F)==PE_REJECTED);
        Candidate(&F,Local,false,true,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_REJECTED && F.T.RTE.Drive.Flt_Latched);
        Candidate(&F,Local,false,false,PE_TORQUE,0);
        for(int i=0;i<50;++i) CHECK(Tick(&F)==PE_REJECTED);
        CHECK(F.T.RTE.Drive.Drive_Cmd_Edge.is_Low_Rst);
        Candidate(&F,Local,false,true,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_WAIT && !F.T.RTE.Drive.Flt_Latched && F.T.Out.e_Mode==PE_SLEEP);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_INIT);
    }
    for (int Authorized=0;Authorized<2;++Authorized) {
        Cfg.is_CAN_Rst_Authorized=Authorized!=0;
        CHECK(!Standby(&F,Cfg));
        Receive(&F,0,F.Raw.IRQ_Time);
        CHECK(Tick(&F)==PE_OK);
        F.Raw.IRQ_Time+=199800;
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE && F.T.Out.Flt==PE_F_LINK);
        Candidate(&F,true,false,false,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK);
        Candidate(&F,true,false,true,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE);
        Candidate(&F,false,true,false,PE_TORQUE,1);
        CHECK(Tick(&F)==PE_OK && !F.T.Com.is_Lost && F.T.Out.e_Mode==PE_FAILURE);
        Candidate(&F,false,false,true,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE);
        Candidate(&F,false,false,false,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK && Tick(&F)==PE_OK);
        Candidate(&F,false,false,true,PE_TORQUE,0);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==(Authorized?PE_INIT:PE_FAILURE));
        CHECK(F.T.RTE.Drive.First_Cause & PE_F_LINK);
#if PE_UNIT_TEST
        /* 同源低到高已产生复位沿，授权只决定状态机能否退出故障。 */
        CHECK(UT_Cmd_Edge.Inst==F.T.In.Inst && UT_Cmd_Edge.Evt==F.T.In.Evt);
        CHECK(!UT_Cmd_Edge.is_Start && UT_Cmd_Edge.is_Rst);
        if (!Authorized) {
            Candidate(&F,false,false,true,PE_TORQUE,0);
            CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE);
            CHECK(UT_Cmd_Edge.Inst==F.T.In.Inst && UT_Cmd_Edge.Evt==F.T.In.Evt);
            CHECK(!UT_Cmd_Edge.is_Start && !UT_Cmd_Edge.is_Rst);
        }
#endif
        if (Authorized) {
            CHECK(!F.T.RTE.Drive.Drive_Cmd_Edge.Owner);
            Candidate(&F,false,true,false,PE_TORQUE,1);
            for(int k=0;k<1220;++k) CHECK(Tick(&F)==PE_OK);
            CHECK(F.T.Out.e_Mode==PE_STANDBY);
        }
    }
    /* 通信恢复不授予远程清锁权。本地复位后，下一次传感器故障不能带上前次相号。 */
    Cfg.is_CAN_Rst_Authorized=false;
    CHECK(!Standby(&F,Cfg));
    F.Raw.ADC[1]=4095;
    CHECK(Tick(&F)==PE_OK && (F.T.Out.Flt&PE_F_SENSOR));
    const uint16_t Old=F.T.RTE.Drive.Bad_Phs_Mask;
    CHECK(Old);
    F.Raw.ADC[1]=ADC_Vectors[ADC_ZERO_STARTUP][1];
    for(int i=0;i<8;++i) CHECK(Tick(&F)==PE_OK);
    Candidate(&F,true,false,true,PE_TORQUE,0);
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE);
    Candidate(&F,true,false,false,PE_TORQUE,0);
    CHECK(Tick(&F)==PE_OK);
    Receive(&F,0x00000102UL,F.Raw.IRQ_Time);
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_FAILURE);
    Candidate(&F,true,false,true,PE_TORQUE,0);
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_INIT && (F.T.RTE.Drive.First_Cause&PE_F_SENSOR));
    F.Raw.ADC[2]=4095;
    CHECK(Tick(&F)==PE_OK && (F.T.Out.Flt&PE_F_SENSOR) && F.T.RTE.Drive.Bad_Phs_Mask);
    CHECK(!(F.T.RTE.Drive.Bad_Phs_Mask&Old));
    return 0;
}

/** @brief 以接收时标跨越心跳截止点，区分重复帧、当拍断联、后续心跳恢复和故障锁存。 */
static int Heartbeat(void)
{
    Fixture F;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(!Standby(&F,Cfg));
    F.Raw.IRQ_Time+=2000000;
    CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_STANDBY && !F.T.Com.is_Seen && !F.T.Out.Flt);
    for (unsigned Early=0;Early<2;++Early) {
        CHECK(!Init(&F,Cfg));
        for (int i=0;i<2202;++i) {
            if (Early && i==1700) Receive(&F,0,170100U);
            CHECK(Tick(&F)==PE_OK && !F.T.Out.Flt);
        }
        const uint32_t Base=Early?220100U:520100U;
        if (!Early) {
            F.Raw.IRQ_Time=Base-100;
            Receive(&F,0,Base);
            CHECK(Tick(&F)==PE_OK);
        }
        CHECK(F.T.Com.is_Seen && F.T.Com.Last_us==Base && !F.T.Com.Last_HB);
        F.Raw.IRQ_Time=Base+189900U;
        F.Raw.is_Bus_Off=true;
        CHECK(Tick(&F)==PE_OK && !F.T.Out.Flt && F.T.Com.Bus_Off_Cnt==1);
        F.Raw.is_Bus_Off=false;
        F.Raw.IRQ_Time=Base+199899U;
        CHECK(Tick(&F)==PE_OK && !F.T.In.is_Heartbeat_Lost && !F.T.Out.Flt);
        Queue(&F,0x00640101UL,Base+199999U);
        F.Raw.IRQ_Time=Base+199900U;
        CHECK(Tick(&F)==PE_OK && F.T.In.is_Heartbeat_Lost && F.T.Out.Flt==PE_F_LINK);
        DTP_Com_Rx_Step(&F.T.Com);
        CHECK(Tick(&F)==PE_OK && F.T.Com.is_Lost && !F.T.In.is_Drive_Cmd_New);
        Receive(&F,0x00640001UL,F.Raw.IRQ_Time);
        CHECK(Tick(&F)==PE_OK && F.T.Com.is_Lost && !F.T.In.Drive_Cmd.is_Enb);
        Receive(&F,0x00648001UL,F.Raw.IRQ_Time);
        CHECK(Tick(&F)==PE_OK && !F.T.Com.is_Lost && F.T.Out.e_Mode==PE_FAILURE);
    }
    for (unsigned Delay=199999;Delay<=200001;++Delay) {
        CHECK(!Standby(&F,Cfg));
        const uint32_t Base=UINT32_MAX-100000U;
        F.Raw.IRQ_Time=Base-100U;
        Receive(&F,0x0000ff00UL,Base);
        CHECK(Tick(&F)==PE_OK);
        Receive(&F,0x00640001UL,Base+Delay);
        F.Raw.IRQ_Time=Base+Delay-100U;
        CHECK(Tick(&F)==PE_OK && F.T.Com.Last_us==Base+Delay && F.T.Com.Lost_Cnt==(Delay>=200000?1U:0U));
        CHECK(F.T.Out.e_Mode==(Delay<200000?PE_RUN:PE_FAILURE));
        CHECK(Tick(&F)==PE_OK && !F.T.In.is_Heartbeat_Lost);
        if (Delay>=200000) CHECK(F.T.Out.Flt==PE_F_LINK);
    }
    for (int Kind=0;Kind<3;++Kind) {
        Cfg.Common_Flt.is_F16_Masked=Kind==1;
        CHECK(!Standby(&F,Cfg));
        Receive(&F,0x00002900UL,F.Raw.IRQ_Time);
        CHECK(Tick(&F)==PE_OK);
        if (Kind==2) {
            Candidate(&F,true,false,false,PE_TORQUE,0);
            CHECK(Tick(&F)==PE_OK);
            Candidate(&F,true,true,false,PE_TORQUE,2);
        }
        const uint32_t Base=F.Raw.IRQ_Time+100;
        Receive(&F,0x00c82a01UL,Base);
        CHECK(Tick(&F)==PE_OK && F.T.Out.e_Mode==PE_RUN);
        for (unsigned k=1;k<=2000;++k) {
            if (!(k%100)) Receive(&F,k%200?0xfc182a0dUL:0x00002a00UL,Base+100U*k);
            CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.Target==2 && !F.T.Com.is_Scope);
            if (k<2000) CHECK(!F.T.Out.Flt && F.T.Out.e_Mode==PE_RUN);
        }
        CHECK(F.T.Com.Duplicate==20 && F.T.Com.Last_us==Base && F.T.In.is_Heartbeat_Lost);
        CHECK(F.T.Out.e_Mode==(Kind?PE_RUN:PE_FAILURE) && F.T.RTE.PWM.is_Inhibit_Cmd==!Kind);
        if (Kind==2) {
            F.Raw.Trip_Phs_Mask=1;
            CHECK(Tick(&F)==PE_OK && F.T.Out.Flt==PE_F_TRIP && F.T.Out.e_Mode==PE_FAILURE);
        } else {
            Receive(&F,0x00002b00UL,F.Raw.IRQ_Time);
            CHECK(Tick(&F)==PE_OK && !F.T.In.Drive_Cmd.is_Enb && F.T.RTE.PWM.is_Inhibit_Cmd);
            CHECK(F.T.Out.e_Mode==(Kind?PE_STANDBY:PE_FAILURE));
        }
    }
    return 0;
}

/** @brief 用固定总线数据验证命令解码与异常帧处理。 */
static int Codec(void)
{
    Fixture F;
    CHECK(!Init(&F,Product_Cfg_Default()));
    Struct_DTP_Com *C=&F.T.Com;
    C->Rx.Read=C->Rx.Write=65535U;
    C->Rx.Slot[1].MDL=0x00640001UL;
    DTP_Com_Rx_Step(C);
    CHECK(!C->Cmd.is_Ready);
    C->Cmd.Request.is_Enb=true;
    CHECK(Tick(&F)==PE_OK && !F.T.In.Drive_Cmd.is_Valid);
    for (unsigned i=0;i<5;++i) {
        const uint16_t Index=C->Rx.Write&1U;
        Queue(&F,0x00640001UL,101);
        if (i==0) C->Rx.Slot[Index].ID=0;
        if (i==1) C->Rx.Slot[Index].ID|=0x80000000UL;
        if (i==2) C->Rx.Slot[Index].Ctrl=20;
        if (i==3) C->Rx.Slot[Index].Ctrl=8;
        if (i==4) C->Rx.Slot[Index].ID=1UL<<18;
        DTP_Com_Rx_Step(C);
        CHECK(!C->Cmd.is_Ready && !C->is_Seen);
    }
    CHECK(C->Rejected==5);
    Receive(&F,0xfe00UL,110);
    Queue(&F,0xff83ff01UL,120);
    DTP_Com_Rx_Step(C);
    CHECK(C->Cmd.is_Ready && C->Cmd.Heartbeat==254 && !C->Cmd.Request.is_Enb);
    CHECK(Tick(&F)==PE_OK && !F.T.In.Drive_Cmd.is_Enb && F.T.In.Drive_Cmd.Time==110);
    DTP_Com_Rx_Step(C);
    CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.is_Enb && NEAR(F.T.In.Drive_Cmd.Target,-1.25));
    CHECK(C->Last_HB==255 && C->Last_us==120 && F.T.In.Drive_Cmd.e_Src==PE_TORQUE);
    Receive(&F,0xfc180005UL,301);
    CHECK(Tick(&F)==PE_OK && !C->Last_HB && !C->is_Scope && F.T.In.Drive_Cmd.Target==-1000);
    CHECK(F.T.In.Drive_Cmd.e_Src==PE_SPEED && !F.T.In.Drive_Cmd.Sequence);
    Receive(&F,0xfc18800dUL,401);
    CHECK(Tick(&F)==PE_OK && C->Last_HB==128 && C->is_Scope);
    Receive(&F,0x80007f05UL,501);
    CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.Target==-32768 && !C->is_Scope);
    Receive(&F,0x7fffff01UL,601);
    CHECK(Tick(&F)==PE_OK && F.T.In.Drive_Cmd.Target==327.67f);
    /* 已持有有效命令时只改帧 ID。载荷可解码且心跳变化，拒收不得续时或覆盖原目标。 */
    for (uint32_t ID=0;ID<2;++ID) {
        const uint16_t Index=C->Rx.Write&1U;
        Queue(&F,0xfc18000cUL,F.Raw.IRQ_Time+1U);
        C->Rx.Slot[Index].ID=ID<<18;
        DTP_Com_Rx_Step(C);
        CHECK(!C->Cmd.is_Ready && C->Rejected==6U+ID);
        CHECK(Tick(&F)==PE_OK && C->Last_HB==255 && C->Last_us==601 && !C->is_Scope);
        CHECK(F.T.In.Drive_Cmd.is_Enb && F.T.In.Drive_Cmd.e_Src==PE_TORQUE);
        CHECK(F.T.In.Drive_Cmd.Target==327.67f && F.T.In.Drive_Cmd.Time==601);
    }
    return 0;
}

/** @brief 核对反馈报文的量化、故障位、通道顺序和积压时各组的采样时刻。 */
static int Feedback(void)
{
    Struct_DTP_Com C={0};
    Struct_Drive_State State={.Flt_Latched=PE_F_LINK|PE_F_OVER|PE_F_PHASE,.Over_Phs_Mask=9,
        .Bus_Latched=PE_BUS_ABC_OVER,.e_Mode=PE_FAILURE};
    Struct_Drive_In In={.is_Present=true,.is_Pos_Valid=true,.ADC={.is_Offs_Ready=true},
        .Cur_Phs_Valid_Mask=63,.Dc_Bus_Volt_Valid_Mask=3,.Dc_Bus_Volt_Meas={48,51},.Theta_Mech=1,
        .Cur_Phs_Meas={{3,-1.5f,-1.5f,2,-1,-1}},.Drive_Cmd={.e_Src=PE_SPEED,.Target=-600}};
    Struct_Drive_Out Out={.Motion={.Spd=-3000,.is_Spd_Ready=true,.Theta_Elec=1,.Omega_Elec=-2}};
    C.DSP_HB=253;
    for(int i=0;i<99;++i) DTP_Com_Publish(&C,&In,&Out,&State,4025);
    CHECK(!C.Status.is_Ready && !C.Scope.is_Ready);
    DTP_Com_Publish(&C,&In,&Out,&State,4025);
    In.Dc_Bus_Volt_Meas[0]=900;
    In.Dc_Bus_Volt_Valid_Mask=1;
    Out.Motion.Spd=-12.5f;
    State.e_Mode=PE_STANDBY;
    DTP_Com_Pack(&C);
    CHECK(C.Tx.Pending==3 && C.Tx.Data[0].MDL==0x00041011UL && C.Tx.Data[0].MDH==0x111000feUL);
    CHECK(C.Tx.Data[1].MDL==0x141e8828UL);
    DTP_Com_Pack(&C);
    CHECK(C.DSP_HB==254 && C.Tx.Data[0].MDH==0x111000feUL);
    C.Tx.Pending=0;
    C.is_Scope=true;
    Out.Cur_Fbk=(Struct_Axes){{0.010f,0.015f,0.005f,0.010f}};
    Out.Cur_Cmd.is_Valid=true;
    Out.Cur_Cmd.Point.Cur=(Struct_Axes){{0.020f,0.030f,0.010f,0.010f}};
    for(int i=0;i<100;++i) DTP_Com_Publish(&C,&In,&Out,&State,4025);
    DTP_Com_Pack(&C);
    CHECK(C.Tx.Pending==127 && C.Tx.Data[0].MDH==0xfffe44ffUL && C.Tx.Saturated==1);
    CHECK(C.Tx.Data[1].MDL==0x141eff28UL);
    CHECK(C.Tx.Data[2].MDL==0x40400000UL && !C.Tx.Data[2].MDH);
    CHECK(C.Tx.Data[3].MDL==0x3f800000UL && C.Tx.Data[3].MDH==0xc0000000UL);
    CHECK(C.Tx.Data[4].MDL==0x00040001UL && C.Tx.Data[4].MDH==0x00020001UL);
    CHECK(C.Tx.Data[5].MDL==0x00030008UL && C.Tx.Data[5].MDH==0x00050006UL);
    CHECK(C.Tx.Data[6].MDL==0xfff3fda8UL && C.Tx.Data[6].MDH==0x00040fb9UL);
    C.Tx.Pending=0;
    In.is_Pos_Valid=false;
    In.Dc_Bus_Volt_Valid_Mask=2;
    for(int i=0;i<100;++i) DTP_Com_Publish(&C,&In,&Out,&State,0);
    DTP_Com_Pack(&C);
    CHECK(C.Tx.Pending==1 && C.Tx.Data[0].MDH==0x11ff4400UL);
    C.is_Bus_Off=true;
    DTP_Com_Pack(&C);
    CHECK(!C.Tx.Pending);

    /* 交换 B、C 相后，F0 的第二分量从正根号三变为负根号三。
     * 两组电流幅值仍为根号十二和根号四十八 A，E1 分别量化为 35 和 69。 */
    In.is_Pos_Valid=true;
    for(int Swap=0;Swap<2;++Swap) {
        C=(Struct_DTP_Com){.is_Scope=true};
        In.Cur_Phs_Meas=(Struct_Phs){{3,Swap?-3.0f:0.0f,Swap?0.0f:-3.0f,0,6,-6}};
        for(int i=0;i<100;++i) DTP_Com_Publish(&C,&In,&Out,&State,4025);
        DTP_Com_Pack(&C);
        CHECK(C.Tx.Pending==127 && (C.Tx.Data[PE_CAN_E1].MDL>>16)==0x4523UL);
        CHECK(C.Tx.Data[PE_CAN_F0].MDL==0x40400000UL);
        CHECK(C.Tx.Data[PE_CAN_F0].MDH==(Swap?0xbfddb3d7UL:0x3fddb3d7UL));
    }
    /* ABC 三相电流测量值之和不为零。第 10 拍示波组保持到后台打包，两个轴分别为
     * 5/3 和根号三 A，按单精度倒数及乘积分别舍入。第 100 拍状态组另取新样本。 */
    C=(Struct_DTP_Com){.is_Scope=true};
    In.Cur_Phs_Meas=(Struct_Phs){{2,1,-2,0,3,-3}};
    for(int i=0;i<9;++i) DTP_Com_Publish(&C,&In,&Out,&State,4025);
    CHECK(!C.Scope.is_Ready && !C.Status.is_Ready);
    DTP_Com_Publish(&C,&In,&Out,&State,4025);
    CHECK(C.Scope.is_Ready && !C.Status.is_Ready);
    In.Cur_Phs_Meas=(Struct_Phs){{4,-2,1,0,6,-6}};
    for(int i=10;i<99;++i) DTP_Com_Publish(&C,&In,&Out,&State,4025);
    CHECK(C.Scope.is_Ready && !C.Status.is_Ready && C.Tx_Dropped==8);
    DTP_Com_Publish(&C,&In,&Out,&State,4025);
    CHECK(C.Scope.is_Ready && C.Status.is_Ready && C.Tx_Dropped==9);
    DTP_Com_Pack(&C);
    CHECK(C.Tx.Pending==127 && (C.Tx.Data[PE_CAN_E1].MDL>>16)==0x4523UL);
    CHECK(C.Tx.Data[PE_CAN_F0].MDL==0x3fd55556UL && C.Tx.Data[PE_CAN_F0].MDH==0x3fddb3d7UL);

    Struct_DTP_Flt Bits={.Flt=PE_F_SENSOR};
    for(unsigned i=0;i<6;++i) {
        const uint32_t Expected[]={1024,512,256,65536,32768,16384};
        Bits.Bad=(uint16_t)(1U<<i);
        CHECK(DTP_Flt_Code(&Bits)==Expected[i]);
    }
    Bits=(Struct_DTP_Flt){PE_F_TRIP|PE_F_LINK|PE_F_SENSOR|PE_F_PHASE,3,0x78,63,63};
    CHECK(DTP_Flt_Code(&Bits)==0x5d77fUL);
    return 0;
}

/** @brief 按用例名执行板端 CAN 命令、心跳、本地接管与反馈编码测试。 */
int Test_Case_Step(const char *Name)
{
    if(!strcmp(Name,"commands")) return Commands();
    if(!strcmp(Name,"ovrd")) return Ovrd_Sample();
    if(!strcmp(Name,"handoff")) return Handoff();
    if(!strcmp(Name,"reset")) return Reset();
    if(!strcmp(Name,"heartbeat")) return Heartbeat();
    if(!strcmp(Name,"codec")) return Codec();
    if(!strcmp(Name,"feedback")) return Feedback();
    return 2;
}
