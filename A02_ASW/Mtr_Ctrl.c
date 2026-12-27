/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Ctrl_Internal.h"
#include "DTP_Ctrl_Internal.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <stddef.h>

#if PE_INTEGRATION_TEST
Struct_Cur_Trace IT_Cur;
#endif

/* 只供未产出或失败的阶段使用，避免在快环栈上构造整组零值。 */
static const Struct_Cur_Cmd Empty_Cmd = {0};
static const Struct_Axes Empty_Fbk = {{0}};
static const Struct_Cur_Reg Empty_Ctrl = {0};
static const Struct_Mod Empty_Mod = {0};

bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Mech,
                     uint32_t Time, Struct_Motion *Out)
{
    if (!(Mech >= 0 && Mech < PE_TAU_F)) return false;
    Struct_Motion Value = {0};
    Value.Ang = Ang_Wrap(Mech*Param->Mtr.Np + Param->Cfg.Zero);
    if (!isfinite(Value.Ang)) return false;
    if (State->is_Started) {
        const uint32_t Elapsed = Time - State->Time;
        float Delta = Mech - State->Ang;
        if (Delta > PE_PI_F) Delta -= PE_TAU_F;
        if (Delta < -PE_PI_F) Delta += PE_TAU_F;
        if (Elapsed != Param->Cfg.Period || fabsf(Delta) > Param->Cfg.Max_Step) return false;
        /* 两个消费者共用本拍机械角速度，乘周期倒数会改变单精度舍入。 */
        const float Mech_Spd = Delta/Param->Period;
        Value.Omega = Mech_Spd*Param->Mtr.Np;
        /* 系数已在构建时确认。新转速和滤波结果有效后再一起提交。 */
        const float Spd = Mech_Spd*PE_RAD_S_TO_RPM_F;
        Value.Spd = State->Spd.is_Valid && Param->Spd_Fil_Coff < 1 ?
                    State->Spd.Value + Param->Spd_Fil_Coff*(Spd - State->Spd.Value) : Spd;
        State->Spd.Value = Value.Spd;
        State->Spd.is_Valid = true;
        Value.is_Ready = true;
    }
    State->is_Started = true;
    State->Ang = Mech;
    State->Time = Time;
    *Out = Value;
    return true;
}

/* 在扣除绕组相移前保留未回绕的预测值。 */
static inline float Ang_At(float Time, Struct_Motion Motion)
{
    return Motion.Ang + Motion.Omega*Time;
}

static bool Phs_Ang_Pred_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing,
                              Struct_Motion Motion, bool is_Local, Struct_Phs_Ang *Out)
{
    const uint32_t Bound = Param->Cfg.Pred_Time;
    /* 本地时序由 acquire 构造，准入已确认周期在外推窗内。 */
    if (is_Local) {
        if (Timing->Center_Time[0] - Timing->Pos_Time > Bound) return false;
        const float Sample = Ang_At(Param->Sample_Time, Motion);
        const float Center = Ang_At(Param->Center_Time, Motion);
        Out->Sample[0] = Ang_Wrap(Sample);
        Out->Center[0] = Ang_Wrap(Center);
        /* 本地作用中心至多外推 1.5 周期，采样时差仍需单独核对。 */
        return isfinite(Out->Sample[0]) && Sample - Param->Shift >= -128.0f*PE_TAU_F;
    }
    /* 外来时刻允许跨 uint32_t 回绕，要求各时刻在同一局部时间窗。 */
    if ((Timing->Sample_Time[1] - Timing->Sample_Time[0] > Param->Cfg.Skew_Time) &&
        (Timing->Sample_Time[0] - Timing->Sample_Time[1] > Param->Cfg.Skew_Time)) return false;
    Struct_Phs_Ang Ang;
    for (int j = 0; j < 2; ++j) {
        const float Shift = j ? Param->Shift : 0;
        if (Timing->Center_Time[j] - Timing->Load_Time > Bound) return false;
        const uint32_t Ahead = Timing->Sample_Time[j] - Timing->Pos_Time;
        const uint32_t Center = Timing->Center_Time[j] - Timing->Pos_Time;
        if ((Ahead > Bound && 0U - Ahead > Bound) ||
            (Center > Bound && 0U - Center > Bound)) return false;
        const float A = Ahead <= Bound ? (float)Ahead : -(float)(0U - Ahead);
        const float B = Center <= Bound ? (float)Center : -(float)(0U - Center);
        Ang.Sample[j] = Ang_Wrap(Ang_At(A*1e-6f, Motion) - Shift);
        Ang.Center[j] = Ang_Wrap(Ang_At(B*1e-6f, Motion) - Shift);
        if (!isfinite(Ang.Sample[j]) || !isfinite(Ang.Center[j])) return false;
    }
    *Out = Ang;
    return true;
}

bool Phs_Ang_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing, Struct_Motion Motion,
                  Struct_Phs_Ang *Out)
{
    return Param && Timing && Out && Motion.is_Ready && Phs_Ang_Pred_Step(Param, Timing, Motion, false, Out);
}

/* 速度、转矩共用已构建的对称步长。目标、增量和更新值是三个不同的量。 */
static inline Struct_Scalar Trq_Ramp_Step(float Req, Struct_Range Range, float Inc, float *State)
{
    const float Target = Req < Range.Low ? Range.Low : Req > Range.High ? Range.High : Req;
    if (Inc == 0) return (Struct_Scalar){Target, true, Target != Req};
    const float Delta = Target - *State;
    if (!isfinite(Delta)) return (Struct_Scalar){0};
    const float Change = Delta < -Inc ? -Inc : Delta > Inc ? Inc : Delta;
    const float Updated = *State + Change;
    if (!isfinite(Updated)) return (Struct_Scalar){0};
    *State = Updated < Range.Low ? Range.Low : Updated > Range.High ? Range.High : Updated;
    return (Struct_Scalar){*State, true, Target != Req || Change != Delta || Updated != *State};
}

static bool Spd_Reg_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param,
                         const Struct_Drive_In *In, Struct_Range Trq_Lim, float Old_Spd)
{
    const Struct_Drive_Cfg *Cfg = &Param->Cfg;
    float Next = State->Ramp;
    const Struct_Scalar Ramp = Trq_Ramp_Step(In->Cmd.Target, (Struct_Range){-Cfg->Spd_Max, Cfg->Spd_Max},
                                      Param->Spd_Inc, &Next);
    if (!Ramp.is_Valid) return false;
    if (Trq_Lim.Low == Trq_Lim.High) {
        State->Trq = 0;
        State->is_Limited = true;
    } else {
        float Raw;
        if (!PI_Axis_Step(Ramp.Value - Old_Spd, Cfg->Spd_Kp, Param->Spd_Ki_Ts, Trq_Lim.Low,
                          Trq_Lim.High, State->Integral, &State->Trq, &State->Integral, &Raw)) return false;
        State->is_Limited = Ramp.is_Limited || State->Trq != Raw;
    }
    State->Ramp = Next;
    State->is_Valid = true;
    State->Evt = In->Evt;
    State->Time = In->Now;
    return true;
}

bool Spd_Ctrl_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   Struct_Range Trq_Lim, float Old_Spd)
{
    return State && Param && In && In_Range(0, Trq_Lim) && isfinite(Old_Spd) &&
           isfinite(In->Cmd.Target) && Spd_Reg_Step(State, Param, In, Trq_Lim, Old_Spd);
}

bool Trq_Cmd_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, Struct_Range Trq_Lim,
                  float Req, float *Trq)
{
    if (!State || !Param || !Trq || !In_Range(0, Trq_Lim) || !isfinite(Req)) return false;
    const Struct_Scalar Result = Trq_Ramp_Step(Req, Trq_Lim, Param->Trq_Inc, &State->Trq_Ramp);
    if (!Result.is_Valid) return false;
    *Trq = Result.Value;
    return true;
}

static Struct_Range Trq_Range_Intersect(const Struct_Drive_Param *Param, const Struct_Drive_In *In)
{
    const Struct_Range Hard = Param->Cfg.Search.Trq, Cmd = In->Cmd.Trq;
    return (Struct_Range){fmaxf(Hard.Low, Cmd.Low), fminf(Hard.High, Cmd.High)};
}

/* 调用方只在给定对象无效时进入。交集仅在活动组的 RUN 拍预先形成。 */
static bool Cur_Cmd_Path_Step(const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                              Struct_Motion Motion, Struct_Spd_State *State, Struct_Cur_Cmd *Out,
                              const Struct_Range *Prepared, Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cmd *Cmd = &In->Cmd;
    if (e_Path == PE_PATH_UNIT) {
        if (!Cmd->is_Valid || !In->Inst || !Cmd->Owner || In->Ver != Param->Ver ||
            In->Now - Cmd->Time >= Param->Cfg.Cmd_Time ||
            !Motion.is_Ready || (!Prepared && !In_Range(0, Cmd->Trq))) return false;
    }
    if (e_Path == PE_PATH_FRAME && !Motion.is_Ready) return false;
    const Struct_Range Trq_Lim = Prepared ? *Prepared : Trq_Range_Intersect(Param, In);
    uint32_t Origin = In->Evt;
    float Trq = 0, Req = 0;
    const Struct_Dq *Direct = NULL;
    if (Cmd->e_Src == PE_DIRECT) {
        if (e_Path == PE_PATH_UNIT && !Cmd->is_Direct_Authorized) return false;
        Direct = &Cmd->Direct;
    } else {
        if (Cmd->e_Src == PE_SPEED) {
            if (e_Path == PE_PATH_UNIT && (!State->is_Valid ||
                In->Now - State->Time >= Param->Cfg.Cmd_Time)) return false;
            Req = State->Trq;
            Origin = State->Evt;
        } else {
            if (e_Path == PE_PATH_UNIT && Cmd->e_Src != PE_TORQUE) return false;
            Req = Cmd->Target;
        }
        if (e_Path == PE_PATH_UNIT && !isfinite(Req)) return false;
        const Struct_Scalar Result = Trq_Ramp_Step(Req, Trq_Lim, Param->Trq_Inc, &State->Trq_Ramp);
        if (!Result.is_Valid) return false;
        Trq = Result.Value;
    }
    /* 独立给定按历史顺序先推进斜坡，外来运动异常只阻止本次求解。 */
    if (e_Path == PE_PATH_UNIT) {
        if (!isfinite(Motion.Omega) || !(fabsf(Motion.Ang) <= 128.0f*PE_TAU_F)) return false;
    }
    if (!Cur_Cmd_Gen_Prepared_Step(&Param->Mtr, &Param->Cfg.Search, Trq_Lim, Param->Cfg.Bridge,
                             e_Path == PE_PATH_UNIT ? NULL : &Param->Base, In->Dc_Bus_Volt_Meas,
                             Motion.Omega, Motion.Ang, Trq, Direct,
                             &Out->Point)) return false;
    Out->Point.is_Derated |= Trq != Req;
    Out->Trq_Read = Req;
    Out->Origin = Origin;
    Out->Evt = In->Evt;
    Out->Inst = In->Inst;
    Out->Ver = Param->Ver;
    Out->is_Valid = true;
    return true;
}

bool Cur_Cmd_Step(const Struct_Drive_Param *Param, const Struct_Drive_In *In, Struct_Motion Motion,
                  Struct_Spd_State *Spd_State, Struct_Cur_Cmd *Out)
{
    if (!Out) return false;
    *Out = Empty_Cmd;
    return Param && In && Spd_State && In->Bus_Mask == 3 &&
           Cur_Cmd_Path_Step(Param, In, Motion, Spd_State, Out, NULL, PE_PATH_UNIT);
}

static const Struct_Mtr_Ctrl_State Stopped = {0};

void Mtr_Ctrl_Rst(Struct_Mtr_Ctrl_State *State)
{
    *State = Stopped;
}

void Cur_Ctrl_Commit(Struct_Cur_Ctrl_State *State, const Struct_Drive_In *In, Enum_Gate e_Gate,
                     Struct_Drive_Out *Out)
{
    if (Out->Flt || e_Gate != PE_GATE_PWM) {
        *State = Stopped.Cur;
        return;
    }
    State->is_Pre = true;
    if (Out->is_Loop_Called) {
        Struct_Actuation *Req = &Out->Req;
        Req->e_Gate = PE_GATE_PWM;
        Req->Load_ID = In->Time.Load_ID;
        Req->Clk = In->Time.Clk;
        Req->Duty = Out->Mod.Duty;
        Req->is_Permit = Req->is_Valid = true;
        Out->is_Limited |= Out->Ctrl.Lim_Mask != 0;
        /* 任一桥跨度饱和时只保持四轴积分，下一拍仍按有效前拍调节。 */
        if (Out->Mod.Lim_Mask) Out->is_Limited = true;
        else State->Integral = Out->Ctrl.Next;
    } else {
        State->Integral = Stopped.Cur.Integral;
    }
}

/* 仅处理已获准的 PWM。返回提交门极，正式状态由调用者统一写回。 */
static Enum_Gate Cur_Loop_Step(const Struct_Cur_Ctrl_State *State, const Struct_Drive_Param *Param,
                               const Struct_Drive_In *In, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path)
{
    Struct_Phs_Ang Ang;
    if (e_Path != PE_PATH_ACTIVE && Out->is_Waiting && !Out->Motion.is_Ready) return PE_GATE_OFF;
    if (!Phs_Ang_Pred_Step(Param, &In->Time, Out->Motion, e_Path == PE_PATH_ACTIVE, &Ang))
        return PE_GATE_OFF;
    /* 采样与作用中心各判一次；独立电机入口仍逐组使用传入的预测角。 */
    const Struct_Timing *Timing = &In->Time;
    const bool is_Same_Sample = e_Path == PE_PATH_ACTIVE ||
        (e_Path == PE_PATH_FRAME && Timing->Sample_Time[0] == Timing->Sample_Time[1]);
#if PE_INTEGRATION_TEST
    IT_Cur.Sample = Ang.Sample[0];
    IT_Cur.Center = Ang.Center[0];
    IT_Cur.is_Same_Sample = is_Same_Sample;
    IT_Cur.is_Sampled = true;
#endif
    if (!Cur_Fbk_Step(&In->Phs, Ang.Sample, is_Same_Sample, &Out->Fbk)) {
        Out->Flt |= PE_F_SENSOR;
    } else if (State->is_Pre && !Out->is_Waiting) {
        /* 整拍独占输出直到返回。独立入口只在该级成功后覆盖调用者的结果。 */
        const bool is_Unit = e_Path == PE_PATH_UNIT;
        const Struct_Axes *Ref = &Out->Cmd.Point.Cur;
        const float Omega = Out->Motion.Omega, Min = Param->Cfg.Mod.Dc_Bus_Volt_Min;
        Struct_Phs Volt;
        Out->is_Loop_Called = true;
        const bool is_OK = is_Unit ?
            Cur_Ctrl_Staged_Step(&Param->Mtr, &Param->Gain, Ref, &Out->Fbk, Omega, &State->Integral, &Out->Ctrl) :
            Cur_Ctrl_Prepared_Step(&Param->Mtr, &Param->Gain, Ref, &Out->Fbk, Omega, &State->Integral, &Out->Ctrl);
        if (is_OK) {
            const bool is_Same_Center = e_Path == PE_PATH_ACTIVE ||
                (e_Path == PE_PATH_FRAME && Timing->Center_Time[0] == Timing->Center_Time[1]);
            if (Cur_Phs_Step(&Out->Ctrl.Volt, Ang.Center, is_Same_Center, &Volt)) {
#if PE_INTEGRATION_TEST
                IT_Cur.Volt = Volt;
                IT_Cur.is_Same_Center = is_Same_Center;
                IT_Cur.is_Transformed = true;
#endif
                const bool is_Modulated = is_Unit ?
                    PWM_Mod_Staged_Step(&Volt, Param->Cfg.Bridge, In->Dc_Bus_Volt_Meas,
                                        Min, &Out->Mod) :
                    PWM_Mod_Prepared_Step(&Volt, Param->Cfg.Bridge, Param->Base.Duty,
                                         In->Dc_Bus_Volt_Meas, Min, &Out->Mod);
                if (is_Modulated) return PE_GATE_PWM;
            }
        } else if (!is_Unit) Out->Ctrl = Empty_Ctrl;
        if (!is_Unit) Out->Mod = Empty_Mod;
        Out->Flt |= PE_F_CONTROL;
    }
    return PE_GATE_PWM;
}

static bool Cur_Cmd_Publish(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, Enum_Gate e_Gate, Struct_Drive_Out *Out,
                            const Struct_Range *Prepared, Enum_Mtr_Path e_Path)
{
    /* 返回母线是否可用。整拍入口另外登记母线故障。 */
    if (e_Path != PE_PATH_ACTIVE && In->Bus_Mask != 3) {
        if (e_Gate == PE_GATE_PWM && !Out->Flt && !Out->is_Waiting) {
            if (e_Path == PE_PATH_UNIT) Out->Cmd = Empty_Cmd;
            Out->Flt |= PE_F_COMMAND;
        }
        return false;
    }
    if (e_Gate != PE_GATE_PWM || Out->Flt || Out->is_Waiting) return true;
    if (e_Path == PE_PATH_UNIT) Out->Cmd = Empty_Cmd;
    else if (In->Cmd.e_Src == PE_SPEED && !Out->is_Spd_Called) {
        /* 首发未到期时已等待。保持拍只需判断历史时效。 */
        if (In->Now - State->Ctrl.Spd.Time >= Param->Cfg.Cmd_Time) {
            Out->Flt |= PE_F_COMMAND;
            return true;
        }
    }
    if (!Cur_Cmd_Path_Step(Param, In, Out->Motion, &State->Ctrl.Spd, &Out->Cmd, Prepared, e_Path))
        Out->Flt |= PE_F_COMMAND;
    else {
        State->Ctrl.is_Published = true;
        Out->is_Limited = State->Ctrl.Spd.is_Limited || Out->Cmd.Point.is_Derated ||
                       Out->Cmd.Point.is_Injection_Removed;
    }
    return true;
}

void Mtr_Ctrl_Cmd_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                       const Struct_Drive_In *In, Enum_Gate e_Gate, Struct_Drive_Out *Out)
{
    (void)Cur_Cmd_Publish(State, Param, In, e_Gate, Out, NULL, PE_PATH_UNIT);
}

void Mtr_Ctrl_Finish(Struct_Drive_State *State, Enum_Gate e_Gate, Struct_Drive_Out *Out)
{
    Out->Req.Bootstrap_ID = State->Bootstrap.ID;
    if (e_Gate != PE_GATE_PWM || Out->Flt) {
        State->Ctrl.Spd = Stopped.Spd;
        State->Ctrl.is_Published = false;
        Out->Cmd.is_Valid = false;
    }
}

void Mtr_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   bool is_Spd_Due, float Old_Spd, Struct_Drive_Out *Out)
{
    Mtr_Ctrl_Path_Step(State, Param, In, is_Spd_Due, Old_Spd, Out, PE_PATH_UNIT);
}

void Mtr_Ctrl_Path_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                        const Struct_Drive_In *In, bool is_Spd_Due, float Old_Spd, Struct_Drive_Out *Out,
                        Enum_Mtr_Path e_Path)
{
#if PE_INTEGRATION_TEST
    IT_Cur = (Struct_Cur_Trace){.Inst = In->Inst, .Evt = In->Evt};
#endif
    /* 整拍已接收命令。独立速度拍共用一次交集，其他独立给定由首次消费者处理。 */
    Struct_Range Trq_Lim;
    const Struct_Range *Shared = NULL;
    if (e_Path == PE_PATH_ACTIVE) {
        /* acquire 同源限矩，允许的在线切版只修改速度斜率。 */
        Shared = &Param->Cfg.Search.Trq;
    } else if (State->e_Mode == PE_RUN && !Out->Flt &&
        (e_Path != PE_PATH_UNIT || (State->e_Src == PE_SPEED && is_Spd_Due &&
         isfinite(In->Cmd.Target) && isfinite(Old_Spd) && In_Range(0, In->Cmd.Trq)))) {
        Trq_Lim = Trq_Range_Intersect(Param, In);
        Shared = &Trq_Lim;
    }
    Enum_Gate e_Gate = PE_GATE_OFF;
    if (e_Path != PE_PATH_ACTIVE || State->e_Mode != PE_STANDBY) {
        if (State->e_Mode == PE_BOOTSTRAP && !State->Bootstrap.is_Exiting) e_Gate = PE_GATE_BOOT;
        if (State->e_Mode == PE_RUN && !Out->Flt) {
            e_Gate = PE_GATE_PWM;
            if (State->e_Src == PE_SPEED) {
                if (is_Spd_Due) {
                    Out->is_Spd_Called = true;
                    Out->Spd_Fbk = Old_Spd;
                    /* 整拍首发与 PI 共用拍初反馈。独立入口沿用调用者提供的初值。 */
                    if (!State->Ctrl.is_Published && e_Path != PE_PATH_UNIT) State->Ctrl.Spd.Ramp = Old_Spd;
                    if (!Shared || !Spd_Reg_Step(&State->Ctrl.Spd, Param, In, *Shared, Old_Spd))
                        Out->Flt |= PE_F_COMMAND;
                } else if (!State->Ctrl.is_Published && !State->Ctrl.Spd.is_Valid) Out->is_Waiting = true;
            }
        }
        if (!Cur_Cmd_Publish(State, Param, In, e_Gate, Out, Shared, e_Path)) Out->Flt |= PE_F_BUS;
    }
    if (e_Path == PE_PATH_UNIT) {
        static const Struct_Actuation Idle = {0};
        Out->Req = Idle;
        Out->is_Loop_Called = false;
        if (In->Trip_Mask) Out->Flt |= PE_F_TRIP;
    }
    /* 外来原值可能含高位，不能用诊断合成后的六位代替。 */
    if (e_Path != PE_PATH_ACTIVE && In->Valid_Mask != 63) Out->Flt |= PE_F_SENSOR;
    Out->Req.Evt = In->Evt;
    Out->Req.Inst = In->Inst;
    Out->Req.Ver = Param->Ver;
    Out->Old = State->Ctrl.Cur.Integral;
    Enum_Gate e_Commit = e_Gate;
    if (!Out->Flt) {
        if (e_Gate == PE_GATE_PWM) e_Commit = Cur_Loop_Step(&State->Ctrl.Cur, Param, In, Out, e_Path);
        else if (e_Gate == PE_GATE_BOOT) {
            if (Param->Cfg.is_Bootstrap) Out->Req.e_Gate = PE_GATE_BOOT;
            else Out->Flt |= PE_F_CONFIG;
        }
    }
    if (e_Path == PE_PATH_ACTIVE && !Out->is_Loop_Called) {
        /* 等待、首资格和中途退出都可能保留本拍已完成的给定或反馈。 */
        if (!Out->Cmd.is_Valid) Out->Cmd = Empty_Cmd;
        if (e_Commit != PE_GATE_PWM || Out->Flt) Out->Fbk = Empty_Fbk;
        Out->Ctrl = Empty_Ctrl;
        Out->Mod = Empty_Mod;
    }
    /* 预测失效只清电流资格。整拍退出由状态转换统一复位。 */
    Out->Req.Bootstrap_ID = State->Bootstrap.ID;
    if (e_Gate == PE_GATE_PWM && !Out->Flt) {
        Cur_Ctrl_Commit(&State->Ctrl.Cur, In, e_Commit, Out);
    } else {
        Out->Cmd.is_Valid = false;
        if (e_Path == PE_PATH_UNIT) Mtr_Ctrl_Rst(&State->Ctrl);
    }
}
