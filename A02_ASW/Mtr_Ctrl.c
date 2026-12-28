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
static const Struct_Cur_Cmd Empty_Cur_Cmd = {0};
static const Struct_Axes Empty_Cur_Fbk = {{0}};
static const Struct_Cur_Reg Empty_Cur_Reg = {0};
static const Struct_Mod Empty_PWM_Mod = {0};

bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Theta_Mech,
                     uint32_t Time, Struct_Motion *Out)
{
    if (!(Theta_Mech >= 0 && Theta_Mech < PE_TAU_F)) return false;
    Struct_Motion Value = {0};
    Value.Theta_Elec = Ang_Wrap(Theta_Mech*Param->Mtr.Np + Param->Cfg.Theta_Elec_Offs);
    if (!isfinite(Value.Theta_Elec)) return false;
    if (State->is_Pos_Seen) {
        const uint16_t Last = State->Index;
        /* 单拍诊断只使用相邻真实位置，保护首值取第一段实际速度。 */
        float Delta = Theta_Mech - State->Theta_Mech[Last];
        if (Delta > PE_PI_F) Delta -= PE_TAU_F;
        else if (Delta < -PE_PI_F) Delta += PE_TAU_F;
        if (Time - State->Time != Param->Cfg.PWM_Period || fabsf(Delta) > Param->Cfg.Theta_Mech_Step_Max) return false;
        const float Spd = Delta*Param->Spd_Prot_Scale;
        State->Spd_Prot = State->Spd_Ctrl_Fil_2.is_Valid && Param->Spd_Prot_Fil_Coff < 1 ?
            State->Spd_Prot + Param->Spd_Prot_Fil_Coff*(Spd - State->Spd_Prot) : Spd;

        /* 下一槽保存十拍前的机械角。初始零槽由 INIT 期间的连续采样自然覆盖。 */
        const uint16_t Next = Last+1U == PE_MOTION_WINDOW ? 0U : Last+1U;
        float Gap = Theta_Mech - State->Theta_Mech[Next];
        if (Gap > PE_PI_F) Gap -= PE_TAU_F;
        else if (Gap < -PE_PI_F) Gap += PE_TAU_F;
        const float A = Param->Spd_Ctrl_Fil_Coff;
        State->Spd_Ctrl_Fil_1 += A*(Gap*Param->Spd_Ctrl_Scale - State->Spd_Ctrl_Fil_1);
        Value.Spd = State->Spd_Ctrl_Fil_2.Value + A*(State->Spd_Ctrl_Fil_1 - State->Spd_Ctrl_Fil_2.Value);
        Value.Omega_Elec = Value.Spd*Param->Omega_Elec_Scale;
        Value.is_Spd_Ready = true;
        State->Spd_Ctrl_Fil_2 = (Struct_Fil){Value.Spd, true};
        State->Index = Next;
    }
    State->is_Pos_Seen = true;
    State->Theta_Mech[State->Index] = Theta_Mech;
    State->Time = Time;
    *Out = Value;
    return true;
}

/* Time_Offs 以 s 计，在扣除绕组相移前保留未回绕的电角预测值。 */
static inline float Theta_Elec_At(float Time_Offs, Struct_Motion Motion)
{
    return Motion.Theta_Elec + Motion.Omega_Elec*Time_Offs;
}

static bool Phs_Ang_Pred_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing,
                              Struct_Motion Motion, bool is_Local, Struct_Phs_Ang *Out)
{
    const uint32_t Bound = Param->Cfg.Pred_Time;
    /* 本地时序由 acquire 构造，准入已确认周期在外推窗内。 */
    if (is_Local) {
        if (Timing->Center_Time[0] - Timing->Pos_Time > Bound) return false;
        const float Theta_Sample = Theta_Elec_At(Param->Sample_Time_Offs, Motion);
        const float Theta_Center = Theta_Elec_At(Param->Center_Time_Offs, Motion);
        Out->Theta_Sample[0] = Ang_Wrap(Theta_Sample);
        Out->Theta_Center[0] = Ang_Wrap(Theta_Center);
        /* 本地作用中心至多外推 1.5 周期，采样时差仍需单独核对。 */
        return isfinite(Out->Theta_Sample[0]) && Theta_Sample - Param->Wdg_Shift >= -128.0f*PE_TAU_F;
    }
    /* 外来时刻允许跨 uint32_t 回绕，要求各时刻在同一局部时间窗。 */
    if ((Timing->Sample_Time[1] - Timing->Sample_Time[0] > Param->Cfg.Skew_Time) &&
        (Timing->Sample_Time[0] - Timing->Sample_Time[1] > Param->Cfg.Skew_Time)) return false;
    Struct_Phs_Ang Ang;
    for (int j = 0; j < 2; ++j) {
        const float Wdg_Shift = j ? Param->Wdg_Shift : 0;
        if (Timing->Center_Time[j] - Timing->Load_Time > Bound) return false;
        const uint32_t Sample_Delta = Timing->Sample_Time[j] - Timing->Pos_Time;
        const uint32_t Center_Delta = Timing->Center_Time[j] - Timing->Pos_Time;
        if ((Sample_Delta > Bound && 0U - Sample_Delta > Bound) ||
            (Center_Delta > Bound && 0U - Center_Delta > Bound)) return false;
        /* 两个有符号偏移均以 μs 计。 */
        const float Sample_Offs = Sample_Delta <= Bound ? (float)Sample_Delta : -(float)(0U - Sample_Delta);
        const float Center_Offs = Center_Delta <= Bound ? (float)Center_Delta : -(float)(0U - Center_Delta);
        Ang.Theta_Sample[j] = Ang_Wrap(Theta_Elec_At(Sample_Offs*1e-6f, Motion) - Wdg_Shift);
        Ang.Theta_Center[j] = Ang_Wrap(Theta_Elec_At(Center_Offs*1e-6f, Motion) - Wdg_Shift);
        if (!isfinite(Ang.Theta_Sample[j]) || !isfinite(Ang.Theta_Center[j])) return false;
    }
    *Out = Ang;
    return true;
}

bool Phs_Ang_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing, Struct_Motion Motion,
                  Struct_Phs_Ang *Out)
{
    return Param && Timing && Out && Motion.is_Spd_Ready && Phs_Ang_Pred_Step(Param, Timing, Motion, false, Out);
}

/* 速度、转矩共用已构建的对称步长。目标、增量和更新值是三个不同的量。 */
static inline Struct_Scalar Ramp_By_Inc_Step(float Req, Struct_Range Range, float Inc, float *State)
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
    float Next = State->Spd_Ramp;
    const Struct_Scalar Ramp = Ramp_By_Inc_Step(In->Drive_Cmd.Target, (Struct_Range){-Cfg->Spd_Max, Cfg->Spd_Max},
                                      Param->Spd_Inc, &Next);
    if (!Ramp.is_Valid) return false;
    if (Trq_Lim.Low == Trq_Lim.High) {
        State->Trq_Cmd = 0;
        State->is_Limited = true;
    } else {
        float Raw;
        if (!PI_Axis_Step(Ramp.Value - Old_Spd, Cfg->Spd_Kp, Param->Spd_Ki_Ts, Trq_Lim.Low,
                          Trq_Lim.High, State->Integral, &State->Trq_Cmd, &State->Integral, &Raw)) return false;
        State->is_Limited = Ramp.is_Limited || State->Trq_Cmd != Raw;
    }
    State->Spd_Ramp = Next;
    State->is_Valid = true;
    State->Evt = In->Evt;
    State->Time = In->Now;
    return true;
}

bool Spd_Ctrl_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   Struct_Range Trq_Lim, float Old_Spd)
{
    return State && Param && In && In_Range(0, Trq_Lim) && isfinite(Old_Spd) &&
           isfinite(In->Drive_Cmd.Target) && Spd_Reg_Step(State, Param, In, Trq_Lim, Old_Spd);
}

bool Trq_Cmd_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, Struct_Range Trq_Lim,
                  float Trq_Req, float *Trq)
{
    if (!State || !Param || !Trq || !In_Range(0, Trq_Lim) || !isfinite(Trq_Req)) return false;
    const Struct_Scalar Result = Ramp_By_Inc_Step(Trq_Req, Trq_Lim, Param->Trq_Inc, &State->Trq_Ramp);
    if (!Result.is_Valid) return false;
    *Trq = Result.Value;
    return true;
}

static Struct_Range Trq_Range_Intersect(const Struct_Drive_Param *Param, const Struct_Drive_In *In)
{
    const Struct_Range Trq_Lim_Cfg = Param->Cfg.Cur_Cmd_Cfg.Trq_Lim, Trq_Lim_Cmd = In->Drive_Cmd.Trq_Lim;
    return (Struct_Range){fmaxf(Trq_Lim_Cfg.Low, Trq_Lim_Cmd.Low), fminf(Trq_Lim_Cfg.High, Trq_Lim_Cmd.High)};
}

/* 调用方只在给定对象无效时进入。交集仅在活动组的 RUN 拍预先形成。 */
static bool Cur_Cmd_Path_Step(const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                              Struct_Motion Motion, Struct_Spd_State *State, Struct_Cur_Cmd *Out,
                              const Struct_Range *Trq_Lim_Prepared, Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
    if (e_Path == PE_PATH_UNIT) {
        if (!Drive_Cmd->is_Valid || !In->Inst || !Drive_Cmd->Owner || In->Ver != Param->Ver ||
            In->Now - Drive_Cmd->Time >= Param->Cfg.Cmd_Time ||
            !Motion.is_Spd_Ready || (!Trq_Lim_Prepared && !In_Range(0, Drive_Cmd->Trq_Lim))) return false;
    }
    if (e_Path == PE_PATH_FRAME && !Motion.is_Spd_Ready) return false;
    const Struct_Range Trq_Lim = Trq_Lim_Prepared ? *Trq_Lim_Prepared : Trq_Range_Intersect(Param, In);
    uint32_t Origin = In->Evt;
    float Trq = 0, Trq_Req = 0;
    const Struct_Dq *Direct = NULL;
    if (Drive_Cmd->e_Src == PE_DIRECT) {
        Direct = &Drive_Cmd->Direct;
        if (e_Path == PE_PATH_UNIT && (!Drive_Cmd->is_Direct_Authorized ||
            !isfinite(Direct->Dx) || !isfinite(Direct->Qx))) return false;
    } else {
        if (Drive_Cmd->e_Src == PE_SPEED) {
            if (e_Path == PE_PATH_UNIT && (!State->is_Valid ||
                In->Now - State->Time >= Param->Cfg.Cmd_Time)) return false;
            Trq_Req = State->Trq_Cmd;
            Origin = State->Evt;
        } else {
            if (e_Path == PE_PATH_UNIT && Drive_Cmd->e_Src != PE_TORQUE) return false;
            Trq_Req = Drive_Cmd->Target;
        }
        if (e_Path == PE_PATH_UNIT && !isfinite(Trq_Req)) return false;
        const Struct_Scalar Result = Ramp_By_Inc_Step(Trq_Req, Trq_Lim, Param->Trq_Inc, &State->Trq_Ramp);
        if (!Result.is_Valid) return false;
        Trq = Result.Value;
    }
    /* 独立给定按历史顺序先推进斜坡，外来运动异常只阻止本次求解。 */
    if (e_Path == PE_PATH_UNIT) {
        if (!isfinite(Motion.Omega_Elec) || !(fabsf(Motion.Theta_Elec) <= 128.0f*PE_TAU_F)) return false;
    }
    Cur_Cmd_Gen_Prepared_Step(&Param->Mtr, &Param->Cfg.Cur_Cmd_Cfg, Trq_Lim, Param->Cfg.Bridge,
                              &Param->Base, Motion.Omega_Elec, Motion.Theta_Elec, Trq, Direct, &Out->Point);
    Out->Point.is_Derated |= Trq != Trq_Req;
    Out->Trq_Read = Trq_Req;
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
    *Out = Empty_Cur_Cmd;
    return Param && In && Spd_State &&
           Cur_Cmd_Path_Step(Param, In, Motion, Spd_State, Out, NULL, PE_PATH_UNIT);
}

static const Struct_Mtr_Ctrl_State Stopped = {0};

void Mtr_Ctrl_Rst(Struct_Mtr_Ctrl_State *State)
{
    *State = Stopped;
}

void Cur_Ctrl_Commit(Struct_Cur_Ctrl_State *State, const Struct_Drive_In *In, Enum_Gate e_Gate, bool is_Boot_Hold,
                     Struct_Drive_Out *Out)
{
    if (Out->Flt || e_Gate != PE_GATE_PWM) {
        *State = Stopped.Cur;
        return;
    }
    State->is_Fbk_Pre_Valid = true;
    if (Out->is_Cur_Ctrl_Called || is_Boot_Hold) {
        Struct_Actuation *Gate_Req = &Out->Gate_Req;
        Gate_Req->e_Gate = PE_GATE_PWM;
        Gate_Req->Load_ID = In->Time.Load_ID;
        Gate_Req->Clk = In->Time.Clk;
        if (is_Boot_Hold) {
            const Struct_Phs Half = {{0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f}};
            Gate_Req->Duty = Half;
        } else Gate_Req->Duty = Out->PWM_Mod.Duty;
        Gate_Req->is_Permit = Gate_Req->is_Valid = true;
    }
    if (Out->is_Cur_Ctrl_Called) {
        Out->is_Ctrl_Limited |= Out->Cur_Reg.PI_Lim_Mask != 0;
        /* 任一桥跨度饱和时只保持四轴积分，下一拍仍按有效前拍调节。 */
        if (Out->PWM_Mod.Span_Lim_Mask) Out->is_Ctrl_Limited = true;
        else State->Integral = Out->Cur_Reg.Integral_Cand;
    } else {
        State->Integral = Stopped.Cur.Integral;
    }
}

/* 仅处理已获准的 PWM。返回提交门极，正式状态由调用者统一写回。 */
static Enum_Gate Cur_Loop_Step(const Struct_Cur_Ctrl_State *State, const Struct_Drive_Param *Param,
                               const Struct_Drive_In *In, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path,
                               bool is_Boot_Run_Entry)
{
    Struct_Phs_Ang Ang;
    if (e_Path != PE_PATH_ACTIVE && Out->is_Waiting && !Out->Motion.is_Spd_Ready) return PE_GATE_OFF;
    if (!Phs_Ang_Pred_Step(Param, &In->Time, Out->Motion, e_Path == PE_PATH_ACTIVE, &Ang))
        return PE_GATE_OFF;
    /* 采样与作用中心各判一次；独立电机入口仍逐组使用传入的预测角。 */
    const Struct_Timing *Timing = &In->Time;
    const bool is_Same_Sample = e_Path == PE_PATH_ACTIVE ||
        (e_Path == PE_PATH_FRAME && Timing->Sample_Time[0] == Timing->Sample_Time[1]);
#if PE_INTEGRATION_TEST
    IT_Cur.Theta_Sample = Ang.Theta_Sample[0];
    IT_Cur.Theta_Center = Ang.Theta_Center[0];
    IT_Cur.is_Same_Sample = is_Same_Sample;
    IT_Cur.is_Sampled = true;
#endif
    if (!Phs_To_Axes_Prepared(&In->Cur_Phs_Meas, Ang.Theta_Sample, is_Same_Sample, &Out->Cur_Fbk)) {
        Out->Flt |= PE_F_SENSOR;
    } else if (!is_Boot_Run_Entry && State->is_Fbk_Pre_Valid && !Out->is_Waiting) {
        /* 整拍独占输出直到返回。独立入口只在该级成功后覆盖调用者的结果。 */
        const bool is_Unit = e_Path == PE_PATH_UNIT;
        const Struct_Axes *Ref = &Out->Cur_Cmd.Point.Cur;
        const float Omega_Elec = Out->Motion.Omega_Elec, Min = Param->Cfg.Mod.Dc_Bus_Volt_Min;
        Struct_Phs Volt;
        Out->is_Cur_Ctrl_Called = true;
        const bool is_OK = is_Unit ?
            Cur_Ctrl_Staged_Step(&Param->Mtr, &Param->Gain, Ref,
                                 &Out->Cur_Fbk, Omega_Elec, &State->Integral, &Out->Cur_Reg) :
            Cur_Ctrl_Prepared_Step(&Param->Mtr, &Param->Gain, Ref,
                                   &Out->Cur_Fbk, Omega_Elec, &State->Integral, &Out->Cur_Reg);
        if (is_OK) {
            const bool is_Same_Center = e_Path == PE_PATH_ACTIVE ||
                (e_Path == PE_PATH_FRAME && Timing->Center_Time[0] == Timing->Center_Time[1]);
            if (Axes_To_Phs_Prepared(&Out->Cur_Reg.Volt_Cmd, Ang.Theta_Center, is_Same_Center, &Volt)) {
#if PE_INTEGRATION_TEST
                IT_Cur.Volt_Phs_Cmd = Volt;
                IT_Cur.is_Same_Center = is_Same_Center;
                IT_Cur.is_Transformed = true;
#endif
                const bool is_Modulated = is_Unit ?
                    PWM_Mod_Staged_Step(&Volt, Param->Cfg.Bridge, In->Dc_Bus_Volt_Meas,
                                        Min, &Out->PWM_Mod) :
                    PWM_Mod_Prepared_Step(&Volt, Param->Cfg.Bridge, Param->Base.Duty,
                                         In->Dc_Bus_Volt_Meas, Min, &Out->PWM_Mod);
                if (is_Modulated) return PE_GATE_PWM;
            }
        } else if (!is_Unit) Out->Cur_Reg = Empty_Cur_Reg;
        if (!is_Unit) Out->PWM_Mod = Empty_PWM_Mod;
        Out->Flt |= PE_F_CONTROL;
    }
    return PE_GATE_PWM;
}

/* 无须给定时也返回 true，只有 Cur_Cmd.is_Valid 表示本拍已发布。 */
static bool Cur_Cmd_Publish(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, Enum_Gate e_Gate, Struct_Drive_Out *Out,
                            const Struct_Range *Trq_Lim_Prepared, Enum_Mtr_Path e_Path)
{
    if (e_Gate != PE_GATE_PWM || Out->Flt || Out->is_Waiting) return true;
    if (e_Path == PE_PATH_UNIT) Out->Cur_Cmd = Empty_Cur_Cmd;
    if (!Cur_Cmd_Path_Step(Param, In, Out->Motion, &State->Ctrl.Spd, &Out->Cur_Cmd, Trq_Lim_Prepared, e_Path))
        return false;
    State->Ctrl.is_Cur_Cmd_Published = true;
    Out->is_Ctrl_Limited = State->Ctrl.Spd.is_Limited || Out->Cur_Cmd.Point.is_Derated ||
                      Out->Cur_Cmd.Point.is_Injection_Removed;
    return true;
}

void Mtr_Ctrl_Cmd_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                       const Struct_Drive_In *In, Enum_Gate e_Gate, Struct_Drive_Out *Out)
{
    (void)Cur_Cmd_Publish(State, Param, In, e_Gate, Out, NULL, PE_PATH_UNIT);
}

void Mtr_Ctrl_Finish(Struct_Drive_State *State, Enum_Gate e_Gate, Struct_Drive_Out *Out)
{
    if (e_Gate != PE_GATE_PWM || Out->Flt || (!Out->is_Waiting && !Out->Cur_Cmd.is_Valid)) {
        State->Ctrl.Spd = Stopped.Spd;
        State->Ctrl.is_Cur_Cmd_Published = false;
        Out->Cur_Cmd.is_Valid = false;
    }
}

void Mtr_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   bool is_Spd_Due, float Old_Spd, Struct_Drive_Out *Out)
{
    Mtr_Ctrl_Path_Step(State, Param, In, is_Spd_Due, Old_Spd, false, Out, PE_PATH_UNIT);
}

void Mtr_Ctrl_Path_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                        const Struct_Drive_In *In, bool is_Spd_Due, float Old_Spd, bool is_Boot_Run_Entry, Struct_Drive_Out *Out,
                        Enum_Mtr_Path e_Path)
{
#if PE_INTEGRATION_TEST
    IT_Cur = (Struct_Cur_Trace){.Inst = In->Inst, .Evt = In->Evt};
#endif
    /* 整拍已接收命令。独立速度拍共用一次交集，其他独立给定由首次消费者处理。 */
    Struct_Range Trq_Lim;
    const Struct_Range *Trq_Lim_Shared = NULL;
    if (e_Path == PE_PATH_ACTIVE) {
        /* acquire 同源限矩，允许的在线切版只修改速度斜率。 */
        Trq_Lim_Shared = &Param->Cfg.Cur_Cmd_Cfg.Trq_Lim;
    } else if (State->e_Mode == PE_RUN && !Out->Flt &&
        (e_Path != PE_PATH_UNIT || (State->e_Src == PE_SPEED && is_Spd_Due &&
         isfinite(In->Drive_Cmd.Target) && isfinite(Old_Spd) && In_Range(0, In->Drive_Cmd.Trq_Lim)))) {
        Trq_Lim = Trq_Range_Intersect(Param, In);
        Trq_Lim_Shared = &Trq_Lim;
    }
    Enum_Gate e_Gate = PE_GATE_OFF;
    if (e_Path != PE_PATH_ACTIVE || State->e_Mode != PE_STANDBY) {
        if (State->e_Mode == PE_BOOTSTRAP) e_Gate = PE_GATE_BOOT;
        if (State->e_Mode == PE_RUN && !Out->Flt) {
            e_Gate = PE_GATE_PWM;
            if (State->e_Src == PE_SPEED) {
                if (is_Spd_Due) {
                    Out->is_Spd_Ctrl_Called = true;
                    Out->Spd_Fbk = Old_Spd;
                    /* 整拍首发与 PI 共用拍初反馈。独立入口沿用调用者提供的初值。 */
                    if (!State->Ctrl.is_Cur_Cmd_Published && e_Path != PE_PATH_UNIT) State->Ctrl.Spd.Spd_Ramp = Old_Spd;
                    if (!Trq_Lim_Shared || !Spd_Reg_Step(&State->Ctrl.Spd, Param, In, *Trq_Lim_Shared, Old_Spd)) {
                        /* 到期未更新，后续保持拍不得复用上一次的转矩。 */
                        State->Ctrl.Spd = Stopped.Spd;
                        e_Gate = PE_GATE_OFF;
                    }
                } else if (!State->Ctrl.Spd.is_Valid) Out->is_Waiting = true;
            }
        }
        if (e_Path != PE_PATH_ACTIVE && In->Dc_Bus_Volt_Valid_Mask != 3) Out->Flt |= PE_F_BUS;
        if (!Cur_Cmd_Publish(State, Param, In, e_Gate, Out, Trq_Lim_Shared, e_Path)) e_Gate = PE_GATE_OFF;
    }
    if (e_Path == PE_PATH_UNIT) {
        static const Struct_Actuation Idle = {0};
        Out->Gate_Req = Idle;
        Out->is_Cur_Ctrl_Called = false;
        if (In->Trip_Bridge_Mask) Out->Flt |= PE_F_TRIP;
    }
    /* 外来原值可能含高位，不能用诊断合成后的六位代替。 */
    if (e_Path != PE_PATH_ACTIVE && In->Cur_Phs_Valid_Mask != 63) Out->Flt |= PE_F_SENSOR;
    Out->Gate_Req.Evt = In->Evt;
    Out->Gate_Req.Inst = In->Inst;
    Out->Gate_Req.Ver = Param->Ver;
    Out->Cur_Integral_Old = State->Ctrl.Cur.Integral;
    Enum_Gate e_Commit = e_Gate;
    if (!Out->Flt) {
        if (e_Gate == PE_GATE_PWM)
            e_Commit = Cur_Loop_Step(&State->Ctrl.Cur, Param, In, Out, e_Path, is_Boot_Run_Entry);
        else if (e_Gate == PE_GATE_BOOT) {
            if (Param->Cfg.is_Bootstrap) {
                Out->Gate_Req.e_Gate = PE_GATE_BOOT;
                Out->Gate_Req.Load_ID = In->Time.Load_ID;
                Out->Gate_Req.Clk = In->Time.Clk;
                Out->Gate_Req.is_Valid = Out->Gate_Req.is_Permit = true;
            }
            else Out->Flt |= PE_F_CONFIG;
        }
    }
    if (e_Path == PE_PATH_ACTIVE && !Out->is_Cur_Ctrl_Called) {
        /* 等待、首资格和中途退出都可能保留本拍已完成的给定或反馈。 */
        if (!Out->Cur_Cmd.is_Valid) Out->Cur_Cmd = Empty_Cur_Cmd;
        if (e_Commit != PE_GATE_PWM || Out->Flt) Out->Cur_Fbk = Empty_Cur_Fbk;
        Out->Cur_Reg = Empty_Cur_Reg;
        Out->PWM_Mod = Empty_PWM_Mod;
    }
    /* 预测失效只清电流资格。整拍退出由状态转换统一复位。 */
    const bool is_Boot_Hold = e_Commit == PE_GATE_PWM && !Out->Flt && !Out->is_Cur_Ctrl_Called &&
        (is_Boot_Run_Entry || (State->is_Boot_Run_Pending && Out->is_Waiting &&
                              !State->Ctrl.is_Cur_Cmd_Published));
    State->is_Boot_Run_Pending = is_Boot_Hold;
    if (e_Gate == PE_GATE_PWM && !Out->Flt) {
        Cur_Ctrl_Commit(&State->Ctrl.Cur, In, e_Commit, is_Boot_Hold, Out);
    } else {
        Out->Cur_Cmd.is_Valid = false;
        if (e_Path == PE_PATH_UNIT) Mtr_Ctrl_Rst(&State->Ctrl);
        else if (State->e_Mode == PE_RUN && !Out->Flt) State->Ctrl.Cur = Stopped.Cur;
    }
}
