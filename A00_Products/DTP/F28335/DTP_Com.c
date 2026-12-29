/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_Com.c
 * @brief 双三相驱动的 CAN 命令接收、心跳监视与反馈组帧。
 */

#include "DTP_Com.h"
#include <math.h>
#include <string.h>

/** @brief 上条命令未消费时暂停出队，标识符、长度和心跳检查通过后再置就绪位。 */
void DTP_Com_Rx_Step(Struct_DTP_Com *Com)
{
    volatile Struct_CAN_FIFO *Rx = &Com->Rx;
    volatile Struct_CAN_Cmd *Cmd = &Com->Cmd;
    const uint16_t Read = Rx->Read;
    if (Cmd->is_Ready || Read == Rx->Write) return;
    const Struct_CAN_Rx Frame = Rx->Slot[Read & 1U];
    Rx->Read = (uint16_t)(Read + 1U);
    if ((Frame.ID & 0x9ffc0000UL) != (0x010UL << 18) || (Frame.Ctrl & 31U) != 4U) {
        ++Com->Rejected;
        return;
    }
    const uint16_t HB = (uint16_t)((Frame.MDL >> 8) & 255U);
    if (Com->is_Seen && HB == Com->Last_HB) {
        ++Com->Duplicate;
        return;
    }
    const int16_t Code = (int16_t)(Frame.MDL >> 16);
    Cmd->Request.is_Enb = (Frame.MDL & 1U) != 0;
    Cmd->Request.is_Rst = (Frame.MDL & 2U) != 0;
    Cmd->Request.e_Src = (Frame.MDL & 4U) ? PE_SPEED : PE_TORQUE;
    Cmd->Request.Target = (Frame.MDL & 4U) ? (float)Code : (float)Code / 100.0f;
    Cmd->is_Scope = (Frame.MDL & 8U) != 0;
    Cmd->Heartbeat = HB;
    Cmd->Rx_us = Frame.Rx_us;
    Cmd->is_Ready = true;
}

/**
 * @brief 按接收时间更新心跳记录和断联计数。
 *
 * 校零完成且已见心跳后才判超时。校零前已收到的心跳从校零完成时起算，
 * 此后按接收时标判断，接收与当前中断的时差按 32 位无符号 μs 回绕。
 * 截止前已接收且可见的变化优先。恰在截止到达时，本拍先报告断联。
 *
 * @param[in,out]  Com     当前实例的命令、心跳与反馈交接状态
 * @param[in]      is_New  是否有可用于更新心跳的新命令
 *
 * @retval true   本拍报告断联，包括新帧恰在截止时到达。
 * @retval false  本拍不报告断联。
 */
static bool DTP_Heartbeat_Step(Struct_DTP_Com *Com, bool is_New)
{
    const uint32_t Now = Com->Now;
    const uint32_t Rx = is_New ? Com->Cmd.Rx_us : Now;
    const bool is_Expired = Com->is_Calibrated && Com->is_Seen && !Com->is_Lost &&
        Now - Rx <= Now - Com->Last_us && Rx - Com->Last_us >= PE_HEARTBEAT_US;
    const bool was_Lost = Com->is_Lost;
    if (is_New) {
        /* 校零前收到的帧不能消耗监视时限。 */
        const bool is_Early = Com->is_Calibrated && (!Com->is_Seen || Com->Last_us == Com->Calib_us) &&
            Now - Rx > Now - Com->Calib_us;
        Com->Last_us = is_Early ? Com->Calib_us : Rx;
        Com->Last_HB = Com->Cmd.Heartbeat;
        Com->is_Seen = true;
        Com->is_Lost = false;
        Com->is_Scope = Com->Cmd.is_Scope;
    }
    if (Com->is_Seen && Com->is_Calibrated && !Com->is_Lost && Now - Com->Last_us >= PE_HEARTBEAT_US) {
        Com->is_Lost = true;
    }
    if (!was_Lost && (is_Expired || Com->is_Lost)) {
        Com->Lost_us = Now;
        ++Com->Lost_Cnt;
    }
    return is_Expired || Com->is_Lost;
}

/** @brief 先按接收时刻更新心跳，再取本地字段或切换后收到的 CAN 命令，换源时清空旧命令。 */
void DTP_Com_Take(Struct_DTP_Com *Com, const volatile Struct_Drive_Cmd_Ovrd *Ovrd, Struct_Drive_In *In,
                  const Struct_F28335_Raw *Raw, const Struct_Drive_Cfg *Cfg)
{
    const bool is_Local = Ovrd->enb;
    const Enum_Cmd_Input Input = is_Local ? PE_INPUT_OVRD : PE_INPUT_CAN;
    const uint32_t Now = Raw->IRQ_Time;
    Com->Now = Now;
    if (Raw->is_Bus_Off && !Com->is_Bus_Off) {
        ++Com->Bus_Off_Cnt;
        ++Com->Tx_Epoch;
    }
    Com->is_Bus_Off = Raw->is_Bus_Off;
    Struct_Drive_Cmd *Cmd = &In->Drive_Cmd;
    if (In->e_Cmd_Input != Input) {
        if (In->e_Cmd_Input != PE_INPUT_OTHER) {
            Com->Select_us = Now;
            Com->is_Switched = true;
        }
        *Cmd = (Struct_Drive_Cmd){0};
        In->e_Cmd_Input = Input;
    }
    In->is_Rst_Authorized = is_Local || Cfg->is_CAN_Rst_Authorized;
    const bool is_Ready = Com->Cmd.is_Ready;
    const bool is_New = is_Ready && (!Com->is_Lost ||
        (Now - Com->Cmd.Rx_us <= Now - Com->Lost_us && Now - Com->Cmd.Rx_us < PE_HEARTBEAT_US));
    In->is_Heartbeat_Lost = DTP_Heartbeat_Step(Com, is_New);
    Struct_DTP_Request Request;
    if (is_Local) {
        if (is_Ready) Com->Cmd.is_Ready = false;
        /* CCS 各字段独立生效。每拍只读一次模式，只取该模式的给定。 */
        Request.is_Enb = Ovrd->is_Enb;
        Request.is_Rst = Ovrd->is_Rst;
        Request.e_Src = Ovrd->e_Src;
        In->is_Drive_Cmd_New = true;
        if (Request.e_Src != PE_TORQUE && Request.e_Src != PE_SPEED) {
            *Cmd = (Struct_Drive_Cmd){0};
            return;
        }
        Request.Target = Request.e_Src == PE_TORQUE ? Ovrd->Trq_Target : Ovrd->Spd_Target;
        if (!isfinite(Request.Target)) {
            *Cmd = (Struct_Drive_Cmd){0};
            return;
        }
        Cmd->Time = Now;
    } else if (is_New && (!Com->is_Switched || Now - Com->Cmd.Rx_us <= Now - Com->Select_us)) {
        Request = Com->Cmd.Request;
        Com->is_Switched = false;
        Cmd->Time = Com->Cmd.Rx_us;
        Com->Cmd.is_Ready = false;
        In->is_Drive_Cmd_New = true;
    } else {
        if (is_Ready) Com->Cmd.is_Ready = false;
        In->is_Drive_Cmd_New = false;
        return;
    }
    Cmd->is_Valid = true;
    Cmd->Owner = (uint16_t)Input;
    Cmd->is_Enb = Request.is_Enb;
    Cmd->is_Rst = Request.is_Rst;
    Cmd->e_Src = Request.e_Src;
    Cmd->Target = Request.Target;
}

/**
 * @brief 分别冻结状态组与示波组，待发组尚未被取走时保留旧样本。
 *
 * 每 10 拍检查一次示波资格，每 100 拍先推进状态心跳。两组独立占用缓冲区，
 * 后台同一次打包的状态和示波数据可能来自不同控制拍。
 */
void DTP_Com_Publish(Struct_DTP_Com *Com, const Struct_Drive_In *In, const Struct_Drive_Out *Out,
                     const Struct_Drive_State *State, uint16_t Pos)
{
    if (++Com->Ticks % 10U) return;
    const bool is_Motor = In->is_Pos_Valid && Out->Motion.is_Spd_Ready && In->Cur_Phs_Valid_Mask == 63U &&
        In->ADC.is_Offs_Ready && In->is_Present;
    if (Com->Ticks == 100U) {
        Com->Ticks = 0;
        Com->DSP_HB = (Com->DSP_HB + 1U) & 255U;
        volatile Struct_DTP_Status *S = &Com->Status;
        if (S->is_Ready || Com->is_Bus_Off) ++Com->Tx_Dropped;
        else {
            S->Fault.Flt = State->Flt_Latched;
            S->Fault.Trip = State->Trip_Bridge_Mask;
            S->Fault.Bus = State->Bus_Latched;
            S->Fault.Bad = State->Bad_Phs_Mask;
            S->Fault.Over = State->Over_Phs_Mask;
            S->Bus_Valid = In->Dc_Bus_Volt_Valid_Mask;
            S->Bus[0] = In->Dc_Bus_Volt_Meas[0];
            S->Bus[1] = In->Dc_Bus_Volt_Meas[1];
            S->Heartbeat = Com->DSP_HB;
            S->Mode = (uint16_t)State->e_Mode;
            S->is_Motor = is_Motor;
            if (is_Motor) {
                S->Cur = In->Cur_Phs_Meas;
                S->Spd = Out->Motion.Spd;
                S->Theta_Mech = In->Theta_Mech;
            }
            S->is_Ready = true;
        }
    }
    if (!Com->is_Scope || !is_Motor || Com->is_Bus_Off) return;
    volatile Struct_DTP_Scope *S = &Com->Scope;
    if (S->is_Ready) {
        ++Com->Tx_Dropped;
        return;
    }
    for (int i = 0; i < 3; ++i) S->Cur[i] = In->Cur_Phs_Meas.X[i];
    S->Theta_Elec = Out->Motion.Theta_Elec;
    S->Omega_Elec = Out->Motion.Omega_Elec;
    S->Fbk = Out->Cur_Fbk;
    S->Cmd = Out->Cur_Cmd.is_Valid ? Out->Cur_Cmd.Point.Cur : (Struct_Axes){0};
    S->Spd_Cmd = In->Drive_Cmd.e_Src == PE_SPEED ? In->Drive_Cmd.Target : 0;
    S->Spd = Out->Motion.Spd;
    S->Pos = Pos;
    S->Mode = (uint16_t)State->e_Mode;
    S->is_Ready = true;
}

/** @brief 按协议位序编码桥别与相别，未实现的直流诊断位保持为零。 */
uint32_t DTP_Flt_Code(const volatile Struct_DTP_Flt *Flt)
{
    uint32_t Code = (Flt->Flt & PE_F_LINK) ? 1U : 0U;
    if (Flt->Flt & PE_F_TRIP) Code |= (Flt->Trip & 3U) << 1;
    Code |= Flt->Bus & 0x78U;
    /* 直流传感器与直流过流没有独立诊断，保留零。 */
    if (Flt->Flt & PE_F_SENSOR)
        for (unsigned i = 0; i < 6U; ++i)
            if (Flt->Bad & (1U << i)) Code |= 1UL << (i < 3U ? 10U-i : 19U-i);
    if (Flt->Flt & PE_F_PHASE) {
        if (Flt->Over & 7U) Code |= 1UL << 12;
        if (Flt->Over & 56U) Code |= 1UL << 18;
    }
    return Code;
}

/**
 * @brief 对有限码值作饱和与半码远离零舍入，累计越界次数。
 *
 * @param[in,out]  Tx     反馈发送状态及饱和计数
 * @param[in]      Value  缩放后的有限码值
 * @param[in]      Low    允许的最小码值
 * @param[in]      High   允许的最大码值
 *
 * @return 有符号结果的 16 位位型。
 */
static uint16_t CAN_Code(Struct_DTP_Tx *Tx, float Value, int16_t Low, int16_t High)
{
    /* 对有限实测值先检查饱和，再按半码远离零舍入。 */
    if (Value >= (float)High + 0.5f) { ++Tx->Saturated; return (uint16_t)High; }
    if (Value <= (float)Low - 0.5f) { ++Tx->Saturated; return (uint16_t)Low; }
    return (uint16_t)(int16_t)(Value < 0 ? Value - 0.5f : Value + 0.5f);
}

/** @brief 复制单精度浮点数的原始位型，返回 CAN 数据寄存器所需的 32 位字。 */
static uint32_t CAN_Float(float Value)
{
    uint32_t Word;
    memcpy(&Word, &Value, sizeof Word);
    return Word;
}

/**
 * @brief 将两个有符号码值分别量化并拼入同一数据字。
 *
 * @param[in,out]  Tx    反馈发送状态及饱和计数
 * @param[in]      Low   低半字对应的码值
 * @param[in]      High  高半字对应的码值
 *
 * @return 首个码占低 16 位的组合字。
 */
static uint32_t CAN_Pair(Struct_DTP_Tx *Tx, float Low, float High)
{
    const uint16_t L = CAN_Code(Tx, Low, INT16_MIN, INT16_MAX);
    const uint16_t H = CAN_Code(Tx, High, INT16_MIN, INT16_MAX);
    return L | ((uint32_t)H << 16);
}

/**
 * @brief 将同一绕组的三相电流作等幅 Clarke 变换。
 *
 * @param[in]   Cur    同一绕组按相序排列的三相电流，A
 * @param[out]  Alpha  静止坐标系 α 轴电流，A
 * @param[out]  Beta   静止坐标系 β 轴电流，A
 */
static void CAN_Clarke(const volatile float *Cur, float *Alpha, float *Beta)
{
    *Alpha = (2.0f * Cur[0] - Cur[1] - Cur[2]) * (1.0f/3.0f);
    *Beta = (Cur[1] - Cur[2]) * 0.57735026919f;
}

/** @brief 按待发位分组占用发送区，离线或发送代次改变时作废旧数据。 */
void DTP_Com_Pack(Struct_DTP_Com *Com)
{
    Struct_DTP_Tx *Tx = &Com->Tx;
    volatile Struct_DTP_Status *S = &Com->Status;
    volatile Struct_DTP_Scope *P = &Com->Scope;
    const uint16_t Epoch = Com->Tx_Epoch;
    if (Epoch != Tx->Epoch || Com->is_Bus_Off) {
        Tx->Pending = 0;
        Tx->Epoch = Epoch;
        S->is_Ready = P->is_Ready = false;
        return;
    }
    if (S->is_Ready && !(Tx->Pending & 3U)) {
        uint32_t High = S->Heartbeat | ((uint32_t)S->Mode * 0x1100UL);
        for (unsigned j = 0; j < 2; ++j) {
            const uint16_t Code = (S->Bus_Valid & (1U << j)) ? CAN_Code(Tx, S->Bus[j]/3.0f, 0, 254) : 255U;
            High |= (uint32_t)Code << (16U + j*8U);
        }
        Tx->Data[PE_CAN_E0] = (Struct_CAN_Data){DTP_Flt_Code(&S->Fault), High};
        Tx->Pending |= 1U;
        if (S->is_Motor) {
            uint32_t Word = CAN_Code(Tx, S->Theta_Mech*40.0f, 0, 255);
            Word |= (uint32_t)(CAN_Code(Tx, S->Spd/25.0f, -128, 127) & 255U) << 8;
            for (unsigned j = 0; j < 2; ++j) {
                float Alpha, Beta;
                CAN_Clarke(&S->Cur.X[3*j], &Alpha, &Beta);
                Word |= (uint32_t)CAN_Code(Tx, sqrtf(Alpha*Alpha+Beta*Beta)*10.0f, 0, 255) << (16U + j*8U);
            }
            Tx->Data[PE_CAN_E1] = (Struct_CAN_Data){Word, 0};
            Tx->Pending |= 2U;
        }
        S->is_Ready = false;
    }
    if (!Com->is_Scope) {
        Tx->Pending &= 3U;
        P->is_Ready = false;
    } else if (P->is_Ready && !(Tx->Pending & 0x7cU)) {
        float Alpha, Beta;
        Struct_Dq Fbk[2], Cmd[2];
        const Struct_Axes F = P->Fbk, C = P->Cmd;
        CAN_Clarke(P->Cur, &Alpha, &Beta);
        if (iTransCmdm(&F, Fbk) && iTransCmdm(&C, Cmd)) {
            Tx->Data[PE_CAN_F0] = (Struct_CAN_Data){CAN_Float(Alpha), CAN_Float(Beta)};
            Tx->Data[PE_CAN_F1] = (Struct_CAN_Data){CAN_Float(P->Theta_Elec), CAN_Float(P->Omega_Elec)};
            Tx->Data[PE_CAN_F2].MDL = CAN_Pair(Tx, Fbk[0].Qx*200, Cmd[0].Qx*200);
            Tx->Data[PE_CAN_F2].MDH = CAN_Pair(Tx, Fbk[0].Dx*200, Cmd[0].Dx*200);
            /* F3 的线序为通道 10、11、12、9。 */
            Tx->Data[PE_CAN_F3].MDL = CAN_Pair(Tx, Cmd[1].Qx*200, Fbk[1].Dx*200);
            Tx->Data[PE_CAN_F3].MDH = CAN_Pair(Tx, Cmd[1].Dx*200, Fbk[1].Qx*200);
            Tx->Data[PE_CAN_F4].MDL = CAN_Pair(Tx, P->Spd_Cmd, P->Spd);
            Tx->Data[PE_CAN_F4].MDH = P->Pos | ((uint32_t)P->Mode << 16);
            Tx->Pending |= 0x7cU;
        }
        P->is_Ready = false;
    }
}
