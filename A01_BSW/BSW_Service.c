/* SPDX-License-Identifier: Apache-2.0 */
#include "BSW_Service_Internal.h"
#include <math.h>
#include <float.h>

bool Drive_Cmd_Pair_Step(uint16_t Enb_Mask, uint16_t Rst_Mask, bool is_Mapped, Struct_Drive_Cmd *Drive_Cmd)
{
    if (!Drive_Cmd) return false;
    const bool is_Valid = Drive_Cmd->is_Valid && is_Mapped && (Enb_Mask == 0 || Enb_Mask == 3) &&
        (Rst_Mask == 0 || Rst_Mask == 3) && !(Enb_Mask && Rst_Mask) &&
        (Drive_Cmd->e_Src == PE_TORQUE || Drive_Cmd->e_Src == PE_SPEED) &&
        isfinite(Drive_Cmd->Target) && In_Range(0, Drive_Cmd->Trq_Lim) &&
        (!Enb_Mask || Drive_Cmd->Trq_Lim.Low != Drive_Cmd->Trq_Lim.High);
    Drive_Cmd->is_Valid = is_Valid;
    Drive_Cmd->is_Enb = is_Valid && Enb_Mask == 3;
    Drive_Cmd->is_Rst = is_Valid && Rst_Mask == 3;
    return is_Valid;
}

bool ADC_Convert(uint16_t Code, Struct_ADC ADC_Calib, float *Value)
{
    if (!Value || !ADC_Calib.Max_Code || Code > ADC_Calib.Max_Code ||
        !In_Range(ADC_Calib.Zero, (Struct_Range){0, (float)ADC_Calib.Max_Code}) ||
        !isfinite(ADC_Calib.Scale) || ADC_Calib.Scale == 0) return false;
    const float Result = ((float)Code - ADC_Calib.Zero)*ADC_Calib.Scale;
    if (!isfinite(Result)) return false;
    *Value = Result;
    return true;
}

/* 板级兼容算法固定为 12 位、3 V、2.048 V 参考。运算顺序与原始帧路径相同。 */
#define ADC_LSB (3.0f / 4095.0f)
#define ADC_INV_REFERENCE_V (1.0f / 2.048f)

bool ADC_Prepare(const Struct_ADC_Cfg *Cfg, uint32_t Ver, Struct_ADC_Setup *Out)
{
    if (!Cfg || !Out || !Ver ||
        (Cfg->e_Zero_Src != PE_ADC_AUTO && Cfg->e_Zero_Src != PE_ADC_MANUAL) ||
        (Cfg->e_Gain_Src != PE_ADC_AUTO && Cfg->e_Gain_Src != PE_ADC_MANUAL) ||
        !(Cfg->Zero_Code >= 0 && Cfg->Zero_Code < 4095.0f) ||
        !(Cfg->Gain > 0)) return false;
    const float Scale = ADC_LSB*Cfg->Gain;
    /* 下游最大倍率小于 100，保证整段码域的工程量可表示。 */
    if (!(Scale > 0 && Scale <= FLT_MAX/(4095.0f*100.0f))) return false;
    *Out = (Struct_ADC_Setup){*Cfg, Scale, Ver};
    return true;
}

/* 码域和统一倍率在上游已校验，正常路径只判电压窗。 */
/* C28x 在八路循环内展开本函数，保留独立调用的外部符号。 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(ADC_Cur_Window_Step)
#endif
bool ADC_Cur_Window_Step(const Struct_ADC_Board *Board, float Volt, uint16_t Bit,
                         Struct_ADC_Quality *ADC_Quality)
{
    if (Volt <= Board->Action.Low) ADC_Quality->Low_Mask |= Bit;
    else if (Volt > Board->Action.High) ADC_Quality->High_Mask |= Bit;
    else if (!(ADC_Quality->Sat_Mask & Bit)) {
        if (Volt >= Board->Recovery.Low && Volt <= Board->Recovery.High) ADC_Quality->Recovery_Mask |= Bit;
        return true;
    }
    return false;
}

uint16_t ADC_Decode(const Struct_ADC_Board *Board, const Struct_ADC_Setup *Setup, Struct_ADC_Data *Frame,
                    Struct_ADC_Quality *ADC_Quality)
{
    const Struct_ADC_Cfg *Cfg = &Setup->Cfg;
    const uint16_t GND = Frame->Raw[10], Ref = Frame->Raw[11];
    Frame->Manual_Mask = (uint16_t)((Cfg->e_Zero_Src == PE_ADC_MANUAL ? 1U : 0U) |
                           (Cfg->e_Gain_Src == PE_ADC_MANUAL ? 2U : 0U));
    ADC_Quality->Received_Mask = 0xffU;
    /* 即使两项均为手动，参考异常也禁止本组换算。禁止沿用前一拍系数。 */
    if (Ref <= GND || Ref >= 4095U) {
        ADC_Quality->Reason = PE_ADC_REFERENCE;
        Frame->Scale = Frame->Gain = Frame->Zero_Code = 0;
        ADC_Quality->Failed_Mask = 0xffU;
        ADC_Quality->Bus_Failed_Mask = 3U;
        for (unsigned i = 0; i < 10; ++i) {
            Frame->Volt[i] = 0;
            if (Frame->Raw[Board->Pin[i]] != 4095U) continue;
            if (i < 8) ADC_Quality->Sat_Mask |= (uint16_t)(1U << i);
            else ADC_Quality->Bus_Sat_Mask |= (uint16_t)(1U << (i-8U));
        }
        return 0;
    }

    Frame->Zero_Code = Cfg->e_Zero_Src == PE_ADC_MANUAL ? Cfg->Zero_Code : (float)GND;
    if (Cfg->e_Gain_Src == PE_ADC_MANUAL) {
        Frame->Gain = Cfg->Gain;
        Frame->Scale = Setup->Manual_Scale;
    } else {
        Frame->Gain = ((float)Ref - (float)GND)*ADC_LSB*ADC_INV_REFERENCE_V;
        Frame->Scale = ADC_LSB*Frame->Gain;
    }
    const float Zero = Frame->Zero_Code, Scale = Frame->Scale;
    for (unsigned i = 0; i < 8; ++i) {
        const uint16_t Bit = (uint16_t)(1U << i), Code = Frame->Raw[Board->Pin[i]];
        if (Code > 4095U) {
            Frame->Volt[i] = 0;
            ADC_Quality->Failed_Mask |= Bit;
            continue;
        }
        if (Code == 4095U) ADC_Quality->Sat_Mask |= Bit;
        const float V = ((float)Code - Zero)*Scale;
        Frame->Volt[i] = V;
        ADC_Cur_Window_Step(Board, V, Bit, ADC_Quality);
    }
    for (unsigned j = 0; j < 2; ++j) {
        const uint16_t Bit = (uint16_t)(1U << j), Code = Frame->Raw[Board->Pin[8U+j]];
        Frame->Volt[8U+j] = Code <= 4095U ? ((float)Code - Zero)*Scale : 0;
        if (Code == 4095U) ADC_Quality->Bus_Sat_Mask |= Bit;
        if (Code >= 4095U || (float)Code < Zero) ADC_Quality->Bus_Failed_Mask |= Bit;
    }
    return (uint16_t)(ADC_Quality->Received_Mask & ~(ADC_Quality->Failed_Mask | ADC_Quality->Sat_Mask | ADC_Quality->Low_Mask | ADC_Quality->High_Mask));
}

bool PWM_Cmp_Lim_Prepare(const Struct_Bridge Bridge[2], uint16_t Top, Struct_PWM_Lim *Out)
{
    Struct_PWM_Lim Cmp_Lim;
    for (unsigned j = 0; j < 2; ++j) {
        const Struct_Range Range = Bridge[j].Duty;
        /* 按本机单精度商找首末计数。乘积取整会误判端点。用宽中点避免 C28x 回绕。 */
        uint32_t Low = 0, High = Top;
        while (Low < High) {
            const uint32_t Mid = (Low + High) >> 1;
            if ((float)Mid / Top < Range.Low) Low = Mid + 1U;
            else High = Mid;
        }
        Cmp_Lim.Low[j] = (uint16_t)Low;
        Low = 0;
        High = Top;
        while (Low < High) {
            const uint32_t Mid = (Low + High + 1U) >> 1;
            if ((float)Mid / Top > Range.High) High = Mid - 1U;
            else Low = Mid;
        }
        if (Low < Cmp_Lim.Low[j]) return false;
        Cmp_Lim.High[j] = (uint16_t)Low;
    }
    *Out = Cmp_Lim;
    return true;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(PWM_Quantize)
#endif
static uint16_t PWM_Quantize(float Duty, float Top, uint16_t Low, uint16_t High)
{
    /* 两入口均保证 0 ≤ duty ≤ 1。非负单精度值截断后至多为 top。 */
    const uint16_t N = (uint16_t)(Duty*Top + 0.5f);
    return N < Low ? Low : N > High ? High : N;
}

bool PWM_Cmp_Step(const Struct_Actuation *Gate_Req, const Struct_Bridge Bridge[2], uint16_t Top,
                  uint16_t Cmp[6])
{
    Struct_PWM_Lim Cmp_Lim;
    if (!Gate_Req || !Cmp || !Bridge || !Top || !Gate_Req->is_Valid || !Gate_Req->is_Permit ||
        Gate_Req->e_Gate != PE_GATE_PWM || !Bridge_Valid(&Bridge[0]) ||
        !Bridge_Valid(&Bridge[1]) || !PWM_Cmp_Lim_Prepare(Bridge, Top, &Cmp_Lim))
        return false;
    /* 独立调用可提供任意浮点值。整组成功才写调用者的数组。 */
    uint16_t Next[6];
    for (unsigned j = 0; j < 2; ++j) {
        const Struct_Range Range = Bridge[j].Duty;
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const float Duty = Gate_Req->Duty.X[i];
            if (!isfinite(Duty)) return false;
            Next[i] = Duty <= Range.Low ? Cmp_Lim.Low[j] : Duty >= Range.High ? Cmp_Lim.High[j] :
                      PWM_Quantize(Duty, Top, Cmp_Lim.Low[j], Cmp_Lim.High[j]);
        }
    }
    for (int i = 0; i < 6; ++i) Cmp[i] = Next[i];
    return true;
}

void PWM_Cmp_Prepared_Step(const Struct_Phs *Duty, Struct_PWM *PWM)
{
    const float Top = PWM->Top;
    unsigned i = 0;
    for (unsigned j = 0; j < 2; ++j) {
        const uint16_t Low = PWM->Lim.Low[j], High = PWM->Lim.High[j];
        for (unsigned k = 0; k < 3; ++k, ++i)
            PWM->Cmp[i] = PWM_Quantize(Duty->X[i], Top, Low, High);
    }
}
