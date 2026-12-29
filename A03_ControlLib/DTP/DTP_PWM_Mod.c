/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PWM_Mod.c
 * @brief 双桥独立的三相电压居中、跨度限制与占空比生成。
 */

#include "DTP_PMSM/DTP_PMSM_Ctrl_Internal.h"
#include <math.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Requires binary32 float"
#endif

/** @brief 复用桥参数校验，只检查实测母线值是否有限，调制下限在换算时处理。 */
bool PWM_Bridge_Valid(const Struct_Bridge *Bridge, float Vdc)
{
    return Bridge_Valid(Bridge) && isfinite(Vdc);
}

/** @brief 检查两桥配置、母线读数和调制下限后调用整组暂存入口。 */
bool PWM_Mod_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2],
                  float Vdc_Mod_Min, Struct_Mod *Out)
{
    if (!Volt || !Bridge || !Dc_Bus_Volt_Meas || !Out) return false;
    if (!(Vdc_Mod_Min > 0 && isfinite(Vdc_Mod_Min))) return false;
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Valid(&Bridge[j], Dc_Bus_Volt_Meas[j])) return false;
    return PWM_Mod_Staged_Step(Volt, Bridge, Dc_Bus_Volt_Meas, Vdc_Mod_Min, Out);
}

/** @brief 从硬限求各桥窗口中点和宽度，第二桥失败时也保留原输出。 */
bool PWM_Mod_Staged_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                         const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, Struct_Mod *Out)
{
    Struct_Duty_Window Window[2];
    for (int j = 0; j < 2; ++j) {
        const Struct_Range Range = Bridge[j].Duty;
        Window[j].Width = Range.High - Range.Low;
        Window[j].Mid = (Range.High + Range.Low)*0.5f;
    }
    Struct_Mod Result;
    if (!PWM_Mod_Prepared_Step(Volt, Bridge, Window, Dc_Bus_Volt_Meas, Vdc_Mod_Min, &Result))
        return false;
    *Out = Result;
    return true;
}

/**
 * @brief 按三相极值居中，跨度超限时等比例缩放后逐相修正占空比。
 *
 * @param[in]   Phs_Value          同一桥的三相电压指令，V
 * @param[in]   Vdc                单桥实测母线电压，V
 * @param[in]   Vdc_Mod_Min        调制换算的母线电压下限，V
 * @param[in]   Duty_Range         单桥占空比闭区间
 * @param[in]   Window             单桥占空比中点与宽度
 * @param[out]  Duty               三相归一化占空比
 * @param[out]  Span               三相最大与最小指令电压之差，V
 * @param[out]  Scale              单桥电压缩放系数，无量纲
 * @param[out]  is_Span_Limited    电压跨度是否超过可用范围
 * @param[out]  is_Duty_Corrected  是否有相占空比被修正到硬限
 *
 * @retval true   单桥调制成功，正常限幅由标志位报告。
 * @retval false  数值无效，调用方须丢弃本次候选。
 *
 * @pre 上游已绑定窗口和正的母线换算下限。相电压绝对值不得超过 FLT_MAX 的一半。
 * @note 仅当电压跨度严格超过可用宽度时改用跨度作除数，恰好等于上限仍按母线电压换算。
 */
static bool PWM_3Phs_Step(const float Phs_Value[3], float Vdc, float Vdc_Mod_Min, Struct_Range Duty_Range,
                          const Struct_Duty_Window *Window, float Duty[3], float *Span, float *Scale,
                          bool *is_Span_Limited, bool *is_Duty_Corrected)
{
    float High = Phs_Value[0], Low = Phs_Value[0];
    if (!(fabsf(Phs_Value[0]) <= FLT_MAX * 0.5f)) return false;
    for (int i = 1; i < 3; ++i) {
        if (!(fabsf(Phs_Value[i]) <= FLT_MAX * 0.5f)) return false;
        if (Phs_Value[i] > High) High = Phs_Value[i];
        if (Phs_Value[i] < Low) Low = Phs_Value[i];
    }
    const float Center = (High + Low) * 0.5f;
    const float Mid = Window->Mid, Width = Window->Width;
    const float Vdc_Mod = Vdc < Vdc_Mod_Min ? Vdc_Mod_Min : Vdc;
    const float Volt_Span = High - Low;
    const bool is_Span_Exceeded = Volt_Span > Vdc_Mod * Width;
    float Gain = 1.0f / (is_Span_Exceeded ? Volt_Span : Vdc_Mod);
    if (is_Span_Exceeded) {
        Gain = Width * Gain;
        *Scale = Vdc_Mod * Gain;
        if (!(*Scale > 0 && isfinite(*Scale))) return false;
    } else *Scale = 1.0f;
    if (!(Gain > 0 && isfinite(Gain))) return false;
    *Span = Volt_Span;
    *is_Span_Limited = is_Span_Exceeded;
    *is_Duty_Corrected = false;
    for (int i = 0; i < 3; ++i) {
        float Value = Mid + (Phs_Value[i] - Center) * Gain;
        if (!isfinite(Value)) return false;
        if (Value < Duty_Range.Low) {
            Value = Duty_Range.Low;
            *is_Duty_Corrected = true;
        } else if (Value > Duty_Range.High) {
            Value = Duty_Range.High;
            *is_Duty_Corrected = true;
        }
        Duty[i] = Value;
    }
    return true;
}

/** @brief 逐桥写入候选区，分别保留跨度受限的桥号与逐相修正标志。 */
bool PWM_Mod_Prepared_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                           const Struct_Duty_Window Window[2], const float Dc_Bus_Volt_Meas[2],
                           float Vdc_Mod_Min, Struct_Mod *Out)
{
    Out->Span_Lim_Mask = 0;
    Out->is_Duty_Corrected = false;
    for (int j = 0; j < 2; ++j) {
        bool is_Span_Limited, is_Duty_Corrected;
        if (!PWM_3Phs_Step(Volt->X + 3*j, Dc_Bus_Volt_Meas[j], Vdc_Mod_Min, Bridge[j].Duty,
                          &Window[j], Out->Duty.X + 3*j,
                          &Out->Span[j], &Out->Scale[j], &is_Span_Limited, &is_Duty_Corrected))
            return false;
        if (is_Span_Limited) Out->Span_Lim_Mask |= (uint16_t)(1U << j);
        Out->is_Duty_Corrected |= is_Duty_Corrected;
    }
    return true;
}
