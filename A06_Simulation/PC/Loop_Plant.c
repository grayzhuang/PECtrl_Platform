/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_Plant.c
 * @brief PC 闭环示例的静止绕组和同步 Buck 离散对象。
 */

#include "Loop_Plant.h"

/** @brief 忽略反电动势和轴间耦合，按绕组端电压扣除电阻压降后作显式欧拉积分。 */
void Wdg_Plant_Step(Struct_Wdg *Plant, float Volt, float Period)
{
    const float Rs = 0.6f;
    const float Inductance = 0.003f;
    Plant->Cur += Period * (Volt - Rs * Plant->Cur)
                      / Inductance;
}

/** @brief 用同一拍初状态求两个导数，随后分别作显式欧拉积分。 */
void Buck_Plant_Step(Struct_Buck *Plant, float Duty, float Period)
{
    const float Src_Volt = 24.0f;
    const float Inductance = 0.001f;
    const float Capacitance = 470.0e-6f;
    const float Load = 4.0f;
    const float Di = (Duty * Src_Volt - Plant->Out_Volt) / Inductance;
    const float Dv = (Plant->Inductor_Cur - Plant->Out_Volt / Load) / Capacitance;
    Plant->Inductor_Cur += Period * Di;
    Plant->Out_Volt += Period * Dv;
}
