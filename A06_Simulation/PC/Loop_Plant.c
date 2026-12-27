/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_Plant.h"

/* 静止时单轴绕组的 RL 等效模型，忽略反电动势和轴间耦合。 */
void Wdg_Plant_Step(Struct_Wdg *Plant, float Volt, float Period)
{
    const float Rs = 0.6f;
    const float Inductance = 0.003f;
    Plant->Cur += Period * (Volt - Rs * Plant->Cur)
                      / Inductance;
}

/* 理想同步 Buck 的周期平均模型，显式欧拉法。导数使用同一拍状态。 */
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
