/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_Plant.h"

/* 静止时单轴绕组的 RL 等效模型，忽略反电动势和轴间耦合。 */
void pe_winding_advance(PeWinding *plant, float voltage_v, float dt_s)
{
    const float resistance_ohm = 0.6f;
    const float inductance_h = 0.003f;
    plant->current_a += dt_s * (voltage_v - resistance_ohm * plant->current_a)
                      / inductance_h;
}

/* 理想同步 Buck 的周期平均模型，显式欧拉法。导数使用同一拍状态。 */
void pe_buck_advance(PeBuck *plant, float duty, float dt_s)
{
    const float source_v = 24.0f;
    const float inductance_h = 0.001f;
    const float capacitance_f = 470.0e-6f;
    const float load_ohm = 4.0f;
    const float di = (duty * source_v - plant->output_v) / inductance_h;
    const float dv = (plant->inductor_a - plant->output_v / load_ohm) / capacitance_f;
    plant->inductor_a += dt_s * di;
    plant->output_v += dt_s * dv;
}
