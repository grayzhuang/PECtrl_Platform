/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_PLANT_H
#define LOOP_PLANT_H

/* 电流单位 A，电压单位 V，周期单位 s。 */
typedef struct {
    float Cur;
} Struct_Wdg;

typedef struct {
    float Inductor_Cur;
    float Out_Volt;
} Struct_Buck;

void Wdg_Plant_Step(Struct_Wdg *Plant, float Volt, float Period);
void Buck_Plant_Step(Struct_Buck *Plant, float Duty, float Period);

#endif
