/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_Plant.h
 * @brief PC 闭环示例的静止绕组和同步 Buck 离散对象接口。
 */

#ifndef LOOP_PLANT_H
#define LOOP_PLANT_H

/* 电流单位 A，电压单位 V，周期单位 s。 */
typedef struct {
    float Cur; /* 绕组电流，A。 */
} Struct_Wdg;

typedef struct {
    float Inductor_Cur; /* 电感电流，A。 */
    float Out_Volt; /* 电容端电压，V。 */
} Struct_Buck;

/**
 * @brief 按静止 RL 绕组方程用显式欧拉法更新电流。
 *
 * @param[in,out]  Plant   绕组电流状态，A
 * @param[in]      Volt    输入电压，V
 * @param[in]      Period  离散步长，s
 *
 * @pre Plant 指向本实例的拍初状态，Period 为正。
 * @post 将拍初电流更新为本步末值，输入电压在整步内保持。
 */
void Wdg_Plant_Step(Struct_Wdg *Plant, float Volt, float Period);

/**
 * @brief 由同一拍初值同步更新 Buck 平均模型的电感电流和输出电压。
 *
 * @param[in,out]  Plant   电感电流和输出电压状态，A 和 V
 * @param[in]      Duty    归一化占空比
 * @param[in]      Period  离散步长，s
 *
 * @pre Plant 指向本实例的拍初状态，Period 为正，Duty 在 0～1 内。
 * @post 两个状态一起推进一步，输出电压的本步增量使用更新前的电感电流。
 */
void Buck_Plant_Step(Struct_Buck *Plant, float Duty, float Period);

#endif
