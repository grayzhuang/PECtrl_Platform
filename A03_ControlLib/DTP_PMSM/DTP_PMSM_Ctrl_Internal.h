/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PMSM_Ctrl_Internal.h
 * @brief 双三相给定、变换、调节与调制的分阶段计算接口。
 *
 * 除注明可空的参数外，输入指针均须有效。候选区与输入分离。采样角与作用角已扣相移并归一化。
 * 直接写入候选区的调用失败时须丢弃整组，不发布中间结果。
 */

#ifndef DTP_PMSM_CTRL_INTERNAL_H
#define DTP_PMSM_CTRL_INTERNAL_H

#include "DTP_PMSM_Cur_Cmd_Gen.h"

/**
 * @brief 使用采样电角将两组三相量变换到共差模坐标系。
 *
 * @param[in]   Phs           按 ABCUVW 排列的六相分量
 * @param[in]   Theta_Sample  两组电流采样时刻的电角，rad
 * @param[in]   is_Shared     两组是否共用基准角并按固定 30° 相移换算
 * @param[out]  Axes          共模 d、q 与差模 d、q 分量，与对应相分量同单位
 *
 * @return 四轴结果有限时为 true。
 *
 * @pre 两组同刻且绑定 30° 相移时可共用基准角，此时仅读 Theta_Sample[0]。否则两角均须有效。
 * @post 先在局部计算两组 dq 分量，四轴合成失败时不改写 Axes。
 */
bool Phs_To_Axes_Prepared(const Struct_Phs *Phs, const float Theta_Sample[2], bool is_Shared, Struct_Axes *Axes);

/**
 * @brief 使用电压作用中心角重建两组三相电压候选。
 *
 * @param[in]   Axes          共模 d、q 与差模 d、q 分量，与对应相分量同单位
 * @param[in]   Theta_Center  两组电压作用中心的电角，rad
 * @param[in]   is_Shared     两组是否共用基准角并按固定 30° 相移换算
 * @param[out]  Phs           按 ABCUVW 排列的六相分量
 *
 * @return 两组 dq 分量可恢复时为 true，后级调制还需检查相电压。
 *
 * @pre 共用基准时只读 Theta_Center[0]，UVW 的作用中心角由 ABC 角减去 30° 得到。否则两角均须有效。
 * @post 任一组 dq 分量不可恢复时不写 Phs。成功仅表示已生成候选。
 * @note 相电压的数值范围由后续调制检查。
 */
bool Axes_To_Phs_Prepared(const Struct_Axes *Axes, const float Theta_Center[2], bool is_Shared, Struct_Phs *Phs);

/**
 * @brief 用共差模分量的和与差恢复两组绕组的 dq 分量。
 *
 * @param[in]   Axes  共模 d、q 与差模 d、q 分量，与对应相分量同单位
 * @param[out]  Pair  按 ABC、UVW 排列的两组 dq 分量
 *
 * @return 两组结果均有限并已写出时为 true。
 */
bool Dual_Dq_iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2]);

/**
 * @brief 核对单桥静态约束及母线读数的有限性。
 *
 * @param[in]  Bridge  单桥电流峰值与占空比范围
 * @param[in]  Vdc     单桥实测母线电压，V
 *
 * @return 桥参数有效且母线读数有限时为 true。
 *
 * @note 本函数仅判断桥约束与读数有效性，低电压下的调制换算另行处理。
 */
bool PWM_Bridge_Valid(const Struct_Bridge *Bridge, float Vdc);

/**
 * @brief 检查电流 PI 增益、限幅与拍初积分。
 *
 * @param[in]  Gain          各轴 PI 增益、输出限幅及解耦选项
 * @param[in]  Integral_Old  四轴拍初积分电压，V
 *
 * @return 调节参数和各轴积分均符合输入约束时为 true。
 */
bool Cur_Gain_Valid(const Struct_Cur_Gain *Gain, const Struct_Axes *Integral_Old);

/**
 * @brief 检查直轴范围内的转矩系数并保存零直轴值。
 *
 * @param[in]   Mtr                 共差模基准下的电机参数
 * @param[in]   Cur_Cmd_Cfg         转矩范围、直轴约束与谐波配置
 * @param[in]   Dx_Max              直给峰值上限，A，仅校验零直轴时取 0
 * @param[out]  Trq_Factor_Zero_Dx  零直轴电流时的转矩系数，N·m/A
 *
 * @return 所需系数均有限且严格超过配置下限时为 true。
 *
 * @pre 电机与给定配置已校验。直给时 Dx_Max 取两桥峰值中的较小值。
 */
bool Trq_Factor_Zero_Dx_Bind(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                             float Dx_Max, float *Trq_Factor_Zero_Dx);

/**
 * @brief 复用已绑定的电流和转矩约束生成本拍给定。
 *
 * @param[in]   Mtr          共差模基准下的电机参数
 * @param[in]   Cur_Cmd_Cfg  转矩范围、直轴约束与谐波配置
 * @param[in]   Trq_Lim      本拍含零的有效转矩区间，N·m
 * @param[in]   Bridge       按 ABC、UVW 排列的两桥约束
 * @param[in]   Base         已绑定的电流峰值和零直轴转矩系数
 * @param[in]   Omega_Elec   电角速度，rad/s
 * @param[in]   Theta_Elec   电角，rad
 * @param[in]   Trq          已限幅的转矩，N·m，直给时忽略
 * @param[in]   Direct       已授权的共模 dq 电流，A，传 NULL 时按转矩求解
 * @param[out]  Out          四轴电流、估计转矩与降额标志
 *
 * @pre 上游已核准电机、给定配置、运动量与两桥峰值。Trq 已按交集限幅。
 * @pre 直给时电流已授权且有限，允许区间内的转矩系数已核准。
 * @note 谐波使用输入电角计算，角度规约或约束检查失败时撤销整组注入。
 */
void Cur_Cmd_Gen_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                               Struct_Range Trq_Lim, const Struct_Bridge Bridge[2],
                               const Struct_Base_Lim *Base, float Omega_Elec, float Theta_Elec, float Trq,
                               const Struct_Dq *Direct, Struct_Cur_Point *Out);

/**
 * @brief 在独立入口整组交付四轴调节结果。
 *
 * @param[in]   Mtr           共差模基准下的电机参数
 * @param[in]   Gain          各轴 PI 增益、输出限幅及解耦选项
 * @param[in]   Ref           四轴电流给定，A
 * @param[in]   Fbk           四轴电流反馈，A
 * @param[in]   Omega_Elec    电角速度，rad/s
 * @param[in]   Integral_Old  四轴拍初积分电压，V
 * @param[out]  Out           四轴调节电压和下一拍积分候选，V
 *
 * @retval true   候选已交付。
 * @retval false  调节计算失败。
 *
 * @pre 调用方已确认地址、电机、速度、增益与积分符合当前路径的约束。
 * @post 任一轴计算失败时保留原输出。
 */
bool Cur_Ctrl_Staged_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out);

/**
 * @brief 从两桥占空比硬限构建窗口并整组交付调制结果。
 *
 * @param[in]   Volt              按 ABCUVW 排列的六相电压指令，V
 * @param[in]   Bridge            按 ABC、UVW 排列的两桥约束
 * @param[in]   Dc_Bus_Volt_Meas  两桥实测母线电压，V
 * @param[in]   Vdc_Mod_Min       调制换算的母线电压下限，V
 * @param[out]  Out               六相占空比、分桥跨度与限幅标志
 *
 * @retval true   两桥均已交付。
 * @retval false  至少一桥未完成调制。
 *
 * @post 失败保留原输出。
 */
bool PWM_Mod_Staged_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                         const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, Struct_Mod *Out);

/**
 * @brief 在调用方提供的候选区执行四轴 PI 和可选的前馈解耦。
 *
 * @param[in]   Mtr           共差模基准下的电机参数
 * @param[in]   Gain          各轴 PI 增益、输出限幅及解耦选项
 * @param[in]   Ref           四轴电流给定，A
 * @param[in]   Fbk           四轴电流反馈，A
 * @param[in]   Omega_Elec    电角速度，rad/s
 * @param[in]   Integral_Old  四轴拍初积分电压，V
 * @param[out]  Out           四轴调节电压和下一拍积分候选，V
 *
 * @retval true   四轴候选均有效。
 * @retval false  前馈或调节结果无效。
 *
 * @pre 机器参数、增益和拍初积分已核准，Out 独占且与输入分离。
 * @post 失败时 Out 可能只写入部分轴，整组候选不得提交。
 */
bool Cur_Ctrl_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                            const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                            Struct_Cur_Reg *Out);

/**
 * @brief 使用活动参数组的占空比窗口计算双桥调制候选。
 *
 * @param[in]   Volt              按 ABCUVW 排列的六相电压指令，V
 * @param[in]   Bridge            按 ABC、UVW 排列的两桥约束
 * @param[in]   Window            两桥预计算的占空比中点与宽度
 * @param[in]   Dc_Bus_Volt_Meas  两桥实测母线电压，V
 * @param[in]   Vdc_Mod_Min       调制换算的母线电压下限，V
 * @param[out]  Out               六相占空比、分桥跨度与限幅标志
 *
 * @retval true   两桥候选均有效。
 * @retval false  至少一桥计算失败。
 *
 * @pre 桥参数和窗口属于同一版本，电压与窗口按相同桥号排列。
 * @post 任一桥失败时丢弃整组候选，即使另一桥已写入。
 */
bool PWM_Mod_Prepared_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                           const Struct_Duty_Window Window[2], const float Dc_Bus_Volt_Meas[2],
                           float Vdc_Mod_Min, Struct_Mod *Out);
#endif
