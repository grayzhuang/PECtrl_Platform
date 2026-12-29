/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Ctrl_Lib_Internal.h
 * @brief 控制库分模块单元测试的场景入口。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#ifndef TEST_CTRL_LIB_INTERNAL_H
#define TEST_CTRL_LIB_INTERNAL_H

#include "DTP_PMSM/DTP_PMSM_Ctrl_Internal.h"
#include "Test_Common.h"

extern const Struct_Bridge Standard; /* 共用单桥基准，电流峰值 3 A，占空比范围 0.1～0.9。 */
extern const Struct_Mtr Nominal_Mtr; /* 控制库用例共用的只读电机，改变工况时复制到用例局部变量。 */

/** @brief 检查两组旋转系数及共用基准角路径。 */
int Test_Phs_Coefficients(void);
/** @brief 验证双三相正逆变换与共差模轴序。 */
int Test_Transform(void);

/** @brief 核对两桥占空比、跨度限制和调制状态。 */
int Test_Mod(void);

/** @brief 检查调制中的除法和浮点数值边界。 */
int Test_Mod_Div(void);

/** @brief 核对四轴调节电压、前馈与积分候选。 */
int Test_Cur(void);

/** @brief 核对转矩换算、直给电流和谐波分配。 */
int Test_Allocation(void);

#endif
