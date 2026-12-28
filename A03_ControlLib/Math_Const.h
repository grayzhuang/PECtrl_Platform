/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Math_Const.h
 * @brief 单精度数学常量、坐标变换系数与角度和转速换算系数。
 */

#ifndef MATH_CONST_H
#define MATH_CONST_H

/* 公共数学常量，按 binary32 舍入。乘预计算倒数与直接相除可能相差一个末位。 */
#define PE_PI_F             3.14159265358979323846f
#define PE_TAU_F            6.28318530717958647693f
#define PE_PI_DIV_6_F       0.52359877559829887308f
#define PE_RAD_S_TO_RPM_F   9.54929658551372014613f  /* rad/s 转 r/min，60/(2π) */

#define PE_INV_3_F          0.33333333333333333333f
#define PE_TWO_DIV_3_F      0.66666666666666666667f
#define PE_SQRT2_DIV_3_F    0.47140452079103168293f  /* sqrt(2)/3 */
#define PE_SQRT3_F          1.73205080756887729353f
#define PE_INV_SQRT3_F      0.57735026918962576451f

#endif
