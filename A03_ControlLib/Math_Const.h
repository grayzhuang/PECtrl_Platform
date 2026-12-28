/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Math_Const.h
 * @brief 单精度数学常量、坐标变换系数与角度和转速换算系数。
 */

#ifndef MATH_CONST_H
#define MATH_CONST_H

/* 公共数学常量，按 binary32 舍入。乘预计算倒数与直接相除可能相差一个末位。 */

/* 圆周率、整周弧度及其倒数 */
#define PE_PI_F                 3.14159265358979323846f
#define PE_TAU_F                6.28318530717958647693f  /* 2π */
#define PE_INV_PI_F             0.31830988618379067154f
#define PE_INV_TAU_F            0.15915494309189533577f  /* 1/(2π) */

/* 常用角度，单位 rad */
#define PE_PI_DIV_6_F           0.52359877559829887308f  /* 30° */
#define PE_PI_DIV_4_F           0.78539816339744830962f  /* 45° */
#define PE_PI_DIV_3_F           1.04719755119659774615f  /* 60° */
#define PE_PI_DIV_2_F           1.57079632679489661923f  /* 90° */
#define PE_TWO_PI_DIV_3_F       2.09439510239319549231f  /* 120° */
#define PE_FIVE_PI_DIV_6_F      2.61799387799149436539f  /* 150° */
#define PE_THREE_PI_DIV_2_F     4.71238898038468985769f  /* 270° */

/* 平方根及其倒数 */
#define PE_SQRT2_F              1.41421356237309504880f
#define PE_SQRT3_F              1.73205080756887729353f
#define PE_SQRT6_F              2.44948974278317809820f
#define PE_INV_SQRT2_F          0.70710678118654752440f
#define PE_INV_SQRT3_F          0.57735026918962576451f
#define PE_INV_SQRT6_F          0.40824829046386301637f

/* 坐标变换与空间矢量调制系数 */
#define PE_INV_3_F              0.33333333333333333333f
#define PE_TWO_DIV_3_F          0.66666666666666666667f
#define PE_SQRT2_DIV_3_F        0.47140452079103168293f  /* sqrt(2)/3 */
#define PE_SQRT3_DIV_2_F        0.86602540378443864676f  /* sqrt(3)/2 */
#define PE_SQRT_TWO_THIRDS_F    0.81649658092772603273f  /* sqrt(2/3) */

/* 角度与转速单位换算，转速换算不含极对数 */
#define PE_DEG_TO_RAD_F         0.01745329251994329577f  /* π/180 */
#define PE_RAD_TO_DEG_F        57.29577951308232087680f  /* 180/π */
#define PE_RPM_TO_RAD_S_F       0.10471975511965977462f  /* r/min 转 rad/s，2π/60 */
#define PE_RAD_S_TO_RPM_F       9.54929658551372014613f  /* rad/s 转 r/min，60/(2π) */

#endif
