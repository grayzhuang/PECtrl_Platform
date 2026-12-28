/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Sig_Proc.h
 * @brief 标量范围判定、限幅、斜坡、一阶滤波与角度回绕接口。
 */

#ifndef SIG_PROC_H
#define SIG_PROC_H

#include "Math_Const.h"
#include <stdbool.h>

typedef struct { float Low, High; } Struct_Range;
typedef struct { float Value; bool is_Valid, is_Limited; } Struct_Scalar;
typedef struct { float Value; bool is_Valid; } Struct_Fil;

/**
 * @brief 检查标量是否落在有限闭区间内。
 *
 * @param[in]  X      待检查的标量值
 * @param[in]  Range  与输入同单位的幅值闭区间
 *
 * @return 上下界有限且包含输入值时为 true。
 */
bool In_Range(float X, Struct_Range Range);

/**
 * @brief 将有限标量裁剪到闭区间。
 *
 * @param[in]  X      待检查的标量值
 * @param[in]  Range  与输入同单位的幅值闭区间
 *
 * @return 输出值、有效标志及是否发生裁剪，非法输入返回无效结果。
 */
Struct_Scalar Lim(float X, Struct_Range Range);

/**
 * @brief 在幅值和双向速率约束下更新一拍斜坡。
 *
 * @param[in]      Target  本拍目标值，与斜坡状态同单位
 * @param[in]      Range   与输入同单位的幅值闭区间
 * @param[in]      Rise    每秒最大上升量，非负
 * @param[in]      Fall    每秒最大下降量，非负
 * @param[in]      Period  离散步长，s
 * @param[in,out]  State   上一拍的斜坡值，受限更新时写回
 *
 * @return 斜坡输出及有效、限幅标志。
 *
 * @post 失败时保留原状态，停机清理由调用方负责。
 */
Struct_Scalar Ramp_Step(float Target, Struct_Range Range, float Rise, float Fall, float Period,
                        float *State);

/**
 * @brief 用一阶低通滤波器处理一个新样本。
 *
 * @param[in]      Sample    新输入的标量样本
 * @param[in]      Fil_Coff  新样本权重，大于 0 且不超过 1
 * @param[in,out]  State     滤波历史值及其有效性
 *
 * @return 滤波值及有效标志。
 *
 * @pre 只在收到新样本时调用。
 * @post 历史无效时首点直通，计算失败保留历史。
 */
Struct_Scalar LPF_Step(float Sample, float Fil_Coff, Struct_Fil *State);

/**
 * @brief 将局部弧度角回绕到一周内，限制输入幅值以避免丢失相位。
 *
 * @param[in]  Ang  输入角，rad
 *
 * @return 单位为 rad，范围从 0 到一整周，不含右端点。非有限输入或绝对值超过 128 周时返回 NaN。
 */
float Ang_Wrap(float Ang);

#endif
