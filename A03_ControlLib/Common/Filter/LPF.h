/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file LPF.h
 * @brief 由调用方保存历史的标量一阶低通滤波接口。
 */

#ifndef LPF_H
#define LPF_H

#include "Common/Signal/Sig_Proc.h"

/**
 * @brief 用一阶低通滤波器处理一个新样本。
 *
 * @param[in]      Sample    新输入的标量样本
 * @param[in]      Fil_Coff  新样本权重，大于 0 且不超过 1
 * @param[in,out]  State     滤波历史值及其有效性
 *
 * @return 与 Sample 同单位的滤波结果。输入或权重无效、状态为空或计算溢出时 is_Valid 为 false。
 *
 * @pre 只在收到新样本时调用。
 * @post 历史无效或权重为 1 时直接写入样本，失败保留原历史。
 */
Struct_Scalar LPF_Step(float Sample, float Fil_Coff, Struct_Fil *State);

#endif
