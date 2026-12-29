/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Flt_Diag_Internal.h
 * @brief 整机保护逻辑使用的故障证据处理入口。
 */

#ifndef FLT_DIAG_INTERNAL_H
#define FLT_DIAG_INTERNAL_H

#include "Flt_Diag.h"

/**
 * @brief 根据上游构造的证据推进故障确认和恢复计时。
 *
 * @param[in,out]  State  本测点的确认计时与恢复状态
 * @param[in]      In     本拍测点证据及其时标
 * @param[in]      On     动作确认时长，与证据 Tick 同单位
 * @param[in]      Off    恢复确认时长，与证据 Tick 同单位
 *
 * @retval true   证据种类为新样本或保持。
 * @retval false  证据间断或种类无效。
 *
 * @pre State 与 In 有效且不重叠，动作与健康证据互斥。
 * @post 间断清计时和恢复资格，已确认的故障仍保持。强制动作即使在间断时也能置位。
 * @note 保持值可因撤销检测或恢复使能而中止对应计时，不能单凭 Tick 到期确认动作或恢复。
 */
bool Flt_Prot_Step(Struct_Flt_Confirm *State, const Struct_Flt_Evidence *In, uint32_t On, uint32_t Off);

#endif
