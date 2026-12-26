/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DTP_INTERNAL_H
#define PE_DTP_INTERNAL_H

#include "pe_command.h"

/* 仅供同拍已准入的整机路径及有自检的公开包装调用。静态参数来自同一只读版。
 * check_feedback 或公开入口的 pe_bridge_valid 保证各桥本拍 dc 有限且高于 dc_min。
 * limits 是含零的当拍交集，转矩来自限幅器。输入、候选区分离，不保存引用。 */
bool pe_command_prepared(const PeMachine *m, const PeSearch *s, PeRange limits,
                         const PeBridge bridge[2], float w, float angle, float torque,
                         const PeDq *direct, PePoint *out);
bool pe_current_prepared(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                         const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out);
bool pe_modulate_prepared(const PePhases *voltage, const PeBridge bridge[2], PeModulation *out);

#endif
