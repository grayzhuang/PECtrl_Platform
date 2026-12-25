/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_SIM_DRIVE_H
#define PE_SIM_DRIVE_H

#include <stdint.h>
#include "pe_pi.h"

/* 仅在同一仿真目标内传递。跨拍状态和拍内工作区分别定长，C 文件检查容量。
 * 数值信号走独立端口，四轴顺序 Md、Mq、Dd、Dq，六相顺序 ABC、UVW。 */
#define PE_SIM_STATE 2048
#define PE_SIM_TICK  3072

void pe_sim_sample(const double samples[11], double motor, const uint8_t state[PE_SIM_STATE],
                   uint8_t tick[PE_SIM_TICK]);
void pe_sim_schedule(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], uint16_t *due);
void pe_sim_check(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], uint16_t *healthy);
void pe_sim_state(const uint8_t src[PE_SIM_TICK], uint16_t healthy, uint8_t tick[PE_SIM_TICK]);
void pe_sim_speed(const uint8_t src[PE_SIM_TICK], uint16_t due, uint8_t tick[PE_SIM_TICK]);
void pe_sim_command(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], float ref[4]);
void pe_sim_guard(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], float phase[6]);
void pe_sim_angles(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK],
                   float sample[2], float center[2]);
void pe_sim_forward(const uint8_t src[PE_SIM_TICK], const float phase[6], const float sample[2],
                    uint8_t tick[PE_SIM_TICK], float feedback[4], uint16_t *run);
void pe_sim_decouple(const uint8_t src[PE_SIM_TICK], const float feedback[4],
                     uint8_t tick[PE_SIM_TICK], float feedforward[4], float gains[20]);
void pe_sim_inverse(const uint8_t src[PE_SIM_TICK], const float center[2], const float voltage[4],
                    const float candidate[4], const uint16_t valid[4],
                    uint8_t tick[PE_SIM_TICK], float phaseV[6]);
void pe_sim_modulate(const uint8_t src[PE_SIM_TICK], const float phaseV[6],
                     uint8_t tick[PE_SIM_TICK], float duty[6]);
void pe_sim_commit(const uint8_t src[PE_SIM_TICK], const float duty[6], uint8_t tick[PE_SIM_TICK]);
void pe_sim_finish(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK]);
void pe_sim_latch(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK]);
void pe_sim_submit(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK]);
void pe_sim_publish(const uint8_t src[PE_SIM_TICK], double control[19],
                    uint8_t next[PE_SIM_STATE], uint16_t *ok);
#endif
