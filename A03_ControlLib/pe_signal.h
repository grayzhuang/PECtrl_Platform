/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_SIGNAL_H
#define PE_SIGNAL_H

#include <stdbool.h>

#define PE_PI_F 3.14159265358979323846f
#define PE_TAU_F (2.0f * PE_PI_F)

typedef struct { float low, high; } PeRange;
typedef struct { float value; bool valid, limited; } PeScalar;
typedef struct { float value; bool valid; } PeFilter;

bool pe_in_range(float x, PeRange range);
PeScalar pe_limit(float x, PeRange range);
/* 上下行速率为非负幅值每秒，周期单位 s。失败不提交，停机由调用者清零。 */
PeScalar pe_ramp_step(float target, PeRange range, float rise, float fall,
                      float period, float *state);
/* 仅新样本调用，历史失效后首点直通。权重为 (0,1]。 */
PeScalar pe_lpf_step(float sample, float alpha, PeFilter *state);
/* 角度 rad，限定局部角度以免超大原始值丢失相位。失败返回 NaN。 */
float pe_angle_wrap(float angle);

#endif
