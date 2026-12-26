/* SPDX-License-Identifier: Apache-2.0 */
#include "PC_BSP.h"
#include "Loop_RTE.h"
#include "Loop_Plant.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 两个例子只在 PC 上运行，使用公开演示参数。输出采样发生在对象更新前。 */
static int simulate(bool buck, bool trace)
{
    const float dt_s = buck ? 20.0e-6f : 100.0e-6f;
    const float target = buck ? 12.0f : 3.0f;
    const int ticks = buck ? 6000 : 1200;
    const PeConfig voltage = {0.015f, 6.0f * dt_s, 0.0f, 1.0f};
    const PeConfig current = {2.4f, 480.0f * dt_s, -12.0f, 12.0f};
    const PeConfig *control = buck ? &voltage : &current;
    PeBoard board = {0};
    PeLoop loop = {0};
    PeWinding winding = {0};
    PeBuck converter = {0};
    float peak = 0.0f;
    float tail_error = 0.0f;

    board.sample.valid = true;
    board.sample.enable = true;
    board.sample.reference = target;
    if (trace) {
        puts(buck ? "time_s,target_v,output_v,duty" : "time_s,target_a,current_a,voltage_v");
    }
    for (int k = 0; k < ticks; ++k) {
        const float y = buck ? converter.output_v : winding.current_a;
        board.sample.feedback = y;
        pe_tick(&board, &loop, control);
        const float u = board.output.command;
        if (board.output.mode != PE_RUNNING || !isfinite(u) ||
            u < control->lower || u > control->upper) {
            fprintf(stderr, "Invalid controller output at tick %d\n", k);
            return 1;
        }
        if (trace) {
            printf("%.9g,%.9g,%.9g,%.9g\n", (float)k * dt_s, target, y, u);
        }
        if (y > peak) {
            peak = y;
        }
        if (k >= ticks * 9 / 10 && fabsf(target - y) > tail_error) {
            tail_error = fabsf(target - y);
        }
        if (buck) {
            pe_buck_advance(&converter, u, dt_s);
        } else {
            pe_winding_advance(&winding, u, dt_s);
        }
    }

    const float final = buck ? converter.output_v : winding.current_a;
    if (!trace) {
        printf("%s: final=%.6f %s, peak=%.6f, tail_max_error=%.6f\n",
               buck ? "buck" : "winding", final, buck ? "V" : "A", peak, tail_error);
    }
    /* 检查最后 10% 的所有采样点，防止只在某个瞬间经过给定值。 */
    return (!isfinite(final) || fabsf(target - final) > 0.01f * target ||
            tail_error > 0.01f * target || peak > 1.2f * target) ? 1 : 0;
}

int main(int argc, char **argv)
{
    if (argc == 1) {
        const int first = simulate(false, false);
        const int second = simulate(true, false);
        return first || second;
    }
    if (argc == 2 && strcmp(argv[1], "winding") == 0) {
        return simulate(false, true);
    }
    if (argc == 2 && strcmp(argv[1], "buck") == 0) {
        return simulate(true, true);
    }
    fputs("Usage: pe_demo [winding|buck]\n", stderr);
    return 2;
}
