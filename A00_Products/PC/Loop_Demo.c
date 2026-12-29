/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_Demo.c
 * @brief PC 绕组电流环和 Buck 电压环的闭环演示与自检。
 */

#include "PC_BSP.h"
#include "Loop_RTE.h"
#include "Loop_Plant.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/**
 * @brief 推进单回路闭环并检查末段跟踪误差。
 *
 * 两个例子只在 PC 上运行，使用公开演示参数。输出采样发生在对象更新前。
 * 末次更新后的终值误差与最后 10% 采样点中的最大误差均不得超过给定的 1%，峰值不得超过给定的 120%。
 *
 * @param[in]  is_Buck   为 true 时选择 Buck，否则选择静止绕组
 * @param[in]  is_Trace  是否逐拍写出波形
 *
 * @retval 0  闭环检查通过。
 * @retval 1  调度或跟踪检查失败。
 */
static int Loop_Demo_Step(bool is_Buck, bool is_Trace)
{
    const float Period = is_Buck ? 20.0e-6f : 100.0e-6f;
    const float Target = is_Buck ? 12.0f : 3.0f;
    const int Ticks = is_Buck ? 6000 : 1200;
    const Struct_Loop_Cfg Volt = {0.015f, 6.0f * Period, 0.0f, 1.0f};
    const Struct_Loop_Cfg Cur = {2.4f, 480.0f * Period, -12.0f, 12.0f};
    const Struct_Loop_Cfg *Ctrl = is_Buck ? &Volt : &Cur;
    Struct_Board Board = {0};
    Struct_Loop_State Loop = {0};
    Struct_Wdg Wdg = {0};
    Struct_Buck Conv = {0};
    float Peak = 0.0f;
    float Tail_Err = 0.0f;

    Board.Sample.is_Valid = true;
    Board.Sample.is_Enb = true;
    Board.Sample.Ref = Target;
    if (is_Trace) {
        puts(is_Buck ? "time_s,target_v,output_v,duty" : "time_s,target_a,current_a,voltage_v");
    }
    for (int k = 0; k < Ticks; ++k) {
        const float Y = is_Buck ? Conv.Out_Volt : Wdg.Cur;
        Board.Sample.Fbk = Y;
        Loop_RTE_Step(&Board, &Loop, Ctrl);
        const float U = Board.Out.Cmd;
        if (Board.Out.e_Mode != PE_RUNNING || !isfinite(U) ||
            U < Ctrl->Lower || U > Ctrl->Upper) {
            fprintf(stderr, "Invalid controller output at tick %d\n", k);
            return 1;
        }
        if (is_Trace) {
            printf("%.9g,%.9g,%.9g,%.9g\n", (float)k * Period, Target, Y, U);
        }
        if (Y > Peak) {
            Peak = Y;
        }
        if (k >= Ticks * 9 / 10 && fabsf(Target - Y) > Tail_Err) {
            Tail_Err = fabsf(Target - Y);
        }
        if (is_Buck) {
            Buck_Plant_Step(&Conv, U, Period);
        } else {
            Wdg_Plant_Step(&Wdg, U, Period);
        }
    }

    const float Final = is_Buck ? Conv.Out_Volt : Wdg.Cur;
    if (!is_Trace) {
        printf("%s: final=%.6f %s, peak=%.6f, tail_max_error=%.6f\n",
               is_Buck ? "buck" : "winding", Final, is_Buck ? "V" : "A", Peak, Tail_Err);
    }
    /* 检查最后 10% 的所有采样点，防止只在某个瞬间经过给定值。 */
    return (!isfinite(Final) || fabsf(Target - Final) > 0.01f * Target ||
            Tail_Err > 0.01f * Target || Peak > 1.2f * Target) ? 1 : 0;
}

/**
 * @brief 选择绕组或 Buck 波形输出，也可连续自检两个对象。
 *
 * @param[in]  argc  含程序名的参数个数
 * @param[in]  argv  程序名与可选的 winding 或 buck 模式
 *
 * @retval 0  执行成功。
 * @retval 1  自检失败。
 * @retval 2  用法错误。
 */
int main(int argc, char **argv)
{
    if (argc == 1) {
        const int First = Loop_Demo_Step(false, false);
        const int Second = Loop_Demo_Step(true, false);
        return First || Second;
    }
    if (argc == 2 && strcmp(argv[1], "winding") == 0) {
        return Loop_Demo_Step(false, true);
    }
    if (argc == 2 && strcmp(argv[1], "buck") == 0) {
        return Loop_Demo_Step(true, true);
    }
    fputs("Usage: pe_demo [winding|buck]\n", stderr);
    return 2;
}
