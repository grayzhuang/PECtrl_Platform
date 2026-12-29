/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_F28335_Drv_Internal.h
 * @brief 板级集成测试共用的采样准备、过零装载与用例声明。
 *
 * 寄存器替身由 Test_F28335_Drv.c 提供。过零装载和中断抢占由测试显式触发，
 * 仅核对寄存器状态与调用次序，不能据此判定引脚边沿时刻。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#ifndef TEST_F28335_DRV_INTERNAL_H
#define TEST_F28335_DRV_INTERNAL_H

#include "DSP28x_Project.h"
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "Test_Common.h"

/* 获取采样和模拟零点装载时使用同一组寄存器替身。 */
extern const float Test_Bus[2];
extern struct EPWM_REGS *const Phs[6];

/** @brief 模拟过零时六路连续强制影子值装载到活动寄存器。 */
void Test_PWM_Zero_Load(void);

/**
 * @brief 构造板级采集测试使用的原始帧。
 *
 * @return 包含模拟外设读数的采集帧。
 */
Struct_F28335_Raw Test_Sample(void);

/** @brief 检查自动和手动零码、增益来源的组合。 */
int Test_ADC_Sources(void);

/** @brief 验证停机切换 ADC 配置的前提和版本处理。 */
int Test_ADC_Switch(void);

/** @brief 核对 ADC 质量掩码和首个异常帧证据。 */
int Test_ADC_Evidence(void);

/** @brief 核对同拍多路 ADC 异常的独立记录。 */
int Test_ADC_Concurrent(void);

/** @brief 检查完整校零过程及候选零点的生效时刻。 */
int Test_ADC_Zero(void);

/** @brief 验证异常采样下的校零失败及原因记录。 */
int Test_ADC_Zero_Fail(void);

/** @brief 验证强制低、自举和运行模式的寄存器交接。 */
int Test_PWM(void);

/** @brief 核对分桥跳闸锁存和整组输出禁止。 */
int Test_Trips(void);

#endif
