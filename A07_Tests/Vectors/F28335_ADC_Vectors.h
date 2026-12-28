/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_ADC_Vectors.h
 * @brief 按 ADCRESULT 顺序独立构造的通道映射与校零向量。
 */

#ifndef F28335_ADC_VECTORS_H
#define F28335_ADC_VECTORS_H

#include <stdint.h>

/* 独立给出右对齐的 ADCRESULT0～11，按实物输入对排列，不调用产品换算。
 * 各列依次为 Ib/Ia、Iu/Iv、Ic/Iw、Vdc1/Idc1、Idc2/Vdc2、地/参考。 */
enum { ADC_PHASE_ORDER, ADC_ZERO_STARTUP };
static const uint16_t ADC_Vectors[][12] = {
    /* 六相按逻辑顺序每相相差 10 码，两桥母线也可区分。 */
    {2210, 2200, 2230, 2240, 2220, 2250, 661, 2260, 2270, 674, 5, 2801},
    /* 零电流、八路偏置不同，按引脚电压独立量化。 */
    {2253, 2263, 2250, 2267, 2265, 2249, 661, 2260, 2256, 661, 5, 2801}
};

#endif
