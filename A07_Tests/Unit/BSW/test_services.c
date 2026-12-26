/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_test.h"
#include "pe_services.h"

/* 对照零点和两端码值。拒绝时保留调用方原值。 */
static int adc(void)
{
    const PeAdc cal = {4095, 2048, 0.125f};
    float value;
    CHECK(pe_adc_convert(0, cal, &value) && value == -256.0f);
    CHECK(pe_adc_convert(2048, cal, &value) && value == 0.0f);
    CHECK(pe_adc_convert(4095, cal, &value) && value == 255.875f);
    CHECK(!pe_adc_convert(4096, cal, &value) && value == 255.875f);
    CHECK(!pe_adc_convert(0, (PeAdc){4095, 0, NAN}, &value) && value == 255.875f);
    return 0;
}

/* 两桥区间不同。最后一相失败时，前五相也不能改写。 */
static int pwm(void)
{
    const PeBridge bridges[2] = {
        {10, 1, 3, 0, {0.1f, 0.9f}}, {10, 1, 3, 0, {0.2f, 0.8f}}
    };
    PeActuation request = {.valid = true, .permit = true, .gate = PE_GATE_PWM,
                           .duty = {{0.125f, 0.375f, 0.875f, 0.25f, 0.5f, 0.75f}}};
    const uint16_t expected[6] = {13, 38, 88, 25, 50, 75};
    uint16_t compare[6] = {0};
    CHECK(pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, expected, sizeof expected));
    request.duty.x[0] = 0.5f;
    /* 同一 Duty 在 C 相合法，移到 U 相越界。已算完的 ABC 也不得交付。 */
    request.duty.x[3] = request.duty.x[2];
    CHECK(!pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, expected, sizeof expected));
    request.duty.x[3] = 0.25f;
    request.duty.x[5] = 0.875f;
    CHECK(!pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, expected, sizeof expected));
    request.duty.x[5] = 0.75f;
    request.permit = false;
    CHECK(!pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, expected, sizeof expected));
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (!strcmp(argv[1], "adc")) return adc();
    if (!strcmp(argv[1], "pwm")) return pwm();
    return 2;
}
