/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Common.h"
#include "BSW_Service_Internal.h"
#include <float.h>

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
    CHECK(!pe_adc_convert(0,cal,NULL));
    const PeAdc invalid[]={{0,0,1},{10,11,1},{10,0,0},{10,0,FLT_MAX}};
    for (unsigned i=0;i<sizeof invalid/sizeof *invalid;++i)
        CHECK(!pe_adc_convert(2,invalid[i],&value) && value==255.875f);
    return 0;
}

/* 两桥区间不同。有限越界只限本相，许可撤销时六路都不能写。 */
static int pwm(void)
{
    const PeBridge bridges[2] = {
        {3, 0, {0.1f, 0.9f}}, {3, 0, {0.2f, 0.8f}}
    };
    PeActuation request = {.valid = true, .permit = true, .gate = PE_GATE_PWM,
                           .duty = {{0.125f, 0.375f, 0.875f, 0.25f, 0.5f, 0.75f}}};
    const uint16_t expected[6] = {13, 38, 88, 25, 50, 75};
    uint16_t compare[6] = {0};
    const PeBridge reversed[2]={{3,0,{0.9f,0.1f}},bridges[1]};
    CHECK(!pe_pwm_compare(&request,reversed,100,compare) && !compare[0] && !compare[5]);
    CHECK(pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, expected, sizeof expected));
    request.duty.x[0] = 0.5f;
    /* 同一占空比在 C 相取 88，在 U 相取第二桥上限 80。 */
    request.duty.x[3] = request.duty.x[2];
    const uint16_t limited_u[6] = {50, 38, 88, 80, 50, 75};
    CHECK(pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, limited_u, sizeof limited_u));
    request.duty.x[3] = 0.25f;
    request.duty.x[5] = 0.875f;
    const uint16_t limited_w[6] = {50, 38, 88, 25, 50, 80};
    CHECK(pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, limited_w, sizeof limited_w));
    request.duty.x[5] = 0.75f;
    request.permit = false;
    CHECK(!pe_pwm_compare(&request, bridges, 100, compare));
    CHECK(!memcmp(compare, limited_w, sizeof limited_w));
    return 0;
}

/* 直接枚举单精度商，避免原值检查掩盖整数边界错误。 */
static int pwm_bounds(void)
{
    static const struct {
        uint16_t top;
        PeRange duty;
        uint16_t first, last; /* 反序表示空集 */
    } cases[] = {
        {1,{0,1},0,1}, {65535,{0,1},0,65535},
        {100,{0.1f,0.9f},10,90}, {100,{0.2f,0.8f},20,80},
        {7500,{0.1f,0.9f},750,6750}, {7500,{0.2f,0.8f},1500,6000},
        {7500,{0.10013f,0.10014f},751,751}, {7500,{0.1001f,0.10011f},1,0},
        {7500,{0.1f,0.10008f},750,750},
        {10000,{0.1f,0.9f},1000,9000}, {10000,{0.2f,0.8f},2000,8000},
        {10000,{0.10013f,0.10014f},1,0}, {10000,{0.1001f,0.10011f},1001,1001},
        {65475,{0.1f,0.9f},6548,58927}
    };
    const PeBridge full = {3,0,{0,1}};
    PeBridge b[2] = {full,full};
    const PePwmBounds old = {{11,22},{33,44}};
    PePwmBounds t = old;
    PeActuation request = {.valid=true,.permit=true,.gate=PE_GATE_PWM};
    uint16_t counts[6]={1,2,3,4,5,6};
    CHECK(!pe_pwm_compare(&request,b,0,counts) && counts[0]==1 && counts[5]==6);
    for (unsigned i=0; i<sizeof cases/sizeof cases[0]; ++i) {
        const uint16_t top=cases[i].top;
        const PeRange d=cases[i].duty;
        const bool valid=cases[i].first<=cases[i].last;
        for (int j=0; j<2; ++j) {
            b[j].duty=d;
            t=old;
            CHECK(pe_pwm_bounds_prepare(b,top,&t)==valid);
            if (valid) {
                CHECK(t.low[j]==cases[i].first && t.high[j]==cases[i].last);
                CHECK(t.low[1-j]==0 && t.high[1-j]==top);
            } else CHECK(!memcmp(&t,&old,sizeof t));
            for (uint32_t n=0; n<=top; ++n) {
                const float q=(float)n/top;
                CHECK((q>=d.low && q<=d.high)==(valid && n>=t.low[j] && n<=t.high[j]));
            }
            b[j]=full;
        }
    }
    return 0;
}

/* 两入口对同一请求独立判定。末相失败时，六个旧比较值都要保留。 */
static int pwm_quantization(void)
{
    PeBridge b[2]={{3,0,{0.1f,0.9f}}, {3,0,{0.2f,0.8f}}};
    const PeActuation good={.gate=PE_GATE_PWM, .valid=true, .permit=true,
        .duty={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}}};
    const uint16_t old[6]={11,22,33,44,55,66};
    PePwm p={.top=7500};
    uint16_t direct[6];
    CHECK(pe_pwm_bounds_prepare(b,p.top,&p.bounds));
    for (int i=0; i<6; ++i) {
        const PeRange d=b[i>=3].duty;
        const float x[]={d.low,d.high,nextafterf(d.low,1),nextafterf(d.high,0),
                         nextafterf(d.low,0),nextafterf(d.high,1),-FLT_MAX,FLT_MAX,
                         NAN,INFINITY,-INFINITY};
        for (int k=0; k<15; ++k) {
            PeActuation a=good;
            if (k<11) a.duty.x[i]=x[k];
            else if (k==11) a.valid=false;
            else if (k==12) a.permit=false;
            else a.gate=k==13 ? PE_GATE_OFF : PE_GATE_BOOT;
            memcpy(direct,old,sizeof old);
            memcpy(p.compare,old,sizeof old);
            CHECK(pe_pwm_compare(&a,b,p.top,direct)==(k<8));
            if (k<4) {
                pe_pwm_compare_prepared(&a.duty,&p);
                CHECK(!memcmp(direct,p.compare,sizeof direct));
            }
            if (k>=8) CHECK(!memcmp(direct,old,sizeof old));
            else CHECK(direct[i]==(k%2 ? p.bounds.high[i>=3] : p.bounds.low[i>=3]));
        }
    }
    PeActuation a=good;
    /* 逐个半计数及左右相邻浮点值对照取整定义，覆盖最大合法 top。 */
    for (unsigned n=750; n<6750; ++n) {
        const float h=((float)n+0.5f)/7500.0f;
        a.duty.x[0]=nextafterf(h,0);
        a.duty.x[1]=h;
        a.duty.x[2]=nextafterf(h,1);
        pe_pwm_compare_prepared(&a.duty,&p);
        for (int i=0; i<3; ++i)
            CHECK(p.compare[i]==(uint16_t)floorf(a.duty.x[i]*7500.0f+0.5f));
    }
    PeBridge full[2]={{3,0,{0,1}},{3,0,{0,1}}};
    PePwm largest={.top=UINT16_MAX};
    CHECK(pe_pwm_bounds_prepare(full,largest.top,&largest.bounds));
    a.duty=(PePhases){{0,0.5f,1,1,0,0.5f}};
    pe_pwm_compare_prepared(&a.duty,&largest);
    CHECK(largest.compare[0]==0 && largest.compare[1]==32768 && largest.compare[2]==65535);
    a=good;
    const float half[]={nextafterf(0.125f,0),0.125f,nextafterf(0.125f,1)};
    const uint16_t values[2][3]={{12,13,13},{937,938,938}};
    for (int j=0; j<2; ++j) {
        p.top=j ? 7500 : 100;
        CHECK(pe_pwm_bounds_prepare(b,p.top,&p.bounds));
        for (int k=0; k<3; ++k) {
            a.duty.x[2]=half[k];
            CHECK(pe_pwm_compare(&a,b,p.top,direct) && direct[2]==values[j][k]);
            pe_pwm_compare_prepared(&a.duty,&p);
            CHECK(!memcmp(direct,p.compare,sizeof direct));
        }
    }
    /* V 在区间内、W 在端点。两者直接舍入均为 751，需限至唯一可用计数 750。 */
    b[1].duty=(PeRange){0.1f,0.10008f};
    a.duty.x[3]=0.1f;
    a.duty.x[4]=0.100075f;
    a.duty.x[5]=b[1].duty.high;
    CHECK(pe_pwm_bounds_prepare(b,p.top,&p.bounds));
    memcpy(direct,old,sizeof old);
    memcpy(p.compare,old,sizeof old);
    CHECK(pe_pwm_compare(&a,b,p.top,direct) && direct[4]==750 && direct[5]==750);
    pe_pwm_compare_prepared(&a.duty,&p);
    CHECK(!memcmp(p.compare,direct,sizeof direct));
    /* 仍在区间内，0.10006 舍入为 750，反向限至唯一可用计数 751。 */
    b[1].duty=(PeRange){0.10005f,0.10014f};
    a.duty.x[3]=0.10006f;
    a.duty.x[4]=a.duty.x[5]=b[1].duty.low;
    CHECK(pe_pwm_bounds_prepare(b,p.top,&p.bounds));
    CHECK(pe_pwm_compare(&a,b,p.top,direct) && direct[3]==751);
    pe_pwm_compare_prepared(&a.duty,&p);
    CHECK(!memcmp(p.compare,direct,sizeof direct));
    memcpy(direct,old,sizeof old);
    b[1].duty=(PeRange){0.1001f,0.10011f};
    CHECK(!pe_pwm_compare(&a,b,p.top,direct) && !memcmp(direct,old,sizeof old));
    CHECK(!pe_pwm_compare(NULL,b,100,direct) && !pe_pwm_compare(&good,NULL,100,direct));
    CHECK(!pe_pwm_compare(&good,b,0,direct) && !pe_pwm_compare(&good,b,100,NULL));
    b[1].duty=(PeRange){0.8f,0.2f};
    CHECK(!pe_pwm_compare(&good,b,100,direct) && !memcmp(direct,old,sizeof old));
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (!strcmp(argv[1], "adc")) return adc();
    if (!strcmp(argv[1], "pwm")) return pwm();
    if (!strcmp(argv[1], "bounds")) return pwm_bounds();
    if (!strcmp(argv[1], "quantization")) return pwm_quantization();
    return 2;
}
