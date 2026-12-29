/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_BSW_Service.c
 * @brief ADC 服务与 PWM 计数量化的边界测试。
 *
 * @note 各无参检查返回 0 表示通过，首次断言失败返回 1。用例名由分派入口单独检查。
 */

#include "Test_Intf.h"
#include "BSW_Service_Internal.h"
#include <float.h>

/**
 * @brief 检查 ADC 换算、标定与非法码值处理。
 *
 * 对照零点和两端码值。拒绝时保留调用方原值。
 */
static int Test_ADC(void)
{
    const Struct_ADC ADC_Calib = {4095, 2048, 0.125f};
    float Value;
    CHECK(ADC_Convert(0, ADC_Calib, &Value) && Value == -256.0f);
    CHECK(ADC_Convert(2048, ADC_Calib, &Value) && Value == 0.0f);
    CHECK(ADC_Convert(4095, ADC_Calib, &Value) && Value == 255.875f);
    CHECK(!ADC_Convert(4096, ADC_Calib, &Value) && Value == 255.875f);
    CHECK(!ADC_Convert(0, (Struct_ADC){4095, 0, NAN}, &Value) && Value == 255.875f);
    CHECK(!ADC_Convert(0,ADC_Calib,NULL));
    const Struct_ADC Invalid[]={{0,0,1},{10,11,1},{10,0,0},{10,0,FLT_MAX}};
    for (unsigned i=0;i<sizeof Invalid/sizeof *Invalid;++i)
        CHECK(!ADC_Convert(2,Invalid[i],&Value) && Value==255.875f);
    return 0;
}

/**
 * @brief 检查独立量化入口的许可、边界与整组写出。
 *
 * 两桥区间不同。有限越界只限本相，许可撤销时六路都不能写。
 */
static int Test_PWM(void)
{
    const Struct_Bridge Bridges[2] = {
        {3,{0.1f, 0.9f}}, {3,{0.2f, 0.8f}}
    };
    Struct_Actuation Gate_Req = {.is_Valid = true, .is_Permit = true, .e_Gate = PE_GATE_PWM,
                           .Duty = {{0.125f, 0.375f, 0.875f, 0.25f, 0.5f, 0.75f}}};
    const uint16_t Expected[6] = {13, 38, 88, 25, 50, 75};
    uint16_t Cmp[6] = {0};
    const Struct_Bridge Reversed[2]={{3,{0.9f,0.1f}},Bridges[1]};
    CHECK(!PWM_Cmp_Step(&Gate_Req,Reversed,100,Cmp) && !Cmp[0] && !Cmp[5]);
    CHECK(PWM_Cmp_Step(&Gate_Req, Bridges, 100, Cmp));
    CHECK(!memcmp(Cmp, Expected, sizeof Expected));
    Gate_Req.Duty.X[0] = 0.5f;
    /* 同一占空比在 C 相取 88，在 U 相取第二桥上限 80。 */
    Gate_Req.Duty.X[3] = Gate_Req.Duty.X[2];
    const uint16_t Limited_U[6] = {50, 38, 88, 80, 50, 75};
    CHECK(PWM_Cmp_Step(&Gate_Req, Bridges, 100, Cmp));
    CHECK(!memcmp(Cmp, Limited_U, sizeof Limited_U));
    Gate_Req.Duty.X[3] = 0.25f;
    Gate_Req.Duty.X[5] = 0.875f;
    const uint16_t Limited_W[6] = {50, 38, 88, 25, 50, 80};
    CHECK(PWM_Cmp_Step(&Gate_Req, Bridges, 100, Cmp));
    CHECK(!memcmp(Cmp, Limited_W, sizeof Limited_W));
    Gate_Req.Duty.X[5] = 0.75f;
    Gate_Req.is_Permit = false;
    CHECK(!PWM_Cmp_Step(&Gate_Req, Bridges, 100, Cmp));
    CHECK(!memcmp(Cmp, Limited_W, sizeof Limited_W));
    return 0;
}

/**
 * @brief 验证占空比边界对应的可用比较计数。
 *
 * 直接枚举单精度商，避免原值检查掩盖整数边界错误。
 */
static int Test_PWM_Lim(void)
{
    static const struct {
        uint16_t Top;
        Struct_Range Duty;
        uint16_t First, Last; /* 反序表示空集 */
    } Cases[] = {
        {1,{0,1},0,1}, {65535,{0,1},0,65535},
        {100,{0.1f,0.9f},10,90}, {100,{0.2f,0.8f},20,80},
        {7500,{0.1f,0.9f},750,6750}, {7500,{0.2f,0.8f},1500,6000},
        {7500,{0.10013f,0.10014f},751,751}, {7500,{0.1001f,0.10011f},1,0},
        {7500,{0.1f,0.10008f},750,750},
        {10000,{0.1f,0.9f},1000,9000}, {10000,{0.2f,0.8f},2000,8000},
        {10000,{0.10013f,0.10014f},1,0}, {10000,{0.1001f,0.10011f},1001,1001},
        {65475,{0.1f,0.9f},6548,58927}
    };
    const Struct_Bridge Full = {3,{0,1}};
    Struct_Bridge Bridge_B[2] = {Full,Full};
    const Struct_PWM_Lim Old = {{11,22},{33,44}};
    Struct_PWM_Lim PWM_Lim = Old;
    Struct_Actuation Gate_Req = {.is_Valid=true,.is_Permit=true,.e_Gate=PE_GATE_PWM};
    uint16_t Cnt[6]={1,2,3,4,5,6};
    CHECK(!PWM_Cmp_Step(&Gate_Req,Bridge_B,0,Cnt) && Cnt[0]==1 && Cnt[5]==6);
    for (unsigned i=0; i<sizeof Cases/sizeof Cases[0]; ++i) {
        const uint16_t Top=Cases[i].Top;
        const Struct_Range Range=Cases[i].Duty;
        const bool is_Valid=Cases[i].First<=Cases[i].Last;
        for (int j=0; j<2; ++j) {
            Bridge_B[j].Duty=Range;
            PWM_Lim=Old;
            CHECK(PWM_Cmp_Lim_Prepare(Bridge_B,Top,&PWM_Lim)==is_Valid);
            if (is_Valid) {
                CHECK(PWM_Lim.Low[j]==Cases[i].First && PWM_Lim.High[j]==Cases[i].Last);
                CHECK(PWM_Lim.Low[1-j]==0 && PWM_Lim.High[1-j]==Top);
            } else CHECK(!memcmp(&PWM_Lim,&Old,sizeof PWM_Lim));
            for (uint32_t N=0; N<=Top; ++N) {
                const float Qx=(float)N/Top;
                CHECK((Qx>=Range.Low && Qx<=Range.High)==(is_Valid && N>=PWM_Lim.Low[j] && N<=PWM_Lim.High[j]));
            }
            Bridge_B[j]=Full;
        }
    }
    return 0;
}

/**
 * @brief 在半计数及相邻浮点值两侧核对舍入方向，另用单个可用计数检查最终裁剪。
 *
 * 两入口对同一请求独立判定。末相失败时，六个旧比较值都要保留。
 */
static int Test_PWM_Quantization(void)
{
    Struct_Bridge Bridge_B[2]={{3,{0.1f,0.9f}}, {3,{0.2f,0.8f}}};
    const Struct_Actuation Good={.e_Gate=PE_GATE_PWM, .is_Valid=true, .is_Permit=true,
        .Duty={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}}};
    const uint16_t Old[6]={11,22,33,44,55,66};
    Struct_PWM PWM={.Top=7500};
    uint16_t Direct[6];
    CHECK(PWM_Cmp_Lim_Prepare(Bridge_B,PWM.Top,&PWM.Lim));
    for (int i=0; i<6; ++i) {
        const Struct_Range Range=Bridge_B[i>=3].Duty;
        const float X[]={Range.Low,Range.High,nextafterf(Range.Low,1),nextafterf(Range.High,0),
                         nextafterf(Range.Low,0),nextafterf(Range.High,1),-FLT_MAX,FLT_MAX,
                         NAN,INFINITY,-INFINITY};
        for (int k=0; k<15; ++k) {
            Struct_Actuation Req_A=Good;
            if (k<11) Req_A.Duty.X[i]=X[k];
            else if (k==11) Req_A.is_Valid=false;
            else if (k==12) Req_A.is_Permit=false;
            else Req_A.e_Gate=k==13 ? PE_GATE_OFF : PE_GATE_BOOT;
            memcpy(Direct,Old,sizeof Old);
            memcpy(PWM.Cmp,Old,sizeof Old);
            CHECK(PWM_Cmp_Step(&Req_A,Bridge_B,PWM.Top,Direct)==(k<8));
            if (k<4) {
                PWM_Cmp_Prepared_Step(&Req_A.Duty,&PWM);
                CHECK(!memcmp(Direct,PWM.Cmp,sizeof Direct));
            }
            if (k>=8) CHECK(!memcmp(Direct,Old,sizeof Old));
            else CHECK(Direct[i]==(k%2 ? PWM.Lim.High[i>=3] : PWM.Lim.Low[i>=3]));
        }
    }
    Struct_Actuation Req_A=Good;
    /* 逐个半计数及左右相邻浮点值对照取整定义，覆盖最大合法 top。 */
    for (unsigned N=750; N<6750; ++N) {
        const float H=((float)N+0.5f)/7500.0f;
        Req_A.Duty.X[0]=nextafterf(H,0);
        Req_A.Duty.X[1]=H;
        Req_A.Duty.X[2]=nextafterf(H,1);
        PWM_Cmp_Prepared_Step(&Req_A.Duty,&PWM);
        for (int i=0; i<3; ++i)
            CHECK(PWM.Cmp[i]==(uint16_t)floorf(Req_A.Duty.X[i]*7500.0f+0.5f));
    }
    Struct_Bridge Full[2]={{3,{0,1}},{3,{0,1}}};
    Struct_PWM Largest={.Top=UINT16_MAX};
    CHECK(PWM_Cmp_Lim_Prepare(Full,Largest.Top,&Largest.Lim));
    Req_A.Duty=(Struct_Phs){{0,0.5f,1,1,0,0.5f}};
    PWM_Cmp_Prepared_Step(&Req_A.Duty,&Largest);
    CHECK(Largest.Cmp[0]==0 && Largest.Cmp[1]==32768 && Largest.Cmp[2]==65535);
    Req_A=Good;
    const float Half[]={nextafterf(0.125f,0),0.125f,nextafterf(0.125f,1)};
    const uint16_t Values[2][3]={{12,13,13},{937,938,938}};
    for (int j=0; j<2; ++j) {
        PWM.Top=j ? 7500 : 100;
        CHECK(PWM_Cmp_Lim_Prepare(Bridge_B,PWM.Top,&PWM.Lim));
        for (int k=0; k<3; ++k) {
            Req_A.Duty.X[2]=Half[k];
            CHECK(PWM_Cmp_Step(&Req_A,Bridge_B,PWM.Top,Direct) && Direct[2]==Values[j][k]);
            PWM_Cmp_Prepared_Step(&Req_A.Duty,&PWM);
            CHECK(!memcmp(Direct,PWM.Cmp,sizeof Direct));
        }
    }
    /* V 在区间内、W 在端点。两者直接舍入均为 751，需限至唯一可用计数 750。 */
    Bridge_B[1].Duty=(Struct_Range){0.1f,0.10008f};
    Req_A.Duty.X[3]=0.1f;
    Req_A.Duty.X[4]=0.100075f;
    Req_A.Duty.X[5]=Bridge_B[1].Duty.High;
    CHECK(PWM_Cmp_Lim_Prepare(Bridge_B,PWM.Top,&PWM.Lim));
    memcpy(Direct,Old,sizeof Old);
    memcpy(PWM.Cmp,Old,sizeof Old);
    CHECK(PWM_Cmp_Step(&Req_A,Bridge_B,PWM.Top,Direct) && Direct[4]==750 && Direct[5]==750);
    PWM_Cmp_Prepared_Step(&Req_A.Duty,&PWM);
    CHECK(!memcmp(PWM.Cmp,Direct,sizeof Direct));
    /* 仍在区间内，0.10006 舍入为 750，反向限至唯一可用计数 751。 */
    Bridge_B[1].Duty=(Struct_Range){0.10005f,0.10014f};
    Req_A.Duty.X[3]=0.10006f;
    Req_A.Duty.X[4]=Req_A.Duty.X[5]=Bridge_B[1].Duty.Low;
    CHECK(PWM_Cmp_Lim_Prepare(Bridge_B,PWM.Top,&PWM.Lim));
    CHECK(PWM_Cmp_Step(&Req_A,Bridge_B,PWM.Top,Direct) && Direct[3]==751);
    PWM_Cmp_Prepared_Step(&Req_A.Duty,&PWM);
    CHECK(!memcmp(PWM.Cmp,Direct,sizeof Direct));
    memcpy(Direct,Old,sizeof Old);
    Bridge_B[1].Duty=(Struct_Range){0.1001f,0.10011f};
    CHECK(!PWM_Cmp_Step(&Req_A,Bridge_B,PWM.Top,Direct) && !memcmp(Direct,Old,sizeof Old));
    CHECK(!PWM_Cmp_Step(NULL,Bridge_B,100,Direct) && !PWM_Cmp_Step(&Good,NULL,100,Direct));
    CHECK(!PWM_Cmp_Step(&Good,Bridge_B,0,Direct) && !PWM_Cmp_Step(&Good,Bridge_B,100,NULL));
    Bridge_B[1].Duty=(Struct_Range){0.8f,0.2f};
    CHECK(!PWM_Cmp_Step(&Good,Bridge_B,100,Direct) && !memcmp(Direct,Old,sizeof Old));
    return 0;
}

/** @brief 分派 ADC 换算、PWM 请求、计数边界和量化场景，未知名称返回 2。 */
int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "adc")) return Test_ADC();
    if (!strcmp(Case_Name, "pwm")) return Test_PWM();
    if (!strcmp(Case_Name, "bounds")) return Test_PWM_Lim();
    if (!strcmp(Case_Name, "quantization")) return Test_PWM_Quantization();
    return 2;
}
