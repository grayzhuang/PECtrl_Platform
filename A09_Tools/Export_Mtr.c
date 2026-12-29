/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Export_Mtr.c
 * @brief 从产品参数库向标准输出导出电机 JSON 快照。
 */

#include "Product_Cfg.h"
#include <stdio.h>
#include <string.h>

/**
 * @brief 按电机名称构建默认参数并导出可往返的单精度快照。
 *
 * 只导出指定型号的默认配置，电感沿用库记录的原始基准。浮点字段按最多 9 位有效数字
 * 写入标准输出以支持单精度往返，不读取运行中的在线标定值。
 *
 * @param[in]  argc  含程序名的参数个数
 * @param[in]  argv  程序名与待导出的电机名称
 *
 * @retval 0  导出成功。
 * @retval 1  标准输出写入失败。
 * @retval 2  参数个数错误或型号未知。
 * @retval 3  产品参数构建失败。
 */
int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    const Struct_Mtr_Param *Record = NULL;
    const Enum_Mtr_ID e_IDs[] = {MTR_DTPPMSM_01, MTR_DTPPMSM_02};
    for (size_t i = 0; i < sizeof e_IDs / sizeof e_IDs[0]; ++i) {
        const Struct_Mtr_Param *Cand = Mtr_Param_Find(e_IDs[i]);
        if (Cand && !strcmp(argv[1],Cand->Name)) Record = Cand;
    }
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_Param Param;
    if (!Record) return 2;
    Cfg.e_Mtr = Record->e_ID;
    if (!ASW_Param_Build(&Cfg,1,&Param)) return 3;
    const bool is_Modal = Record->e_Basis == MTR_MODAL;
    printf("{\n \"meta\":{\"motorId\":\"%s\",\"motorType\":\"DTPPMSM\",\"schemaVersion\":3,"
           "\"parameterVersion\":%u,\"snapshotType\":\"default\",\"sourceRevision\":\"%s\","
           "\"buildConfig\":\"PC-%u\"},\n",Record->Name,(unsigned)Record->Ver,
           PE_PARAM_SOURCE,(unsigned)CFG_MOTOR);
    printf(" \"configuration\":{\"phaseCount\":6,\"windingCount\":2,\"windingShiftDeg\":%.9g,"
           "\"polePairs\":%u,\"periodUs\":%lu},\n",
           Record->Wdg_Shift*180.0f/PE_PI_F,(unsigned)Record->Np,(unsigned long)Cfg.PWM_Period);
    printf(" \"electrical\":{\"Rs\":%.9g,\"Psif\":%.9g,",Record->Rs,Record->Psif);
    if (is_Modal) {
        printf("\"inductanceBasis\":\"modal\",\"LdMu\":%.9g,\"LqMu\":%.9g,"
               "\"LdDelta\":%.9g,\"LqDelta\":%.9g},\n",
               Record->Modal.X[0],Record->Modal.X[1],Record->Modal.X[2],Record->Modal.X[3]);
    } else {
        printf("\"inductanceBasis\":\"selfMutual\",\"LdSelf\":%.9g,\"LqSelf\":%.9g,"
               "\"Md\":%.9g,\"Mq\":%.9g},\n",Record->Self_Dx,Record->Self_Qx,Record->Mutual_Dx,Record->Mutual_Qx);
    }
    printf(" \"mechanical\":{\"J\":%.9g},\n",Record->J);
    printf(" \"units\":{\"Rs\":\"Ohm\",\"Psif\":\"Wb\",\"J\":\"kg*m^2\",%s}\n}\n",
        is_Modal ? "\"LdMu\":\"H\",\"LqMu\":\"H\",\"LdDelta\":\"H\",\"LqDelta\":\"H\"" :
                "\"LdSelf\":\"H\",\"LqSelf\":\"H\",\"Md\":\"H\",\"Mq\":\"H\"");
    return fflush(stdout) != 0 || ferror(stdout);
}
