/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Replay_Main.c
 * @brief 从标准输入逐拍回放整机快照或虚拟外设数据。
 */

#include "PC_PWM_ISR.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>

/**
 * @brief 解析回放选项并逐行读入采样，向标准输出写出每拍结果。
 *
 * 标准输入每行按回放端口顺序给出 14 个空白分隔的数。输出为逗号分隔的 19 列，
 * ISR 路径另附诊断量和事件记录。遇错立即退出，先前已输出的行仍保留。
 *
 * @param[in]  argc  含程序名的参数个数
 * @param[in]  argv  程序名、电机型号和可选的 ISR 回放参数
 *
 * @retval 0  回放成功。
 * @retval 1  无有效行或流读写失败。
 * @retval 2  命令行参数无效。
 * @retval 3  控制实例初始化失败。
 * @retval 4  输入行格式错误。
 * @retval 5  单拍回放失败。
 */
int main(int argc, char **argv)
{
    const bool is_Raw = (argc == 10 || argc == 14) && !strcmp(argv[2],"--raw");
    const bool is_ISR = is_Raw || (argc == 6 && !strcmp(argv[2],"--isr"));
    if (argc != 2 && !is_ISR) return 2;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    if (!strcmp(argv[1],"1")) Cfg.e_Mtr = MTR_DTPPMSM_01;
    else if (!strcmp(argv[1],"2")) Cfg.e_Mtr = MTR_DTPPMSM_02;
    else return 2;
    Struct_Drive_RTE RTE;
    Struct_F28335_Target Target;
    Struct_ISR_Opt Opt = {0};
    float Diag[PE_DIAG_COUNT];
    uint32_t Evt[PE_EVT_COUNT];
    if (is_ISR) {
        long Values[3];
        for (int i = 0; i < 3; ++i) {
            char *End;
            errno = 0;
            const char *Arg = argv[i+3];
            Values[i] = strtol(Arg, &End, 10);
            if (End == Arg || *End || errno || Values[i] < -1 ||
                (i < 2 && Values[i] != 0 && Values[i] != 1)) return 2;
        }
        Opt = (Struct_ISR_Opt){.is_Spd_Mode=Values[0]!=0, .is_Board_Timing=Values[1]!=0,
            .Exit_Trip_At=Values[2], .is_Raw_IO=is_Raw};
        if (is_Raw) {
            double *Ch[] = {&Opt.ADC_Miss_At,
                &Opt.RDC_Timeout_At, &Opt.RDC_Flt_At, &Opt.Bad_Zero_At};
            for (int i = 0; i < 4; ++i) {
                char *End;
                errno = 0;
                const char *Arg = argv[i+6];
                const double X = strtod(Arg,&End);
                if (Arg==End || *End || errno || !isfinite(X) ||
                    X < -1 || X != floor(X)) return 2;
                *Ch[i] = X;
            }
        }
        if (F28335_Target_Init(&Target,&Cfg) != PE_OK) return 3;
        if (is_Raw && argc == 14) {
            double ADC[4];
            for (int i = 0; i < 4; ++i) {
                char *End;
                const char *Arg = argv[i+10];
                errno = 0;
                ADC[i] = strtod(Arg, &End);
                if (End == Arg || *End || errno) return 2;
            }
            if (!PC_ADC_Init(&Target, ADC)) return 2;
        }
    } else if (Drive_RTE_Init(&RTE,&Cfg,1,0,1) != PE_OK) return 3;
    double U[PE_REPLAY_INPUTS], Y[PE_REPLAY_OUTPUTS];
    uint32_t k = 0;
    char Line[1024];
    while (fgets(Line, sizeof Line, stdin)) {
        if (!strchr(Line,'\n') && !feof(stdin)) return 4;
        char *Field = Line;
        for (int i = 0; i < PE_REPLAY_INPUTS; ++i) {
            char *End;
            errno = 0;
            U[i] = strtod(Field,&End);
            if (End == Field || errno == ERANGE || (*End && !isspace((unsigned char)*End))) return 4;
            Field = End;
        }
        while (isspace((unsigned char)*Field)) ++Field;
        if (*Field) return 4;
        if (is_ISR) {
            if (!PC_PWM_ISR(&Target,&Opt,U,Y,Diag,Evt)) return 5;
        } else if (!Drive_Replay_Step(&RTE,k,U,Y)) return 5;
        ++k;
        for (int i = 0; i < PE_REPLAY_OUTPUTS; ++i) printf("%s%.17g",i ? "," : "",Y[i]);
        if (is_ISR) {
            for (int i = 0; i < PE_DIAG_COUNT; ++i) printf(",%.17g",Diag[i]);
            for (int i = 0; i < PE_EVT_COUNT; ++i) printf(",%lu",(unsigned long)Evt[i]);
        }
        putchar('\n');
    }
    return !k || !feof(stdin) || ferror(stdout);
}
