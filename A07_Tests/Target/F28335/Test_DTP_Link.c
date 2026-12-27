/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_RTE.h"

/* F28335 离线链接探针。没有中断向量和外设绑定，不可作为固件使用。 */
static Struct_Drive_RTE Drive;
static Struct_Drive_In Sample;
static Struct_Drive_Out Out;
static Struct_Window_State Window;
static Struct_Drive_Cfg Cfg;

int main(void)
{
    Cfg = Product_Cfg_Default();
    if (Drive_RTE_Init(&Drive, &Cfg, 1, 0, 1) != PE_OK) return 1;
    return (int)Drive_RTE_Step(&Drive, &Sample, &Window, &Out);
}
