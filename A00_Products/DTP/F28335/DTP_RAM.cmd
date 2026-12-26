/* SPDX-License-Identifier: Apache-2.0 */
/* F28335 内部 SARAM，地址和长度均按 16 位字计。外设由 TI nonBIOS 文件分配。 */
MEMORY
{
    PAGE 0:
        BEGIN    : origin = 0x000000, length = 0x000002
        RAML0_5  : origin = 0x008000, length = 0x006000
        RESET    : origin = 0x3fffc0, length = 0x000002
        ADC_CAL  : origin = 0x380080, length = 0x000009
    PAGE 1:
        RAML6    : origin = 0x00e000, length = 0x001000
        RAML7    : origin = 0x00f000, length = 0x001000
}

SECTIONS
{
    codestart   : > BEGIN,   PAGE = 0
    .text       : > RAML0_5, PAGE = 0
    .TI.ramfunc : > RAML0_5, PAGE = 0
    .cinit      : > RAML0_5, PAGE = 0
    .pinit      : > RAML0_5, PAGE = 0
    .switch     : > RAML0_5, PAGE = 0
    .econst     : > RAML0_5, PAGE = 0
    FPUmathTables : > RAML0_5, PAGE = 0, ALIGN(2)
    .reset      : > RESET,   PAGE = 0, TYPE = DSECT
    .adc_cal    : > ADC_CAL, PAGE = 0, TYPE = NOLOAD
    .ebss       : > RAML6,   PAGE = 1
    .esysmem    : > RAML6,   PAGE = 1
    .stack      : > RAML7,   PAGE = 1
}
