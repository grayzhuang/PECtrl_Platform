/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_rte.h"

/* F28335 离线链接探针。没有中断向量和外设绑定，不可作为固件使用。 */
static PeDriveRte drive;
static PeDriveInput sample;
static PeDriveOutput output;
static PeWindowState window;
static PeDriveConfig config;

int main(void)
{
    config = ProductConfig_Default();
    if (pe_drive_init(&drive, &config, 1, 0, 1) != PE_OK) return 1;
    return (int)pe_rte_fast_step(&drive, &sample, &window, &output);
}
