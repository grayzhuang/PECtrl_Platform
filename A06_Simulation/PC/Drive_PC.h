/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_PC_H
#define DRIVE_PC_H

#include "Drive_RTE.h"

/* PC 激励逐拍提供 ABC、UVW 两路母线电压（V），bus_mask 的低两位依次标记有效性。 */
PeDriveInput pe_pc_frame(const PeDriveRte *r, uint32_t event, uint32_t now_us,
                         const float Dc_Bus_Volt_Meas[2], uint16_t bus_mask);
PeWindowState pe_pc_window(const PeDriveInput *in);

#endif
