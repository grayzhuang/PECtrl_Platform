/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_PC_H
#define DRIVE_PC_H

#include "Drive_RTE.h"

/* PC 激励逐拍提供 ABC、UVW 两路母线电压（V），Dc_Bus_Volt_Valid_Mask 的低两位依次标记有效性。 */
Struct_Drive_In PC_Frame_Build(const Struct_Drive_RTE *RTE, uint32_t Evt, uint32_t Now,
                               const float Dc_Bus_Volt_Meas[2], uint16_t Dc_Bus_Volt_Valid_Mask);
Struct_Window_State PC_Window_Build(const Struct_Drive_In *In);

#endif
