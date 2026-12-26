/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_PLANT_H
#define LOOP_PLANT_H

typedef struct {
    float current_a;
} PeWinding;

typedef struct {
    float inductor_a;
    float output_v;
} PeBuck;

void pe_winding_advance(PeWinding *plant, float voltage_v, float dt_s);
void pe_buck_advance(PeBuck *plant, float duty, float dt_s);

#endif
