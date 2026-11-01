/*

  thc.h - plasma cutter tool height control plugin

  Part of grblHAL

  Copyright (c) 2020-2026 Terje Io

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.

*/

#pragma once

#include "driver.h"

#if PLASMA_ENABLE

#define PLASMA_TMP_MATERIAL_ID_START 1000000
// parameter lookup entries
#define PLASMA_MATERIAL_NUMBER  12
#define PLASMA_MATERIAL_NAME    13
#define PLASMA_THC_ENABLE       14

typedef enum {
    Plasma_SetMode = 0,
    Plasma_SetCurrent,
    Plasma_SetPressure,
    Plasma_GetCurrentMin,
    Plasma_GetCurrentMax,
    Plasma_GetPressureMin,
    Plasma_GetPressureMax,
    Plasma_GetArcOnTimeLow,
    Plasma_GetArcOnTimeHigh,
} plasma_rs485_msg_t;

typedef struct
{
    bool thc_enabled;                // th
    union {
        float values[12];
        struct {
            float pierce_height;    //  0: ph - mandatory
            float pierce_delay;     //  1: pd - mandatory
            float feed_rate;        //  2: fr - mandatory
            float cut_height;       //  3: ch - mandatory
            float cut_voltage;      //  4: cv
            float pause_at_end;     //  5: pe
            float jump_height;      //  6: jh
            float jump_delay;       //  7: jd
            float kerf_width;       //  8: kw
            float cut_amps;         //  9: ca - PowerMax
            float gas_pressure;     // 10: gp - PowerMax
            float cut_mode;         // 11: cm - PowerMax
        };
    };
} plasma_params_t;

typedef struct material
{
    int32_t id;                     // nu
    char name[50];                  // na
    union {
        uint8_t flags;
        struct {
            uint8_t thc_enabled :1,
                    unassigned  :7;
        };
    } opts;
    plasma_params_t param;
    struct material *next;
} material_t;

typedef bool plasma_enumerate_materials_callback_ptr (material_t *material, void *data);
typedef bool (*plasma_set_current_ptr)(float current);
typedef bool (*plasma_set_pressure_ptr)(float psi);
typedef bool (*plasma_set_cut_mode_ptr)(uint16_t mode);

typedef bool (*plasma_load_materials_ptr)(void);
typedef bool (*plasma_save_materials_ptr)(void);

typedef struct {
    plasma_set_current_ptr set_current;
    plasma_set_pressure_ptr set_pressure;
    plasma_set_cut_mode_ptr set_cut_mode;
} plasma_control_t;

extern plasma_control_t cutter;

bool plasma_material_is_valid (material_t *material);
bool plasma_materials_clear (void);
bool plasma_material_add (material_t *material, bool overwrite);
bool plasma_enumerate_materials (plasma_enumerate_materials_callback_ptr callback, void *data);
bool plasma_register_material_handler (plasma_load_materials_ptr load, plasma_save_materials_ptr save);

#endif
