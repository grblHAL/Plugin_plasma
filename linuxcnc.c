/*

  linuxcnc.c - plasma cutter tool height control plugin

  Part of grblHAL

  Copyright (c) 2025 - 2026 Terje Io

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

#include "thc.h"

#if PLASMA_ENABLE

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "grbl/vfs.h"
#include "grbl/strutils.h"
#include "grbl/task.h"

static const char mfile[] = "/linuxcnc/material.cfg";
static const char params[] = "PIERCE_HEIGHT,PIERCE_DELAY,CUT_SPEED,CUT_HEIGHT,CUT_VOLTS,PAUSE_AT_END,PUDDLE_JUMP_HEIGHT,PUDDLE_JUMP_DELAY,KERF_WIDTH,CUT_AMPS,GAS_PRESSURE,CUT_MODE,-,NAME,THC";

static on_vfs_mount_ptr on_vfs_mount;

static void write_value (uint_fast8_t idx, char *value, vfs_file_t *file)
{
    char buf[30];

    vfs_puts(strgetentry(buf, params, idx, ','), file);
    vfs_puts(" = ", file);
    vfs_puts(value, file);
    vfs_puts(ASCII_EOL, file);
}

static bool save_material (material_t *material, void *data)
{
    vfs_file_t *file = data;

    if(material->id >= 0 && material->id < PLASMA_TMP_MATERIAL_ID_START) {

        vfs_puts("[PLASMA_MATERIAL_NUMBER_", file);
        vfs_puts(uitoa(material->id), file);
        vfs_puts("]" ASCII_EOL, file);

        write_value(PLASMA_MATERIAL_NAME, material->name, file);

        if(material->param.thc_enabled)
            write_value(PLASMA_THC_ENABLE, uitoa(material->param.thc_enabled), file);

        uint_fast8_t idx;

        for(idx = 0; idx < sizeof_field(material_t, param.values) / sizeof(float); idx++) {
            if(!isnanf(material->param.values[idx]))
                write_value(idx, trim_float(ftoa(material->param.values[idx], 3)), file);
        }

        vfs_puts(ASCII_EOL, file);
    }

    return false;
}

static bool save_materials (void)
{
    vfs_stat_t st;
    vfs_file_t *file = NULL;

    if(vfs_stat(mfile, &st) != 0)
        return false;

    if(!st.st_mode.read_only && (file = vfs_open(mfile, "w"))) {
        plasma_enumerate_materials(save_material, file);
        vfs_close(file);
    }

    return !!file;
}

static bool load_materials (void /*const char *path*/)
{
    // NOTE: must match layout of material_t

    char c, *eq, buf[100];
    uint_fast8_t idx = 0;
    vfs_file_t *file;
    status_code_t status = Status_GcodeUnusedWords;

    material_t material;

    if((file = vfs_open(mfile, "r"))) {

        plasma_materials_clear();

        while(vfs_read(&c, 1, 1, file) == 1) {

            if(c == ASCII_CR || c == ASCII_LF) {

                buf[idx] = '\0';

                if(*buf == '[') {

                    if(status == Status_OK && plasma_material_is_valid(&material))
                        plasma_material_add(&material, true);

                    status = Status_GcodeUnusedWords;

                    if((eq = strchr(buf, ']'))) {

                        *eq = '\0';

                        if((eq = strrchr(buf, '_'))) {
                            uint32_t id;
                            uint_fast8_t cc = 1;
                            if((status = read_uint(eq, &cc, &id)) == Status_OK) {
                                material.id = (int32_t)id;
                                material.opts.flags = 0;
//??                            material.opts.thc_enabled = On;
                                material.param.thc_enabled = material.opts.thc_enabled;
                                *material.name = '\0';
                                for(idx = 0; idx < sizeof_field(material_t, param.values) / sizeof(float); idx++)
                                    material.param.values[idx] = NAN;
                            }
                        }
                    }
                }

                if(status == Status_OK && (eq = strchr(buf, '='))) {

                    int32_t p;

                    *eq++ = '\0';

                    while(*eq == ' ')
                        eq++;

                    switch((p = strlookup(strtok(buf, " "), params, ','))) {

                        case -1:
                            status = Status_GcodeUnsupportedCommand;
                            break;

                        case PLASMA_MATERIAL_NUMBER:
                            // read out of the header
                            break;

                        case PLASMA_MATERIAL_NAME:
                            strncpy(material.name, eq, sizeof(material.name) - 1);
                            material.name[sizeof(material.name) - 1] = '\0';
                            break;

                        case PLASMA_THC_ENABLE:
                            material.opts.thc_enabled = On;
                            material.param.thc_enabled = *eq != '0';
                            break;

                        default:
                            {
                                uint_fast8_t cc = 0;
                                if(!read_float(eq, &cc, &material.param.values[p]))
                                    status = Status_BadNumberFormat;
                            }
                            break;
                    }
                }
                idx = 0;
            } else if(idx < sizeof(buf))
                buf[idx++] = c;
        }

        if(status == Status_OK && plasma_material_is_valid(&material))
            plasma_material_add(&material, true);

        vfs_close(file);
    }

    return status == Status_OK;
}

static void try_load_materials (void *data)
{
    vfs_stat_t st;

    if(vfs_stat(mfile, &st) == 0 && plasma_register_material_handler(load_materials, save_materials))
        load_materials();
}

static void onMount (const char *path, const vfs_t *fs, vfs_st_mode_t mode)
{
    if(on_vfs_mount)
        on_vfs_mount(path, fs, mode);

    if(sys.driver_started)
        try_load_materials(NULL);
    else
        task_run_on_startup(try_load_materials, NULL);
}

void linuxcnc_init (void)
{
    on_vfs_mount = vfs.on_mount;
    vfs.on_mount = onMount;
}

#endif // PLASMA_ENABLE
