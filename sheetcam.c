/*

  sheetcam.c - plasma cutter tool height control plugin

  Part of grblHAL

  Copyright (c) 2025-2026 Terje Io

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

typedef struct {
    uint16_t id;
    vfs_file_t *file;
} scm_t;

static struct
{
    int8_t to;
    bool custom;
} const map[] = {
    {  8, false }, // 8: kw
    {  1, false }, // 5: pd - mandatory
    {  5, false }, // 5: pe
    {  0, false }, // 5: ph - mandatory
    {  3, false }, // 3: ch - mandatory
    {  2, false }, // 2: fr - mandatory
    {  4, true  }, // 4: cv
    { -1, false },
    { -1, false },
    {  9, true  }, // 9: ca - PowerMax
    { -1, false },
    { -1, false }
};

// Custom fields [[Tool<n>/Custom]] - Preset\ volts - Preset\ current - NO\ DTHC\ -\ 0
static const char mfile[] = "/sheetcam/default.tools";
static const char params[] = "Pierce\\ height,Pierce\\ delay,Feed\\ rate,Cut\\ height,Preset\\ volts,Pause\\ at\\ end\\ of\\ cut,jh,jd,Kerf\\ width,Preset\\ current,gp,cm,Tool\\ number,Name,NO\\ DTHC\\ -\\ 0"; // NOTE: must match layout of material_t

static on_vfs_mount_ptr on_vfs_mount;

static void write_value (uint_fast8_t idx, char *value, vfs_file_t *file)
{
    char buf[30];

    vfs_puts(strgetentry(buf, params, idx, ','), file);
    vfs_puts("=", file);
    vfs_puts(value, file);
    vfs_puts(ASCII_EOL, file);
}

static bool save_material (material_t *material, void *data)
{
    scm_t *scm = data;

    if(material->id >= 0 && material->id < PLASMA_TMP_MATERIAL_ID_START) {

        vfs_puts("[Tool", scm->file);
        vfs_puts(uitoa(scm->id), scm->file);
        vfs_puts("]" ASCII_EOL "Type=PlasmaTool" ASCII_EOL, scm->file);

        write_value(PLASMA_MATERIAL_NAME, material->name, scm->file);
        write_value(PLASMA_MATERIAL_NUMBER, uitoa(material->id), scm->file);

        vfs_puts("Comment=" ASCII_EOL, scm->file);

        int_fast8_t idx, map_to;
        bool custom = material->opts.thc_enabled;

        for(idx = 0; idx < sizeof_field(material_t, param.values) / sizeof(float); idx++) {
            if((map_to = map[idx].to) >= 0 && !isnanf(material->param.values[map_to])) {
                if(!map[idx].custom)
                    write_value(map_to, trim_float(ftoa(material->param.values[map_to], 3)), scm->file);
                else
                    custom = true;
            }
        }

        if(custom) {

            vfs_puts("[Tool", scm->file);
            vfs_puts(uitoa(scm->id), scm->file);
            vfs_puts("/Custom]" ASCII_EOL, scm->file);

            for(idx = 0; idx < sizeof_field(material_t, param.values) / sizeof(float); idx++) {
                if((map_to = map[idx].to) >= 0 && map[idx].custom && !isnanf(material->param.values[map_to]))
                    write_value(map_to, trim_float(ftoa(material->param.values[map_to], 3)), scm->file);
            }

            if(material->opts.thc_enabled)
                write_value(PLASMA_THC_ENABLE, uitoa(material->param.thc_enabled == 0), scm->file);
        }

        scm->id++;
    }

    return false;
}

static bool save_materials (void)
{
    scm_t scm = {0} ;
    vfs_stat_t st;

    if(vfs_stat(mfile, &st) != 0)
        return false;

    if(!st.st_mode.read_only && (scm.file = vfs_open(mfile, "w"))) {
        plasma_enumerate_materials(save_material, &scm);
        vfs_close(scm.file);
    }

    return !!scm.file;
}

static bool load_materials (void /*const char *path*/)
{
    char c, *eq, buf[50];
    uint_fast8_t idx = 0;
    vfs_file_t *file;
    status_code_t status = Status_GcodeUnusedWords;

    material_t material;

    if((file = vfs_open(mfile, "r"))) {

        plasma_materials_clear();

        while(vfs_read(&c, 1, 1, file) == 1) {

            if(c == ASCII_CR || c == ASCII_LF) {
                buf[idx] = '\0';
                if(*buf && !strncmp(buf, "[Tool", 5) && !strchr(buf, '/')) {

                    if(status == Status_OK && plasma_material_is_valid(&material))
                        plasma_material_add(&material, true);

                    material.id = -1;
                    *material.name = '\0';
                    material.opts.flags = 0;
                    material.param.thc_enabled = On;
                    status = Status_GcodeUnusedWords;

                    for(idx = 0; idx < sizeof_field(material_t, param.values) / sizeof(float); idx++)
                        material.param.values[idx] = NAN;
                }

                if((eq = strchr(buf, '='))) {

                    int32_t p;

                    *eq = '\0';

                    switch((p = strlookup(buf, params, ','))) {

                        case -1:
                            break;

                        case PLASMA_MATERIAL_NUMBER:
                            {
                                uint32_t id;
                                uint_fast8_t cc = 1;
                                if((status = read_uint(eq, &cc, &id)) == Status_OK) {
                                    if(id > 0)
                                        material.id = (int32_t)id;
                                    else
                                        status = Status_SettingValueOutOfRange;
                                }
                            }
                            break;

                        case PLASMA_MATERIAL_NAME:
                            strncpy(material.name, eq + 1, sizeof(material.name) - 1);
                            break;

                        case PLASMA_THC_ENABLE:
                            material.opts.thc_enabled = On;
                            material.param.thc_enabled = eq[1] == '0';
                            break;

                        default:
                            {
                                uint_fast8_t cc = 1;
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

void sheetcam_init (void)
{
    on_vfs_mount = vfs.on_mount;
    vfs.on_mount = onMount;
}

#endif // PLASMA_ENABLE
