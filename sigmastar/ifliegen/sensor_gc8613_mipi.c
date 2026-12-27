/*
 * sensor_gc8613_mipi.c- Sgs
 *
 * Copyright (c) [2019~2025] Sgs Technology Ltd.
 *
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License version 2 for more details.
 *
 */
#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>
#include <drv_sensor.h>

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(gc8613_MIPI);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_MIPI_LANE_NUM (2)

#define SENSOR_IFBUS_TYPE CUS_SENIF_BUS_MIPI
#define SENSOR_DATAPREC   CUS_DATAPRECISION_10
#define SENSOR_BAYERID    CUS_BAYER_RG
#define SENSOR_RGBIRID    CUS_RGBIR_NONE

#define Preview_MCLK_SPEED         CUS_CMU_CLK_24MHZ
#define Preview_MCLK_SPEED_HDR_DOL CUS_CMU_CLK_27MHZ

#define Preview_line_period 22222
#define vts_30fps           2250
#define Preview_WIDTH       3840
#define Preview_HEIGHT      2160
#define Preview_MAX_FPS     20
#define Preview_MIN_FPS     5

#define Preview_line_period_HDR_DOL 29630
#define vts_30fps_HDR_DOL           2500
#define Preview_MAX_FPS_HDR_DOL     15
#define Preview_MIN_FPS_HDR_DOL     5
#define MAX_SHORT_EXP_HDR_DOL       130

#define SENSOR_I2C_ADDR   0x62
#define SENSOR_I2C_SPEED  200000
#define SENSOR_I2C_LEGACY I2C_NORMAL_MODE
#define SENSOR_I2C_FMT    I2C_FMT_A16D8

#define SENSOR_MAX_GAIN                  (776 * 1024)
#define SENSOR_MIN_GAIN                  (1 * 1024)
#define SENSOR_GAIN_DELAY_FRAME_COUNT    (2)
#define SENSOR_SHUTTER_DELAY_FRAME_COUNT (2)
#define SENSOR_GAIN_CTRL_NUM             (1)
#define SENSOR_SHUTTER_CTRL_NUM          (1)
#define SENSOR_SHUTTER_CTRL_NUM_HDR_DOL  (2)

typedef struct {
    struct {
        u16 pre_div0;
        u16 div124;
        u16 div_cnt7b;
        u16 sdiv0;
        u16 mipi_div0;
        u16 r_divp;
        u16 sdiv1;
        u16 r_seld5;
        u16 r_sclk_dac;
        u16 sys_sel;
        u16 pdac_sel;
        u16 adac_sel;
        u16 pre_div_sp;
        u16 r_div_sp;
        u16 div_cnt5b;
        u16 sdiv_sp;
        u16 div12_sp;
        u16 mipi_lane_sel;
        u16 div_dac;
    } clk_tree;
    struct {
        float sclk;
        u32 hts;
        u32 vts;
        u32 ho;
        u32 xinc;
        u32 line_freq;
        u32 us_per_line;
        u32 final_us;
        u32 final_gain;
        u32 back_pv_us;
        u32 half_lines;
        u32 half_line;
        u32 fps;
        u32 preview_fps;
        u32 max_short_exp;
        u32 line;
    } expo;
    struct {
        bool bVideoMode;
        u16 res_idx;
        CUS_CAMSENSOR_ORIT orit;
    } res;

    int sen_init;
    int still_u16min_fps;
    int video_u16min_fps;
    bool reg_mf;
    bool reg_dirty;
    bool orient_dirty;
    CUS_CAMSENSOR_ORIT cur_orien;
} gc8613_params;

const static I2C_ARRAY Sensor_id_table[] = {
    {0x03f0, 0x86},
    {0x03f2, 0x23},
};

const static I2C_ARRAY Sensor_init_table_8M30fps[] = {
    {0x03fe, 0xf0},
    {0x03fe, 0x00},
    {0x03fe, 0x10},
    {0x0a38, 0x01},
    {0x0a20, 0x19},
    {0x061b, 0x17},
    {0x061c, 0x50},
    {0x061d, 0x05},
    {0x061e, 0x5a},
    {0x061f, 0x05},
    {0x0a21, 0x30},
    {0x0a30, 0x00},
    {0x0a31, 0xb4},
    {0x0a34, 0x40},
    {0x0a35, 0x08},
    {0x0a37, 0x43},
    {0x0314, 0x50},
    {0x0315, 0x00},
    {0x031c, 0xce},
    {0x0219, 0x47},
    {0x0342, 0x04},
    {0x0343, 0xb0},
    {0x0259, 0x08},
    {0x025a, 0x96},
    {0x0340, 0x08},
    {0x0341, 0xca},
    {0x0351, 0x00},
    {0x0345, 0x02},
    {0x0347, 0x02},
    {0x0348, 0x0f},
    {0x0349, 0x18},
    {0x034a, 0x08},
    {0x034b, 0x88},
    {0x034f, 0xf0},
    {0x0094, 0x0f},
    {0x0095, 0x00},
    {0x0096, 0x08},
    {0x0097, 0x70},
    {0x0099, 0x0c},
    {0x009b, 0x0c},
    {0x060c, 0x06},
    {0x060e, 0x20},
    {0x060f, 0x0f},
    {0x070c, 0x06},
    {0x070e, 0x20},
    {0x070f, 0x0f},
    {0x0087, 0x50},
    {0x141b, 0x03},
    {0x0907, 0xd5},
    {0x0909, 0x06},
    {0x0901, 0x0e},
    {0x0902, 0x0b},
    {0x0904, 0x08},
    {0x0908, 0x09},
    {0x0903, 0xc5},
    {0x090c, 0x09},
    {0x0905, 0x10},
    {0x0906, 0x00},
    {0x072a, 0x7c},
    {0x0724, 0x2b},
    {0x0727, 0x2b},
    {0x072b, 0x1c},
    {0x073e, 0x40},
    {0x0078, 0x88},
    {0x0618, 0x01},
    {0x1466, 0x12},
    {0x1468, 0x07},
    {0x1467, 0x07},
    {0x0709, 0x40},
    {0x0719, 0x40},
    {0x1469, 0x80},
    {0x146a, 0xc0},
    {0x146b, 0x03},
    {0x1480, 0x02},
    {0x1481, 0x80},
    {0x1484, 0x08},
    {0x1485, 0xc0},
    {0x1430, 0x80},
    {0x1407, 0x10},
    {0x1408, 0x16},
    {0x1409, 0x03},
    {0x1434, 0x04},
    {0x1447, 0x75},
    {0x1470, 0x10},
    {0x1471, 0x13},
    {0x1438, 0x00},
    {0x143a, 0x00},
    {0x0220, 0x80},
    {0x024b, 0x02},
    {0x0245, 0xc7},
    {0x025b, 0x07},
    {0x02bb, 0x77},
    {0x0612, 0x01},
    {0x0613, 0x26},
    {0x0243, 0x66},
    {0x0087, 0x53},
    {0x0053, 0x05},
    {0x0089, 0x02},
    {0x0002, 0xeb},
    {0x005a, 0x0c},
    {0x0040, 0x83},
    {0x0075, 0x54},
    {0x0205, 0x0c},
    {0x0202, 0x01},
    {0x0203, 0x27},
    {0x061a, 0x02},
    {0x03fe, 0x00},
    {0x0106, 0x78},
    {0x0136, 0x00},
    {0x0181, 0xf0},
    {0x0185, 0x01},
    {0x0180, 0x46},
    {0x0106, 0x38},
    {0x010d, 0xc0},
    {0x010e, 0x12},
    {0x0113, 0x02},
    {0x0114, 0x01},
    {0x0115, 0x12},
    {0x0122, 0x11},
    {0x0123, 0x40},
    {0x0126, 0x0e},
    {0x0129, 0x12},
    {0x012a, 0x1a},
    {0x012b, 0x0f},
    {0x0219, 0x47},
    {0x0054, 0x98},
    {0x0076, 0x01},
    {0x0052, 0x02},
    {0x021a, 0x10},
    {0x0430, 0x10},
    {0x0431, 0x10},
    {0x0432, 0x10},
    {0x0433, 0x10},
    {0x0434, 0x6d},
    {0x0435, 0x6d},
    {0x0436, 0x6d},
    {0x0437, 0x6d},
    {0x0704, 0x03},
    {0x0706, 0x02},
    {0x0716, 0x02},
    {0x0708, 0xc8},
    {0x0718, 0xc8},
    {0x071d, 0xdc},
    {0x071e, 0x05},
    {0x031f, 0x01},
    {0x031f, 0x00},
    {0x0a67, 0x80},
    {0x0a54, 0x0e},
    {0x0a65, 0x10},
    {0x0a98, 0x04},
    {0x05be, 0x00},
    {0x05a9, 0x01},
    {0x0089, 0x02},
    {0x0aa0, 0x00},
    {0x0023, 0x00},
    {0x0022, 0x00},
    {0x0025, 0x00},
    {0x0024, 0x00},
    {0x0028, 0x0f},
    {0x0029, 0x18},
    {0x002a, 0x08},
    {0x002b, 0x88},
    {0x0317, 0x1c},
    {0x0a70, 0x03},
    {0x0a82, 0x00},
    {0x0a83, 0xe0},
    {0x0a71, 0x00},
    {0x0a72, 0x02},
    {0x0a73, 0x60},
    {0x0a75, 0x41},
    {0x0a70, 0x03},
    {0x0a5a, 0x80},
    {0xffff, 0x14},
    {0x0089, 0x02},
    {0x05be, 0x01},
    {0x0a70, 0x00},
    {0x0080, 0x02},
    {0x0a67, 0x00},
    {0x0100, 0x09},
    {0x0058, 0x00},
    {0x0059, 0x04},
};

const static I2C_ARRAY Sensor_init_table_HDR_DOL[] = {
    {0x03fe, 0xf0},
    {0x03fe, 0x00},
    {0x03fe, 0x10},
    {0x0a38, 0x01},
    {0x0a20, 0x19},
    {0x061b, 0x17},
    {0x061c, 0x50},
    {0x061d, 0x05},
    {0x061e, 0x50},
    {0x061f, 0x05},
    {0x0a21, 0x30},
    {0x0a30, 0x00},
    {0x0a31, 0xa0},
    {0x0a34, 0x40},
    {0x0a35, 0x08},
    {0x0a37, 0x43},
    {0x0314, 0x50},
    {0x0315, 0x00},
    {0x031c, 0xce},
    {0x0219, 0x47},
    {0x0342, 0x03},
    {0x0343, 0x20},
    {0x0259, 0x08},
    {0x025a, 0x96},
    {0x0340, 0x08},
    {0x0341, 0xca},
    {0x0351, 0x00},
    {0x0345, 0x02},
    {0x0347, 0x02},
    {0x0348, 0x0f},
    {0x0349, 0x18},
    {0x034a, 0x08},
    {0x034b, 0x88},
    {0x034f, 0xf0},
    {0x0094, 0x0f},
    {0x0095, 0x00},
    {0x0096, 0x08},
    {0x0097, 0x70},
    {0x0099, 0x0c},
    {0x009b, 0x0c},
    {0x060c, 0x06},
    {0x060e, 0x20},
    {0x060f, 0x0f},
    {0x070c, 0x06},
    {0x070e, 0x20},
    {0x070f, 0x0f},
    {0x0087, 0x50},
    {0x141b, 0x03},
    {0x0907, 0xd5},
    {0x0909, 0x06},
    {0x0901, 0x0e},
    {0x0902, 0x0b},
    {0x0904, 0x08},
    {0x0908, 0x09},
    {0x0903, 0xc5},
    {0x090c, 0x09},
    {0x0905, 0x10},
    {0x0906, 0x00},
    {0x072a, 0x7c},
    {0x0724, 0x2b},
    {0x0727, 0x2b},
    {0x072b, 0x1c},
    {0x073e, 0x40},
    {0x0078, 0x88},
    {0x0618, 0x01},
    {0x1466, 0x12},
    {0x1468, 0x07},
    {0x1467, 0x07},
    {0x0709, 0x40},
    {0x0719, 0x40},
    {0x1469, 0x80},
    {0x146a, 0xc0},
    {0x146b, 0x03},
    {0x1480, 0x02},
    {0x1481, 0x80},
    {0x1484, 0x08},
    {0x1485, 0xc0},
    {0x1430, 0x80},
    {0x1407, 0x10},
    {0x1408, 0x16},
    {0x1409, 0x03},
    {0x1434, 0x04},
    {0x1447, 0x75},
    {0x1470, 0x10},
    {0x1471, 0x13},
    {0x1438, 0x00},
    {0x143a, 0x00},
    {0x0220, 0x80},
    {0x024b, 0x02},
    {0x0245, 0xc7},
    {0x025b, 0x07},
    {0x02bb, 0x77},
    {0x0612, 0x01},
    {0x0613, 0x26},
    {0x0243, 0x66},
    {0x0087, 0x53},
    {0x0053, 0x05},
    {0x0089, 0x02},
    {0x0002, 0xeb},
    {0x005a, 0x0c},
    {0x0040, 0x83},
    {0x0075, 0x68},
    {0x0205, 0x0c},
    {0x0202, 0x01},
    {0x0203, 0x27},
    {0x061a, 0x02},
    {0x03fe, 0x00},
    {0x0106, 0x78},
    {0x0136, 0x00},
    {0x0181, 0xf0},
    {0x0185, 0x01},
    {0x0180, 0x46},
    {0x0106, 0x38},
    {0x010d, 0xc0},
    {0x010e, 0x12},
    {0x0113, 0x02},
    {0x0114, 0x01},
    {0x0115, 0x12},
    {0x0122, 0x11},
    {0x0123, 0x40},
    {0x0126, 0x0e},
    {0x0129, 0x12},
    {0x012a, 0x1a},
    {0x012b, 0x0f},
    {0x023b, 0x58},
    {0x0619, 0x01},
    {0x0222, 0x49},
    {0x0107, 0x89},
    {0x023e, 0x00},
    {0x023f, 0x84},
    {0x0220, 0xcf},
    {0x021b, 0x69},
    {0x0004, 0x0f},
    {0x000e, 0x06},
    {0x0219, 0x47},
    {0x0054, 0x98},
    {0x0076, 0x01},
    {0x0052, 0x02},
    {0x021a, 0x10},
    {0x0430, 0x10},
    {0x0431, 0x10},
    {0x0432, 0x10},
    {0x0433, 0x10},
    {0x0434, 0x6d},
    {0x0435, 0x6d},
    {0x0436, 0x6d},
    {0x0437, 0x6d},
    {0x0438, 0x10},
    {0x0439, 0x10},
    {0x043a, 0x10},
    {0x043b, 0x10},
    {0x043c, 0x6d},
    {0x043d, 0x6d},
    {0x043e, 0x6d},
    {0x043f, 0x6d},
    {0x0704, 0x03},
    {0x0706, 0x02},
    {0x0716, 0x02},
    {0x0708, 0xc8},
    {0x0718, 0xc8},
    {0x071d, 0xdc},
    {0x071e, 0x05},
    {0x031f, 0x01},
    {0x031f, 0x00},
    {0x0a67, 0x80},
    {0x0a54, 0x0e},
    {0x0a65, 0x10},
    {0x0a98, 0x04},
    {0x05be, 0x00},
    {0x05a9, 0x01},
    {0x0089, 0x02},
    {0x0aa0, 0x00},
    {0x0023, 0x00},
    {0x0022, 0x00},
    {0x0025, 0x00},
    {0x0024, 0x00},
    {0x0028, 0x0f},
    {0x0029, 0x18},
    {0x002a, 0x08},
    {0x002b, 0x88},
    {0x0317, 0x1c},
    {0x0a70, 0x03},
    {0x0a82, 0x00},
    {0x0a83, 0xe0},
    {0x0a71, 0x00},
    {0x0a72, 0x02},
    {0x0a73, 0x60},
    {0x0a75, 0x41},
    {0x0a70, 0x03},
    {0x0a5a, 0x80},
    {0xffff, 0x14},
    {0x0089, 0x02},
    {0x05be, 0x01},
    {0x0a70, 0x00},
    {0x0080, 0x02},
    {0x0a67, 0x00},
    {0x0100, 0x09},
    {0x0058, 0x00},
    {0x0059, 0x04},
};

static I2C_ARRAY mirror_reg1[] = {
    {0x022c, 0x00},
    {0x0063, 0x00},
    {0x0a67, 0x80},
    {0x0a98, 0x04},
    {0x05be, 0x00},
    {0x05a9, 0x01},
    {0x0a70, 0x03},
    {0x0a73, 0x60},
    {0x0a5a, 0x80},
};

static I2C_ARRAY mirror_reg2[] = {
    {0x05be, 0x01},
    {0x0a70, 0x00},
    {0x0080, 0x02},
    {0x0a67, 0x00},
};

static I2C_ARRAY expo_reg[] = {
    {0x0202, 0x01},
    {0x0203, 0x27},
};

static I2C_ARRAY expo_reg_hdr[] = {
    {0x0200, 0x00},
    {0x0201, 0x02},
};

static I2C_ARRAY vts_reg[] = {
    {0x0340, 0x06},
    {0x0341, 0xd6},
};

typedef struct {
    u32 gain;
    u16 again_reg_val_0614;
    u16 again_reg_val_0615;
    u16 again_reg_val_0225;
    u16 again_reg_val_1467;
    u16 again_reg_val_1468;
    u16 again_reg_val_00b8;
    u16 again_reg_val_00b9;
    u16 again_reg_val_1447;
} Gain_ARRAY;

static I2C_ARRAY gain_reg[] = {
    {0x031d, 0x2d},
    {0x0614, 0x00},
    {0x0615, 0x00},
    {0x031d, 0x28},
    {0x0225, 0x00},
    {0x1467, 0x07},
    {0x1468, 0x07},
    {0x00b8, 0x01},
    {0x00b9, 0x00},
    {0x1447, 0x77},
    {0x0064, 0x01},
    {0x0065, 0x00},
};

const static Gain_ARRAY gain_table[] = {
    {1024, 0x00, 0x00, 0x00, 0x07, 0x07, 0x01, 0x00, 0x77},
    {1171, 0x90, 0x02, 0x00, 0x07, 0x07, 0x01, 0x09, 0x77},
    {1431, 0x01, 0x00, 0x00, 0x08, 0x08, 0x01, 0x19, 0x77},
    {1704, 0x91, 0x02, 0x00, 0x08, 0x08, 0x01, 0x2a, 0x77},
    {2014, 0x02, 0x00, 0x00, 0x09, 0x09, 0x01, 0x3d, 0x77},
    {2305, 0x00, 0x00, 0x00, 0x07, 0x07, 0x02, 0x10, 0x75},
    {2717, 0x90, 0x02, 0x00, 0x07, 0x07, 0x02, 0x29, 0x75},
    {3261, 0x01, 0x00, 0x00, 0x08, 0x08, 0x03, 0x0b, 0x75},
    {3825, 0x91, 0x02, 0x00, 0x08, 0x08, 0x03, 0x2f, 0x75},
    {4548, 0x02, 0x00, 0x00, 0x08, 0x08, 0x04, 0x1c, 0x75},
    {5401, 0x92, 0x02, 0x00, 0x09, 0x09, 0x05, 0x11, 0x75},
    {6658, 0x03, 0x00, 0x00, 0x0a, 0x0a, 0x06, 0x20, 0x75},
    {7771, 0x93, 0x02, 0x00, 0x0b, 0x0b, 0x07, 0x25, 0x75},
    {8686, 0x00, 0x00, 0x01, 0x0c, 0x0c, 0x08, 0x1e, 0x75},
    {10163, 0x90, 0x02, 0x01, 0x0d, 0x0d, 0x09, 0x3b, 0x75},
    {12214, 0x01, 0x00, 0x01, 0x0d, 0x0d, 0x0b, 0x3b, 0x75},
    {14390, 0x91, 0x02, 0x01, 0x0e, 0x0e, 0x0e, 0x03, 0x75},
    {16979, 0x02, 0x00, 0x01, 0x0f, 0x0f, 0x10, 0x25, 0x75},
    {20315, 0x92, 0x02, 0x01, 0x10, 0x10, 0x13, 0x35, 0x75},
    {24329, 0x03, 0x00, 0x01, 0x11, 0x11, 0x17, 0x30, 0x75},
    {28775, 0x93, 0x02, 0x01, 0x13, 0x13, 0x1c, 0x06, 0x75},
    {33905, 0x04, 0x00, 0x01, 0x14, 0x14, 0x21, 0x07, 0x75},
    {40836, 0x94, 0x02, 0x01, 0x15, 0x15, 0x27, 0x38, 0x75},
    {48525, 0x05, 0x00, 0x01, 0x17, 0x17, 0x2f, 0x18, 0x75},
    {57490, 0x95, 0x02, 0x01, 0x19, 0x19, 0x38, 0x09, 0x75},
    {67455, 0x06, 0x00, 0x01, 0x1a, 0x1a, 0x41, 0x37, 0x75},
};

typedef struct {
    u32 gain;
    u16 again_reg_val_0614;
    u16 again_reg_val_0615;
    u16 again_reg_val_0225;
    u16 again_reg_val_1467;
    u16 again_reg_val_1468;
    u16 again_reg_val_B8;
    u16 again_reg_val_B9;
    u16 again_reg_val_1447;
} Gain_ARRAY_HDR_LEF;

static I2C_ARRAY gain_reg_hdr_lef[] = {
    {0x0225, 0x00},
    {0x1467, 0x06},
    {0x1468, 0x06},
    {0x1447, 0x77},
    {0x00b8, 0x01},
    {0x00b9, 0x00},
    {0x0064, 0x01},
    {0x0065, 0x00},
    {0x031d, 0x2d},
    {0x0614, 0x00},
    {0x0614, 0x00},
    {0x0615, 0x00},
    {0x0615, 0x00},
    {0x031d, 0x28},
};

const static Gain_ARRAY_HDR_LEF gain_table_hdr_lef[] = {
    {1024, 0x00, 0x00, 0x00, 0x0a, 0x0a, 0x01, 0x00, 0x77},
    {1191, 0x90, 0x02, 0x00, 0x0b, 0x0b, 0x01, 0x0a, 0x77},
    {1439, 0x01, 0x00, 0x00, 0x0c, 0x0c, 0x01, 0x1a, 0x77},
    {1678, 0x91, 0x02, 0x00, 0x0c, 0x0c, 0x01, 0x29, 0x77},
    {2016, 0x02, 0x00, 0x00, 0x0d, 0x0d, 0x01, 0x3e, 0x77},
    {2264, 0x00, 0x00, 0x00, 0x0a, 0x0a, 0x02, 0x0d, 0x75},
    {2630, 0x90, 0x02, 0x00, 0x0b, 0x0b, 0x02, 0x24, 0x75},
    {3201, 0x01, 0x00, 0x00, 0x0c, 0x0c, 0x03, 0x08, 0x75},
    {3818, 0x91, 0x02, 0x00, 0x0c, 0x0c, 0x03, 0x2e, 0x75},
    {4536, 0x02, 0x00, 0x00, 0x0d, 0x0d, 0x04, 0x1b, 0x75},
    {5452, 0x92, 0x02, 0x00, 0x0e, 0x0e, 0x05, 0x14, 0x75},
    {6517, 0x03, 0x00, 0x00, 0x0f, 0x0f, 0x06, 0x17, 0x75},
    {7828, 0x93, 0x02, 0x00, 0x10, 0x10, 0x07, 0x29, 0x75},
    {8506, 0x00, 0x00, 0x01, 0x12, 0x12, 0x08, 0x13, 0x75},
    {10116, 0x90, 0x02, 0x01, 0x12, 0x12, 0x09, 0x38, 0x75},
    {12293, 0x01, 0x00, 0x01, 0x14, 0x14, 0x0c, 0x00, 0x75},
    {15177, 0x91, 0x02, 0x01, 0x14, 0x14, 0x0e, 0x35, 0x75},
    {16761, 0x02, 0x00, 0x01, 0x16, 0x16, 0x10, 0x18, 0x75},
    {20116, 0x92, 0x02, 0x01, 0x17, 0x17, 0x13, 0x29, 0x75},
    {24004, 0x03, 0x00, 0x01, 0x19, 0x19, 0x17, 0x1c, 0x75},
    {28188, 0x93, 0x02, 0x01, 0x1a, 0x1a, 0x1b, 0x22, 0x75},
    {33855, 0x04, 0x00, 0x01, 0x1d, 0x1d, 0x21, 0x04, 0x75},
    {40324, 0x94, 0x02, 0x01, 0x1e, 0x1e, 0x27, 0x18, 0x75},
    {48786, 0x05, 0x00, 0x01, 0x21, 0x21, 0x2f, 0x29, 0x75},
    {58695, 0x95, 0x02, 0x01, 0x22, 0x22, 0x39, 0x0b, 0x75},
    {69877, 0x06, 0x00, 0x01, 0x26, 0x26, 0x44, 0x0f, 0x75},
};

typedef struct {
    u32 gain;
    u16 again_reg_val_0614;
    u16 again_reg_val_0615;
    u16 again_reg_val_0225;
    u16 again_reg_val_1467;
    u16 again_reg_val_1468;
    u16 again_reg_val_B8;
    u16 again_reg_val_B9;
    u16 again_reg_val_1447;
} Gain_ARRAY_HDR_SEF;

static I2C_ARRAY gain_reg_hdr_sef[] = {
    {0x0225, 0x00},
    {0x1467, 0x06},
    {0x1468, 0x06},
    {0x1447, 0x77},
    {0x00b8, 0x01},
    {0x00b9, 0x00},
    {0x007b, 0x01},
    {0x007c, 0x00},
    {0x031d, 0x2d},
    {0x0614, 0x00},
    {0x0614, 0x00},
    {0x0615, 0x00},
    {0x0615, 0x00},
    {0x031d, 0x28},
};

const static Gain_ARRAY_HDR_SEF gain_table_hdr_sef[] = {
    {1024, 0x00, 0x00, 0x00, 0x0a, 0x0a, 0x01, 0x00, 0x77},
    {1191, 0x90, 0x02, 0x00, 0x0b, 0x0b, 0x01, 0x0a, 0x77},
    {1439, 0x01, 0x00, 0x00, 0x0c, 0x0c, 0x01, 0x1a, 0x77},
    {1678, 0x91, 0x02, 0x00, 0x0c, 0x0c, 0x01, 0x29, 0x77},
    {2016, 0x02, 0x00, 0x00, 0x0d, 0x0d, 0x01, 0x3e, 0x77},
    {2264, 0x00, 0x00, 0x00, 0x0a, 0x0a, 0x02, 0x0d, 0x75},
    {2630, 0x90, 0x02, 0x00, 0x0b, 0x0b, 0x02, 0x24, 0x75},
    {3201, 0x01, 0x00, 0x00, 0x0c, 0x0c, 0x03, 0x08, 0x75},
    {3818, 0x91, 0x02, 0x00, 0x0c, 0x0c, 0x03, 0x2e, 0x75},
    {4536, 0x02, 0x00, 0x00, 0x0d, 0x0d, 0x04, 0x1b, 0x75},
    {5452, 0x92, 0x02, 0x00, 0x0e, 0x0e, 0x05, 0x14, 0x75},
    {6517, 0x03, 0x00, 0x00, 0x0f, 0x0f, 0x06, 0x17, 0x75},
    {7828, 0x93, 0x02, 0x00, 0x10, 0x10, 0x07, 0x29, 0x75},
    {8506, 0x00, 0x00, 0x01, 0x12, 0x12, 0x08, 0x13, 0x75},
    {10116, 0x90, 0x02, 0x01, 0x12, 0x12, 0x09, 0x38, 0x75},
    {12293, 0x01, 0x00, 0x01, 0x14, 0x14, 0x0c, 0x00, 0x75},
    {15177, 0x91, 0x02, 0x01, 0x14, 0x14, 0x0e, 0x35, 0x75},
    {16761, 0x02, 0x00, 0x01, 0x16, 0x16, 0x10, 0x18, 0x75},
    {20116, 0x92, 0x02, 0x01, 0x17, 0x17, 0x13, 0x29, 0x75},
    {24004, 0x03, 0x00, 0x01, 0x19, 0x19, 0x17, 0x1c, 0x75},
    {28188, 0x93, 0x02, 0x01, 0x1a, 0x1a, 0x1b, 0x22, 0x75},
    {33855, 0x04, 0x00, 0x01, 0x1d, 0x1d, 0x21, 0x04, 0x75},
    {40324, 0x94, 0x02, 0x01, 0x1e, 0x1e, 0x27, 0x18, 0x75},
    {48786, 0x05, 0x00, 0x01, 0x21, 0x21, 0x2f, 0x29, 0x75},
    {58695, 0x95, 0x02, 0x01, 0x22, 0x22, 0x39, 0x0b, 0x75},
    {69877, 0x06, 0x00, 0x01, 0x26, 0x26, 0x44, 0x0f, 0x75},
};

#define SensorReg_Read(_reg, _data)  (handle->i2c_bus->i2c_rx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorReg_Write(_reg, _data) (handle->i2c_bus->i2c_tx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorRegArrayW(_reg, _len)  (handle->i2c_bus->i2c_array_tx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))
#define SensorRegArrayR(_reg, _len)  (handle->i2c_bus->i2c_array_rx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))

static int pCus_SetOrien(ss_cus_sensor* handle, CUS_CAMSENSOR_ORIT orit);

static int pCus_poweron(ss_cus_sensor* handle, u32 idx)
{
    ISensorIfAPI* sensor_if = handle->sensor_if_api;
    SENSOR_DMSG("[%s] ", __FUNCTION__);

    sensor_if->SetIOPad(idx, handle->sif_bus, handle->interface_attr.attr_mipi.mipi_lane_num);
    if (handle->interface_attr.attr_mipi.mipi_hdr_mode == CUS_HDR_MODE_DCG) {
        sensor_if->SetCSI_hdr_mode(idx, handle->interface_attr.attr_mipi.mipi_hdr_mode, 2);
    }

    SENSOR_DMSG("[%s] power high\n", __FUNCTION__);
    sensor_if->PowerOff(idx, CUS_CLK_POL_POS);
    SENSOR_USLEEP(1000);

    SENSOR_DMSG("[%s] reset low\n", __FUNCTION__);
    sensor_if->Reset(idx, CUS_CLK_POL_NEG);
    SENSOR_USLEEP(1000);

    sensor_if->PowerOff(idx, CUS_CLK_POL_NEG);
    SENSOR_USLEEP(1000);
    SENSOR_DMSG("[%s] reset high\n", __FUNCTION__);
    sensor_if->Reset(idx, CUS_CLK_POL_POS);
    SENSOR_USLEEP(1000);

    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_USLEEP(5000);

    return SUCCESS;
}

static int pCus_poweroff(ss_cus_sensor* handle, u32 idx)
{
    ISensorIfAPI* sensor_if = handle->sensor_if_api;

    SENSOR_DMSG("[%s] power low\n", __FUNCTION__);
    sensor_if->PowerOff(idx, CUS_CLK_POL_POS);
    sensor_if->Reset(idx, CUS_CLK_POL_NEG);

    SENSOR_USLEEP(1000);

    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    if (handle->interface_attr.attr_mipi.mipi_hdr_mode == CUS_HDR_MODE_DCG) {
        sensor_if->SetCSI_hdr_mode(idx, handle->interface_attr.attr_mipi.mipi_hdr_mode, 0);
    }
    sensor_if->MCLK(idx, 0, handle->mclk);

    return SUCCESS;
}

static int pCus_GetSensorID(ss_cus_sensor* handle, u32* id)
{
    int i, n;
    int table_length = ARRAY_SIZE(Sensor_id_table);
    I2C_ARRAY id_from_sensor[ARRAY_SIZE(Sensor_id_table)];
    SENSOR_DMSG("\n\n[%s]", __FUNCTION__);
    for (n = 0; n < table_length; ++n) {
        id_from_sensor[n].reg = Sensor_id_table[n].reg;
        id_from_sensor[n].data = 0;
    }

    *id = 0;
    if (table_length > 8)
        table_length = 8;
    SENSOR_DMSG("\n\n[%s]", __FUNCTION__);
    for (n = 0; n < 4; ++n) {
        if (n > 2)
            return FAIL;
        if (SensorRegArrayR((I2C_ARRAY*)id_from_sensor, table_length) == SUCCESS)
            break;
    }

    for (i = 0; i < table_length; ++i) {
        if (id_from_sensor[i].data != Sensor_id_table[i].data)
            return FAIL;
        *id = ((*id) + id_from_sensor[i].data) << 8;
    }

    *id >>= 8;
    SENSOR_DMSG("[%s]gc8613 Read sensor id, get 0x%x Success\n", __FUNCTION__, (int)*id);
    return SUCCESS;
}

static int gc8613_SetPatternMode(ss_cus_sensor* handle, u32 mode)
{
    SENSOR_DMSG("\n\n[%s], mode=%d \n", __FUNCTION__, mode);
    return SUCCESS;
}

static int pCus_init_mipi4lane_linear_8M30fps(ss_cus_sensor* handle)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    int i, cnt;
    ISensorIfAPI* sensor_if = handle->sensor_if_api;

    for (i = 0; i < ARRAY_SIZE(Sensor_init_table_8M30fps); i++) {
        if (Sensor_init_table_8M30fps[i].reg == 0x0100 && Sensor_init_table_8M30fps[i].data == 0x09) {
            sensor_if->SetCSI_Clk(handle->i2c_bus->nSensorID, CUS_CSI_CLK_216M);
            sensor_if->SetCSI_Lane(handle->i2c_bus->nSensorID, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
            sensor_if->SetCSI_LongPacketType(handle->i2c_bus->nSensorID, 0, 0x1C00, 0);
            SENSOR_MSLEEP(50);
        }
        if (Sensor_init_table_8M30fps[i].reg == 0xffff) {
            SENSOR_MSLEEP(Sensor_init_table_8M30fps[i].data);
        } else {
            cnt = 0;
            while (SensorReg_Write(Sensor_init_table_8M30fps[i].reg, Sensor_init_table_8M30fps[i].data) != SUCCESS) {
                cnt++;
                SENSOR_DMSG("Sensor_init_table -> Retry %d...\n", cnt);
                if (cnt >= 10) {
                    SENSOR_DMSG("[%s:%d]Sensor init fail!!\n", __FUNCTION__, __LINE__);
                    return FAIL;
                }
                SENSOR_MSLEEP(10);
            }
        }
    }
    pCus_SetOrien(handle, params->cur_orien);

    vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
    vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
    params->reg_dirty = true;

    return SUCCESS;
}

static int pCus_init_mipi4lane_HDR_DOL(ss_cus_sensor* handle)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    ISensorIfAPI* sensor_if = handle->sensor_if_api;
    int i, cnt;

    for (i = 0; i < ARRAY_SIZE(Sensor_init_table_HDR_DOL); i++) {
        if (Sensor_init_table_HDR_DOL[i].reg == 0x0100 && Sensor_init_table_HDR_DOL[i].data == 0x09) {
            sensor_if->SetCSI_Clk(handle->i2c_bus->nSensorID, CUS_CSI_CLK_384M);
            sensor_if->SetCSI_Lane(handle->i2c_bus->nSensorID, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
            sensor_if->SetCSI_LongPacketType(handle->i2c_bus->nSensorID, 0, 0x1C00, 0);
            if (handle->interface_attr.attr_mipi.mipi_hdr_mode == CUS_HDR_MODE_DCG) {
                sensor_if->SetCSI_hdr_mode(handle->i2c_bus->nSensorID, handle->interface_attr.attr_mipi.mipi_hdr_mode, 2);
            }
            SENSOR_MSLEEP(50);
        }
        if (Sensor_init_table_HDR_DOL[i].reg == 0xffff) {
            SENSOR_MSLEEP(Sensor_init_table_HDR_DOL[i].data);
        } else {
            cnt = 0;
            SENSOR_DMSG("reg =  %x, data = %x\n", Sensor_init_table_HDR_DOL[i].reg, Sensor_init_table_HDR_DOL[i].data);
            while (SensorReg_Write(Sensor_init_table_HDR_DOL[i].reg, Sensor_init_table_HDR_DOL[i].data) != SUCCESS) {
                cnt++;
                SENSOR_DMSG("Sensor_init_table_HDR_DOL -> Retry %d...\n", cnt);
                if (cnt >= 10) {
                    return FAIL;
                }
            }
        }
    }
    pCus_SetOrien(handle, params->cur_orien);

    vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
    vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetVideoResNum(ss_cus_sensor* handle, u32* ulres_num)
{
    *ulres_num = handle->video_res_supported.num_res;
    return SUCCESS;
}

static int pCus_GetVideoRes(ss_cus_sensor* handle, u32 res_idx, cus_camsensor_res** res)
{
    u32 num_res = handle->video_res_supported.num_res;

    if (res_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[res_idx];

    return SUCCESS;
}

static int pCus_GetCurVideoRes(ss_cus_sensor* handle, u32* cur_idx, cus_camsensor_res** res)
{
    u32 num_res = handle->video_res_supported.num_res;

    *cur_idx = handle->video_res_supported.ulcur_res;

    if (*cur_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[*cur_idx];

    return SUCCESS;
}

static int pCus_SetVideoRes(ss_cus_sensor* handle, u32 res_idx)
{
    u32 num_res = handle->video_res_supported.num_res;
    gc8613_params* params = (gc8613_params*)handle->private_data;

    if (res_idx >= num_res) {
        return FAIL;
    }
    switch (res_idx) {
        case 0:
            handle->video_res_supported.ulcur_res = 0;
            handle->pCus_sensor_init = pCus_init_mipi4lane_linear_8M30fps;
            params->expo.vts = vts_30fps;
            params->expo.fps = Preview_MAX_FPS;
            break;
        default:
            break;
    }

    return SUCCESS;
}

static int pCus_SetVideoRes_HDR_DOL(ss_cus_sensor* handle, u32 res_idx)
{
    u32 num_res = handle->video_res_supported.num_res;
    gc8613_params* params = (gc8613_params*)handle->private_data;
    if (res_idx >= num_res) {
        return FAIL;
    }
    switch (res_idx) {
        case 0:
            handle->video_res_supported.ulcur_res = 0;
            handle->pCus_sensor_init = pCus_init_mipi4lane_HDR_DOL;
            params->expo.vts = vts_30fps_HDR_DOL;
            params->expo.fps = Preview_MAX_FPS_HDR_DOL;
            params->expo.max_short_exp = MAX_SHORT_EXP_HDR_DOL;
            break;
        default:
            break;
    }
    return SUCCESS;
}

static int pCus_GetOrien(ss_cus_sensor* handle, CUS_CAMSENSOR_ORIT* orit)
{
    char sen_data;
    sen_data = mirror_reg1[1].data;
    SENSOR_DMSG("mirror:%x\r\n", sen_data);
    switch (sen_data) {
        case 0x00:
            *orit = CUS_ORIT_M0F0;
            break;
        case 0x05:
            *orit = CUS_ORIT_M1F0;
            break;
        case 0x02:
            *orit = CUS_ORIT_M0F1;
            break;
        case 0x07:
            *orit = CUS_ORIT_M1F1;
            break;
    }
    return SUCCESS;
}

static int pCus_SetOrien(ss_cus_sensor* handle, CUS_CAMSENSOR_ORIT orit)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    switch (orit) {
        case CUS_ORIT_M0F0:
            mirror_reg1[0].data = 0x00;
            mirror_reg1[1].data = 0x00;
            mirror_reg1[2].data = 0x80;
            mirror_reg1[3].data = 0x04;
            mirror_reg1[4].data = 0x00;
            mirror_reg1[5].data = 0x01;
            mirror_reg1[6].data = 0x03;
            mirror_reg1[7].data = 0x60;
            mirror_reg1[8].data = 0x80;
            mirror_reg2[0].data = 0x01;
            mirror_reg2[1].data = 0x00;
            mirror_reg2[2].data = 0x02;
            mirror_reg2[3].data = 0x00;
            params->orient_dirty = true;
            break;
        case CUS_ORIT_M1F0:
            mirror_reg1[0].data = 0x00;
            mirror_reg1[1].data = 0x05;
            mirror_reg1[2].data = 0x80;
            mirror_reg1[3].data = 0x04;
            mirror_reg1[4].data = 0x00;
            mirror_reg1[5].data = 0x01;
            mirror_reg1[6].data = 0x03;
            mirror_reg1[7].data = 0x61;
            mirror_reg1[8].data = 0x80;
            mirror_reg2[0].data = 0x01;
            mirror_reg2[1].data = 0x00;
            mirror_reg2[2].data = 0x02;
            mirror_reg2[3].data = 0x00;
            params->orient_dirty = true;
            break;
        case CUS_ORIT_M0F1:
            mirror_reg1[0].data = 0x01;
            mirror_reg1[1].data = 0x02;
            mirror_reg1[2].data = 0x80;
            mirror_reg1[3].data = 0x04;
            mirror_reg1[4].data = 0x00;
            mirror_reg1[5].data = 0x01;
            mirror_reg1[6].data = 0x03;
            mirror_reg1[7].data = 0x62;
            mirror_reg1[8].data = 0x80;
            mirror_reg2[0].data = 0x01;
            mirror_reg2[1].data = 0x00;
            mirror_reg2[2].data = 0x02;
            mirror_reg2[3].data = 0x00;
            params->orient_dirty = true;
            break;
        case CUS_ORIT_M1F1:
            mirror_reg1[0].data = 0x01;
            mirror_reg1[1].data = 0x07;
            mirror_reg1[2].data = 0x80;
            mirror_reg1[3].data = 0x04;
            mirror_reg1[4].data = 0x00;
            mirror_reg1[5].data = 0x01;
            mirror_reg1[6].data = 0x03;
            mirror_reg1[7].data = 0x63;
            mirror_reg1[8].data = 0x80;
            mirror_reg2[0].data = 0x01;
            mirror_reg2[1].data = 0x00;
            mirror_reg2[2].data = 0x02;
            mirror_reg2[3].data = 0x00;
            params->orient_dirty = true;
            break;
        default:
            return FAIL;
    }
    params->cur_orien = orit;

    return SUCCESS;
}

static int pCus_GetFPS(ss_cus_sensor* handle)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 vts = params->expo.line + 8 > params->expo.vts ? params->expo.line + 8 : params->expo.vts;

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (vts_30fps * Preview_MAX_FPS * 1000) / vts;
    else
        params->expo.preview_fps = (vts_30fps * Preview_MAX_FPS) / vts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS(ss_cus_sensor* handle, u32 fps)
{
    u32 vts = 0;
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u16 u16max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u16 u16min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    if (fps >= u16min_fps && fps <= u16max_fps) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps * u16max_fps) / fps;
    } else if ((fps >= (u16min_fps * 1000)) && (fps <= (u16max_fps * 1000))) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps * (u16max_fps * 1000)) / fps;
    } else {
        SENSOR_DMSG("[%s] FPS %d out of range.\n", __FUNCTION__, fps);
        return FAIL;
    }

    if (params->expo.line > params->expo.vts - 4) {
        vts = params->expo.line + 4;
    } else {
        vts = params->expo.vts;
    }

    vts_reg[0].data = (vts >> 8) & 0x003f;
    vts_reg[1].data = (vts >> 0) & 0x00ff;
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetFPS_HDR_DOL_SEF(ss_cus_sensor* handle)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 u16max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (vts_30fps_HDR_DOL * u16max_fps * 1000) / params->expo.vts;
    else
        params->expo.preview_fps = (vts_30fps_HDR_DOL * u16max_fps) / params->expo.vts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS_HDR_DOL_SEF(ss_cus_sensor* handle, u32 fps)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 u16max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 u16min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    if (fps >= u16min_fps && fps <= u16max_fps) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps_HDR_DOL * u16max_fps) / fps;
        vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
        vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
        params->reg_dirty = true;
        return SUCCESS;
    } else if ((fps >= (u16min_fps * 1000)) && (fps <= (u16max_fps * 1000))) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps_HDR_DOL * (u16max_fps * 1000)) / fps;
        vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
        vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
        params->reg_dirty = true;
        return SUCCESS;
    } else {
        SENSOR_DMSG("[%s] FPS %d out of range.\n", __FUNCTION__, fps);
        return FAIL;
    }
}

static int pCus_GetFPS_hdr_dol_lef(ss_cus_sensor* handle)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 u16max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (vts_30fps_HDR_DOL * u16max_fps * 1000) / params->expo.vts;
    else
        params->expo.preview_fps = (vts_30fps_HDR_DOL * u16max_fps) / params->expo.vts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS_hdr_dol_lef(ss_cus_sensor* handle, u32 fps)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 u16max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 u16min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    if (fps >= u16min_fps && fps <= u16max_fps) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps_HDR_DOL * u16max_fps) / fps;
        vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
        vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
        params->reg_dirty = true;
        return SUCCESS;
    } else if ((fps >= (u16min_fps * 1000)) && (fps <= (u16max_fps * 1000))) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps_HDR_DOL * (u16max_fps * 1000)) / fps;
        vts_reg[0].data = (params->expo.vts >> 8) & 0x003f;
        vts_reg[1].data = (params->expo.vts >> 0) & 0x00ff;
        params->reg_dirty = true;
        return SUCCESS;
    } else {
        SENSOR_DMSG("[%s] FPS %d out of range.\n", __FUNCTION__, fps);
        return FAIL;
    }
}

static int pCus_AEStatusNotify(ss_cus_sensor* handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;

    switch (status) {
        case CUS_FRAME_INACTIVE:
            break;
        case CUS_FRAME_ACTIVE:
            if (params->orient_dirty) {
                SensorRegArrayW((I2C_ARRAY*)mirror_reg1, ARRAY_SIZE(mirror_reg1));
                msleep(20);
                SensorRegArrayW((I2C_ARRAY*)mirror_reg2, ARRAY_SIZE(mirror_reg2));
                params->orient_dirty = false;
            }
            if (params->reg_dirty) {
                SensorRegArrayW((I2C_ARRAY*)gain_reg, ARRAY_SIZE(gain_reg));
                SensorRegArrayW((I2C_ARRAY*)expo_reg, ARRAY_SIZE(expo_reg));
                SensorRegArrayW((I2C_ARRAY*)vts_reg, ARRAY_SIZE(vts_reg));
                params->reg_dirty = false;
            }
            break;
        default:
            break;
    }
    return SUCCESS;
}

static int pCus_AEStatusNotifyHDR_DOL_LEF(ss_cus_sensor* handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;

    switch (status) {
        case CUS_FRAME_INACTIVE:
            break;
        case CUS_FRAME_ACTIVE:
            if (params->orient_dirty) {
                SensorRegArrayW((I2C_ARRAY*)mirror_reg1, ARRAY_SIZE(mirror_reg1));
                msleep(20);
                SensorRegArrayW((I2C_ARRAY*)mirror_reg2, ARRAY_SIZE(mirror_reg2));
                params->orient_dirty = false;
            }
            if (params->reg_dirty) {
                SensorRegArrayW((I2C_ARRAY*)vts_reg, ARRAY_SIZE(vts_reg));
                SensorRegArrayW((I2C_ARRAY*)gain_reg_hdr_lef, ARRAY_SIZE(gain_reg_hdr_lef));
                SensorRegArrayW((I2C_ARRAY*)gain_reg_hdr_sef, ARRAY_SIZE(gain_reg_hdr_sef));
                SensorRegArrayW((I2C_ARRAY*)expo_reg, ARRAY_SIZE(expo_reg));
                SensorRegArrayW((I2C_ARRAY*)expo_reg_hdr, ARRAY_SIZE(expo_reg_hdr));
                params->reg_dirty = false;
            }
            break;
        default:
            break;
    }
    return SUCCESS;
}

static int pCus_AEStatusNotifyHDR_DOL_SEF(ss_cus_sensor* handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    return SUCCESS;
}

static int pCus_SetAEUSecsHDR_DOL_LEF(ss_cus_sensor* handle, u32 us)
{
    u32 lines = 0, i;
    gc8613_params* params = (gc8613_params*)handle->private_data;
    I2C_ARRAY expo_reg_temp[ARRAY_SIZE(expo_reg)];

    memcpy(expo_reg_temp, expo_reg, sizeof(expo_reg));
    lines = (1000 * us) / Preview_line_period_HDR_DOL;
    if (lines <= 2)
        lines = 2;
    if (lines > params->expo.vts - MAX_SHORT_EXP_HDR_DOL - 8)
        lines = params->expo.vts - MAX_SHORT_EXP_HDR_DOL - 8;
    params->expo.line = lines;
    SENSOR_DMSG("[%s] us %ld, lines %ld, vts %ld\n", __FUNCTION__, us, lines, params->expo.vts);

    expo_reg[1].data = (lines >> 0) & 0x00ff;
    expo_reg[0].data = (lines >> 8) & 0x003f;

    for (i = 0; i < ARRAY_SIZE(expo_reg); i++) {
        if (expo_reg[i].data != expo_reg_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }

    return SUCCESS;
}

static u32 pCus_TryAEShutter_DOL_LEF(ss_cus_sensor* handle, u32 us)
{
    u32 lines = (1000 * us) / Preview_line_period_HDR_DOL;

    if (lines <= 2)
        lines = 2;

    return (lines * Preview_line_period_HDR_DOL) / 1000;
}

static int pCus_GetAEUSecsHDR_DOL_SEF(ss_cus_sensor* handle, u32* us)
{
    int rc = 0;
    u32 lines = 0;

    lines = (u32)(expo_reg_hdr[1].data & 0xff) << 0;
    lines |= (u32)(expo_reg_hdr[0].data & 0x3f) << 8;
    *us = (lines * Preview_line_period_HDR_DOL) / 1000;

    return rc;
}

static int pCus_SetAEUSecsHDR_DOL_SEF(ss_cus_sensor* handle, u32 us)
{
    u32 lines = 0, i;
    gc8613_params* params = (gc8613_params*)handle->private_data;
    I2C_ARRAY expo_reg_hdr_temp[ARRAY_SIZE(expo_reg_hdr)];

    memcpy(expo_reg_hdr_temp, expo_reg_hdr, sizeof(expo_reg_hdr));
    lines = (1000 * us) / Preview_line_period_HDR_DOL;
    if (lines < 2)
        lines = 2;
    if (lines > MAX_SHORT_EXP_HDR_DOL)
        lines = MAX_SHORT_EXP_HDR_DOL;
    params->expo.line = lines;
    SENSOR_DMSG("[%s] us %ld, lines %ld, vts %ld\n", __FUNCTION__, us, lines, params->expo.vts);

    expo_reg_hdr[1].data = (lines >> 0) & 0x00ff;
    expo_reg_hdr[0].data = (lines >> 8) & 0x003f;

    for (i = 0; i < ARRAY_SIZE(expo_reg_hdr); i++) {
        if (expo_reg_hdr[i].data != expo_reg_hdr_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }
    return SUCCESS;
}

static int pCus_GetAEUSecs(ss_cus_sensor* handle, u32* us)
{
    int rc = 0;
    u32 lines = 0;

    lines = (u32)(expo_reg[1].data & 0xff) << 0;
    lines |= (u32)(expo_reg[0].data & 0x3f) << 8;
    *us = (lines * Preview_line_period) / 1000;

    SENSOR_DMSG("[%s] sensor expo lines/us %d, %dus\n", __FUNCTION__, lines, *us);

    return rc;
}

static int pCus_GetAEUSecsHDR_DOL_LEF(ss_cus_sensor* handle, u32* us)
{
    int rc = 0;
    u32 lines = 0;

    lines = (u32)(expo_reg[1].data & 0xff) << 0;
    lines |= (u32)(expo_reg[0].data & 0x3f) << 8;
    *us = (lines * Preview_line_period_HDR_DOL) / 1000;

    SENSOR_DMSG("[%s] sensor expo lines/us %d, %dus\n", __FUNCTION__, lines, *us);

    return rc;
}

static int pCus_SetAEUSecs(ss_cus_sensor* handle, u32 us)
{
    u32 lines = 0, vts = 0, i;
    gc8613_params* params = (gc8613_params*)handle->private_data;
    I2C_ARRAY expo_reg_temp[ARRAY_SIZE(expo_reg)];

    memcpy(expo_reg_temp, expo_reg, sizeof(expo_reg));
    lines = (1000 * us) / Preview_line_period;
    if (lines < 1)
        lines = 1;
    if (lines > params->expo.vts - 8)
        vts = lines + 8;
    else
        vts = params->expo.vts;
    params->expo.line = lines;
    SENSOR_DMSG("[%s] us %ld, lines %ld, vts %ld\n", __FUNCTION__, us, lines, params->expo.vts);

    expo_reg[1].data = (lines >> 0) & 0x00ff;
    expo_reg[0].data = (lines >> 8) & 0x003f;
    vts_reg[0].data = (vts >> 8) & 0x003f;
    vts_reg[1].data = (vts >> 0) & 0x00ff;

    for (i = 0; i < ARRAY_SIZE(expo_reg); i++) {
        if (expo_reg[i].data != expo_reg_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }

    return SUCCESS;
}

static int pCus_GetAEGain(ss_cus_sensor* handle, u32* gain)
{
    int rc = 0;
    u32 Dgain_0;
    u8 i;
    u32 Fine_again = 1024;

    for (i = 0; i < ARRAY_SIZE(gain_table); i++) {
        if (gain_table[i].again_reg_val_0614 == gain_reg[1].data && gain_table[i].again_reg_val_0615 == gain_reg[2].data && gain_table[i].again_reg_val_0225 == gain_reg[4].data
            && gain_table[i].again_reg_val_1467 == gain_reg[5].data && gain_table[i].again_reg_val_1468 == gain_reg[6].data
            && gain_table[i].again_reg_val_00b8 == gain_reg[7].data && gain_table[i].again_reg_val_00b9 == gain_reg[8].data
            && gain_table[i].again_reg_val_1447 == gain_reg[9].data) {
            Fine_again = gain_table[i].gain;
            break;
        }
    }
    Dgain_0 = (gain_reg[10].data & 0x0f) * 64 + gain_reg[11].data;
    *gain = (Dgain_0 * Fine_again) >> 6;

    return rc;
}

static int pCus_GetAEGainHdr_lef(ss_cus_sensor* handle, u32* gain)
{
    int rc = 0;
    u32 Dgain_0;
    u8 i;
    u32 Fine_again = 1024;

    for (i = 0; i < ARRAY_SIZE(gain_table_hdr_lef); i++) {
        if (gain_table_hdr_lef[i].again_reg_val_0614 == gain_reg_hdr_lef[9].data && gain_table_hdr_lef[i].again_reg_val_0615 == gain_reg_hdr_lef[11].data && gain_table_hdr_lef[i].again_reg_val_0225 == gain_reg_hdr_lef[0].data
            && gain_table_hdr_lef[i].again_reg_val_1467 == gain_reg_hdr_lef[1].data && gain_table_hdr_lef[i].again_reg_val_1468 == gain_reg_hdr_lef[2].data && gain_table_hdr_lef[i].again_reg_val_1447 == gain_reg_hdr_lef[3].data) {
            Fine_again = gain_table_hdr_lef[i].gain;
            break;
        }
    }
    Dgain_0 = (gain_reg_hdr_lef[6].data & 0x0f) * 64 + (gain_reg_hdr_lef[7].data & 0x3f);
    *gain = (Dgain_0 * Fine_again) >> 6;

    return rc;
}

static int pCus_GetAEGainHdr_sef(ss_cus_sensor* handle, u32* gain)
{
    int rc = 0;
    u32 Dgain_0;
    u8 i;
    u32 Fine_again = 1024;

    for (i = 0; i < ARRAY_SIZE(gain_table_hdr_sef); i++) {
        if (gain_table_hdr_sef[i].again_reg_val_0614 == gain_reg_hdr_sef[9].data && gain_table_hdr_sef[i].again_reg_val_0615 == gain_reg_hdr_sef[11].data && gain_table_hdr_sef[i].again_reg_val_0225 == gain_reg_hdr_sef[0].data
            && gain_table_hdr_sef[i].again_reg_val_1467 == gain_reg_hdr_sef[1].data && gain_table_hdr_sef[i].again_reg_val_1468 == gain_reg_hdr_sef[2].data && gain_table_hdr_sef[i].again_reg_val_1447 == gain_reg_hdr_sef[3].data) {
            Fine_again = gain_table_hdr_sef[i].gain;
            break;
        }
    }
    Dgain_0 = (gain_reg_hdr_sef[6].data & 0x0f) * 64 + (gain_reg_hdr_sef[7].data & 0x3f);
    *gain = (Dgain_0 * Fine_again) >> 6;

    return rc;
}

static int pCus_SetAEGain(ss_cus_sensor* handle, u32 gain)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 dgain = 1;
    u8 dgain_0, dgain_1;
    u8 i = 0, tmp = 0;
    I2C_ARRAY gain_reg_temp[ARRAY_SIZE(gain_reg)];

    memcpy(gain_reg_temp, gain_reg, sizeof(gain_reg));

    params->expo.final_gain = gain;
    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain >= SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;

    for (i = 0; i < ARRAY_SIZE(gain_table) - 1; i++) {
        if ((gain >= gain_table[i].gain) && (gain < gain_table[i + 1].gain)) {
            tmp = i;
            break;
        } else {
            tmp = ARRAY_SIZE(gain_table) - 1;
        }
    }

    dgain = (gain << 6) / gain_table[tmp].gain;
    dgain_0 = dgain >> 6;
    dgain_1 = dgain & 0x3f;

    gain_reg[0].data = 0x2d;
    gain_reg[1].data = gain_table[tmp].again_reg_val_0614;
    gain_reg[2].data = gain_table[tmp].again_reg_val_0615;
    gain_reg[3].data = 0x28;
    gain_reg[4].data = gain_table[tmp].again_reg_val_0225;
    gain_reg[5].data = gain_table[tmp].again_reg_val_1467;
    gain_reg[6].data = gain_table[tmp].again_reg_val_1468;
    gain_reg[7].data = gain_table[tmp].again_reg_val_00b8;
    gain_reg[8].data = gain_table[tmp].again_reg_val_00b9;
    gain_reg[9].data = gain_table[tmp].again_reg_val_1447;
    gain_reg[10].data = dgain_0;
    gain_reg[11].data = dgain_1;

    SENSOR_DMSG("[%s] set gain/regH/regL=%d/0x%x/0x%x\n", __FUNCTION__, gain, gain_reg[0].data, gain_reg[1].data);

    for (i = 0; i < ARRAY_SIZE(gain_reg); i++) {
        if (gain_reg[i].data != gain_reg_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }
    return SUCCESS;
}

static int pCus_SetAEGainHDR_DOL_LEF(ss_cus_sensor* handle, u32 gain)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 dgain = 1;
    u8 dgain_0, dgain_1;
    u8 i = 0, tmp = 0;
    I2C_ARRAY gain_reg_lef_temp[ARRAY_SIZE(gain_reg_hdr_lef)];

    memcpy(gain_reg_lef_temp, gain_reg_hdr_lef, sizeof(gain_reg_hdr_lef));

    params->expo.final_gain = gain;
    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain >= SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;

    for (i = 0; i < ARRAY_SIZE(gain_table_hdr_lef) - 1; i++) {
        if ((gain >= gain_table_hdr_lef[i].gain) && (gain < gain_table_hdr_lef[i + 1].gain)) {
            tmp = i;
            break;
        } else {
            tmp = ARRAY_SIZE(gain_table_hdr_lef) - 1;
        }
    }

    dgain = (gain << 6) / gain_table_hdr_lef[tmp].gain;
    dgain_0 = dgain >> 6;
    dgain_1 = dgain & 0x3f;

    gain_reg_hdr_lef[0].data = gain_table_hdr_lef[tmp].again_reg_val_0225;
    gain_reg_hdr_lef[1].data = gain_table_hdr_lef[tmp].again_reg_val_1467;
    gain_reg_hdr_lef[2].data = gain_table_hdr_lef[tmp].again_reg_val_1468;
    gain_reg_hdr_lef[3].data = gain_table_hdr_lef[tmp].again_reg_val_1447;

    gain_reg_hdr_lef[4].data = gain_table_hdr_lef[tmp].again_reg_val_B8;
    gain_reg_hdr_lef[5].data = gain_table_hdr_lef[tmp].again_reg_val_B9;

    gain_reg_hdr_lef[6].data = dgain_0;
    gain_reg_hdr_lef[7].data = dgain_1;
    gain_reg_hdr_lef[8].data = 0x2d;
    gain_reg_hdr_lef[9].data = gain_table_hdr_lef[tmp].again_reg_val_0614;
    gain_reg_hdr_lef[10].data = gain_table_hdr_lef[tmp].again_reg_val_0614;
    gain_reg_hdr_lef[11].data = gain_table_hdr_lef[tmp].again_reg_val_0615;
    gain_reg_hdr_lef[12].data = gain_table_hdr_lef[tmp].again_reg_val_0615;
    gain_reg_hdr_lef[13].data = 0x28;

    SENSOR_DMSG("[%s] set gain/regH/regL=%d/0x%x/0x%x\n", __FUNCTION__, gain, gain_reg_hdr_lef[1].data, gain_reg_hdr_lef[2].data);

    for (i = 0; i < ARRAY_SIZE(gain_reg_hdr_lef); i++) {
        if (gain_reg_hdr_lef[i].data != gain_reg_lef_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }
    return SUCCESS;
}

static int pCus_SetAEGainHDR_DOL_SEF(ss_cus_sensor* handle, u32 gain)
{
    gc8613_params* params = (gc8613_params*)handle->private_data;
    u32 dgain = 1;
    u8 dgain_0, dgain_1;
    u8 i = 0, tmp = 0;
    I2C_ARRAY gain_reg_sef_temp[ARRAY_SIZE(gain_reg_hdr_sef)];

    memcpy(gain_reg_sef_temp, gain_reg_hdr_sef, sizeof(gain_reg_hdr_sef));

    params->expo.final_gain = gain;
    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain >= SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;

    for (i = 0; i < ARRAY_SIZE(gain_table_hdr_sef) - 1; i++) {
        if ((gain >= gain_table_hdr_sef[i].gain) && (gain < gain_table_hdr_sef[i + 1].gain)) {
            tmp = i;
            break;
        } else {
            tmp = ARRAY_SIZE(gain_table_hdr_sef) - 1;
        }
    }

    dgain = (gain << 6) / gain_table_hdr_sef[tmp].gain;
    if (dgain > 1023)
        dgain = 1023;
    dgain_0 = dgain >> 6;
    dgain_1 = dgain & 0x3f;

    gain_reg_hdr_sef[0].data = gain_table_hdr_sef[tmp].again_reg_val_0225;
    gain_reg_hdr_sef[1].data = gain_table_hdr_sef[tmp].again_reg_val_1467;
    gain_reg_hdr_sef[2].data = gain_table_hdr_sef[tmp].again_reg_val_1468;
    gain_reg_hdr_sef[3].data = gain_table_hdr_sef[tmp].again_reg_val_1447;

    gain_reg_hdr_sef[4].data = gain_table_hdr_sef[tmp].again_reg_val_B8;
    gain_reg_hdr_sef[5].data = gain_table_hdr_sef[tmp].again_reg_val_B9;

    gain_reg_hdr_sef[6].data = dgain_0;
    gain_reg_hdr_sef[7].data = dgain_1;
    gain_reg_hdr_sef[8].data = 0x2d;
    gain_reg_hdr_sef[9].data = gain_table_hdr_sef[tmp].again_reg_val_0614;
    gain_reg_hdr_sef[10].data = gain_table_hdr_sef[tmp].again_reg_val_0614;
    gain_reg_hdr_sef[11].data = gain_table_hdr_sef[tmp].again_reg_val_0615;
    gain_reg_hdr_sef[12].data = gain_table_hdr_sef[tmp].again_reg_val_0615;
    gain_reg_hdr_sef[13].data = 0x28;

    for (i = 0; i < ARRAY_SIZE(gain_reg_hdr_sef); i++) {
        if (gain_reg_hdr_sef[i].data != gain_reg_sef_temp[i].data) {
            params->reg_dirty = true;
            break;
        }
    }
    return SUCCESS;
}

static int pCus_sensor_GetAEInfo(ss_cus_sensor* handle, CUS_SENSOR_AE_INFO_t* info)
{
    info->u8AEGainDelay = SENSOR_GAIN_DELAY_FRAME_COUNT;
    info->u8AEShutterDelay = SENSOR_SHUTTER_DELAY_FRAME_COUNT;
    info->u8AEGainCtrlNum = SENSOR_GAIN_CTRL_NUM;
    info->u8AEShutterCtrlNum = SENSOR_SHUTTER_CTRL_NUM;
    info->u32AEGain_min = SENSOR_MIN_GAIN;
    info->u32AEGain_max = SENSOR_MAX_GAIN;
    info->u32AEShutter_min = Preview_line_period;
    info->u32AEShutter_max = 1000000000 / Preview_MIN_FPS;
    info->u32AEShutter_step = Preview_line_period;
    return SUCCESS;
}

static int pCus_sensor_GetAEInfo_SEF(ss_cus_sensor* handle, CUS_SENSOR_AE_INFO_t* info)
{
    info->u8AEGainDelay = SENSOR_GAIN_DELAY_FRAME_COUNT;
    info->u8AEShutterDelay = SENSOR_SHUTTER_DELAY_FRAME_COUNT;
    info->u8AEGainCtrlNum = SENSOR_GAIN_CTRL_NUM;
    info->u8AEShutterCtrlNum = SENSOR_SHUTTER_CTRL_NUM_HDR_DOL;
    info->u32AEGain_min = SENSOR_MIN_GAIN;
    info->u32AEGain_max = SENSOR_MAX_GAIN;
    info->u32AEShutter_min = Preview_line_period_HDR_DOL;
    info->u32AEShutter_max = Preview_line_period_HDR_DOL * MAX_SHORT_EXP_HDR_DOL;
    info->u32AEShutter_step = Preview_line_period_HDR_DOL;
    return SUCCESS;
}

static int pCus_sensor_GetAEInfo_LEF(ss_cus_sensor* handle, CUS_SENSOR_AE_INFO_t* info)
{
    info->u8AEGainDelay = SENSOR_GAIN_DELAY_FRAME_COUNT;
    info->u8AEShutterDelay = SENSOR_SHUTTER_DELAY_FRAME_COUNT;
    info->u8AEGainCtrlNum = SENSOR_GAIN_CTRL_NUM;
    info->u8AEShutterCtrlNum = SENSOR_SHUTTER_CTRL_NUM_HDR_DOL;
    info->u32AEGain_min = SENSOR_MIN_GAIN;
    info->u32AEGain_max = SENSOR_MAX_GAIN;
    info->u32AEShutter_min = Preview_line_period_HDR_DOL;
    info->u32AEShutter_max = 1000000000 / Preview_MIN_FPS_HDR_DOL;
    info->u32AEShutter_step = Preview_line_period_HDR_DOL;
    return SUCCESS;
}

static int pCus_poweron_hdr_dol_lef(ss_cus_sensor* handle, u32 idx)
{
    return SUCCESS;
}

static int pCus_poweroff_hdr_dol_lef(ss_cus_sensor* handle, u32 idx)
{
    return SUCCESS;
}

static int pCus_GetSensorID_hdr_dol_lef(ss_cus_sensor* handle, u32* id)
{
    *id = 0;
    return SUCCESS;
}

static int pCus_init_hdr_dol_lef(ss_cus_sensor* handle)
{
    return SUCCESS;
}

static int cus_camsensor_release_handle(ss_cus_sensor* handle)
{
    return SUCCESS;
}

static int cus_camsensor_init_handle_linear(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor* handle = drv_handle;
    gc8613_params* params;
    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }
    SENSOR_DMSG("[%s]", __FUNCTION__);

    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }

    params = (gc8613_params*)handle->private_data;

    CamOsSnprintf(handle->strSensorStreamName, 32, "GC8613_MIPI");

    handle->sif_bus = SENSOR_IFBUS_TYPE;
    handle->data_prec = SENSOR_DATAPREC;
    handle->bayer_id = SENSOR_BAYERID;
    handle->RGBIR_id = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order = 0;
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.num_res = 1;
    handle->video_res_supported.ulcur_res = 0;
    handle->video_res_supported.res[0].u16width = Preview_WIDTH;
    handle->video_res_supported.res[0].u16height = Preview_HEIGHT;
    handle->video_res_supported.res[0].u16max_fps = Preview_MAX_FPS;
    handle->video_res_supported.res[0].u16min_fps = Preview_MIN_FPS;
    handle->video_res_supported.res[0].u16crop_start_x = 0;
    handle->video_res_supported.res[0].u16crop_start_y = 0;
    handle->video_res_supported.res[0].u16OutputWidth = Preview_WIDTH;
    handle->video_res_supported.res[0].u16OutputHeight = Preview_HEIGHT;
    sprintf(handle->video_res_supported.res[0].strResDesc, "3840x2160@20fps");

    handle->i2c_cfg.mode = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt = SENSOR_I2C_FMT;
    handle->i2c_cfg.address = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed = SENSOR_I2C_SPEED;

    handle->mclk = Preview_MCLK_SPEED;

    handle->pCus_sensor_release = cus_camsensor_release_handle;
    handle->pCus_sensor_init = pCus_init_mipi4lane_linear_8M30fps;
    handle->pCus_sensor_poweron = pCus_poweron;
    handle->pCus_sensor_poweroff = pCus_poweroff;

    handle->pCus_sensor_GetSensorID = pCus_GetSensorID;
    handle->pCus_sensor_GetVideoResNum = pCus_GetVideoResNum;
    handle->pCus_sensor_GetVideoRes = pCus_GetVideoRes;
    handle->pCus_sensor_GetCurVideoRes = pCus_GetCurVideoRes;
    handle->pCus_sensor_SetVideoRes = pCus_SetVideoRes;

    handle->pCus_sensor_GetOrien = pCus_GetOrien;
    handle->pCus_sensor_SetOrien = pCus_SetOrien;
    handle->pCus_sensor_GetFPS = pCus_GetFPS;
    handle->pCus_sensor_SetFPS = pCus_SetFPS;
    handle->pCus_sensor_SetPatternMode = gc8613_SetPatternMode;

    handle->pCus_sensor_AEStatusNotify = pCus_AEStatusNotify;
    handle->pCus_sensor_GetAEUSecs = pCus_GetAEUSecs;
    handle->pCus_sensor_SetAEUSecs = pCus_SetAEUSecs;
    handle->pCus_sensor_GetAEGain = pCus_GetAEGain;
    handle->pCus_sensor_SetAEGain = pCus_SetAEGain;
    handle->pCus_sensor_GetAEInfo = pCus_sensor_GetAEInfo;

    params->expo.vts = vts_30fps;
    params->expo.fps = Preview_MAX_FPS;
    params->expo.line = 1000;

    params->orient_dirty = false;
    params->reg_dirty = false;

    return SUCCESS;
}

static int cus_camsensor_init_handle_hdr_dol_sef(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor* handle = drv_handle;
    gc8613_params* params;

    if (cus_camsensor_init_handle_linear(drv_handle) != SUCCESS)
        return FAIL;
    params = (gc8613_params*)handle->private_data;

    CamOsSnprintf(handle->strSensorStreamName, 32, "GC8613_MIPI_SEF");

    handle->bayer_id = SENSOR_BAYERID;
    handle->RGBIR_id = SENSOR_RGBIRID;
    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_DCG;

    handle->video_res_supported.num_res = 1;
    handle->video_res_supported.ulcur_res = 0;
    handle->video_res_supported.res[0].u16width = Preview_WIDTH;
    handle->video_res_supported.res[0].u16height = Preview_HEIGHT;
    handle->video_res_supported.res[0].u16max_fps = Preview_MAX_FPS_HDR_DOL;
    handle->video_res_supported.res[0].u16min_fps = Preview_MIN_FPS_HDR_DOL;
    handle->video_res_supported.res[0].u16crop_start_x = 0;
    handle->video_res_supported.res[0].u16crop_start_y = 0;
    handle->video_res_supported.res[0].u16OutputWidth = Preview_WIDTH;
    handle->video_res_supported.res[0].u16OutputHeight = Preview_HEIGHT;
    sprintf(handle->video_res_supported.res[0].strResDesc, "3840x2160@15fps_HDR");

    handle->pCus_sensor_SetVideoRes = pCus_SetVideoRes_HDR_DOL;
    handle->mclk = Preview_MCLK_SPEED_HDR_DOL;

    handle->pCus_sensor_init = pCus_init_mipi4lane_HDR_DOL;
    handle->pCus_sensor_GetFPS = pCus_GetFPS_HDR_DOL_SEF;
    handle->pCus_sensor_SetFPS = pCus_SetFPS_HDR_DOL_SEF;

    handle->pCus_sensor_AEStatusNotify = pCus_AEStatusNotifyHDR_DOL_SEF;
    handle->pCus_sensor_GetAEUSecs = pCus_GetAEUSecsHDR_DOL_SEF;
    handle->pCus_sensor_SetAEUSecs = pCus_SetAEUSecsHDR_DOL_SEF;
    handle->pCus_sensor_GetAEGain = pCus_GetAEGainHdr_sef;
    handle->pCus_sensor_SetAEGain = pCus_SetAEGainHDR_DOL_SEF;
    handle->pCus_sensor_GetAEInfo = pCus_sensor_GetAEInfo_SEF;
    params->expo.vts = vts_30fps_HDR_DOL;
    params->expo.fps = Preview_MAX_FPS_HDR_DOL;
    params->expo.max_short_exp = MAX_SHORT_EXP_HDR_DOL;

    handle->data_prec = SENSOR_DATAPREC;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 1;

    params->orient_dirty = false;

    return SUCCESS;
}

static int cus_camsensor_init_handle_hdr_dol_lef(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor* handle = drv_handle;
    gc8613_params* params;
    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }
    SENSOR_DMSG("[%s]", __FUNCTION__);

    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }

    params = (gc8613_params*)handle->private_data;

    CamOsSnprintf(handle->strSensorStreamName, 32, "GC8613_MIPI_LEF");

    handle->sif_bus = SENSOR_IFBUS_TYPE;
    handle->data_prec = SENSOR_DATAPREC;
    handle->bayer_id = SENSOR_BAYERID;
    handle->RGBIR_id = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order = 0;
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_DCG;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.num_res = 1;
    handle->video_res_supported.ulcur_res = 0;
    handle->video_res_supported.res[0].u16width = Preview_WIDTH;
    handle->video_res_supported.res[0].u16height = Preview_HEIGHT;
    handle->video_res_supported.res[0].u16max_fps = Preview_MAX_FPS_HDR_DOL;
    handle->video_res_supported.res[0].u16min_fps = Preview_MIN_FPS_HDR_DOL;
    handle->video_res_supported.res[0].u16crop_start_x = 0;
    handle->video_res_supported.res[0].u16crop_start_y = 0;
    handle->video_res_supported.res[0].u16OutputWidth = Preview_WIDTH;
    handle->video_res_supported.res[0].u16OutputHeight = Preview_HEIGHT;
    sprintf(handle->video_res_supported.res[0].strResDesc, "3840x2160@15fps_HDR");

    handle->i2c_cfg.mode = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt = SENSOR_I2C_FMT;
    handle->i2c_cfg.address = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed = SENSOR_I2C_SPEED;

    handle->mclk = Preview_MCLK_SPEED_HDR_DOL;

    handle->pCus_sensor_release = cus_camsensor_release_handle;
    handle->pCus_sensor_init = pCus_init_hdr_dol_lef;
    handle->pCus_sensor_poweron = pCus_poweron_hdr_dol_lef;
    handle->pCus_sensor_poweroff = pCus_poweroff_hdr_dol_lef;

    handle->pCus_sensor_GetSensorID = pCus_GetSensorID_hdr_dol_lef;
    handle->pCus_sensor_GetVideoResNum = NULL;
    handle->pCus_sensor_GetVideoRes = NULL;
    handle->pCus_sensor_GetCurVideoRes = NULL;
    handle->pCus_sensor_SetVideoRes = NULL;
    handle->pCus_sensor_GetOrien = pCus_GetOrien;
    handle->pCus_sensor_SetOrien = pCus_SetOrien;
    handle->pCus_sensor_GetFPS = pCus_GetFPS_hdr_dol_lef;
    handle->pCus_sensor_SetFPS = pCus_SetFPS_hdr_dol_lef;

    handle->pCus_sensor_AEStatusNotify = pCus_AEStatusNotifyHDR_DOL_LEF;
    handle->pCus_sensor_GetAEUSecs = pCus_GetAEUSecsHDR_DOL_LEF;
    handle->pCus_sensor_SetAEUSecs = pCus_SetAEUSecsHDR_DOL_LEF;
    handle->pCus_sensor_GetAEGain = pCus_GetAEGainHdr_lef;
    handle->pCus_sensor_SetAEGain = pCus_SetAEGainHDR_DOL_LEF;
    handle->pCus_sensor_TryAEShutter = pCus_TryAEShutter_DOL_LEF;
    handle->pCus_sensor_GetAEInfo = pCus_sensor_GetAEInfo_LEF;

    params->expo.vts = vts_30fps_HDR_DOL;
    params->expo.fps = Preview_MAX_FPS_HDR_DOL;
    params->expo.max_short_exp = MAX_SHORT_EXP_HDR_DOL;
    params->reg_dirty = false;
    params->orient_dirty = false;

    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(gc8613_MIPI,
                             cus_camsensor_init_handle_linear,
                             cus_camsensor_init_handle_hdr_dol_sef,
                             cus_camsensor_init_handle_hdr_dol_lef,
                             gc8613_params);
