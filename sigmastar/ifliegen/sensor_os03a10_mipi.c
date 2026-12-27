/*
 * sensor_os03a10_mipi.c- Sgs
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

#ifdef __cplusplus
extern "C"
{
#endif

#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>
#include <drv_sensor.h>

#ifdef __cplusplus
}
#endif

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(OS03A10);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_PAD_GROUP_SET CUS_SENSOR_PAD_GROUP_A
#define SENSOR_CHANNEL_NUM (0)
#define SENSOR_CHANNEL_MODE CUS_SENSOR_CHANNEL_MODE_REALTIME_NORMAL
#define SENSOR_CHANNEL_MODE_SONY_DOL CUS_SENSOR_CHANNEL_MODE_RAW_STORE_HDR

#define SENSOR_MIPI_LANE_NUM (2)

#define R_GAIN_REG 1
#define G_GAIN_REG 2
#define B_GAIN_REG 3

#define SENSOR_DBG 0

#define SENSOR_IFBUS_TYPE          CUS_SENIF_BUS_MIPI      //CFG //CUS_SENIF_BUS_PARL, CUS_SENIF_BUS_MIPI
#define SENSOR_MIPI_HSYNC_MODE     PACKET_HEADER_EDGE1
#define SENSOR_MIPI_HSYNC_MODE_HDR PACKET_FOOTER_EDGE
#define SENSOR_DATAPREC            CUS_DATAPRECISION_10    //CFG //CUS_DATAPRECISION_8, CUS_DATAPRECISION_10
#define SENSOR_BAYERID             CUS_BAYER_BG            //CFG //CUS_BAYER_GB, CUS_BAYER_GR, CUS_BAYER_BG, CUS_BAYER_RG
#define SENSOR_BAYERID_HDR         CUS_BAYER_BG            //CFG //CUS_BAYER_GB, CUS_BAYER_GR, CUS_BAYER_BG, CUS_BAYER_RG
#define SENSOR_RGBIRID             CUS_RGBIR_NONE
#define SENSOR_ORIT                CUS_ORIT_M0F0           //CUS_ORIT_M0F0, CUS_ORIT_M1F0, CUS_ORIT_M0F1, CUS_ORIT_M1F1,

#define SENSOR_MAX_GAIN            248//(16*15.5)    // max sensor again, a-gain * conversion-gain*d-gain
#define SENSOR_CG_RATIO            1093//hcg/lcg gain, 256 = 1x
#define SENSOR_MIN_GAIN            1024//(1*1024)          // min sensor again

#define Preview_MCLK_SPEED         CUS_CMU_CLK_24MHZ       //CFG //CUS_CMU_CLK_12M, CUS_CMU_CLK_16M, CUS_CMU_CLK_24M, CUS_CMU_CLK_27M

static int Preview_line_period = 19290;

static int vts_30fps = 1728;

#define Preview_line_period_LCG_redundancy     (Preview_line_period * 5 / 10)
#define Preview_line_period_HCG_redundancy     (Preview_line_period * 5 / 10)

#define Preview_WIDTH              2560                    //resolution Width when preview
#define Preview_HEIGHT             1440                    //resolution Height when preview
#define Preview_MAX_FPS            30                      //fastest preview FPS
#define Preview_MAX_FPS_HDR        15                      //fastest preview FPS
#define Preview_MIN_FPS            2                       //slowest preview FPS

#define SENSOR_I2C_ADDR            0x6c                    //I2C slave address
#define SENSOR_I2C_SPEED           200000 //300000// 240000//I2C speed, 60000~320000

#define SENSOR_I2C_LEGACY          I2C_NORMAL_MODE         //usally set CUS_I2C_NORMAL_MODE,  if use old OVT I2C protocol=> set CUS_I2C_LEGACY_MODE
#define SENSOR_I2C_FMT             I2C_FMT_A16D8           //CUS_I2C_FMT_A8D8, CUS_I2C_FMT_A8D16, CUS_I2C_FMT_A16D8, CUS_I2C_FMT_A16D16

#define SENSOR_VSYNC_POL           CUS_CLK_POL_NEG         // if VSYNC pin High and data bus have data, set CUS_CLK_POL_POS
#define SENSOR_HSYNC_POL           CUS_CLK_POL_POS         // if HSYNC pin High and data bus have data, set CUS_CLK_POL_POS
#define SENSOR_PCLK_POL            CUS_CLK_POL_POS         // depend on sensor setting, sometimes need to try CUS_CLK_POL_POS or CUS_CLK_POL_NEG

#if defined (SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e) #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char *sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif
static int cus_camsensor_release_handle(ss_cus_sensor *handle);
static int OS03A0_SetAEGain(ss_cus_sensor *handle, u32 gain);
static int OS03A0_SetAEUSecs(ss_cus_sensor *handle, u32 us);
static int OS03A0_SetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit);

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
        bool bVideoMode;
        u16 res_idx;
        CUS_CAMSENSOR_ORIT  orit;
    } res;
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
        u32 fps;
        u32 preview_fps;
        u32 lines;
        u32 max_short;
    } expo;
    u32 otp_data;
    int sen_init;
    int still_min_fps;
    int video_min_fps;
    bool mirror_dirty;
    bool dirty;
    I2C_ARRAY tVts_reg[2];
    I2C_ARRAY tGain_reg[7];
    I2C_ARRAY tExpo_reg[2];
    I2C_ARRAY tMirror_reg[1];
    CUS_CAMSENSOR_ORIT cur_orien;
    bool dcg_change;
} OS03A0_params;

const static I2C_ARRAY Sensor_id_table[] =
{
    {0x300a, 0x53},      // {address of ID, ID },
    {0x300b, 0x04},      // {address of ID, ID },
};

static struct {     // LINEAR
    enum {LINEAR_RES_1 = 0,LINEAR_RES_2 = 1,LINEAR_RES_3 = 2,LINEAR_RES_END}mode;
    struct _senout{
        s32 width, height, min_fps, max_fps;
    }senout;
    struct _sensif{
        s32 crop_start_X, crop_start_y, preview_w, preview_h;
    }senif;
    struct _senstr{
        const char* strResDesc;
    }senstr;
}OS03A0_mipi_linear[] = {
    {LINEAR_RES_1, {2560, 1440, 2, 30}, {128, 72, 2304, 1296}, {"2304x1296@30fps"}},
    {LINEAR_RES_2, {2560, 1440, 2, 30}, {0, 0, 2560, 1440}, {"2560x1440@30fps"}},
    {LINEAR_RES_3, {2560, 1440, 2, 12}, {0, 0, 2560, 1440}, {"2560x1440@12fps"}},
};

const static I2C_ARRAY Sensor_init_table_4M_30[] =
{
    {0xffff, 0x32},
    {0x0103, 0x01},
    {0x0109, 0x01},
    {0x0104, 0x02},
    {0x0102, 0x00},
    {0x0305, 0x60},//
    {0x0306, 0x00},
    {0x0308, 0x04},
    {0x030a, 0x01},
    {0x0317, 0x09},
    {0x0322, 0x01},
    {0x0323, 0x02},
    {0x0324, 0x00},
    {0x0325, 0x90},
    {0x0327, 0x05},
    {0x0329, 0x01},
    {0x032c, 0x02},
    {0x300f, 0x11},
    {0x3012, 0x21},//
    {0x3026, 0x10},
    {0x3027, 0x08},
    {0x302d, 0x24},
    {0x3106, 0x10},
    {0x3400, 0x00},
    {0x3408, 0x05},
    {0x340c, 0x0c},
    {0x340d, 0xb0},
    {0x3425, 0x51},
    {0x3426, 0x10},
    {0x3427, 0x14},
    {0x3428, 0x10},
    {0x3429, 0x10},
    {0x342a, 0x10},
    {0x342b, 0x04},
    {0x3501, 0x02},
    {0x3504, 0x08},
    {0x3508, 0x03},//
    {0x3509, 0x00},
    {0x350a, 0x01},
    {0x3542, 0x10},
    {0x3544, 0x08},
    {0x3548, 0x01},
    {0x3549, 0x00},
    {0x3582, 0x02},
    {0x3584, 0x08},
    {0x3588, 0x01},
    {0x3589, 0x00},
    {0x3601, 0x70},
    {0x3604, 0xe3},
    {0x3603, 0xe5},
    {0x3605, 0x7f},
    {0x3606, 0x00},
    {0x3608, 0xa8},
    {0x360a, 0xd0},
    {0x360b, 0x18},
    {0x360e, 0xc8},
    {0x360f, 0x66},
    {0x3610, 0x89},
    {0x3611, 0x8a},
    {0x3612, 0x4e},
    {0x3613, 0xbd},
    {0x3614, 0x9b},
    {0x3623, 0x08},
    {0x362a, 0x0e},
    {0x362b, 0x0e},
    {0x362c, 0x0e},
    {0x362d, 0x0e},
    {0x362e, 0x07},
    {0x362f, 0x0f},
    {0x3630, 0x1f},
    {0x3631, 0x40},
    {0x3638, 0x00},
    {0x3643, 0x00},
    {0x3644, 0x00},
    {0x3645, 0x00},
    {0x3646, 0x00},
    {0x3647, 0x00},
    {0x3648, 0x00},
    {0x3649, 0x00},
    {0x364a, 0x04},
    {0x364c, 0x0e},
    {0x364d, 0x0e},
    {0x364e, 0x0e},
    {0x364f, 0x0e},
    {0x3650, 0xff},
    {0x3651, 0xff},
    {0x365a, 0x00},
    {0x365b, 0x00},
    {0x365c, 0x00},
    {0x365d, 0x00},
    {0x3661, 0x07},
    {0x3662, 0x02},
    {0x3663, 0x20},
    {0x3665, 0x12},
    {0x3667, 0xd4},
    {0x3668, 0x80},
    {0x366c, 0x00},
    {0x366d, 0x00},
    {0x366e, 0x00},
    {0x366f, 0x00},
    {0x3671, 0x08},
    {0x3673, 0x2a},
    {0x3681, 0x80},
    {0x3700, 0x2d},
    {0x3701, 0x22},
    {0x3702, 0x25},
    {0x3703, 0x20},
    {0x3705, 0x00},
    {0x3706, 0x60},
    {0x3707, 0x0a},
    {0x3708, 0x36},
    {0x3709, 0x57},
    {0x370a, 0x00},
    {0x370b, 0xd0},
    {0x3714, 0x01},
    {0x371b, 0x16},
    {0x371c, 0x00},
    {0x371d, 0x08},
    {0x373f, 0x4c},
    {0x3740, 0x4c},
    {0x3741, 0x4c},
    {0x3742, 0x63},
    {0x3756, 0x95},
    {0x3757, 0x95},
    {0x3762, 0x1d},
    {0x376c, 0x00},
    {0x3776, 0x05},
    {0x3777, 0x22},
    {0x3779, 0x60},
    {0x377c, 0x48},
    {0x3793, 0x04},
    {0x3794, 0x07},
    {0x379c, 0x4d},
    {0x3784, 0x06},
    {0x3785, 0x0a},
    {0x37c4, 0x72},
    {0x37c5, 0x72},
    {0x37c6, 0x72},
    {0x37d0, 0x00},
    {0x37d1, 0x60},
    {0x37d2, 0x00},
    {0x37d3, 0xd0},
    {0x37d4, 0x00},
    {0x37d5, 0x6c},
    {0x37d6, 0x00},
    {0x37d7, 0xf7},
    {0x37d8, 0x01},
    {0x37da, 0x00},
    {0x37db, 0x00},
    {0x37dc, 0x00},
    {0x37dd, 0x00},
    {0x3790, 0x10},
    {0x3793, 0x04},
    {0x3794, 0x07},
    {0x3796, 0x00},
    {0x3797, 0x02},
    {0x37a1, 0x80},
    {0x37bb, 0x88},
    {0x37bd, 0x01},
    {0x37be, 0x48},
    {0x37bf, 0x01},
    {0x37c0, 0x01},
    {0x37ca, 0x21},
    {0x37cc, 0x13},
    {0x37cd, 0x90},
    {0x37cf, 0x02},
    {0x37ec, 0x00},
    {0x37ed, 0x00},
    {0x3800, 0x00},
    {0x3801, 0x00},
    {0x3802, 0x00},
    {0x3803, 0x00},
    {0x3804, 0x0a},
    {0x3805, 0x0f},
    {0x3806, 0x05},
    {0x3807, 0xaf},
    {0x3808, 0x0a},
    {0x3809, 0x00},
    {0x380a, 0x05},
    {0x380b, 0xa0},
    {0x380c, 0x05},//05//0x03
    {0x380d, 0x6c},//c4//0x60
    {0x380e, 0x06},//06//0x0a
    {0x380f, 0xc0},//58//0xda
    {0x3811, 0x08},
    {0x3813, 0x08},
    {0x3814, 0x01},
    {0x3815, 0x01},
    {0x3816, 0x01},
    {0x3817, 0x01},
    {0x381c, 0x00},
    {0x3820, 0x04},
    {0x3821, 0x00},
    {0x3822, 0x14},
    {0x3823, 0x18},
    {0x3826, 0x00},
    {0x3827, 0x00},
    {0x3833, 0x40},
    {0x384c, 0x02},
    {0x384d, 0xdc},
    {0x3858, 0x3c},
    {0x3865, 0x02},
    {0x3866, 0x00},
    {0x3867, 0x00},
    {0x3868, 0x02},
    {0x3900, 0x13},
    {0x3940, 0x13},
    {0x3980, 0x13},
    {0x3c01, 0x11},
    {0x3c05, 0x00},
    {0x3c0f, 0x1c},
    {0x3c12, 0x0d},
    {0x3c19, 0x00},
    {0x3c21, 0x00},
    {0x3c3a, 0x50},
    {0x3c3b, 0x18},
    {0x3c3d, 0xc6},
    {0x3c55, 0xcb},
    {0x3c5d, 0xcf},
    {0x3c5e, 0xcf},
    {0x3ce0, 0x00},
    {0x3ce1, 0x00},
    {0x3ce2, 0x00},
    {0x3ce3, 0x00},
    {0x3d8c, 0x70},
    {0x3d8d, 0x10},
    {0x4000, 0xf9},//f8->f9
    {0x4001, 0x2f},
    {0x4004, 0x00},
    {0x4005, 0x3c}, //ob 4096->3840
    {0x4008, 0x02},
    {0x4009, 0x11},
    {0x400a, 0x07},
    {0x400b, 0x00},
    {0x400e, 0x40},
    {0x4011, 0xbb},
    {0x402e, 0x00},
    {0x402f, 0x40},
    {0x4030, 0x00},
    {0x4031, 0x40},
    {0x4032, 0x0f},
    {0x4033, 0x80},
    {0x4050, 0x00},
    {0x4051, 0x07},
    {0x405e, 0x20},
    {0x410f, 0x01},
    {0x4288, 0xcf},
    {0x4289, 0x00},
    {0x428a, 0x46},
    {0x430b, 0x0f},
    {0x430c, 0xfc},
    {0x430d, 0x00},
    {0x430e, 0x00},
    {0x4314, 0x04},
    {0x4500, 0x18},
    {0x4501, 0x18},
    {0x4503, 0x10},
    {0x4504, 0x00},
    {0x4506, 0x32},
    {0x4507, 0x02},
    {0x4601, 0x30},
    {0x4603, 0x00},
    {0x460a, 0x50},
    {0x460c, 0x60},
    {0x4640, 0x62},
    {0x4646, 0xaa},
    {0x4647, 0x55},
    {0x4648, 0x99},
    {0x4649, 0x66},
    {0x464d, 0x00},
    {0x4654, 0x11},
    {0x4655, 0x22},
    {0x4800, 0x64},
    {0x480e, 0x00},
    {0x4810, 0xff},
    {0x4811, 0xff},
    {0x4813, 0x00},
    {0x481f, 0x30},
    {0x4837, 0x0d},//
    {0x484b, 0x27},
    {0x4d00, 0x4d},
    {0x4d01, 0x9d},
    {0x4d02, 0xb9},
    {0x4d03, 0x2e},
    {0x4d04, 0x4a},
    {0x4d05, 0x3d},
    {0x4d09, 0x4f},
    {0x5000, 0x1f},
    {0x5001, 0x0d},
    {0x5080, 0x00},
    {0x50c0, 0x00},
    {0x5100, 0x00},
    {0x5200, 0x00},
    {0x5201, 0x00},
    {0x5202, 0x03},
    {0x5203, 0xff},
    {0x5393, 0x30},
    {0x5395, 0x18},
    {0x5397, 0x00},
    {0x539a, 0x01},
    {0x539b, 0x01},
    {0x539c, 0x01},
    {0x539d, 0x01},
    {0x539e, 0x01},
    {0x539f, 0x01},
    {0x5413, 0x18},
    {0x5415, 0x0c},
    {0x5417, 0x00},
    {0x541a, 0x01},
    {0x541b, 0x01},
    {0x541c, 0x01},
    {0x541d, 0x01},
    {0x541e, 0x01},
    {0x541f, 0x01},
    {0x5493, 0x06},
    {0x5495, 0x03},
    {0x5497, 0x00},
    {0x549a, 0x01},
    {0x549b, 0x01},
    {0x549c, 0x01},
    {0x549d, 0x01},
    {0x549e, 0x01},
    {0x549f, 0x01},
    {0x5393, 0x30},
    {0x5395, 0x18},
    {0x5397, 0x00},
    {0x539a, 0x01},
    {0x539b, 0x01},
    {0x539c, 0x01},
    {0x539d, 0x01},
    {0x539e, 0x01},
    {0x539f, 0x01},
    {0x5413, 0x18},
    {0x5415, 0x0c},
    {0x5417, 0x00},
    {0x541a, 0x01},
    {0x541b, 0x01},
    {0x541c, 0x01},
    {0x541d, 0x01},
    {0x541e, 0x01},
    {0x541f, 0x01},
    {0x5493, 0x06},
    {0x5495, 0x03},
    {0x5497, 0x00},
    {0x549a, 0x01},
    {0x549b, 0x01},
    {0x549c, 0x01},
    {0x549d, 0x01},
    {0x549e, 0x01},
    {0x549f, 0x01},

    {0x5780, 0x53},
    {0x5782, 0x18},
    {0x5783, 0x3c},
    {0x5786, 0x01},
    {0x5788, 0x18},
    {0x5789, 0x3c},
    {0x5792, 0x11},
    {0x5793, 0x33},
    {0x5857, 0x00},
    {0x5858, 0x00},
    {0x5859, 0x00},
    {0x58d7, 0x00},
    {0x58d8, 0x00},
    {0x58d9, 0x00},
    {0x5393, 0x30},//dpc
    {0x5395, 0x18},
    {0x5397, 0x00},
    {0x539a, 0x01},
    {0x539b, 0x01},
    {0x539c, 0x01},
    {0x539d, 0x01},
    {0x539e, 0x01},
    {0x539f, 0x01},
    {0x5413, 0x18},
    {0x5415, 0x0c},
    {0x5417, 0x00},
    {0x541a, 0x01},
    {0x541b, 0x01},
    {0x541c, 0x01},
    {0x541d, 0x01},
    {0x541e, 0x01},
    {0x541f, 0x01},
    {0x5493, 0x06},
    {0x5495, 0x03},
    {0x5497, 0x00},
    {0x549a, 0x01},
    {0x549b, 0x01},
    {0x549c, 0x01},
    {0x549d, 0x01},
    {0x549e, 0x01},
    {0x549f, 0x01},
    {0x5393, 0x30},
    {0x5395, 0x18},
    {0x5397, 0x00},
    {0x539a, 0x01},
    {0x539b, 0x01},
    {0x539c, 0x01},
    {0x539d, 0x01},
    {0x539e, 0x01},
    {0x539f, 0x01},
    {0x5413, 0x18},
    {0x5415, 0x0c},
    {0x5417, 0x00},
    {0x541a, 0x01},
    {0x541b, 0x01},
    {0x541c, 0x01},
    {0x541d, 0x01},
    {0x541e, 0x01},
    {0x541f, 0x01},
    {0x5493, 0x06},
    {0x5495, 0x03},
    {0x5497, 0x00},
    {0x549a, 0x01},
    {0x549b, 0x01},
    {0x549c, 0x01},
    {0x549d, 0x01},
    {0x549e, 0x01},
    {0x549f, 0x01},//dpc end
    {0x0100, 0x01},
    {0x0100, 0x01},
};

const static I2C_ARRAY Sensor_init_table_4M_12[] =
{
    {0x380c, 0x0F},//05//0x03
    {0x380d, 0x84},//c4//0x60
    {0x380e, 0x05},//06//0x0a
    {0x380f, 0xe6},//58//0xda
    {0xffff, 0x0a},
};

const static I2C_ARRAY mirror_reg[] = {
    {0x3820, 0x04},//[2]Flip [1]mirror
};

const static I2C_ARRAY gain_reg[] = {
    {0x3508, 0x01},//long a-gain [8:4] bit[7:0]
    {0x3509, 0x00},//long a-gain [3:0] bit[7:4]
    {0x350A, 0x01},// d-gain[13:10]
    {0x350B, 0x00},// d-gain[9:2]
    {0x350C, 0x00},// d-gain[1:0] bit[7:6]
    {0x376c, 0x04},
    {0x3c55, 0xcb},
};

const static I2C_ARRAY expo_reg[] = {
    {0x3501, 0x02},//long exp[15,8]
    {0x3502, 0x00},//long exp[7,0]
};

const static I2C_ARRAY vts_reg[] = {
    {0x380e, 0x06},
    {0x380f, 0xc0},
};

#undef SENSOR_NAME
#define SENSOR_NAME OS03A10

#define SensorReg_Read(_reg,_data)     (handle->i2c_bus->i2c_rx(handle->i2c_bus, &(handle->i2c_cfg),_reg,_data))
#define SensorReg_Write(_reg,_data)    (handle->i2c_bus->i2c_tx(handle->i2c_bus, &(handle->i2c_cfg),_reg,_data))
#define SensorRegArrayW(_reg,_len)  (handle->i2c_bus->i2c_array_tx(handle->i2c_bus, &(handle->i2c_cfg),(_reg),(_len)))
#define SensorRegArrayR(_reg,_len)  (handle->i2c_bus->i2c_array_rx(handle->i2c_bus, &(handle->i2c_cfg),(_reg),(_len)))

static int OS03A0_poweron(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sensor_if = handle->sensor_if_api;

    SENSOR_DMSG("[%s] ", __FUNCTION__);
    sensor_if->PowerOff(idx, CUS_CLK_POL_NEG);
    sensor_if->Reset(idx, CUS_CLK_POL_NEG);
    SENSOR_UDELAY(5000);
    sensor_if->SetIOPad(idx, handle->sif_bus, handle->interface_attr.attr_mipi.mipi_lane_num);
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_288M);
    sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
    sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);

    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_UDELAY(20);

    SENSOR_DMSG("[%s] power high\n", __FUNCTION__);
    sensor_if->PowerOff(idx, !CUS_CLK_POL_NEG);
    SENSOR_UDELAY(20);
    SENSOR_DMSG("[%s] reset high\n", __FUNCTION__);
    sensor_if->Reset(idx, !CUS_CLK_POL_NEG);
    SENSOR_USLEEP(6000);

    return SUCCESS;
}

static int OS03A0_poweroff(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sensor_if = handle->sensor_if_api;
    SENSOR_DMSG("[%s] reset low\n", __FUNCTION__);
    sensor_if->Reset(idx, CUS_CLK_POL_NEG);
    SENSOR_UDELAY(30);
    SENSOR_DMSG("[%s] power low\n", __FUNCTION__);
    sensor_if->PowerOff(idx, CUS_CLK_POL_NEG);
    SENSOR_UDELAY(30);
    sensor_if->MCLK(idx, 0, handle->mclk);

    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);

    SENSOR_USLEEP(2000);

    return SUCCESS;
}

static int OS03A0_GetSensorID(ss_cus_sensor *handle, u32 *id)
{
    int i,n;
    int table_length= ARRAY_SIZE(Sensor_id_table);
    I2C_ARRAY id_from_sensor[ARRAY_SIZE(Sensor_id_table)];

    for(n=0;n<table_length;++n)
    {
      id_from_sensor[n].reg = Sensor_id_table[n].reg;
      id_from_sensor[n].data = 0;
    }
    *id =0;
    if(table_length>8) table_length=8;

    SENSOR_DMSG("\n\n[%s]", __FUNCTION__);

    for(n=0;n<4;++n) //retry , until I2C success
    {
        if(n>2) return FAIL;

        if( SensorRegArrayR((I2C_ARRAY*)id_from_sensor,table_length) == SUCCESS) //read sensor ID from I2C
        break;
        else
        continue;

    }

    for(i=0;i<table_length;++i)
    {
      if( id_from_sensor[i].data != Sensor_id_table[i].data )
        return FAIL;
      *id = ((*id)+ id_from_sensor[i].data)<<8;
    }

    *id >>= 8;
    SENSOR_DMSG("[%s]OS03A10 Read sensor id, get 0x%x Success\n", __FUNCTION__, (int)*id);

    return SUCCESS;
}

static int OS03A0_SetPatternMode(ss_cus_sensor *handle,u32 mode)
{

    return SUCCESS;
}

static int OS03A0_SetFPS(ss_cus_sensor *handle, u32 fps);
static int OS03A0_AEStatusNotify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status);

static int OS03A0_init_4M_30(ss_cus_sensor *handle)
{
    int i;
    OS03A0_params *params = (OS03A0_params *)handle->private_data;

    for(i=0;i< ARRAY_SIZE(Sensor_init_table_4M_30);i++)
    {
        if(Sensor_init_table_4M_30[i].reg==0xffff)
        {
            SENSOR_MSLEEP(Sensor_init_table_4M_30[i].data);
            continue;
        }
        if(SensorReg_Write(Sensor_init_table_4M_30[i].reg,Sensor_init_table_4M_30[i].data) != SUCCESS)
        {
           SENSOR_DMSG("[%s] I2C write fail\n", __FUNCTION__);
            return FAIL;
        }
    }

    SENSOR_USLEEP(10000);

    params->otp_data = SENSOR_CG_RATIO;

    params->tVts_reg[0].data = ((params->expo.vts >> 8) & 0x00ff);
    params->tVts_reg[1].data = ((params->expo.vts >> 0) & 0x00ff);
    params->mirror_dirty = true;
    params->dirty = true;

    return SUCCESS;
}

static int OS03A0_init_4M_12(ss_cus_sensor *handle)
{
    int i;
    OS03A0_params *params = (OS03A0_params *)handle->private_data;

    for(i=0;i< ARRAY_SIZE(Sensor_init_table_4M_30);i++)
    {
        if(Sensor_init_table_4M_30[i].reg==0xffff)
        {
            SENSOR_MSLEEP(Sensor_init_table_4M_30[i].data);
            continue;
        }
        if(SensorReg_Write(Sensor_init_table_4M_30[i].reg,Sensor_init_table_4M_30[i].data) != SUCCESS)
        {
           SENSOR_DMSG("[%s] I2C write fail\n", __FUNCTION__);
            return FAIL;
        }
    }

    for(i=0;i< ARRAY_SIZE(Sensor_init_table_4M_12);i++)
    {
        if(Sensor_init_table_4M_12[i].reg==0xffff)
        {
            SENSOR_MSLEEP(Sensor_init_table_4M_12[i].data);
            continue;
        }
        if(SensorReg_Write(Sensor_init_table_4M_12[i].reg,Sensor_init_table_4M_12[i].data) != SUCCESS)
        {
           SENSOR_DMSG("[%s] I2C write fail\n", __FUNCTION__);
            return FAIL;
        }
    }

    SENSOR_USLEEP(10000);

    params->otp_data = SENSOR_CG_RATIO;

    params->tVts_reg[0].data = ((params->expo.vts >> 8) & 0x00ff);
    params->tVts_reg[1].data = ((params->expo.vts >> 0) & 0x00ff);
    params->mirror_dirty = true;
    params->dirty = true;

    return SUCCESS;
}

static int OS03A0_GetVideoResNum( ss_cus_sensor *handle, u32 *ulres_num)
{
    *ulres_num = handle->video_res_supported.num_res;
    return SUCCESS;
}

static int OS03A0_GetVideoRes(ss_cus_sensor *handle, u32 res_idx, cus_camsensor_res **res)
{
    u32 num_res = handle->video_res_supported.num_res;

    if (res_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[res_idx];

    return SUCCESS;
}

static int OS03A0_GetCurVideoRes(ss_cus_sensor *handle, u32 *cur_idx, cus_camsensor_res **res)
{
    u32 num_res = handle->video_res_supported.num_res;

    *cur_idx = handle->video_res_supported.ulcur_res;

    if (*cur_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[*cur_idx];

    return SUCCESS;
}

static int OS03A0_SetVideoRes(ss_cus_sensor *handle, u32 res_idx)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    u32 num_res = handle->video_res_supported.num_res;
    if (res_idx >= num_res) {
        return FAIL;
    }
    switch (res_idx) {
        case 0://2560x1440@30fps
            handle->video_res_supported.ulcur_res = 0;
            handle->pCus_sensor_init = OS03A0_init_4M_30;
            vts_30fps = 1728;
            params->expo.vts = vts_30fps;
            Preview_line_period = 19290;
            params->expo.fps = 30;
            break;
        case 1://2560x1440@25fps
            handle->video_res_supported.ulcur_res = 1;
            handle->pCus_sensor_init = OS03A0_init_4M_30;
            vts_30fps = 1728;
            params->expo.vts = vts_30fps;
            Preview_line_period = 19290;
            params->expo.fps = 30;
            break;
        case 2://2560x1440@12fps
            handle->video_res_supported.ulcur_res = 2;
            handle->pCus_sensor_init = OS03A0_init_4M_12;
            vts_30fps = 1510;
            params->expo.vts = vts_30fps;
            Preview_line_period = 55187;
            params->expo.fps = 12;
            break;
        default:
            break;
    }

    return SUCCESS;
}

static int OS03A0_GetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orit) {
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    *orit = params->cur_orien;
    return SUCCESS;
}

static int OS03A0_SetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    switch(orit)
    {
        case CUS_ORIT_M0F0:
            params->tMirror_reg[0].data = 0x00;
            params->mirror_dirty = true;
        break;
        case CUS_ORIT_M1F0:
            params->tMirror_reg[0].data = 0x02;
            params->mirror_dirty = true;
        break;
        case CUS_ORIT_M0F1:
            params->tMirror_reg[0].data = 0x04;
            params->mirror_dirty = true;
            break;
        case CUS_ORIT_M1F1:
            params->tMirror_reg[0].data = 0x06;
            params->mirror_dirty = true;
            break;
        default :
            break;
    }

    params->cur_orien = orit;
    return SUCCESS;
}

static int OS03A0_GetFPS(ss_cus_sensor *handle)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 tVts = (params->tVts_reg[0].data << 8) | (params->tVts_reg[1].data << 0);

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (vts_30fps*max_fps*1000)/tVts;
    else
        params->expo.preview_fps = (vts_30fps*max_fps)/tVts;

    return params->expo.preview_fps;
}

static int OS03A0_SetFPS(ss_cus_sensor *handle, u32 fps)
{
    u32 vts = 0;
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    SENSOR_DMSG("\n\n[%s]", __FUNCTION__);

    if(fps>=min_fps && fps <= max_fps){
        params->expo.fps = fps;
        params->expo.vts=  (vts_30fps*max_fps)/fps;
    }else if(fps>=(min_fps*1000) && fps <= (max_fps*1000)){
        params->expo.fps = fps;
        params->expo.vts=  (vts_30fps*(max_fps*1000))/fps;
    }else{
        SENSOR_DMSG("[%s] FPS %d out of range.\n",__FUNCTION__,fps);
        return FAIL;
    }

    if ((params->expo.lines) > (params->expo.vts - 8))
        vts = params->expo.lines +8;
    else
        vts = params->expo.vts;
    params->tVts_reg[0].data = (vts >> 8) & 0x00ff;
    params->tVts_reg[1].data = (vts >> 0) & 0x00ff;
    params->dirty = true;
    return SUCCESS;
}

static int OS03A0_AEStatusNotify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    switch(status)
    {
        case CUS_FRAME_INACTIVE:

        break;
        case CUS_FRAME_ACTIVE:

        if(params->mirror_dirty)
        {
            SensorRegArrayW((I2C_ARRAY*)params->tMirror_reg, ARRAY_SIZE(mirror_reg));
            params->mirror_dirty = false;
        }
        if(params->dirty)
        {
            if(params->dcg_change == true)
            {
            SensorReg_Write(0x3208,0x00);
            SensorReg_Write(0x3504,0x18);
            SensorRegArrayW((I2C_ARRAY*)params->tExpo_reg, ARRAY_SIZE(expo_reg));
            SensorRegArrayW((I2C_ARRAY*)params->tGain_reg, ARRAY_SIZE(gain_reg));
            SensorRegArrayW((I2C_ARRAY*)params->tVts_reg, ARRAY_SIZE(vts_reg));
            SensorReg_Write(0x3208,0x10);
            SensorReg_Write(0x320d,0x00);
            SensorReg_Write(0x3208,0xa0);
            SensorReg_Write(0x3504,0x08);
            params->dirty = false;
                params->dcg_change = false;
            }else{
                SensorReg_Write(0x3208,0x00);
                SensorReg_Write(0x3504,0x08);
                SensorRegArrayW((I2C_ARRAY*)params->tExpo_reg, ARRAY_SIZE(expo_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tGain_reg, ARRAY_SIZE(gain_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tVts_reg, ARRAY_SIZE(vts_reg));
                SensorReg_Write(0x3208,0x10);
                SensorReg_Write(0x3208,0xa0);
                params->dirty = false;
        }
        }
        break;
        default :
        break;
    }
    return SUCCESS;
}

static int OS03A0_GetAEUSecs(ss_cus_sensor *handle, u32 *us)
{
    int rc = SUCCESS;
    u32 lines = 0;
    OS03A0_params *params = (OS03A0_params *)handle->private_data;

    lines |= (u32)(params->tExpo_reg[0].data&0xff)<<8;
    lines |= (u32)(params->tExpo_reg[1].data&0xff)<<0;

    *us = (lines*Preview_line_period)/1000;

    return rc;
}
static u32 lcg = 0;
static unsigned long long int Need_Dgain_Compensate_Shutter_Linear = 1024;
static int OS03A0_SetAEUSecs(ss_cus_sensor *handle, u32 us)
{
    u32 lines = 0, vts = 0;
    OS03A0_params *params = (OS03A0_params *)handle->private_data;

    lines=(1000*us)/Preview_line_period;
    if(lines<2) lines=2;
    if (lines >params->expo.vts-8)
    {
        vts = lines + 8;
    }else{
        vts=params->expo.vts;
    }
    lines = lines - 1;
    if(1 == lcg)
    {
        Need_Dgain_Compensate_Shutter_Linear = (((unsigned long long int)lines + 1) * Preview_line_period) * 1024/ ((unsigned long long int)lines * Preview_line_period + Preview_line_period_LCG_redundancy);
    }
    else
    {
        Need_Dgain_Compensate_Shutter_Linear = (((unsigned long long int)lines + 1) * Preview_line_period) * 1024/ ((unsigned long long int)lines * Preview_line_period + Preview_line_period_HCG_redundancy);

    }
    if(Need_Dgain_Compensate_Shutter_Linear < 1024)
    {
        Need_Dgain_Compensate_Shutter_Linear = 1024;
    }
    params->expo.lines = lines;

    SENSOR_DMSG("[%s] us %ld, lines %ld, vts %ld\n", __FUNCTION__,
                us,
                lines,
                params->expo.vts
                );
    params->tExpo_reg[0].data = (lines>>8) & 0x00ff;
    params->tExpo_reg[1].data = (lines>>0) & 0x00ff;

    params->tVts_reg[0].data = (vts >> 8) & 0x00ff;
    params->tVts_reg[1].data = (vts >> 0) & 0x00ff;

    params->dirty = true;

    return SUCCESS;
}

static int OS03A0_GetAEGain(ss_cus_sensor *handle, u32* gain)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    u16 cg_enable = 0;
    u16 again_h = 0,again_l = 0, dgain_1 = 0, dgain_2 = 0,dgain_3 = 0;
    SensorReg_Read(params->tGain_reg[5].reg, &cg_enable);
    SensorReg_Read(params->tGain_reg[0].reg, &again_h);
    SensorReg_Read(params->tGain_reg[1].reg, &again_l);
    SensorReg_Read(params->tGain_reg[2].reg, &dgain_1);
    SensorReg_Read(params->tGain_reg[3].reg, &dgain_2);
    SensorReg_Read(params->tGain_reg[4].reg, &dgain_3);

    if(cg_enable == 0x10){//lcg
        *gain = (again_h * 1024 + again_l * 4) * (dgain_1 * 1024 + dgain_2 * 4 + dgain_3/64) / 1024;
    } else {
        *gain = (again_h * 1024 + again_l * 4) * (dgain_1 * 1024 + dgain_2 * 4 + dgain_3/64) / 1024 * (params->otp_data) / 256;
    }
    return SUCCESS;
}

#define MAX_A_GAIN (15872) //15.5*1024
static int OS03A0_SetAEGain(ss_cus_sensor *handle, u32 gain)
{
    OS03A0_params *params = (OS03A0_params *)handle->private_data;
    u32 gain16 = 0, Again = 0x01, gain1024 = 0x00;

    I2C_ARRAY gain_reg_temp[] = {
        {0x3508, 0x01},//long a-gain [8:4] bit[7:0]
        {0x3509, 0x00},//long a-gain [3:0] bit[7:4]
        {0x350A, 0x01},// d-gain[13:10]
        {0x350B, 0x00},// d-gain[9:2]
        {0x350C, 0x00},// d-gain[1:0] bit[7:6]
        {0x376c, 0x04},
        {0x3c55, 0xcb},
    };
    memcpy(gain_reg_temp, params->tGain_reg, sizeof(gain_reg_temp));
    if (gain<1024) {
        gain = 1024;
    } else if (gain >= SENSOR_MAX_GAIN * (params->otp_data * 1024 / 256)) {
        gain = SENSOR_MAX_GAIN * (params->otp_data  * 1024 / 256); //again max 15.5x,Without using digital gain
    }

    if (gain < (params->otp_data * 1024 / 256))
    {
        lcg = 1;
    }else
    {
        gain = gain * 1024/ (params->otp_data * 1024 / 256);
        lcg = 0;
    }
    gain = gain * Need_Dgain_Compensate_Shutter_Linear / 1024;
    if(gain <= 2*1024)
    {
        Again = gain>>10; gain16 = ((gain&0x3ff)>>6);
        gain1024 = (16*gain)/((Again<<4) + gain16); //sensor dgain compensate again
    }else if(gain <= 4*1024)
    {
        Again = gain>>10; gain16 = ((gain&0x3ff)>>7) << 1;
        gain1024 = (16*gain)/((Again<<4) + gain16); //sensor dgain compensate again
    }else if(gain <= 8*1024)
    {
        Again = gain>>10; gain16 = ((gain&0x3ff)>>8) << 2;
        gain1024 = (16*gain)/((Again<<4) + gain16); //sensor dgain compensate again
    }else if(gain <= MAX_A_GAIN)
    {
        Again = gain>>10; gain16 = ((gain&0x3ff)>>9) << 3;
        gain1024 = (16*gain)/((Again<<4) + gain16); //sensor dgain compensate again
    }else
    {
        Again = 0x0f; gain16 = 0x8;
        gain1024 = gain*1024/15872;
    }

    params->tGain_reg[0].data = Again;//high bit
    params->tGain_reg[1].data = (gain16<<4)&0xf0; //low byte
    params->tGain_reg[2].data = (gain1024>>10)&0x0f; //low byte
    params->tGain_reg[3].data = (gain1024>>2)&0xff;
    params->tGain_reg[4].data = (gain1024&0x03)<<6; //low byte
    params->tGain_reg[5].data = lcg ? 0x10 : 0x00; //low byte
    params->tGain_reg[6].data = lcg ? 0x08 : 0xcb; //low byte

    if(params->tGain_reg[5].data != gain_reg_temp[5].data)
        params->dcg_change = true;
    params->dirty = true;
    return SUCCESS;
}

static int pCus_sensor_GetAEInfo(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    info->u8AEGainDelay                      = 2;
    info->u8AEShutterDelay                   = 2;
    info->u8AEGainCtrlNum                    = 1;
    info->u8AEShutterCtrlNum                 = 1;
    info->u32AEGain_min                      = SENSOR_MIN_GAIN;
    info->u32AEGain_max                      = SENSOR_MAX_GAIN * 4096;
    info->u32AEShutter_min                   = Preview_line_period*2+999;
    info->u32AEShutter_step                  = Preview_line_period;
    info->u32AEShutter_max                   = 1000000000/Preview_MIN_FPS;
    return SUCCESS;
}
#define CMDID_I2C_READ   (0x01)
#define CMDID_I2C_WRITE  (0x02)
#define CMDID_AE_Read    (0x03)
#define CMDID_AE_WRITE   (0x04)
static int pCus_sensor_CustDefineFunction(ss_cus_sensor* handle,u32 cmd_id, void *param) {
    OS03A0_params *params = (OS03A0_params *)handle->private_data;

    I2C_ARRAY ae_reg[] = {
        {0x3501, 0x02},//long exp[15,8]
        {0x3502, 0x00},//long exp[7,0]
        {0x3508, 0x01},//long a-gain [8:4] bit[7:0]
        {0x3509, 0x00},//long a-gain [3:0] bit[7:4]
        {0x350A, 0x01},// d-gain[13:10]
        {0x350B, 0x00},// d-gain[9:2]
        {0x350C, 0x00},// d-gain[1:0] bit[7:6]
        {0x376c, 0x04},
        {0x3c55, 0xcb},
        {0x380e, 0x06},
        {0x380f, 0x58},
    };

    if(param == NULL || handle == NULL)
    {
        SENSOR_EMSG("param/handle data NULL \n");
        return FAIL;
    }
    switch(cmd_id)
    {
        case CMDID_I2C_READ:
        {
            I2C_ARRAY *reg = (I2C_ARRAY *)param;
            SensorReg_Read(reg->reg, &reg->data);
            SENSOR_EMSG("reg %x, read data %x \n", reg->reg, reg->data);
            break;
        }
        case CMDID_I2C_WRITE:
        {
            I2C_ARRAY *reg = (I2C_ARRAY *)param;
            SENSOR_EMSG("reg %x, write data %x \n", reg->reg, reg->data);
            SensorReg_Write(reg->reg, reg->data);
            break;
        }
        case CMDID_AE_Read:
        {
            SensorRegArrayR((I2C_ARRAY*)ae_reg, ARRAY_SIZE(ae_reg));
            memcpy(param, ae_reg, sizeof(ae_reg));
            break;
        }
        case CMDID_AE_WRITE:
        {
            memcpy(ae_reg, param, sizeof(ae_reg));
            params->tExpo_reg[0].data = ae_reg[0].data;
            params->tExpo_reg[1].data = ae_reg[1].data;
            params->tGain_reg[0].data = ae_reg[2].data;
            params->tGain_reg[1].data = ae_reg[3].data;
            params->tGain_reg[2].data = ae_reg[4].data;
            params->tGain_reg[3].data = ae_reg[5].data;
            params->tGain_reg[4].data = ae_reg[6].data;
            params->tGain_reg[5].data = ae_reg[7].data;
            params->tGain_reg[6].data = ae_reg[8].data;
            params->tVts_reg[0].data  = ae_reg[9].data;
            params->tVts_reg[1].data  = ae_reg[10].data;
            params->dirty = true;
            OS03A0_AEStatusNotify(handle, 0, CUS_FRAME_ACTIVE);
            break;
        }
        default:
            SENSOR_EMSG("cmd id %d err \n", cmd_id);
            break;
    }

    return SUCCESS;
}

static int cus_camsensor_init_handle(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor *handle = drv_handle;
    OS03A0_params *params;
    int res;

    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }
    SENSOR_DMSG("[%s]", __FUNCTION__);
    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }
    params = (OS03A0_params *)handle->private_data;
    memcpy(params->tVts_reg, vts_reg, sizeof(vts_reg));
    memcpy(params->tGain_reg, gain_reg, sizeof(gain_reg));
    memcpy(params->tExpo_reg, expo_reg, sizeof(expo_reg));
    memcpy(params->tMirror_reg, mirror_reg, sizeof(mirror_reg));

    sprintf(handle->strSensorStreamName,"OS03A10_MIPI");

    handle->sif_bus     = SENSOR_IFBUS_TYPE;//CUS_SENIF_BUS_PARL;
    handle->data_prec   = SENSOR_DATAPREC;  //CUS_DATAPRECISION_8;
    handle->bayer_id    = SENSOR_BAYERID;   //CUS_BAYER_GB;
    handle->RGBIR_id    = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB; // RGB pattern.
    handle->interface_attr.attr_mipi.mipi_yuv_order = 0; //don't care in RGB pattern.
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0; //Short frame

    handle->video_res_supported.ulcur_res = 0;
    for (res = 0; res < LINEAR_RES_END; res++) {
        handle->video_res_supported.num_res = res+1;
        handle->video_res_supported.res[res].u16width         = OS03A0_mipi_linear[res].senif.preview_w;
        handle->video_res_supported.res[res].u16height        = OS03A0_mipi_linear[res].senif.preview_h;
        handle->video_res_supported.res[res].u16max_fps       = OS03A0_mipi_linear[res].senout.max_fps;
        handle->video_res_supported.res[res].u16min_fps       = OS03A0_mipi_linear[res].senout.min_fps;
        handle->video_res_supported.res[res].u16crop_start_x  = OS03A0_mipi_linear[res].senif.crop_start_X;
        handle->video_res_supported.res[res].u16crop_start_y  = OS03A0_mipi_linear[res].senif.crop_start_y;
        handle->video_res_supported.res[res].u16OutputWidth  = OS03A0_mipi_linear[res].senout.width;
        handle->video_res_supported.res[res].u16OutputHeight = OS03A0_mipi_linear[res].senout.height;
        sprintf(handle->video_res_supported.res[res].strResDesc, OS03A0_mipi_linear[res].senstr.strResDesc);
    }

    handle->i2c_cfg.mode                = SENSOR_I2C_LEGACY;    //(CUS_ISP_I2C_MODE) FALSE;
    handle->i2c_cfg.fmt                 = SENSOR_I2C_FMT;       //CUS_I2C_FMT_A16D16;
    handle->i2c_cfg.address             = SENSOR_I2C_ADDR;      //0x5a;
    handle->i2c_cfg.speed               = SENSOR_I2C_SPEED;     //320000;

    handle->mclk                        = Preview_MCLK_SPEED;

    params->cur_orien = SENSOR_ORIT;

    handle->pCus_sensor_release     = cus_camsensor_release_handle;
    handle->pCus_sensor_init        = OS03A0_init_4M_30    ;
    handle->pCus_sensor_poweron     = OS03A0_poweron ;
    handle->pCus_sensor_poweroff    = OS03A0_poweroff;

    handle->pCus_sensor_GetSensorID       = OS03A0_GetSensorID   ;
    handle->pCus_sensor_GetVideoResNum = OS03A0_GetVideoResNum;
    handle->pCus_sensor_GetVideoRes       = OS03A0_GetVideoRes;
    handle->pCus_sensor_GetCurVideoRes  = OS03A0_GetCurVideoRes;
    handle->pCus_sensor_SetVideoRes       = OS03A0_SetVideoRes;
    handle->pCus_sensor_GetOrien          = OS03A0_GetOrien      ;
    handle->pCus_sensor_SetOrien          = OS03A0_SetOrien      ;
    handle->pCus_sensor_GetFPS          = OS03A0_GetFPS      ;
    handle->pCus_sensor_SetFPS          = OS03A0_SetFPS      ;
    handle->pCus_sensor_SetPatternMode = OS03A0_SetPatternMode;
    handle->pCus_sensor_AEStatusNotify = OS03A0_AEStatusNotify;
    handle->pCus_sensor_GetAEUSecs      = OS03A0_GetAEUSecs;
    handle->pCus_sensor_SetAEUSecs      = OS03A0_SetAEUSecs;
    handle->pCus_sensor_GetAEGain       = OS03A0_GetAEGain;
    handle->pCus_sensor_SetAEGain       = OS03A0_SetAEGain;
    handle->pCus_sensor_GetAEInfo          = pCus_sensor_GetAEInfo;
    handle->pCus_sensor_CustDefineFunction = pCus_sensor_CustDefineFunction;

    params->otp_data = SENSOR_CG_RATIO;
    params->expo.vts = vts_30fps;
    params->expo.fps = 30;
    params->expo.lines = 1000;
    params->mirror_dirty = false;
    params->dirty = false;
    params->dcg_change = false;
    return SUCCESS;
}

static int cus_camsensor_release_handle(ss_cus_sensor *handle)
{
    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(  OS03A10,
                            cus_camsensor_init_handle,
                            NULL,
                            NULL,
                            OS03A0_params
                         );
