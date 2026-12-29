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
#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>
#include <drv_sensor.h>

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(os03a10);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_MIPI_LANE_NUM (2)
#define SENSOR_BAYERID       CUS_BAYER_BG
#define SENSOR_MCLK          CUS_CMU_CLK_24MHZ

#define SENSOR_WIDTH   2560
#define SENSOR_HEIGHT  1440
#define SENSOR_MAX_FPS 30
#define SENSOR_MIN_FPS 3
#define SENSOR_VTS     1728 // at SENSOR_MAX_FPS
#define SENSOR_LINE_NS 19290

#define SENSOR_MAX_GAIN (1058 * 1024) // x4.27 conversion, x15.5 analog, x16 digital
#define SENSOR_HCG_GAIN 4372 // 1093 / 256
#define SENSOR_MIN_GAIN (1 * 1024)

#define SENSOR_I2C_ADDR  0x6c
#define SENSOR_I2C_SPEED 200000

#if defined(SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e)   #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char* sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif

// 0x5303, or 0x5304 on some parts
const static I2C_ARRAY Sensor_id_table[] = {
    {0x300a, 0x53},
    {0x300b, 0x03},
};

const static I2C_ARRAY Sensor_init_table[] = {
    {0xffff, 0x32},
    {0x0103, 0x01},
    {0x0109, 0x01},
    {0x0104, 0x02},
    {0x0102, 0x00},
    {0x0305, 0x60},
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
    {0x3012, 0x21},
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
    {0x3508, 0x03},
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
    {0x380c, 0x05},
    {0x380d, 0x6c},
    {0x380e, 0x06},
    {0x380f, 0xc0},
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
    {0x4000, 0xf9},
    {0x4001, 0x2f},
    {0x4004, 0x00},
    {0x4005, 0x40},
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
    {0x4837, 0x0d},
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
    {0x0100, 0x01},
    {0x0100, 0x01},
};

const static I2C_ARRAY mirror_reg[] = {
    {0x3820, 0x00},
};

const static I2C_ARRAY gain_reg[] = {
    {0x3508, 0x01},
    {0x3509, 0x00},
    {0x350a, 0x01},
    {0x350b, 0x00},
    {0x350c, 0x00},
    {0x376c, 0x10},
    {0x3c55, 0x08},
};

const static I2C_ARRAY expo_reg[] = {
    {0x3501, 0x02},
    {0x3502, 0x00},
};

const static I2C_ARRAY vts_reg[] = {
    {0x380e, 0x06},
    {0x380f, 0xc0},
};

typedef struct {
    u32 vts;
    u32 fps;
    u32 lines;
    u32 gain;
    bool lcg;
    bool lcg_dirty;
    I2C_ARRAY tVts_reg[ARRAY_SIZE(vts_reg)];
    I2C_ARRAY tExpo_reg[ARRAY_SIZE(expo_reg)];
    I2C_ARRAY tGain_reg[ARRAY_SIZE(gain_reg)];
    I2C_ARRAY tMirror_reg[ARRAY_SIZE(mirror_reg)];
    bool reg_dirty;
    bool orient_dirty;
} sensor_params;

#define SensorReg_Read(_reg, _data)  (handle->i2c_bus->i2c_rx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorReg_Write(_reg, _data) (handle->i2c_bus->i2c_tx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorRegArrayW(_reg, _len)  (handle->i2c_bus->i2c_array_tx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))
#define SensorRegArrayR(_reg, _len)  (handle->i2c_bus->i2c_array_rx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))

static int pCus_poweron(ms_cus_sensor* handle, u32 idx)
{
    ISensorIfAPI* sensor_if = handle->sensor_if_api;

    sensor_if->PowerOff(idx, handle->pwdn_POLARITY);
    sensor_if->Reset(idx, handle->reset_POLARITY);
    SENSOR_USLEEP(5000);

    sensor_if->SetIOPad(idx, handle->sif_bus, handle->interface_attr.attr_mipi.mipi_lane_num);
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_288M);
    sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
    sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);
    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_USLEEP(2000);

    sensor_if->PowerOff(idx, !handle->pwdn_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->Reset(idx, !handle->reset_POLARITY);
    SENSOR_USLEEP(6000);

    return SUCCESS;
}

static int pCus_poweroff(ms_cus_sensor* handle, u32 idx)
{
    ISensorIfAPI* sensor_if = handle->sensor_if_api;

    sensor_if->PowerOff(idx, handle->pwdn_POLARITY);
    sensor_if->Reset(idx, handle->reset_POLARITY);
    SENSOR_USLEEP(1000);

    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    sensor_if->MCLK(idx, 0, handle->mclk);

    return SUCCESS;
}

static int pCus_GetSensorID(ms_cus_sensor* handle, u32* id)
{
    I2C_ARRAY regs[ARRAY_SIZE(Sensor_id_table)];
    int i, n;

    *id = 0;
    for (i = 0; i < ARRAY_SIZE(regs); i++) {
        regs[i].reg = Sensor_id_table[i].reg;
        regs[i].data = 0;
    }

    for (n = 0; SensorRegArrayR(regs, ARRAY_SIZE(regs)) != SUCCESS; n++) {
        if (n == 2)
            return FAIL;
        SENSOR_USLEEP(1000);
    }

    for (i = 0; i < ARRAY_SIZE(regs); i++) {
        if (regs[i].data != Sensor_id_table[i].data && (i == 0 || regs[i].data != 0x04))
            return FAIL;
        *id = (*id << 8) | regs[i].data;
    }
    SENSOR_DMSG("[%s] sensor id 0x%x\n", __FUNCTION__, (int)*id);

    return SUCCESS;
}

static void set_vts(sensor_params* params)
{
    u32 vts = params->lines + 8 > params->vts ? params->lines + 8 : params->vts;

    params->tVts_reg[0].data = (vts >> 8) & 0xff;
    params->tVts_reg[1].data = vts & 0xff;
}

static int pCus_init(ms_cus_sensor* handle)
{
    sensor_params* params = (sensor_params*)handle->private_data;
    int i, cnt;

    for (i = 0; i < ARRAY_SIZE(Sensor_init_table); i++) {
        if (Sensor_init_table[i].reg == 0xffff) {
            SENSOR_MSLEEP(Sensor_init_table[i].data);
            continue;
        }
        for (cnt = 0; SensorReg_Write(Sensor_init_table[i].reg, Sensor_init_table[i].data) != SUCCESS; cnt++) {
            if (cnt == 10) {
                SENSOR_EMSG("[%s] register 0x%x: write failed\n", __FUNCTION__, Sensor_init_table[i].reg);
                return FAIL;
            }
            SENSOR_MSLEEP(10);
        }
    }

    set_vts(params);
    params->lcg_dirty = true;
    params->reg_dirty = true;
    params->orient_dirty = true;
    return SUCCESS;
}

static int pCus_GetVideoResNum(ms_cus_sensor* handle, u32* ulres_num)
{
    *ulres_num = handle->video_res_supported.num_res;
    return SUCCESS;
}

static int pCus_GetVideoRes(ms_cus_sensor* handle, u32 res_idx, cus_camsensor_res** res)
{
    if (res_idx >= handle->video_res_supported.num_res)
        return FAIL;

    *res = &handle->video_res_supported.res[res_idx];
    return SUCCESS;
}

static int pCus_GetCurVideoRes(ms_cus_sensor* handle, u32* cur_idx, cus_camsensor_res** res)
{
    *cur_idx = handle->video_res_supported.ulcur_res;
    return pCus_GetVideoRes(handle, *cur_idx, res);
}

static int pCus_SetVideoRes(ms_cus_sensor* handle, u32 res_idx)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    if (res_idx >= handle->video_res_supported.num_res)
        return FAIL;

    handle->video_res_supported.ulcur_res = res_idx;
    params->vts = SENSOR_VTS;
    params->fps = SENSOR_MAX_FPS;
    set_vts(params);
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetFPS(ms_cus_sensor* handle)
{
    sensor_params* params = (sensor_params*)handle->private_data;
    u32 vts = (params->tVts_reg[0].data << 8) | params->tVts_reg[1].data;

    if (params->fps >= 1000)
        return SENSOR_VTS * SENSOR_MAX_FPS * 1000 / vts;
    return SENSOR_VTS * SENSOR_MAX_FPS / vts;
}

static int pCus_SetFPS(ms_cus_sensor* handle, u32 fps)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    if (fps >= SENSOR_MIN_FPS && fps <= SENSOR_MAX_FPS) {
        params->vts = SENSOR_VTS * SENSOR_MAX_FPS / fps;
    } else if (fps >= SENSOR_MIN_FPS * 1000 && fps <= SENSOR_MAX_FPS * 1000) {
        params->vts = SENSOR_VTS * SENSOR_MAX_FPS * 1000 / fps;
    } else {
        SENSOR_DMSG("[%s] FPS %d out of range.\n", __FUNCTION__, fps);
        return FAIL;
    }

    params->fps = fps;
    set_vts(params);
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetOrien(ms_cus_sensor* handle, CUS_CAMSENSOR_ORIT* orit)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    switch (params->tMirror_reg[0].data) {
        case 0x00:
            *orit = CUS_ORIT_M0F0;
            break;
        case 0x02:
            *orit = CUS_ORIT_M1F0;
            break;
        case 0x04:
            *orit = CUS_ORIT_M0F1;
            break;
        case 0x06:
            *orit = CUS_ORIT_M1F1;
            break;
    }
    return SUCCESS;
}

static int pCus_SetOrien(ms_cus_sensor* handle, CUS_CAMSENSOR_ORIT orit)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    switch (orit) {
        case CUS_ORIT_M0F0:
            params->tMirror_reg[0].data = 0x00;
            break;
        case CUS_ORIT_M1F0:
            params->tMirror_reg[0].data = 0x02;
            break;
        case CUS_ORIT_M0F1:
            params->tMirror_reg[0].data = 0x04;
            break;
        case CUS_ORIT_M1F1:
            params->tMirror_reg[0].data = 0x06;
            break;
        default:
            return FAIL;
    }
    params->orient_dirty = true;
    return SUCCESS;
}

static int pCus_AEStatusNotify(ms_cus_sensor* handle, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    if (status != CUS_FRAME_ACTIVE)
        return SUCCESS;

    if (params->orient_dirty) {
        SensorRegArrayW(params->tMirror_reg, ARRAY_SIZE(mirror_reg));
        params->orient_dirty = false;
    }
    if (params->reg_dirty) {
        SensorReg_Write(0x3208, 0x00);
        SensorReg_Write(0x3504, params->lcg_dirty ? 0x18 : 0x08);
        SensorRegArrayW(params->tExpo_reg, ARRAY_SIZE(expo_reg));
        SensorRegArrayW(params->tGain_reg, ARRAY_SIZE(gain_reg));
        SensorRegArrayW(params->tVts_reg, ARRAY_SIZE(vts_reg));
        SensorReg_Write(0x3208, 0x10);
        if (params->lcg_dirty)
            SensorReg_Write(0x320d, 0x00);
        SensorReg_Write(0x3208, 0xa0);
        if (params->lcg_dirty)
            SensorReg_Write(0x3504, 0x08);
        params->lcg_dirty = false;
        params->reg_dirty = false;
    }
    return SUCCESS;
}

static int pCus_GetAEUSecs(ms_cus_sensor* handle, u32* us)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    *us = params->lines * SENSOR_LINE_NS / 1000;
    return SUCCESS;
}

static int pCus_SetAEUSecs(ms_cus_sensor* handle, u32 us)
{
    sensor_params* params = (sensor_params*)handle->private_data;
    u32 lines = 1000 * us / SENSOR_LINE_NS;

    if (lines < 2)
        lines = 2;
    params->lines = lines;

    lines--;
    params->tExpo_reg[0].data = (lines >> 8) & 0xff;
    params->tExpo_reg[1].data = lines & 0xff;
    set_vts(params);
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetAEGain(ms_cus_sensor* handle, u32* gain)
{
    sensor_params* params = (sensor_params*)handle->private_data;

    *gain = params->gain;
    return SUCCESS;
}

static int pCus_SetAEGain(ms_cus_sensor* handle, u32 gain)
{
    sensor_params* params = (sensor_params*)handle->private_data;
    u32 again, dgain, shift = 0;
    bool lcg;

    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain > SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;
    params->gain = gain;

    lcg = gain < SENSOR_HCG_GAIN;
    if (!lcg)
        gain = (u32)(1024ULL * gain / SENSOR_HCG_GAIN);

    // analog gain in 1/16, with fewer fraction bits the higher it is
    again = gain >> 6;
    if (again > 0xf8)
        again = 0xf8;
    while (again >> shift >= 0x20)
        shift++;
    again = again >> shift << shift;
    dgain = 16 * gain / again;

    params->tGain_reg[0].data = again >> 4;
    params->tGain_reg[1].data = (again & 0x0f) << 4;
    params->tGain_reg[2].data = (dgain >> 10) & 0x0f;
    params->tGain_reg[3].data = (dgain >> 2) & 0xff;
    params->tGain_reg[4].data = (dgain & 0x03) << 6;
    params->tGain_reg[5].data = lcg ? 0x10 : 0x00;
    params->tGain_reg[6].data = lcg ? 0x08 : 0xcb;
    if (lcg != params->lcg) {
        params->lcg = lcg;
        params->lcg_dirty = true;
    }
    params->reg_dirty = true;
    return SUCCESS;
}

static int pCus_GetAEMinMaxUSecs(ms_cus_sensor* handle, u32* min, u32* max)
{
    *min = 30;
    *max = 1000000 / SENSOR_MIN_FPS;
    return SUCCESS;
}

static int pCus_GetAEMinMaxGain(ms_cus_sensor* handle, u32* min, u32* max)
{
    *min = SENSOR_MIN_GAIN;
    *max = SENSOR_MAX_GAIN;
    return SUCCESS;
}

static int pCus_GetShutterInfo(ms_cus_sensor* handle, CUS_SHUTTER_INFO* info)
{
    info->max = 1000000000 / SENSOR_MIN_FPS;
    info->min = SENSOR_LINE_NS * 2 + 999;
    info->step = SENSOR_LINE_NS;
    return SUCCESS;
}

static int pCus_setCaliData_gain_linearity(ms_cus_sensor* handle, CUS_GAIN_GAP_ARRAY* pArray, u32 num)
{
    return SUCCESS;
}

static int pCus_SetAEGain_cal(ms_cus_sensor* handle, u32 gain)
{
    return SUCCESS;
}

static int pCus_SetPatternMode(ms_cus_sensor* handle, u32 mode)
{
    return SUCCESS;
}

#define CMDID_I2C_READ  (0x01)
#define CMDID_I2C_WRITE (0x02)

static int pCus_sensor_CustDefineFunction(ms_cus_sensor* handle, u32 cmd_id, void* param)
{
    I2C_ARRAY* reg = (I2C_ARRAY*)param;

    if (param == NULL || handle == NULL) {
        SENSOR_EMSG("param/handle data NULL \n");
        return FAIL;
    }

    switch (cmd_id) {
        case CMDID_I2C_READ:
            SensorReg_Read(reg->reg, &reg->data);
            break;
        case CMDID_I2C_WRITE:
            SensorReg_Write(reg->reg, reg->data);
            break;
        default:
            SENSOR_EMSG("cmd id %d err \n", cmd_id);
            break;
    }

    return SUCCESS;
}

static int cus_camsensor_release_handle(ms_cus_sensor* handle)
{
    return SUCCESS;
}

static int cus_camsensor_init_handle(ms_cus_sensor* handle)
{
    sensor_params* params;
    cus_camsensor_res* res;

    if (!handle || !handle->private_data) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }
    params = (sensor_params*)handle->private_data;
    memcpy(params->tVts_reg, vts_reg, sizeof(vts_reg));
    memcpy(params->tExpo_reg, expo_reg, sizeof(expo_reg));
    memcpy(params->tGain_reg, gain_reg, sizeof(gain_reg));
    memcpy(params->tMirror_reg, mirror_reg, sizeof(mirror_reg));

    CamOsSnprintf(handle->model_id, sizeof(handle->model_id), "os03a10_MIPI");

    handle->isp_type = ISP_EXT;
    handle->data_mode = CUS_SEN_10TO12_9000;
    handle->orient = CUS_ORIT_M0F0;
    handle->pwdn_POLARITY = CUS_CLK_POL_NEG;
    handle->reset_POLARITY = CUS_CLK_POL_NEG;
    handle->sat_mingain = SENSOR_MIN_GAIN;
    handle->sif_bus = CUS_SENIF_BUS_MIPI;
    handle->data_prec = CUS_DATAPRECISION_10;
    handle->bayer_id = SENSOR_BAYERID;
    handle->RGBIR_id = CUS_RGBIR_NONE;
    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_hsync_mode = PACKET_HEADER_EDGE1;
    handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order = 0;
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.ulcur_res = 0;
    handle->video_res_supported.num_res = 1;
    res = &handle->video_res_supported.res[0];
    res->width = SENSOR_WIDTH;
    res->height = SENSOR_HEIGHT;
    res->max_fps = SENSOR_MAX_FPS;
    res->min_fps = SENSOR_MIN_FPS;
    res->crop_start_x = 0;
    res->crop_start_y = 0;
    res->nOutputWidth = SENSOR_WIDTH;
    res->nOutputHeight = SENSOR_HEIGHT;
    sprintf(res->strResDesc, "%dx%d@%dfps", SENSOR_WIDTH, SENSOR_HEIGHT, SENSOR_MAX_FPS);

    handle->i2c_cfg.mode = I2C_NORMAL_MODE;
    handle->i2c_cfg.fmt = I2C_FMT_A16D8;
    handle->i2c_cfg.address = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed = SENSOR_I2C_SPEED;

    handle->mclk = SENSOR_MCLK;

    handle->ae_gain_delay = 2;
    handle->ae_shutter_delay = 2;
    handle->ae_gain_ctrl_num = 1;
    handle->ae_shutter_ctrl_num = 1;

    handle->pCus_sensor_release = cus_camsensor_release_handle;
    handle->pCus_sensor_init = pCus_init;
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
    handle->pCus_sensor_SetPatternMode = pCus_SetPatternMode;
    handle->pCus_sensor_AEStatusNotify = pCus_AEStatusNotify;
    handle->pCus_sensor_GetAEUSecs = pCus_GetAEUSecs;
    handle->pCus_sensor_SetAEUSecs = pCus_SetAEUSecs;
    handle->pCus_sensor_GetAEGain = pCus_GetAEGain;
    handle->pCus_sensor_SetAEGain = pCus_SetAEGain;
    handle->pCus_sensor_GetAEMinMaxGain = pCus_GetAEMinMaxGain;
    handle->pCus_sensor_GetAEMinMaxUSecs = pCus_GetAEMinMaxUSecs;
    handle->pCus_sensor_GetShutterInfo = pCus_GetShutterInfo;
    handle->pCus_sensor_SetAEGain_cal = pCus_SetAEGain_cal;
    handle->pCus_sensor_setCaliData_gain_linearity = pCus_setCaliData_gain_linearity;
    handle->pCus_sensor_CustDefineFunction = pCus_sensor_CustDefineFunction;

    params->vts = SENSOR_VTS;
    params->fps = SENSOR_MAX_FPS;
    params->lines = 513;
    params->gain = SENSOR_MIN_GAIN;
    params->lcg = false;
    params->lcg_dirty = true;

    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(os03a10, cus_camsensor_init_handle, NULL, NULL, sensor_params);
