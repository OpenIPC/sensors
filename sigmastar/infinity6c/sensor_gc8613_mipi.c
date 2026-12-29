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

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(gc8613);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_MIPI_LANE_NUM (4)
#define SENSOR_BAYERID       CUS_BAYER_RG
#define SENSOR_MCLK          CUS_CMU_CLK_27MHZ

#define SENSOR_WIDTH   3840
#define SENSOR_HEIGHT  2160
#define SENSOR_MAX_FPS 30
#define SENSOR_MIN_FPS 5
#define SENSOR_VTS     2250 // at SENSOR_MAX_FPS
#define SENSOR_LINE_NS 14810

#define SENSOR_MAX_GAIN (776 * 1024)
#define SENSOR_MIN_GAIN (1 * 1024)

#define SENSOR_I2C_ADDR  0x62
#define SENSOR_I2C_SPEED 200000

#if defined(SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e)   #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char* sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif

const static I2C_ARRAY Sensor_id_table[] = {
    {0x03f0, 0x86},
    {0x03f1, 0x13},
};

const static I2C_ARRAY Sensor_init_table[] = {
    {0x03fe, 0xf0},
    {0x03fe, 0x00},
    {0x03fe, 0x10},
    {0x0a38, 0x01},
    {0x0a20, 0x19},
    {0x061b, 0x17},
    {0x061c, 0x50},
    {0x061d, 0x06},
    {0x061e, 0x78},
    {0x061f, 0x05},
    {0x0a21, 0x10},
    {0x0a31, 0xdf},
    {0x0a34, 0x40},
    {0x0a35, 0x08},
    {0x0a37, 0x46},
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
    {0x0114, 0x03},
    {0x0100, 0x09},
    {0x0004, 0x0f},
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
    {0x024b, 0x02},
    {0x0220, 0x80},
    {0x0058, 0x00},
    {0x0059, 0x04},
};

const static I2C_ARRAY mirror_reg[] = {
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

const static I2C_ARRAY restart_reg[] = {
    {0x05be, 0x01},
    {0x0a70, 0x00},
    {0x0080, 0x02},
    {0x0a67, 0x00},
};

const static I2C_ARRAY gain_reg[] = {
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

static const struct {
    u32 gain;
    u16 regs[8];
} gain_table[] = {
    {1024, {0x00, 0x00, 0x00, 0x07, 0x07, 0x01, 0x00, 0x77}},
    {1171, {0x90, 0x02, 0x00, 0x07, 0x07, 0x01, 0x09, 0x77}},
    {1431, {0x01, 0x00, 0x00, 0x08, 0x08, 0x01, 0x19, 0x77}},
    {1704, {0x91, 0x02, 0x00, 0x08, 0x08, 0x01, 0x2a, 0x77}},
    {2014, {0x02, 0x00, 0x00, 0x09, 0x09, 0x01, 0x3d, 0x77}},
    {2305, {0x00, 0x00, 0x00, 0x07, 0x07, 0x02, 0x10, 0x75}},
    {2717, {0x90, 0x02, 0x00, 0x07, 0x07, 0x02, 0x29, 0x75}},
    {3261, {0x01, 0x00, 0x00, 0x08, 0x08, 0x03, 0x0b, 0x75}},
    {3825, {0x91, 0x02, 0x00, 0x08, 0x08, 0x03, 0x2f, 0x75}},
    {4548, {0x02, 0x00, 0x00, 0x08, 0x08, 0x04, 0x1c, 0x75}},
    {5401, {0x92, 0x02, 0x00, 0x09, 0x09, 0x05, 0x11, 0x75}},
    {6658, {0x03, 0x00, 0x00, 0x0a, 0x0a, 0x06, 0x20, 0x75}},
    {7771, {0x93, 0x02, 0x00, 0x0b, 0x0b, 0x07, 0x25, 0x75}},
    {8686, {0x00, 0x00, 0x01, 0x0c, 0x0c, 0x08, 0x1e, 0x75}},
    {10163, {0x90, 0x02, 0x01, 0x0d, 0x0d, 0x09, 0x3b, 0x75}},
    {12214, {0x01, 0x00, 0x01, 0x0d, 0x0d, 0x0b, 0x3b, 0x75}},
    {14390, {0x91, 0x02, 0x01, 0x0e, 0x0e, 0x0e, 0x03, 0x75}},
    {16979, {0x02, 0x00, 0x01, 0x0f, 0x0f, 0x10, 0x25, 0x75}},
    {20315, {0x92, 0x02, 0x01, 0x10, 0x10, 0x13, 0x35, 0x75}},
    {24329, {0x03, 0x00, 0x01, 0x11, 0x11, 0x17, 0x30, 0x75}},
    {28775, {0x93, 0x02, 0x01, 0x13, 0x13, 0x1c, 0x06, 0x75}},
    {33905, {0x04, 0x00, 0x01, 0x14, 0x14, 0x21, 0x07, 0x75}},
    {40836, {0x94, 0x02, 0x01, 0x15, 0x15, 0x27, 0x38, 0x75}},
    {48525, {0x05, 0x00, 0x01, 0x17, 0x17, 0x2f, 0x18, 0x75}},
    {57490, {0x95, 0x02, 0x01, 0x19, 0x19, 0x38, 0x09, 0x75}},
    {67455, {0x06, 0x00, 0x01, 0x1a, 0x1a, 0x41, 0x37, 0x75}},
};

const static I2C_ARRAY expo_reg[] = {
    {0x0202, 0x06},
    {0x0203, 0x40},
};

const static I2C_ARRAY vts_reg[] = {
    {0x0340, 0x08},
    {0x0341, 0xca},
};

typedef struct {
    u32 vts;
    u32 fps;
    u32 lines;
    u32 gain;
    CUS_CAMSENSOR_ORIT orient;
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
    sensor_if->PowerOff(idx, !handle->pwdn_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->Reset(idx, !handle->reset_POLARITY);
    SENSOR_USLEEP(1000);

    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_USLEEP(5000);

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
        if (regs[i].data != Sensor_id_table[i].data)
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
    ISensorIfAPI* sensor_if = handle->sensor_if_api;
    u32 idx = handle->i2c_bus->nSensorID;
    int i, cnt;

    for (i = 0; i < ARRAY_SIZE(Sensor_init_table); i++) {
        if (Sensor_init_table[i].reg == 0x0100) {
            sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_288M);
            sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
            sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);
            SENSOR_MSLEEP(50);
        }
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

    *orit = params->orient;
    return SUCCESS;
}

static int pCus_SetOrien(ms_cus_sensor* handle, CUS_CAMSENSOR_ORIT orit)
{
    static const u8 orient_reg[] = {0x00, 0x05, 0x02, 0x07}; // in CUS_CAMSENSOR_ORIT order
    sensor_params* params = (sensor_params*)handle->private_data;

    if (orit >= ARRAY_SIZE(orient_reg))
        return FAIL;

    params->orient = orit;
    params->tMirror_reg[0].data = orit >> 1;
    params->tMirror_reg[1].data = orient_reg[orit];
    params->tMirror_reg[7].data = 0x60 | orit;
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
        SENSOR_MSLEEP(20);
        SensorRegArrayW((I2C_ARRAY*)restart_reg, ARRAY_SIZE(restart_reg));
        params->orient_dirty = false;
    }
    if (params->reg_dirty) {
        SensorRegArrayW(params->tExpo_reg, ARRAY_SIZE(expo_reg));
        SensorRegArrayW(params->tGain_reg, ARRAY_SIZE(gain_reg));
        SensorRegArrayW(params->tVts_reg, ARRAY_SIZE(vts_reg));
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

    params->tExpo_reg[0].data = (lines >> 8) & 0x3f;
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
    u32 dgain;
    int i, n = ARRAY_SIZE(gain_table) - 1;

    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain > SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;
    params->gain = gain;

    while (n > 0 && gain < gain_table[n].gain)
        n--;
    dgain = (gain << 6) / gain_table[n].gain;

    params->tGain_reg[1].data = gain_table[n].regs[0];
    params->tGain_reg[2].data = gain_table[n].regs[1];
    for (i = 2; i < ARRAY_SIZE(gain_table[n].regs); i++)
        params->tGain_reg[i + 2].data = gain_table[n].regs[i];
    params->tGain_reg[10].data = dgain >> 6;
    params->tGain_reg[11].data = dgain & 0x3f;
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

    CamOsSnprintf(handle->model_id, sizeof(handle->model_id), "gc8613_MIPI");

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
    params->lines = 1600;
    params->gain = SENSOR_MIN_GAIN;
    params->orient = CUS_ORIT_M0F0;

    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(gc8613, cus_camsensor_init_handle, NULL, NULL, sensor_params);
