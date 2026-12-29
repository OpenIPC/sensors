/*
 * sensor_sc835hai_mipi.c- Sgs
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

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(sc835hai);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_MIPI_LANE_NUM (4)
#define SENSOR_BAYERID       CUS_BAYER_BG
#define SENSOR_MCLK          CUS_CMU_CLK_27MHZ

#define SENSOR_WIDTH   3840
#define SENSOR_HEIGHT  2160
#define SENSOR_MAX_FPS 30
#define SENSOR_MIN_FPS 3
#define SENSOR_VTS     2250 // at SENSOR_MAX_FPS
#define SENSOR_LINE_NS 14815

#define SENSOR_MAX_GAIN (187 * 1024) // x1.5 conversion, x31.5 analog, x3.97 digital
#define SENSOR_MIN_GAIN (1 * 1024)

#define SENSOR_I2C_ADDR  0x60
#define SENSOR_I2C_SPEED 200000

#if defined(SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e)   #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char* sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif

const static I2C_ARRAY Sensor_id_table[] = {
    {0x3107, 0xc1},
    {0x3108, 0x70},
};

const static I2C_ARRAY Sensor_init_table[] = {
    {0x0103, 0x01},
    {0x0100, 0x00},
    {0x36e9, 0x80},
    {0x37f9, 0x80},
    {0x301f, 0x02},
    {0x30b8, 0x44},
    {0x320c, 0x08},
    {0x320d, 0x34},
    {0x320e, 0x08},
    {0x320f, 0xca},
    {0x3301, 0x0a},
    {0x3302, 0x10},
    {0x3303, 0x10},
    {0x3304, 0x68},
    {0x3305, 0x00},
    {0x3306, 0x70},
    {0x3307, 0x08},
    {0x3308, 0x14},
    {0x3309, 0x98},
    {0x330a, 0x00},
    {0x330b, 0xf8},
    {0x330c, 0x10},
    {0x330d, 0x08},
    {0x330e, 0x3c},
    {0x331e, 0x41},
    {0x331f, 0x71},
    {0x3333, 0x10},
    {0x3334, 0x40},
    {0x334c, 0x10},
    {0x335d, 0x60},
    {0x3364, 0x5e},
    {0x3367, 0x04},
    {0x338f, 0x80},
    {0x3390, 0x01},
    {0x3391, 0x03},
    {0x3392, 0x07},
    {0x3393, 0x28},
    {0x3394, 0x4c},
    {0x3395, 0x4c},
    {0x3396, 0x01},
    {0x3397, 0x03},
    {0x3398, 0x07},
    {0x3399, 0x0e},
    {0x339a, 0x12},
    {0x339b, 0x4c},
    {0x339c, 0x4c},
    {0x33ad, 0x24},
    {0x33ae, 0x58},
    {0x33af, 0x88},
    {0x33b2, 0x50},
    {0x33b3, 0x20},
    {0x33f8, 0x00},
    {0x33f9, 0x88},
    {0x33fa, 0x00},
    {0x33fb, 0xa0},
    {0x33fc, 0x43},
    {0x33fd, 0x47},
    {0x349f, 0x03},
    {0x34a6, 0x43},
    {0x34a7, 0x47},
    {0x34a8, 0x20},
    {0x34a9, 0x20},
    {0x34aa, 0x01},
    {0x34ab, 0x10},
    {0x34ac, 0x01},
    {0x34ad, 0x28},
    {0x34f8, 0x43},
    {0x34f9, 0x08},
    {0x3632, 0x64},
    {0x363b, 0x16},
    {0x363c, 0x0e},
    {0x363d, 0x8e},
    {0x363e, 0x6c},
    {0x3654, 0x00},
    {0x3674, 0x94},
    {0x3675, 0x84},
    {0x3676, 0x68},
    {0x367c, 0x41},
    {0x367d, 0x43},
    {0x3690, 0x35},
    {0x3691, 0x35},
    {0x3692, 0x45},
    {0x3693, 0x40},
    {0x3694, 0x41},
    {0x3696, 0x81},
    {0x3697, 0x80},
    {0x3698, 0x80},
    {0x3699, 0x83},
    {0x369a, 0x81},
    {0x369b, 0xff},
    {0x369c, 0xff},
    {0x369d, 0xff},
    {0x36a2, 0x40},
    {0x36a3, 0x41},
    {0x36a4, 0x43},
    {0x36a5, 0x47},
    {0x36a6, 0x4f},
    {0x36a7, 0x4f},
    {0x36a8, 0x4f},
    {0x36d0, 0x15},
    {0x36ea, 0x09},
    {0x36eb, 0x04},
    {0x36ec, 0x43},
    {0x36ed, 0x3a},
    {0x370f, 0x01},
    {0x3724, 0xe5},
    {0x3725, 0xa8},
    {0x3727, 0x14},
    {0x37b0, 0x17},
    {0x37b1, 0x9b},
    {0x37b2, 0xfb},
    {0x37b3, 0x41},
    {0x37b4, 0x43},
    {0x37fa, 0x0e},
    {0x37fb, 0x31},
    {0x37fc, 0x00},
    {0x37fd, 0x06},
    {0x3905, 0x0f},
    {0x391f, 0x41},
    {0x3933, 0x80},
    {0x3934, 0xd3},
    {0x3937, 0x70},
    {0x3939, 0x0f},
    {0x393a, 0xf8},
    {0x3e00, 0x01},
    {0x3e01, 0x17},
    {0x3e02, 0x00},
    {0x3e16, 0x00},
    {0x3e17, 0xbc},
    {0x3e18, 0x00},
    {0x3e19, 0xbc},
    {0x4424, 0x02},
    {0x4509, 0x1a},
    {0x450d, 0x0b},
    {0x4800, 0x24},
    {0x5000, 0x0e},
    {0x575c, 0x10},
    {0x575d, 0x08},
    {0x5780, 0x76},
    {0x5784, 0x10},
    {0x5785, 0x08},
    {0x5787, 0x0a},
    {0x5788, 0x0a},
    {0x5789, 0x08},
    {0x578a, 0x0a},
    {0x578b, 0x0a},
    {0x578c, 0x08},
    {0x578d, 0x41},
    {0x5790, 0x08},
    {0x5791, 0x04},
    {0x5792, 0x04},
    {0x5793, 0x08},
    {0x5794, 0x04},
    {0x5795, 0x04},
    {0x57a8, 0xd2},
    {0x57aa, 0x2a},
    {0x57ab, 0x7f},
    {0x57ac, 0x00},
    {0x57ad, 0x00},
    {0x36e9, 0x24},
    {0x37f9, 0x27},
    {0x0100, 0x01},
    {0xffff, 0x0a},
};

const static I2C_ARRAY mirror_reg[] = {
    {0x3221, 0x00},
};

const static I2C_ARRAY gain_reg[] = {
    {0x3e06, 0x00},
    {0x3e07, 0x80},
    {0x3e08, 0x00},
    {0x3e09, 0x20},
};

const static I2C_ARRAY expo_reg[] = {
    {0x3e00, 0x01},
    {0x3e01, 0x17},
    {0x3e02, 0x00},
};

const static I2C_ARRAY vts_reg[] = {
    {0x320e, 0x08},
    {0x320f, 0xca},
};

typedef struct {
    u32 vts;
    u32 fps;
    u32 lines;
    u32 gain;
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
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_216M);
    sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
    sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);
    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_USLEEP(2000);

    sensor_if->Reset(idx, !handle->reset_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->PowerOff(idx, !handle->pwdn_POLARITY);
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
        case 0x06:
            *orit = CUS_ORIT_M1F0;
            break;
        case 0x60:
            *orit = CUS_ORIT_M0F1;
            break;
        case 0x66:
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
            params->tMirror_reg[0].data = 0x06;
            break;
        case CUS_ORIT_M0F1:
            params->tMirror_reg[0].data = 0x60;
            break;
        case CUS_ORIT_M1F1:
            params->tMirror_reg[0].data = 0x66;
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

    // in half lines
    params->tExpo_reg[0].data = (lines >> 11) & 0x0f;
    params->tExpo_reg[1].data = (lines >> 3) & 0xff;
    params->tExpo_reg[2].data = (lines << 5) & 0xf0;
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
    u32 conversion = 1024, coarse = 1, digital = 1, analog, dfine = 0x80;

    if (gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if (gain > SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;
    params->gain = gain;

    // conversion gain x1.5, coarse gain x1..x16, fine gain in 1/32, digital gain in 1/128
    if (gain >= 1536)
        conversion = 1536;
    while (coarse < 16 && gain >= conversion * coarse * 2)
        coarse *= 2;
    analog = 32 * gain / (conversion * coarse);
    if (analog > 0x3f) {
        analog = 0x3f;
        dfine = 128 * gain / (conversion * coarse * 63 / 32);
        while (dfine >= 0x100) {
            digital *= 2;
            dfine /= 2;
        }
    }

    params->tGain_reg[0].data = digital - 1;
    params->tGain_reg[1].data = dfine & 0xfc;
    params->tGain_reg[2].data = (conversion > 1024 ? 0x80 : 0x00) | (coarse - 1);
    params->tGain_reg[3].data = analog;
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

    CamOsSnprintf(handle->model_id, sizeof(handle->model_id), "sc835hai_MIPI");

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
    params->lines = 2232;
    params->gain = SENSOR_MIN_GAIN;

    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(sc835hai, cus_camsensor_init_handle, NULL, NULL, sensor_params);
