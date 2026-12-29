// SPDX-License-Identifier: GPL-2.0
//
// OmniVision OS04L10 MIPI sensor driver for SigmaStar Ifado (SSC373, SSC375).
//
// The sensor is the 4 MP part on the Reolink E1 (IPC_MS4NO24MPW). It answers on
// I2C bus 1 at 8-bit address 0x78 with 8-bit register addresses and a page
// register at 0xfd:
//   page 0: chip ID 0x02..0x05 = 0x53 0x04 0x4c 0x10
//   page 1: exposure 0x03/0x04 (lines), VTS extension 0x05/0x06 over 1468,
//           analog gain 0x24, orientation 0x32/0x5e, stream 0x01
//   page 5: digital gain 0x39 (low) / 0x37 (high)
//
// Register table, gain arithmetic and AE limits come from the vendor
// os04l10_mipi.ko (SigmaStar, 5.10.117) shipped in the stock rootfs.

#include "drv_sensor_common.h"

#define OS04L10_VTS        1468
#define OS04L10_LINE_NS    22707
#define OS04L10_STEP_NS    22707
#define OS04L10_LINE_MIN   4
#define OS04L10_GAIN_MIN   1024
#define OS04L10_GAIN_MAX   507904
#define OS04L10_AGAIN_MAX  15872
#define OS04L10_MCLK       CUS_CMU_CLK_24MHZ

#define OS04L10_REG_PAGE   0xfd
#define OS04L10_PAGE_1     0x01
#define OS04L10_PAGE_5     0x05
#define OS04L10_REG_EXPO_H 0x03
#define OS04L10_REG_EXPO_L 0x04
#define OS04L10_REG_VTS_H  0x05
#define OS04L10_REG_VTS_L  0x06
#define OS04L10_REG_AGAIN  0x24
#define OS04L10_REG_DGAIN_L 0x39
#define OS04L10_REG_DGAIN_H 0x37
#define OS04L10_REG_ORIEN  0x32
#define OS04L10_REG_MIRROR 0x5e

struct os04l10_params
{
    u32                vts;
    u32                fps;
    u32                gain;
    u32                expo;
    u8                 again;
    u8                 dgain_l;
    u8                 dgain_h;
    CUS_CAMSENSOR_ORIT orien;
    bool               orient_dirty;
    bool               reg_dirty;
};

static const I2C_ARRAY os04l10_init_regs[] = {
    {0xfd, 0x00}, {0x36, 0x01}, {0xfd, 0x00}, {0x36, 0x00}, {0xfd, 0x00}, {0x20, 0x00}, {0xffff, 0x05}, {0xfd, 0x00},
    {0x20, 0x01}, {0x38, 0x15}, {0xfd, 0x00}, {0x31, 0x30}, {0x41, 0x14}, {0xfd, 0x05}, {0x2f, 0x02}, {0x37, 0x00},
    {0x39, 0x40}, {0xfd, 0x01}, {0x03, 0x00}, {0x04, 0x02}, {0x24, 0xff}, {0x01, 0x03}, {0x44, 0x81}, {0x47, 0x0c},
    {0x48, 0x0c}, {0xdb, 0x1f}, {0xdc, 0x1a}, {0xdf, 0xb5}, {0xfd, 0x01}, {0x50, 0x01}, {0x51, 0x0a}, {0x52, 0x0c},
    {0x53, 0x0e}, {0x54, 0x01}, {0x55, 0x0e}, {0x57, 0x10}, {0x5c, 0x3a}, {0x5e, 0x11}, {0x76, 0x1b}, {0x7c, 0x0c},
    {0x7d, 0x3a}, {0x7f, 0x1a}, {0x90, 0xa1}, {0x91, 0x0f}, {0x92, 0x21}, {0x93, 0x24}, {0x94, 0x0f}, {0x95, 0x78},
    {0x98, 0xa0}, {0xca, 0x42}, {0xcb, 0x48}, {0xcc, 0x42}, {0xcd, 0x52}, {0xce, 0x40}, {0xcf, 0x46}, {0xd0, 0x40},
    {0xd1, 0x50}, {0xfd, 0x01}, {0x46, 0x77}, {0xdd, 0x00}, {0xde, 0x3f}, {0xfd, 0x03}, {0x2b, 0x45}, {0x00, 0x0f},
    {0x01, 0x01}, {0x02, 0x03}, {0x2a, 0xa2}, {0x29, 0x6f}, {0x1e, 0x11}, {0x1f, 0x11}, {0x1a, 0x15}, {0x1b, 0x2a},
    {0x1c, 0x51}, {0x1d, 0x98}, {0xfd, 0x03}, {0x05, 0x0c}, {0x08, 0x2c}, {0x12, 0xd8}, {0x13, 0x28}, {0x14, 0x03},
    {0x16, 0x0c}, {0x17, 0x0c}, {0x18, 0x0c}, {0x19, 0x0c}, {0x21, 0x86}, {0x22, 0x55}, {0x23, 0x77}, {0x2c, 0x99},
    {0x2d, 0x03}, {0xfd, 0x05}, {0xc0, 0x04}, {0xc1, 0x03}, {0xc2, 0x02}, {0xc3, 0x01}, {0xc4, 0x69}, {0xc5, 0x6b},
    {0xc6, 0x6c}, {0xc7, 0x6a}, {0xf0, 0x40}, {0xf1, 0x40}, {0xf2, 0x40}, {0xf3, 0x40}, {0xf4, 0x00}, {0xf6, 0x00},
    {0xf7, 0xc0}, {0xfc, 0x00}, {0xfe, 0xc0}, {0xff, 0xcc}, {0xfa, 0x5c}, {0xfb, 0x6b}, {0xfd, 0x02}, {0x34, 0x80},
    {0x05, 0x01}, {0x0b, 0x0c}, {0x0c, 0x0f}, {0x5e, 0x22}, {0xa1, 0x04}, {0xa3, 0xa0}, {0xa5, 0x04}, {0xa7, 0x00},
    {0xfd, 0x05}, {0x8e, 0x0a}, {0x8f, 0x00}, {0x90, 0x05}, {0x91, 0xa0}, {0x92, 0x19}, {0x9d, 0x03}, {0x9e, 0x5f},
    {0xa1, 0x03}, {0xb1, 0x01}, {0xae, 0x65}, {0xfd, 0x05}, {0xb1, 0x03}, {0xfd, 0x01}, {0x33, 0x03}, {0x01, 0x02},
};

static const struct
{
    const char *desc;
    u16         width;
    u16         height;
    u16         max_fps;
    u16         min_fps;
    u32         vts;
} os04l10_modes[] = {
    {"2560x1440@30fps", 2560, 1440, 30, 3, OS04L10_VTS},
};

static u32 os04l10_vts_ext(struct os04l10_params *params)
{
    return params->vts - OS04L10_VTS;
}

static int os04l10_get_id(ss_cus_sensor *handle, u32 *id)
{
    I2C_ARRAY regs[] = {{0x02, 0}, {0x03, 0}, {0x04, 0}, {0x05, 0}};
    int       retry;

    *id = 0;
    for (retry = 0; retry < 3; retry++)
    {
        if (SENSOR_REG_WRITE(handle, OS04L10_REG_PAGE, 0x00) == SENSOR_OK
            && SENSOR_REG_ARRAY_READ(handle, regs) == SENSOR_OK)
        {
            if (regs[0].data != 0x53 || regs[1].data != 0x04 || regs[2].data != 0x4c || regs[3].data != 0x10)
            {
                return SENSOR_FAIL;
            }
            *id = (u32)regs[0].data << 24 | (u32)regs[1].data << 16 | (u32)regs[2].data << 8 | regs[3].data;
            return SENSOR_OK;
        }
        CamOsMsSleep(1);
    }

    return SENSOR_FAIL;
}

static int os04l10_write_orien(ss_cus_sensor *handle, struct os04l10_params *params)
{
    if (SENSOR_REG_WRITE(handle, OS04L10_REG_PAGE, OS04L10_PAGE_1) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_ORIEN, (u8)params->orien) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_MIRROR, params->orien == CUS_ORIT_M0F0 ? 0x22 : 0x32) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }
    params->orient_dirty = false;

    return SENSOR_OK;
}

static int os04l10_set_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orien)
{
    struct os04l10_params *params = handle->private_data;

    if (orien <= CUS_ORIT_M1F1)
    {
        params->orien        = orien;
        params->orient_dirty = true;
    }

    return SENSOR_OK;
}

static int os04l10_get_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orien)
{
    struct os04l10_params *params = handle->private_data;

    *orien = params->orien;

    return SENSOR_OK;
}

static int os04l10_init(ss_cus_sensor *handle)
{
    struct os04l10_params *params = handle->private_data;

    if (sensor_write_table(handle, os04l10_init_regs, ARRAY_SIZE(os04l10_init_regs)) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }
    if (os04l10_write_orien(handle, params) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int os04l10_set_res(ss_cus_sensor *handle, u32 idx)
{
    struct os04l10_params *params = handle->private_data;

    if (idx >= ARRAY_SIZE(os04l10_modes))
    {
        return SENSOR_FAIL;
    }

    handle->video_res_supported.ulcur_res = idx;
    handle->pCus_sensor_init              = os04l10_init;
    params->vts                           = os04l10_modes[idx].vts;
    params->fps                           = os04l10_modes[idx].max_fps;

    return SENSOR_OK;
}

static int os04l10_get_fps(ss_cus_sensor *handle)
{
    struct os04l10_params *params = handle->private_data;
    u32                    vts    = OS04L10_VTS + os04l10_vts_ext(params);
    u32                    unit   = params->fps >= 1000 ? 1000 : 1;

    return OS04L10_VTS * os04l10_modes[0].max_fps * unit / vts;
}

static int os04l10_set_fps(ss_cus_sensor *handle, u32 fps)
{
    struct os04l10_params *params = handle->private_data;
    u32                    vts;
    cus_camsensor_res     *res    = &handle->video_res_supported.res[handle->video_res_supported.ulcur_res];

    if (fps >= res->u16min_fps && fps <= res->u16max_fps)
    {
        vts = OS04L10_VTS * res->u16max_fps / fps;
    }
    else if (fps >= res->u16min_fps * 1000 && fps <= res->u16max_fps * 1000)
    {
        vts = OS04L10_VTS * res->u16max_fps * 1000 / fps;
    }
    else
    {
        return SENSOR_FAIL;
    }

    params->vts = max_t(u32, vts, 1008);
    params->fps = fps;
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int os04l10_get_us(ss_cus_sensor *handle, u32 *us)
{
    struct os04l10_params *params = handle->private_data;

    *us = params->expo * OS04L10_LINE_NS / 1000;

    return SENSOR_OK;
}

static int os04l10_set_us(ss_cus_sensor *handle, u32 us)
{
    struct os04l10_params *params = handle->private_data;
    u32                    line   = us * 1000 / OS04L10_LINE_NS;

    if (line < OS04L10_LINE_MIN)
    {
        line = OS04L10_LINE_MIN;
    }
    if (line > params->vts - 9)
    {
        params->vts = line + 9;
    }
    if (line != params->expo)
    {
        params->expo      = line;
        params->reg_dirty = true;
    }

    return SENSOR_OK;
}

static int os04l10_get_gain(ss_cus_sensor *handle, u32 *gain)
{
    struct os04l10_params *params = handle->private_data;

    *gain = params->gain;

    return SENSOR_OK;
}

static int os04l10_set_gain(ss_cus_sensor *handle, u32 gain)
{
    struct os04l10_params *params = handle->private_data;
    u32                    again, dgain;

    gain  = clamp_t(u32, gain, OS04L10_GAIN_MIN, OS04L10_GAIN_MAX);
    again = min_t(u32, gain, OS04L10_AGAIN_MAX) >> 6;
    dgain = gain <= OS04L10_AGAIN_MAX ? 64 : gain * 64 / OS04L10_AGAIN_MAX;

    if (params->gain != gain || params->again != again || params->dgain_l != (dgain & 0xff)
        || params->dgain_h != ((dgain >> 8) & 0xff))
    {
        params->gain      = gain;
        params->again     = again;
        params->dgain_l   = dgain & 0xff;
        params->dgain_h   = (dgain >> 8) & 0xff;
        params->reg_dirty = true;
    }

    return SENSOR_OK;
}

static int os04l10_ae_status_notify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    struct os04l10_params *params = handle->private_data;

    if (status == CUS_FRAME_INACTIVE)
    {
        if (params->orient_dirty)
        {
            return os04l10_write_orien(handle, params);
        }
        return SENSOR_OK;
    }

    if (status != CUS_FRAME_ACTIVE || !params->reg_dirty)
    {
        return SENSOR_OK;
    }

    if (SENSOR_REG_WRITE(handle, OS04L10_REG_PAGE, OS04L10_PAGE_1) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_EXPO_H, (params->expo >> 8) & 0xff) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_EXPO_L, params->expo & 0xff) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_VTS_H, (os04l10_vts_ext(params) >> 8) & 0xff) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_VTS_L, os04l10_vts_ext(params) & 0xff) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_AGAIN, params->again) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_PAGE, OS04L10_PAGE_5) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_DGAIN_L, params->dgain_l) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, OS04L10_REG_DGAIN_H, params->dgain_h) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }
    params->reg_dirty = false;

    return SENSOR_OK;
}

static int os04l10_get_ae_info(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    const CUS_SENSOR_AE_INFO_t *cfg = &handle->sensor_ae_info_cfg;

    info->u8AEGainDelay      = cfg->u8AEGainDelay;
    info->u8AEShutterDelay   = cfg->u8AEShutterDelay;
    info->u8AEGainCtrlNum    = cfg->u8AEGainCtrlNum;
    info->u8AEShutterCtrlNum = cfg->u8AEShutterCtrlNum;
    info->u32AEGain_min      = cfg->u32AEGain_min;
    info->u32AEGain_max      = cfg->u32AEGain_max;
    info->u32AEShutter_min   = cfg->u32AEShutter_min;
    info->u32AEShutter_step  = cfg->u32AEShutter_step;
    info->u32AEShutter_max   = cfg->u32AEShutter_max;

    return SENSOR_OK;
}

static int os04l10_power_on(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif   = handle->sensor_if_api;
    u8            lanes = handle->interface_attr.attr_mipi.mipi_lane_num;

    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);
    sif->PowerOff(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);

    sif->SetIOPad(idx, handle->sif_bus, lanes);
    sif->MCLK(idx, 1, sensor_mclk(handle));
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_216M);
    sif->SetCSI_Lane(idx, lanes, 1);
    sif->SetCSI_LongPacketType(idx, 0, 0x3c00, 0);
    CamOsUsSleep(5000);

    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);
    sif->PowerOff(idx, CUS_CLK_POL_NEG);
    CamOsUsSleep(5000);
    sif->Reset(idx, CUS_CLK_POL_NEG);
    CamOsUsSleep(5000);

    return SENSOR_OK;
}

static int os04l10_power_off(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif = handle->sensor_if_api;

    sif->PowerOff(idx, CUS_CLK_POL_POS);
    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    sif->MCLK(idx, 0, sensor_mclk(handle));

    return SENSOR_OK;
}

static int os04l10_set_pattern_mode(ss_cus_sensor *handle, u32 mode)
{
    return SENSOR_OK;
}

static int os04l10_release(ss_cus_sensor *handle)
{
    return SENSOR_OK;
}

static int os04l10_init_handle(ss_cus_sensor *handle)
{
    struct os04l10_params *params;
    u32                    i;

    if (!handle || !handle->private_data)
    {
        return SENSOR_FAIL;
    }

    params = handle->private_data;
    memset(params, 0, sizeof(*params));

    strscpy(handle->strSensorStreamName, "OS04L10_MIPI", sizeof(handle->strSensorStreamName));
    handle->i2c_cfg.mode    = I2C_NORMAL_MODE;
    handle->i2c_cfg.fmt     = I2C_FMT_A8D8;
    handle->i2c_cfg.speed   = 240000;
    handle->i2c_cfg.address = 0x78;
    handle->sif_bus         = CUS_SENIF_BUS_MIPI;
    handle->bayer_id        = CUS_BAYER_BG;
    handle->RGBIR_id        = CUS_RGBIR_NONE;
    handle->data_prec       = CUS_DATAPRECISION_10;
    handle->mclk            = OS04L10_MCLK;

    handle->interface_attr.attr_mipi.mipi_lane_num                = 2;
    handle->interface_attr.attr_mipi.mipi_data_format             = SENSOR_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order               = 0;
    handle->interface_attr.attr_mipi.mipi_hdr_mode                = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.num_res   = ARRAY_SIZE(os04l10_modes);
    handle->video_res_supported.ulcur_res = 0;
    for (i = 0; i < ARRAY_SIZE(os04l10_modes); i++)
    {
        cus_camsensor_res *res = &handle->video_res_supported.res[i];

        res->u16width        = os04l10_modes[i].width;
        res->u16height       = os04l10_modes[i].height;
        res->u16max_fps      = os04l10_modes[i].max_fps;
        res->u16min_fps      = os04l10_modes[i].min_fps;
        res->u16OutputWidth  = os04l10_modes[i].width;
        res->u16OutputHeight = os04l10_modes[i].height;
        strscpy(res->strResDesc, os04l10_modes[i].desc, sizeof(res->strResDesc));
    }

    params->vts    = os04l10_modes[0].vts;
    params->fps    = os04l10_modes[0].max_fps;
    params->gain   = OS04L10_GAIN_MIN;
    params->again  = OS04L10_GAIN_MIN >> 6;
    params->dgain_l = 0x40;
    params->dgain_h = 0x00;
    params->expo   = 2;
    params->orien  = CUS_ORIT_M0F0;

    handle->sensor_ae_info_cfg.u8AEGainDelay      = 2;
    handle->sensor_ae_info_cfg.u8AEShutterDelay   = 2;
    handle->sensor_ae_info_cfg.u8AEGainCtrlNum    = 1;
    handle->sensor_ae_info_cfg.u8AEShutterCtrlNum = 1;
    handle->sensor_ae_info_cfg.u32AEGain_min      = OS04L10_GAIN_MIN;
    handle->sensor_ae_info_cfg.u32AEGain_max      = OS04L10_GAIN_MAX;
    handle->sensor_ae_info_cfg.u32AEShutter_min   = OS04L10_LINE_MIN * OS04L10_LINE_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_step  = OS04L10_STEP_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_max   = 1000000000 / os04l10_modes[0].min_fps;

    handle->pCus_sensor_init           = os04l10_init;
    handle->pCus_sensor_release        = os04l10_release;
    handle->pCus_sensor_poweron        = os04l10_power_on;
    handle->pCus_sensor_poweroff       = os04l10_power_off;
    handle->pCus_sensor_GetSensorID    = os04l10_get_id;
    handle->pCus_sensor_SetPatternMode = os04l10_set_pattern_mode;
    handle->pCus_sensor_SetVideoRes    = os04l10_set_res;
    handle->pCus_sensor_GetOrien       = os04l10_get_orien;
    handle->pCus_sensor_SetOrien       = os04l10_set_orien;
    handle->pCus_sensor_AEStatusNotify = os04l10_ae_status_notify;
    handle->pCus_sensor_GetFPS         = os04l10_get_fps;
    handle->pCus_sensor_SetFPS         = os04l10_set_fps;
    handle->pCus_sensor_GetAEUSecs     = os04l10_get_us;
    handle->pCus_sensor_SetAEUSecs     = os04l10_set_us;
    handle->pCus_sensor_GetAEGain      = os04l10_get_gain;
    handle->pCus_sensor_SetAEGain      = os04l10_set_gain;
    handle->pCus_sensor_GetAEInfo      = os04l10_get_ae_info;

    return SENSOR_OK;
}

SENSOR_DRV_MODULE("os04l10", "Sensor_os04l10", os04l10_init_handle, struct os04l10_params);
