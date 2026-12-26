#ifndef _SENSOR_SC_COMMON_H_
#define _SENSOR_SC_COMMON_H_

#include "drv_sensor_common.h"

#define SC_REG_MIRROR   0x3221
#define SC_REG_VTS_H    0x320e
#define SC_REG_VTS_L    0x320f
#define SC_REG_EXPO_H   0x3e00
#define SC_REG_EXPO_M   0x3e01
#define SC_REG_EXPO_L   0x3e02
#define SC_REG_DGAIN    0x3e06
#define SC_REG_DGAIN_FN 0x3e07
#define SC_REG_AGAIN    0x3e09

#define SC_MIRROR 0x06
#define SC_FLIP   0x60

struct sc_params
{
    u32                vts;
    u32                fps;
    u32                gain;
    I2C_ARRAY          vts_reg[2];
    I2C_ARRAY          gain_reg[3];
    I2C_ARRAY          expo_reg[3];
    I2C_ARRAY          mirror_reg[1];
    bool               orient_dirty;
    bool               reg_dirty;
    CUS_CAMSENSOR_ORIT orien;
};

struct sc_mode
{
    const char      *desc;
    u16              width;
    u16              height;
    u16              max_fps;
    u16              min_fps;
    u32              vts;
    u32              line_ns;
    const I2C_ARRAY *init;
    u32              init_num;
};

static inline cus_camsensor_res *sc_cur_res(ss_cus_sensor *handle)
{
    return &handle->video_res_supported.res[handle->video_res_supported.ulcur_res];
}

static inline u32 sc_limit_us(ss_cus_sensor *handle, u32 us)
{
    return min_t(u32, us, 1000000 / sc_cur_res(handle)->u16min_fps);
}

static inline void sc_put_vts(struct sc_params *params, u32 vts)
{
    params->vts_reg[0].data = (vts >> 8) & 0xff;
    params->vts_reg[1].data = vts & 0xff;
}

static inline void sc_put_expo(struct sc_params *params, u32 line)
{
    params->expo_reg[0].data = (line >> 12) & 0x0f;
    params->expo_reg[1].data = (line >> 4) & 0xff;
    params->expo_reg[2].data = (line << 4) & 0xf0;
}

static inline u32 sc_vts_for_line(struct sc_params *params, u32 line, u32 spare)
{
    return line > params->vts - spare ? line + spare : params->vts;
}

static inline void sc_put_gain(struct sc_params *params, u16 again, u16 dgain, u16 fine)
{
    params->gain_reg[0].data = dgain;
    params->gain_reg[1].data = fine;
    params->gain_reg[2].data = again;
}

static int sc_set_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orien)
{
    static const u8   value[] = {0, SC_MIRROR, SC_FLIP, SC_MIRROR | SC_FLIP};
    struct sc_params *params  = handle->private_data;

    if (orien <= CUS_ORIT_M1F1)
    {
        params->orien              = orien;
        params->mirror_reg[0].data = value[orien];
        params->orient_dirty       = true;
    }

    return SENSOR_OK;
}

static int sc_get_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orien)
{
    struct sc_params *params = handle->private_data;
    u16               value  = params->mirror_reg[0].data;

    *orien = (value & SC_MIRROR ? CUS_ORIT_M1F0 : 0) | (value & SC_FLIP ? CUS_ORIT_M0F1 : 0);

    return SENSOR_OK;
}

static inline int sc_vts_for_fps(ss_cus_sensor *handle, u32 max_fps_vts, u32 fps, u32 *vts)
{
    cus_camsensor_res *res = sc_cur_res(handle);

    if (fps >= res->u16min_fps && fps <= res->u16max_fps)
    {
        *vts = max_fps_vts * res->u16max_fps / fps;
    }
    else if (fps >= res->u16min_fps * 1000 && fps <= res->u16max_fps * 1000)
    {
        *vts = max_fps_vts * res->u16max_fps * 1000 / fps;
    }
    else
    {
        return SENSOR_FAIL;
    }

    return SENSOR_OK;
}

static inline int sc_fps_from_vts(ss_cus_sensor *handle, u32 max_fps_vts)
{
    struct sc_params *params = handle->private_data;
    u32               vts    = params->vts_reg[0].data << 8 | params->vts_reg[1].data;
    u32               unit   = params->fps >= 1000 ? 1000 : 1;

    return max_fps_vts * sc_cur_res(handle)->u16max_fps * unit / vts;
}

static int sc_ae_status_notify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    struct sc_params *params = handle->private_data;

    if (status != CUS_FRAME_ACTIVE)
    {
        return SENSOR_OK;
    }

    if (params->orient_dirty)
    {
        if (SENSOR_REG_ARRAY_WRITE(handle, params->mirror_reg) != SENSOR_OK)
        {
            return SENSOR_FAIL;
        }
        params->orient_dirty = false;
    }

    if (params->reg_dirty)
    {
        if (SENSOR_REG_ARRAY_WRITE(handle, params->expo_reg) != SENSOR_OK
            || SENSOR_REG_ARRAY_WRITE(handle, params->gain_reg) != SENSOR_OK
            || SENSOR_REG_ARRAY_WRITE(handle, params->vts_reg) != SENSOR_OK)
        {
            return SENSOR_FAIL;
        }
        params->reg_dirty = false;
    }

    return SENSOR_OK;
}

static inline u32 sc_expo_lines(struct sc_params *params)
{
    return (params->expo_reg[0].data & 0x0f) << 12 | (params->expo_reg[1].data & 0xff) << 4
           | (params->expo_reg[2].data & 0xf0) >> 4;
}

static int sc_get_gain(ss_cus_sensor *handle, u32 *gain)
{
    struct sc_params *params = handle->private_data;

    *gain = params->gain;

    return SENSOR_OK;
}

static int sc_set_pattern_mode(ss_cus_sensor *handle, u32 mode)
{
    return SENSOR_OK;
}

static inline void sc_init_handle(ss_cus_sensor *handle, const struct sc_mode *modes, u32 num)
{
    static const struct
    {
        I2C_ARRAY vts[2], gain[3], expo[3], mirror[1];
    } regs = {
        {{SC_REG_VTS_H, 0}, {SC_REG_VTS_L, 0}},
        {{SC_REG_DGAIN, 0x00}, {SC_REG_DGAIN_FN, 0x80}, {SC_REG_AGAIN, 0x00}},
        {{SC_REG_EXPO_H, 0}, {SC_REG_EXPO_M, 0}, {SC_REG_EXPO_L, 0}},
        {{SC_REG_MIRROR, 0x00}},
    };
    struct sc_params  *params = handle->private_data;
    cus_camsensor_res *res    = handle->video_res_supported.res;
    u32                i;

    memcpy(params->vts_reg, regs.vts, sizeof(regs.vts));
    memcpy(params->gain_reg, regs.gain, sizeof(regs.gain));
    memcpy(params->expo_reg, regs.expo, sizeof(regs.expo));
    memcpy(params->mirror_reg, regs.mirror, sizeof(regs.mirror));

    handle->sif_bus     = CUS_SENIF_BUS_MIPI;
    handle->data_prec   = CUS_DATAPRECISION_10;
    handle->bayer_id    = CUS_BAYER_BG;
    handle->RGBIR_id    = CUS_RGBIR_NONE;

    handle->interface_attr.attr_mipi.mipi_lane_num                = 2;
    handle->interface_attr.attr_mipi.mipi_data_format             = SENSOR_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order               = 0;
    handle->interface_attr.attr_mipi.mipi_hdr_mode                = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.num_res   = num;
    handle->video_res_supported.ulcur_res = 0;
    for (i = 0; i < num; i++, res++)
    {
        res->u16width        = modes[i].width;
        res->u16height       = modes[i].height;
        res->u16max_fps      = modes[i].max_fps;
        res->u16min_fps      = modes[i].min_fps;
        res->u16crop_start_x = 0;
        res->u16crop_start_y = 0;
        res->u16OutputWidth  = modes[i].width;
        res->u16OutputHeight = modes[i].height;
        strscpy(res->strResDesc, modes[i].desc, sizeof(res->strResDesc));
    }

    handle->i2c_cfg.mode    = I2C_NORMAL_MODE;
    handle->i2c_cfg.fmt     = I2C_FMT_A16D8;
    handle->i2c_cfg.address = 0x60;
    handle->i2c_cfg.speed   = 200000;
    handle->mclk            = CUS_CMU_CLK_27MHZ;

    handle->sensor_ae_info_cfg.u8AEGainDelay      = 2;
    handle->sensor_ae_info_cfg.u8AEShutterDelay   = 2;
    handle->sensor_ae_info_cfg.u8AEGainCtrlNum    = 1;
    handle->sensor_ae_info_cfg.u8AEShutterCtrlNum = 1;

    handle->pCus_sensor_GetVideoResNum = sensor_get_res_num;
    handle->pCus_sensor_GetVideoRes    = sensor_get_res;
    handle->pCus_sensor_GetCurVideoRes = sensor_get_cur_res;
    handle->pCus_sensor_GetOrien       = sc_get_orien;
    handle->pCus_sensor_SetOrien       = sc_set_orien;
    handle->pCus_sensor_SetPatternMode = sc_set_pattern_mode;
    handle->pCus_sensor_AEStatusNotify = sc_ae_status_notify;
    handle->pCus_sensor_GetAEGain      = sc_get_gain;

    params->fps          = modes[0].max_fps;
    params->vts          = modes[0].vts;
    params->reg_dirty    = false;
    params->orient_dirty = false;
}

#endif
