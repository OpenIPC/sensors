#include "sensor_sc_common.h"

#define SC431HAI_VTS       1500
#define SC431HAI_LINE_NS   22222
#define SC431HAI_HALF_MIN  4
#define SC431HAI_SPARE     11
#define SC431HAI_GAIN_MIN  1024
#define SC431HAI_GAIN_MAX  (764 * 1024)
#define SC431HAI_HCG_MILLI 1540

#define SC431HAI_REG_AGAIN   0x3e08
#define SC431HAI_REG_GUST    0x3337
#define SC431HAI_REG_PATTERN 0x4501
#define SC431HAI_REG_DPC     0x5799

struct sc431hai_params
{
    struct sc_params sc;
    I2C_ARRAY        gain_reg[4];
    I2C_ARRAY        dpc_reg[1];
    bool             dpc_dirty;
};

static const I2C_ARRAY sc431hai_init_regs[] = {
    {0x0100, 0x00}, {0x36e9, 0x80}, {0x37f9, 0x80}, {0x3018, 0x3a}, {0x3019, 0x0c}, {0x301f, 0x05},
    {0x3058, 0x21}, {0x3059, 0x53}, {0x305a, 0x40}, {0x3250, 0x00}, {0x3301, 0x0c}, {0x3304, 0x50},
    {0x3305, 0x00}, {0x3306, 0x50}, {0x3307, 0x04}, {0x3308, 0x0a}, {0x3309, 0x60}, {0x330b, 0xc8},
    {0x330d, 0x08}, {0x330e, 0x38}, {0x331e, 0x41}, {0x331f, 0x51}, {0x3333, 0x10}, {0x3334, 0x40},
    {0x3364, 0x5e}, {0x338e, 0xe2}, {0x338f, 0x80}, {0x3390, 0x08}, {0x3391, 0x18}, {0x3392, 0xb8},
    {0x3393, 0x12}, {0x3394, 0x14}, {0x3395, 0x10}, {0x3396, 0x88}, {0x3397, 0x98}, {0x3398, 0xb8},
    {0x3399, 0x10}, {0x339a, 0x16}, {0x339b, 0x1c}, {0x339c, 0x40}, {0x33ac, 0x0a}, {0x33ad, 0x10},
    {0x33ae, 0x4f}, {0x33af, 0x5e}, {0x33b2, 0x50}, {0x33b3, 0x10}, {0x33f8, 0x00}, {0x33f9, 0x50},
    {0x33fa, 0x00}, {0x33fb, 0x50}, {0x33fc, 0x48}, {0x33fd, 0x78}, {0x349f, 0x03}, {0x34a6, 0x40},
    {0x34a7, 0x58}, {0x34a8, 0x10}, {0x34a9, 0x10}, {0x34f8, 0x78}, {0x34f9, 0x10}, {0x3633, 0x44},
    {0x363b, 0x8f}, {0x363c, 0x02}, {0x3641, 0x08}, {0x3650, 0x32}, {0x3651, 0x9e}, {0x3654, 0x20},
    {0x3674, 0xc2}, {0x3675, 0xb4}, {0x3676, 0x88}, {0x367c, 0x88}, {0x367d, 0xb8}, {0x3690, 0x34},
    {0x3691, 0x44}, {0x3692, 0x54}, {0x3693, 0x88}, {0x3694, 0x98}, {0x3696, 0x80}, {0x3697, 0x83},
    {0x3698, 0x81}, {0x3699, 0x81}, {0x369a, 0x84}, {0x369b, 0x82}, {0x36a2, 0x80}, {0x36a3, 0x88},
    {0x36a4, 0xf8}, {0x36a5, 0xb8}, {0x36a6, 0x98}, {0x36d0, 0x15}, {0x36ec, 0x55}, {0x36ed, 0x18},
    {0x370f, 0x01}, {0x3722, 0x03}, {0x3724, 0x92}, {0x3727, 0x14}, {0x37b0, 0x17}, {0x37b1, 0x9b},
    {0x37b2, 0x9b}, {0x37b3, 0x88}, {0x37b4, 0xb8}, {0x37fa, 0x23}, {0x37fb, 0x54}, {0x37fc, 0x21},
    {0x391f, 0x41}, {0x3926, 0xe0}, {0x3933, 0x80}, {0x3934, 0xf8}, {0x3935, 0x00}, {0x3936, 0x45},
    {0x3937, 0x66}, {0x3938, 0x66}, {0x3939, 0x00}, {0x393a, 0x03}, {0x393b, 0x00}, {0x393c, 0x00},
    {0x393d, 0x02}, {0x393e, 0x80}, {0x3e00, 0x00}, {0x3e01, 0xba}, {0x3e02, 0xd0}, {0x3e16, 0x00},
    {0x3e17, 0xc5}, {0x3e18, 0x00}, {0x3e19, 0xc5}, {0x4509, 0x20}, {0x450d, 0x0b}, {0x4819, 0x08},
    {0x481b, 0x05}, {0x481d, 0x11}, {0x481f, 0x04}, {0x4821, 0x09}, {0x4823, 0x04}, {0x4825, 0x04},
    {0x4827, 0x04}, {0x4829, 0x07}, {0x5780, 0x76}, {0x5784, 0x0a}, {0x5785, 0x04}, {0x5787, 0x0a},
    {0x5788, 0x0a}, {0x5789, 0x08}, {0x578a, 0x0a}, {0x578b, 0x0a}, {0x578c, 0x08}, {0x578d, 0x40},
    {0x5790, 0x08}, {0x5791, 0x04}, {0x5792, 0x04}, {0x5793, 0x08}, {0x5794, 0x04}, {0x5795, 0x04},
    {0x57ac, 0x00}, {0x57ad, 0x00}, {0x36e9, 0x44}, {0x37f9, 0x44}, {0x0100, 0x01}, {SENSOR_REG_DELAY, 10},
};

static const struct sc_mode sc431hai_modes[] = {
    {"2560x1440@30fps", 2560, 1440, 30, 3, SC431HAI_VTS, SC431HAI_LINE_NS, sc431hai_init_regs,
     ARRAY_SIZE(sc431hai_init_regs)},
};

static int sc431hai_power_on(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif   = handle->sensor_if_api;
    u8            lanes = handle->interface_attr.attr_mipi.mipi_lane_num;

    sif->PowerOff(idx, CUS_CLK_POL_POS);
    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);

    sif->SetIOPad(idx, handle->sif_bus, lanes);
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_216M);
    sif->SetCSI_Lane(idx, lanes, 1);
    sif->SetCSI_LongPacketType(idx, 0, 0x1c00, 0);
    sif->MCLK(idx, 1, sensor_mclk(handle));
    CamOsUsSleep(2000);

    sif->Reset(idx, CUS_CLK_POL_NEG);
    CamOsUsSleep(1000);
    sif->PowerOff(idx, CUS_CLK_POL_NEG);
    CamOsUsSleep(2000);

    return SENSOR_OK;
}

static int sc431hai_power_off(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif = handle->sensor_if_api;

    sif->PowerOff(idx, CUS_CLK_POL_POS);
    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    sif->MCLK(idx, 0, sensor_mclk(handle));

    return SENSOR_OK;
}

static int sc431hai_get_id(ss_cus_sensor *handle, u32 *id)
{
    I2C_ARRAY regs[] = {{0x3107, 0}, {0x3108, 0}};
    int       retry;

    *id = 0;
    for (retry = 0; retry < 3; retry++)
    {
        if (SENSOR_REG_ARRAY_READ(handle, regs) == SENSOR_OK)
        {
            if (regs[0].data != 0xcd)
            {
                break;
            }

            *id = 0xcd << 8;
            if (regs[1].data != 0x6b)
            {
                break;
            }

            *id |= 0x6b;
            return SENSOR_OK;
        }
        CamOsUsSleep(1000);
    }

    return SENSOR_FAIL;
}

static u32 sc431hai_vts(struct sc_params *params)
{
    u32 half = sc_expo_lines(params);

    return half > params->vts * 2 - SC431HAI_SPARE ? (half + SC431HAI_SPARE + 1) / 2 : params->vts;
}

static int sc431hai_init(ss_cus_sensor *handle)
{
    struct sc431hai_params *params = handle->private_data;

    if (sensor_write_table(handle, sc431hai_init_regs, ARRAY_SIZE(sc431hai_init_regs)) != SENSOR_OK
        || SENSOR_REG_ARRAY_WRITE(handle, params->sc.mirror_reg) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    sc_put_vts(&params->sc, sc431hai_vts(&params->sc));
    params->sc.reg_dirty = true;
    params->dpc_dirty |= params->dpc_reg[0].data != 0;

    return SENSOR_OK;
}

static int sc431hai_set_res(ss_cus_sensor *handle, u32 idx)
{
    struct sc431hai_params *params = handle->private_data;

    if (idx >= handle->video_res_supported.num_res)
    {
        return SENSOR_FAIL;
    }

    handle->video_res_supported.ulcur_res = idx;
    handle->pCus_sensor_init              = sc431hai_init;
    params->sc.vts                        = sc431hai_modes[idx].vts;
    params->sc.fps                        = sc431hai_modes[idx].max_fps;

    return SENSOR_OK;
}

static int sc431hai_get_fps(ss_cus_sensor *handle)
{
    return sc_fps_from_vts(handle, SC431HAI_VTS);
}

static int sc431hai_set_fps(ss_cus_sensor *handle, u32 fps)
{
    struct sc431hai_params *params = handle->private_data;

    if (sc_vts_for_fps(handle, SC431HAI_VTS, fps, &params->sc.vts) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    params->sc.fps = fps;
    sc_put_vts(&params->sc, sc431hai_vts(&params->sc));
    params->sc.reg_dirty = true;

    return SENSOR_OK;
}

static int sc431hai_get_us(ss_cus_sensor *handle, u32 *us)
{
    *us = sc_expo_lines(handle->private_data) * SC431HAI_LINE_NS / 2000;

    return SENSOR_OK;
}

static int sc431hai_set_us(ss_cus_sensor *handle, u32 us)
{
    struct sc431hai_params *params = handle->private_data;
    u32                     half   = max_t(u32, sc_limit_us(handle, us) * 2000 / SC431HAI_LINE_NS, SC431HAI_HALF_MIN);

    if (half != sc_expo_lines(&params->sc))
    {
        params->sc.reg_dirty = true;
    }

    sc_put_expo(&params->sc, half);
    sc_put_vts(&params->sc, sc431hai_vts(&params->sc));

    return SENSOR_OK;
}

static void sc431hai_set_dpc(struct sc431hai_params *params, u32 gain)
{
    u16 value = params->dpc_reg[0].data;

    if (gain >= 30 * 1024)
    {
        value = 0x07;
    }
    else if (gain <= 20 * 1024)
    {
        value = 0x00;
    }

    if (value != params->dpc_reg[0].data)
    {
        params->dpc_reg[0].data = value;
        params->dpc_dirty       = true;
    }
}

static int sc431hai_set_gain(ss_cus_sensor *handle, u32 gain)
{
    static const struct
    {
        u32 max;
        u8  again, dgain, shift;
    } steps[] = {
        {3153, 0x80, 0x00, 0},  {6307, 0x81, 0x00, 1},   {12615, 0x83, 0x00, 2},
        {25231, 0x87, 0x00, 3}, {49674, 0x8f, 0x00, 4},  {99349, 0x8f, 0x00, 4},
        {198699, 0x8f, 0x01, 5}, {397399, 0x8f, 0x03, 6}, {SC431HAI_GAIN_MAX, 0x8f, 0x07, 7},
    };
    struct sc431hai_params *params = handle->private_data;
    I2C_ARRAY               old[4];
    u16                     again = 0x00, dgain = 0x00, dgain_fine = 0x80, again_fine;
    u32                     step;

    memcpy(old, params->gain_reg, sizeof(old));
    gain = clamp_t(u32, gain, SC431HAI_GAIN_MIN, SC431HAI_GAIN_MAX);

    if (gain <= 1576)
    {
        again_fine = gain >> 5;
    }
    else
    {
        for (step = 0; gain > steps[step].max; step++)
        {
        }

        again = steps[step].again;
        dgain = steps[step].dgain;
        if (gain <= 49674)
        {
            again_fine = gain * 1000 / (SC431HAI_HCG_MILLI << steps[step].shift) >> 5;
        }
        else
        {
            again_fine = 0x3f;
            dgain_fine = min_t(u32, gain * 4000 / (SC431HAI_HCG_MILLI << steps[step].shift) / again_fine, 0xff);
        }
    }

    params->sc.gain          = gain;
    params->gain_reg[0].data = dgain;
    params->gain_reg[1].data = dgain_fine;
    params->gain_reg[2].data = again;
    params->gain_reg[3].data = again_fine;
    if (memcmp(old, params->gain_reg, sizeof(old)))
    {
        params->sc.reg_dirty = true;
    }

    sc431hai_set_dpc(params, gain);

    return SENSOR_OK;
}

static int sc431hai_ae_status_notify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    struct sc431hai_params *params = handle->private_data;

    if (status != CUS_FRAME_ACTIVE)
    {
        return SENSOR_OK;
    }

    if (params->sc.orient_dirty)
    {
        if (SENSOR_REG_ARRAY_WRITE(handle, params->sc.mirror_reg) != SENSOR_OK)
        {
            return SENSOR_FAIL;
        }
        params->sc.orient_dirty = false;
    }

    if (params->sc.reg_dirty)
    {
        if (SENSOR_REG_ARRAY_WRITE(handle, params->sc.expo_reg) != SENSOR_OK
            || SENSOR_REG_ARRAY_WRITE(handle, params->gain_reg) != SENSOR_OK
            || SENSOR_REG_ARRAY_WRITE(handle, params->sc.vts_reg) != SENSOR_OK)
        {
            return SENSOR_FAIL;
        }
        params->sc.reg_dirty = false;
    }

    if (params->dpc_dirty)
    {
        if (SENSOR_REG_ARRAY_WRITE(handle, params->dpc_reg) != SENSOR_OK)
        {
            return SENSOR_FAIL;
        }
        params->dpc_dirty = false;
    }

    return SENSOR_OK;
}

static int sc431hai_get_ae_info(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    info->u8AEGainDelay      = 2;
    info->u8AEShutterDelay   = 2;
    info->u8AEGainCtrlNum    = 1;
    info->u8AEShutterCtrlNum = 1;
    info->u32AEGain_min      = SC431HAI_GAIN_MIN;
    info->u32AEGain_max      = SC431HAI_GAIN_MAX;
    info->u32AEShutter_min   = SC431HAI_LINE_NS * SC431HAI_HALF_MIN / 2;
    info->u32AEShutter_step  = SC431HAI_LINE_NS / 2;
    info->u32AEShutter_max   = 1000000000 / sc_cur_res(handle)->u16min_fps;

    return SENSOR_OK;
}

static int sc431hai_set_pattern_mode(ss_cus_sensor *handle, u32 mode)
{
    return SENSOR_REG_WRITE(handle, SC431HAI_REG_PATTERN, mode == 1 ? 0xc8 : 0xc0) == SENSOR_OK ? SENSOR_OK : SENSOR_FAIL;
}

static int sc431hai_custom(ss_cus_sensor *handle, u32 cmd, void *param)
{
    const u32 *data = param;

    if (data[0] == 0)
    {
        SENSOR_REG_WRITE(handle, SC431HAI_REG_GUST, data[1] == 1 ? 0x30 : 0x00);
    }

    return SENSOR_OK;
}

static int sc431hai_release(ss_cus_sensor *handle)
{
    return SENSOR_OK;
}

static int sc431hai_init_handle(ss_cus_sensor *handle)
{
    static const I2C_ARRAY gain_reg[] = {{SC_REG_DGAIN, 0x00}, {SC_REG_DGAIN_FN, 0x80}, {SC431HAI_REG_AGAIN, 0x00},
                                         {SC_REG_AGAIN, 0x20}};
    struct sc431hai_params *params;

    if (!handle || !handle->private_data)
    {
        return SENSOR_FAIL;
    }

    params = handle->private_data;
    sc_init_handle(handle, sc431hai_modes, ARRAY_SIZE(sc431hai_modes));
    strscpy(handle->strSensorStreamName, "sc431hai_MIPI", sizeof(handle->strSensorStreamName));
    handle->i2c_cfg.speed = 240000;

    params->sc.gain = SC431HAI_GAIN_MIN;
    sc_put_vts(&params->sc, SC431HAI_VTS);
    params->sc.expo_reg[1].data = 0xba;
    params->sc.expo_reg[2].data = 0xd0;
    memcpy(params->gain_reg, gain_reg, sizeof(gain_reg));
    params->dpc_reg[0].reg  = SC431HAI_REG_DPC;
    params->dpc_reg[0].data = 0x00;
    params->dpc_dirty       = false;

    sc431hai_get_ae_info(handle, &handle->sensor_ae_info_cfg);

    handle->pCus_sensor_init               = sc431hai_init;
    handle->pCus_sensor_release            = sc431hai_release;
    handle->pCus_sensor_poweron            = sc431hai_power_on;
    handle->pCus_sensor_poweroff           = sc431hai_power_off;
    handle->pCus_sensor_GetSensorID        = sc431hai_get_id;
    handle->pCus_sensor_SetPatternMode     = sc431hai_set_pattern_mode;
    handle->pCus_sensor_SetVideoRes        = sc431hai_set_res;
    handle->pCus_sensor_AEStatusNotify     = sc431hai_ae_status_notify;
    handle->pCus_sensor_GetFPS             = sc431hai_get_fps;
    handle->pCus_sensor_SetFPS             = sc431hai_set_fps;
    handle->pCus_sensor_GetAEUSecs         = sc431hai_get_us;
    handle->pCus_sensor_SetAEUSecs         = sc431hai_set_us;
    handle->pCus_sensor_SetAEGain          = sc431hai_set_gain;
    handle->pCus_sensor_GetAEInfo          = sc431hai_get_ae_info;
    handle->pCus_sensor_CustDefineFunction = sc431hai_custom;

    return SENSOR_OK;
}

SENSOR_DRV_MODULE("sc431hai", "Sensor_sc431hai", sc431hai_init_handle, struct sc431hai_params);
