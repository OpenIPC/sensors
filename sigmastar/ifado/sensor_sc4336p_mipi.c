#include "sensor_sc_common.h"

#define SC4336P_VTS       1500
#define SC4336P_LINE_NS   22222
#define SC4336P_VTS_SPARE 8
#define SC4336P_LINE_MIN  2
#define SC4336P_GAIN_MIN  1024
#define SC4336P_GAIN_MAX  (480 * 1024)

static const I2C_ARRAY sc4336p_init_regs[] = {
    {0x0103, 0x01}, {0x36e9, 0x80}, {0x37f9, 0x80}, {0x301f, 0x01}, {0x30b8, 0x44}, {0x3253, 0x10},
    {0x3301, 0x0a}, {0x3302, 0xff}, {0x3305, 0x00}, {0x3306, 0x90}, {0x3308, 0x08}, {0x330a, 0x01},
    {0x330b, 0xb0}, {0x330d, 0xf0}, {0x3314, 0x14}, {0x3333, 0x10}, {0x3334, 0x40}, {0x335e, 0x06},
    {0x335f, 0x0a}, {0x3364, 0x5e}, {0x337d, 0x0e}, {0x338f, 0x20}, {0x3390, 0x08}, {0x3391, 0x09},
    {0x3392, 0x0f}, {0x3393, 0x18}, {0x3394, 0x60}, {0x3395, 0xff}, {0x3396, 0x08}, {0x3397, 0x09},
    {0x3398, 0x0f}, {0x3399, 0x0a}, {0x339a, 0x18}, {0x339b, 0x60}, {0x339c, 0xff}, {0x33a2, 0x04},
    {0x33ad, 0x0c}, {0x33b2, 0x40}, {0x33b3, 0x30}, {0x33f8, 0x00}, {0x33f9, 0xb0}, {0x33fa, 0x00},
    {0x33fb, 0xf8}, {0x33fc, 0x09}, {0x33fd, 0x1f}, {0x349f, 0x03}, {0x34a6, 0x09}, {0x34a7, 0x1f},
    {0x34a8, 0x28}, {0x34a9, 0x28}, {0x34aa, 0x01}, {0x34ab, 0xe0}, {0x34ac, 0x02}, {0x34ad, 0x28},
    {0x34f8, 0x1f}, {0x34f9, 0x20}, {0x3630, 0xc0}, {0x3631, 0x84}, {0x3632, 0x54}, {0x3633, 0x44},
    {0x3637, 0x49}, {0x363f, 0xc0}, {0x3641, 0x28}, {0x3670, 0x56}, {0x3674, 0xb0}, {0x3675, 0xa0},
    {0x3676, 0xa0}, {0x3677, 0x84}, {0x3678, 0x88}, {0x3679, 0x8d}, {0x367c, 0x09}, {0x367d, 0x0b},
    {0x367e, 0x08}, {0x367f, 0x0f}, {0x3696, 0x24}, {0x3697, 0x34}, {0x3698, 0x34}, {0x36a0, 0x0f},
    {0x36a1, 0x1f}, {0x36b0, 0x81}, {0x36b1, 0x83}, {0x36b2, 0x85}, {0x36b3, 0x8b}, {0x36b4, 0x09},
    {0x36b5, 0x0b}, {0x36b6, 0x0f}, {0x370f, 0x01}, {0x3722, 0x09}, {0x3724, 0x21}, {0x3771, 0x09},
    {0x3772, 0x05}, {0x3773, 0x05}, {0x377a, 0x0f}, {0x377b, 0x1f}, {0x3905, 0x8c}, {0x391d, 0x02},
    {0x391f, 0x49}, {0x3926, 0x21}, {0x3933, 0x80}, {0x3934, 0x03}, {0x3937, 0x7b}, {0x3939, 0x00},
    {0x393a, 0x00}, {0x39dc, 0x02}, {0x3e00, 0x00}, {0x3e01, 0x5d}, {0x3e02, 0x40}, {0x440d, 0x10},
    {0x440e, 0x01}, {0x4509, 0x28}, {0x450d, 0x32}, {0x5000, 0x06}, {0x5780, 0x76}, {0x5784, 0x10},
    {0x5785, 0x04}, {0x5787, 0x0a}, {0x5788, 0x0a}, {0x5789, 0x08}, {0x578a, 0x0a}, {0x578b, 0x0a},
    {0x578c, 0x08}, {0x578d, 0x40}, {0x5790, 0x08}, {0x5791, 0x04}, {0x5792, 0x04}, {0x5793, 0x08},
    {0x5794, 0x04}, {0x5795, 0x04}, {0x5799, 0x46}, {0x579a, 0x77}, {0x57a1, 0x04}, {0x57a8, 0xd2},
    {0x57aa, 0x2a}, {0x57ab, 0x7f}, {0x57ac, 0x00}, {0x57ad, 0x00}, {0x57d9, 0x46}, {0x57da, 0x77},
    {0x59e2, 0x08}, {0x59e3, 0x03}, {0x59e4, 0x00}, {0x59e5, 0x10}, {0x59e6, 0x06}, {0x59e7, 0x00},
    {0x59e8, 0x08}, {0x59e9, 0x02}, {0x59ea, 0x00}, {0x59eb, 0x10}, {0x59ec, 0x04}, {0x59ed, 0x00},
    {0x5ae0, 0xfe}, {0x5ae1, 0x40}, {0x5ae2, 0x38}, {0x5ae3, 0x30}, {0x5ae4, 0x28}, {0x5ae5, 0x38},
    {0x5ae6, 0x30}, {0x5ae7, 0x28}, {0x5ae8, 0x3f}, {0x5ae9, 0x34}, {0x5aea, 0x2c}, {0x5aeb, 0x3f},
    {0x5aec, 0x34}, {0x5aed, 0x2c}, {0x36e9, 0x44}, {0x37f9, 0x44}, {0x0100, 0x01}, {SENSOR_REG_DELAY, 10},
};

static const struct sc_mode sc4336p_modes[] = {
    {"2560x1440@30fps", 2560, 1440, 30, 3, SC4336P_VTS, SC4336P_LINE_NS, sc4336p_init_regs, ARRAY_SIZE(sc4336p_init_regs)},
};

static int sc4336p_get_id(ss_cus_sensor *handle, u32 *id)
{
    I2C_ARRAY regs[] = {{0x3107, 0}, {0x3108, 0}};
    int       retry;

    *id = 0;
    for (retry = 0; retry < 3; retry++)
    {
        if (SENSOR_REG_ARRAY_READ(handle, regs) == SENSOR_OK)
        {
            if (regs[0].data != 0x9c)
            {
                break;
            }

            *id = 0x9c << 8;
            if (regs[1].data != 0x42)
            {
                break;
            }

            *id |= 0x42;
            return SENSOR_OK;
        }
    }

    return SENSOR_FAIL;
}

static int sc4336p_init(ss_cus_sensor *handle)
{
    struct sc_params *params = handle->private_data;

    if (sensor_write_table(handle, sc4336p_init_regs, ARRAY_SIZE(sc4336p_init_regs)) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    sc_set_orien(handle, params->orien);
    sc_put_vts(params, sc_vts_for_line(params, sc_expo_lines(params), SC4336P_VTS_SPARE));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc4336p_set_res(ss_cus_sensor *handle, u32 idx)
{
    struct sc_params *params = handle->private_data;

    if (idx >= handle->video_res_supported.num_res)
    {
        return SENSOR_FAIL;
    }

    handle->video_res_supported.ulcur_res = idx;
    handle->pCus_sensor_init              = sc4336p_init;
    params->vts                           = sc4336p_modes[idx].vts;
    params->fps                           = sc4336p_modes[idx].max_fps;

    return SENSOR_OK;
}

static int sc4336p_get_fps(ss_cus_sensor *handle)
{
    return sc_fps_from_vts(handle, SC4336P_VTS);
}

static int sc4336p_set_fps(ss_cus_sensor *handle, u32 fps)
{
    struct sc_params *params = handle->private_data;

    if (sc_vts_for_fps(handle, SC4336P_VTS, fps, &params->vts) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    params->fps = fps;
    sc_put_vts(params, sc_vts_for_line(params, sc_expo_lines(params), SC4336P_VTS_SPARE));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc4336p_get_us(ss_cus_sensor *handle, u32 *us)
{
    *us = sc_expo_lines(handle->private_data) * SC4336P_LINE_NS / 1000;

    return SENSOR_OK;
}

static int sc4336p_set_us(ss_cus_sensor *handle, u32 us)
{
    struct sc_params *params = handle->private_data;
    u32               line   = max_t(u32, sc_limit_us(handle, us) * 1000 / SC4336P_LINE_NS, SC4336P_LINE_MIN);

    sc_put_expo(params, line);
    sc_put_vts(params, sc_vts_for_line(params, line, SC4336P_VTS_SPARE));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc4336p_set_gain(ss_cus_sensor *handle, u32 gain)
{
    static const struct
    {
        u8 again, dgain;
    } steps[] = {
        {0x00, 0x00}, {0x08, 0x00}, {0x09, 0x00}, {0x0b, 0x00}, {0x0f, 0x00}, {0x1f, 0x00},
        {0x1f, 0x01}, {0x1f, 0x03}, {0x1f, 0x07},
    };
    struct sc_params *params = handle->private_data;
    u32               milli, step;

    gain  = clamp_t(u32, gain, SC4336P_GAIN_MIN, SC4336P_GAIN_MAX);
    milli = gain * 1000 / 1024;
    for (step = 0; step < ARRAY_SIZE(steps) - 1 && milli >= 2000 << step; step++)
    {
    }

    params->gain = gain;
    sc_put_gain(params, steps[step].again, steps[step].dgain, (milli * 128 / (4000 << step)) << 2);
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc4336p_get_ae_info(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    info->u8AEGainDelay      = 2;
    info->u8AEShutterDelay   = 2;
    info->u8AEGainCtrlNum    = 1;
    info->u8AEShutterCtrlNum = 1;
    info->u32AEGain_min      = SC4336P_GAIN_MIN;
    info->u32AEGain_max      = SC4336P_GAIN_MAX;
    info->u32AEShutter_min   = SC4336P_LINE_NS * 2;
    info->u32AEShutter_step  = SC4336P_LINE_NS;
    info->u32AEShutter_max   = 1000000000 / sc_cur_res(handle)->u16min_fps;

    return SENSOR_OK;
}

static int sc4336p_init_handle(ss_cus_sensor *handle)
{
    struct sc_params *params;

    if (!handle || !handle->private_data)
    {
        return SENSOR_FAIL;
    }

    params = handle->private_data;
    sc_init_handle(handle, sc4336p_modes, ARRAY_SIZE(sc4336p_modes));

    sc_put_vts(params, SC4336P_VTS);
    params->expo_reg[1].data = 0x5d;
    params->expo_reg[2].data = 0x40;

    handle->pCus_sensor_init        = sc4336p_init;
    handle->pCus_sensor_poweron     = sensor_power_on;
    handle->pCus_sensor_poweroff    = sensor_power_off;
    handle->pCus_sensor_GetSensorID = sc4336p_get_id;
    handle->pCus_sensor_SetVideoRes = sc4336p_set_res;
    handle->pCus_sensor_GetFPS      = sc4336p_get_fps;
    handle->pCus_sensor_SetFPS      = sc4336p_set_fps;
    handle->pCus_sensor_GetAEUSecs  = sc4336p_get_us;
    handle->pCus_sensor_SetAEUSecs  = sc4336p_set_us;
    handle->pCus_sensor_SetAEGain   = sc4336p_set_gain;
    handle->pCus_sensor_GetAEInfo   = sc4336p_get_ae_info;

    return SENSOR_OK;
}

SENSOR_DRV_MODULE("SC4336p", "Sensor_SC4336p", sc4336p_init_handle, struct sc_params);
