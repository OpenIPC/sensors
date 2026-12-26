#include "sensor_sc_common.h"

#define SC2337P_VTS       1125
#define SC2337P_LINE_NS   29629
#define SC2337P_STEP_NS   29630
#define SC2337P_VTS_SPARE 6
#define SC2337P_LINE_MIN  1
#define SC2337P_GAIN_MIN  1024
#define SC2337P_GAIN_MAX  (128 * 1024)

static const I2C_ARRAY sc2337p_init_regs[] = {
    {0x0103, 0x01}, {0x0100, 0x00}, {0x36e9, 0x80}, {0x37f9, 0x80}, {0x301f, 0x02}, {0x3106, 0x05},
    {0x3248, 0x04}, {0x3249, 0x0b}, {0x3253, 0x08}, {0x3301, 0x09}, {0x3302, 0xff}, {0x3303, 0x10},
    {0x3306, 0x80}, {0x3307, 0x02}, {0x3309, 0xc8}, {0x330a, 0x01}, {0x330b, 0x30}, {0x330c, 0x16},
    {0x330d, 0xff}, {0x3318, 0x02}, {0x331f, 0xb9}, {0x3321, 0x0a}, {0x3327, 0x0e}, {0x332b, 0x12},
    {0x3333, 0x10}, {0x3334, 0x40}, {0x335e, 0x06}, {0x335f, 0x0a}, {0x3364, 0x1f}, {0x337c, 0x02},
    {0x337d, 0x0e}, {0x3390, 0x09}, {0x3391, 0x0f}, {0x3392, 0x1f}, {0x3393, 0x20}, {0x3394, 0x20},
    {0x3395, 0xe0}, {0x33a2, 0x04}, {0x33b1, 0x80}, {0x33b2, 0x68}, {0x33b3, 0x42}, {0x33f9, 0x90},
    {0x33fb, 0xd0}, {0x33fc, 0x0f}, {0x33fd, 0x1f}, {0x349f, 0x03}, {0x34a6, 0x0f}, {0x34a7, 0x1f},
    {0x34a8, 0x42}, {0x34a9, 0x18}, {0x34aa, 0x01}, {0x34ab, 0x43}, {0x34ac, 0x01}, {0x34ad, 0x80},
    {0x3630, 0xf4}, {0x3632, 0x44}, {0x3633, 0x22}, {0x3639, 0xf4}, {0x363c, 0x47}, {0x3650, 0x33},
    {0x3651, 0x7f}, {0x3670, 0x09}, {0x3674, 0xf4}, {0x3675, 0xfb}, {0x3676, 0xed}, {0x367c, 0x09},
    {0x367d, 0x0f}, {0x3690, 0x22}, {0x3691, 0x22}, {0x3692, 0x22}, {0x3698, 0x89}, {0x3699, 0x96},
    {0x369a, 0xd0}, {0x369b, 0xd0}, {0x369c, 0x09}, {0x369d, 0x0f}, {0x36a2, 0x09}, {0x36a3, 0x0f},
    {0x36a4, 0x1f}, {0x36d0, 0x01}, {0x3722, 0xc1}, {0x3724, 0x41}, {0x3725, 0xc1}, {0x3728, 0x20},
    {0x3900, 0x0d}, {0x3905, 0x98}, {0x3919, 0x04}, {0x391b, 0x81}, {0x391c, 0x10}, {0x3933, 0x81},
    {0x3934, 0xd0}, {0x3940, 0x75}, {0x3941, 0x00}, {0x3942, 0x01}, {0x3943, 0xd1}, {0x3952, 0x02},
    {0x3953, 0x0f}, {0x3e01, 0x45}, {0x3e02, 0xf0}, {0x3e08, 0x1f}, {0x3e1b, 0x14}, {0x4509, 0x38},
    {0x5799, 0x06}, {0x5ae0, 0xfe}, {0x5ae1, 0x40}, {0x5ae2, 0x30}, {0x5ae3, 0x28}, {0x5ae4, 0x20},
    {0x5ae5, 0x30}, {0x5ae6, 0x28}, {0x5ae7, 0x20}, {0x5ae8, 0x3c}, {0x5ae9, 0x30}, {0x5aea, 0x28},
    {0x5aeb, 0x3c}, {0x5aec, 0x30}, {0x5aed, 0x28}, {0x5aee, 0xfe}, {0x5aef, 0x40}, {0x5af4, 0x30},
    {0x5af5, 0x28}, {0x5af6, 0x20}, {0x5af7, 0x30}, {0x5af8, 0x28}, {0x5af9, 0x20}, {0x5afa, 0x3c},
    {0x5afb, 0x30}, {0x5afc, 0x28}, {0x5afd, 0x3c}, {0x5afe, 0x30}, {0x5aff, 0x28}, {0x36e9, 0x20},
    {0x37f9, 0x27}, {0x5787, 0x18}, {0x5788, 0x13}, {0x5789, 0x10}, {0x578a, 0x18}, {0x578b, 0x13},
    {0x578c, 0x10}, {0x5790, 0x18}, {0x5791, 0x14}, {0x5792, 0x11}, {0x5793, 0x18}, {0x5794, 0x14},
    {0x5795, 0x11}, {0x0100, 0x01}, {SENSOR_REG_DELAY, 10},
};

static const struct sc_mode sc2337p_modes[] = {
    {"1920x1080@30fps", 1920, 1080, 30, 3, SC2337P_VTS, SC2337P_LINE_NS, sc2337p_init_regs, ARRAY_SIZE(sc2337p_init_regs)},
};

static int sc2337p_get_id(ss_cus_sensor *handle, u32 *id)
{
    I2C_ARRAY regs[] = {{0x3107, 0}, {0x3108, 0}};
    int       retry;

    *id = 0;
    for (retry = 0; retry < 3; retry++)
    {
        if (SENSOR_REG_ARRAY_READ(handle, regs) == SENSOR_OK)
        {
            if (regs[0].data != 0x9b)
            {
                break;
            }

            *id = 0x9b << 8;
            if (regs[1].data != 0x3a)
            {
                break;
            }

            *id |= 0x3a;
            return SENSOR_OK;
        }
    }

    return SENSOR_FAIL;
}

static int sc2337p_init(ss_cus_sensor *handle)
{
    struct sc_params *params = handle->private_data;

    if (sensor_write_table(handle, sc2337p_init_regs, ARRAY_SIZE(sc2337p_init_regs)) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    sc_set_orien(handle, params->orien);
    sc_put_vts(params, sc_vts_for_line(params, sc_expo_lines(params), SC2337P_VTS_SPARE));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc2337p_set_res(ss_cus_sensor *handle, u32 idx)
{
    struct sc_params *params = handle->private_data;

    if (idx >= handle->video_res_supported.num_res)
    {
        return SENSOR_FAIL;
    }

    handle->video_res_supported.ulcur_res = idx;
    handle->pCus_sensor_init              = sc2337p_init;
    params->vts                           = sc2337p_modes[idx].vts;
    params->fps                           = sc2337p_modes[idx].max_fps;

    return SENSOR_OK;
}

static int sc2337p_get_fps(ss_cus_sensor *handle)
{
    return sc_fps_from_vts(handle, SC2337P_VTS);
}

static int sc2337p_set_fps(ss_cus_sensor *handle, u32 fps)
{
    struct sc_params *params = handle->private_data;

    if (sc_vts_for_fps(handle, SC2337P_VTS, fps, &params->vts) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    params->fps = fps;
    sc_put_vts(params, sc_vts_for_line(params, sc_expo_lines(params), SC2337P_VTS_SPARE));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int sc2337p_get_us(ss_cus_sensor *handle, u32 *us)
{
    *us = sc_expo_lines(handle->private_data) * SC2337P_LINE_NS / 1000;

    return SENSOR_OK;
}

static int sc2337p_set_us(ss_cus_sensor *handle, u32 us)
{
    struct sc_params *params = handle->private_data;
    u32               line   = max_t(u32, sc_limit_us(handle, us) * 1000 / SC2337P_LINE_NS, SC2337P_LINE_MIN);

    if (line != sc_expo_lines(params))
    {
        params->reg_dirty = true;
    }

    sc_put_expo(params, line);
    sc_put_vts(params, sc_vts_for_line(params, line, SC2337P_VTS_SPARE));

    return SENSOR_OK;
}

static int sc2337p_set_gain(ss_cus_sensor *handle, u32 gain)
{
    static const struct
    {
        u8 again, dgain, shift;
    } steps[] = {
        {0x00, 0x00, 3}, {0x08, 0x00, 4}, {0x09, 0x00, 5}, {0x0b, 0x00, 6}, {0x0f, 0x00, 7}, {0x1f, 0x00, 8},
        {0x1f, 0x01, 9}, {0x1f, 0x03, 10},
    };
    struct sc_params *params = handle->private_data;
    I2C_ARRAY         old[3];
    int               step;

    memcpy(old, params->gain_reg, sizeof(old));
    gain = clamp_t(u32, gain, SC2337P_GAIN_MIN, SC2337P_GAIN_MAX);
    step = fls(gain) - 11;

    params->gain = gain;
    sc_put_gain(params, steps[step].again, steps[step].dgain, gain >> steps[step].shift);
    if (memcmp(old, params->gain_reg, sizeof(old)))
    {
        params->reg_dirty = true;
    }

    return SENSOR_OK;
}

static int sc2337p_get_ae_info(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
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

static int sc2337p_release(ss_cus_sensor *handle)
{
    return SENSOR_OK;
}

static int sc2337p_init_handle(ss_cus_sensor *handle)
{
    struct sc_params *params;

    if (!handle || !handle->private_data)
    {
        return SENSOR_FAIL;
    }

    params = handle->private_data;
    sc_init_handle(handle, sc2337p_modes, ARRAY_SIZE(sc2337p_modes));
    strscpy(handle->strSensorStreamName, "sc2337P_MIPI", sizeof(handle->strSensorStreamName));

    params->gain = SC2337P_GAIN_MIN;
    sc_put_vts(params, SC2337P_VTS);
    params->expo_reg[1].data = 0x46;

    handle->sensor_ae_info_cfg.u32AEGain_min     = SC2337P_GAIN_MIN;
    handle->sensor_ae_info_cfg.u32AEGain_max     = SC2337P_GAIN_MAX;
    handle->sensor_ae_info_cfg.u32AEShutter_min  = SC2337P_STEP_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_step = SC2337P_STEP_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_max  = 1000000000 / sc2337p_modes[0].min_fps;

    handle->pCus_sensor_init        = sc2337p_init;
    handle->pCus_sensor_release     = sc2337p_release;
    handle->pCus_sensor_poweron     = sensor_power_on;
    handle->pCus_sensor_poweroff    = sensor_power_off;
    handle->pCus_sensor_GetSensorID = sc2337p_get_id;
    handle->pCus_sensor_SetVideoRes = sc2337p_set_res;
    handle->pCus_sensor_GetFPS      = sc2337p_get_fps;
    handle->pCus_sensor_SetFPS      = sc2337p_set_fps;
    handle->pCus_sensor_GetAEUSecs  = sc2337p_get_us;
    handle->pCus_sensor_SetAEUSecs  = sc2337p_set_us;
    handle->pCus_sensor_SetAEGain   = sc2337p_set_gain;
    handle->pCus_sensor_GetAEInfo   = sc2337p_get_ae_info;

    return SENSOR_OK;
}

SENSOR_DRV_MODULE("sc2337P", "Sensor_sc2337P", sc2337p_init_handle, struct sc_params);
