#include "sensor_sc_common.h"

#define CV2003_VTS       2400
#define CV2003_LINE_NS   13889
#define CV2003_STEP_NS   27778
#define CV2003_VTS_SPARE 10
#define CV2003_LINE_MIN  4
#define CV2003_AGAIN_MAX 0xf8
#define CV2003_GAIN_MIN  1024
#define CV2003_GAIN_MAX  (128 * 1024)

#define CV2003_REG_STANDBY 0x3000
#define CV2003_REG_ROW     0x3034
#define CV2003_ROW         4

static const I2C_ARRAY cv2003_init_regs[] = {
    {0x3004, 0x01}, {0x3004, 0x00}, {SENSOR_REG_DELAY, 1},
    {0x3029, 0x00}, {0x302a, 0x00}, {0x3300, 0x01}, {0x3401, 0x01}, {0x3440, 0x03}, {0x3442, 0x00},
    {0x3806, 0x01}, {0x3908, 0x4b}, {0x3909, 0x00}, {0x3158, 0x01}, {0x3159, 0x01}, {0x315a, 0x01},
    {0x315b, 0x01}, {0x3148, 0x64}, {0x3670, 0x00}, {0x3679, 0x02}, {0x35b3, 0x10}, {0x320e, 0x02},
    {0x3804, 0x10}, {0x35a1, 0x06}, {0x35a8, 0x06}, {0x35a9, 0x06}, {0x35aa, 0x06}, {0x35ab, 0x06},
    {0x35ac, 0x06}, {0x35ad, 0x06}, {0x35ae, 0x07}, {0x35af, 0x07}, {0x333b, 0x01}, {0x3339, 0x00},
    {0x3031, 0x00}, {0x3118, 0x01}, {0x3119, 0x06}, {0x3330, 0x00}, {0x3030, 0x01}, {0x3020, 0x60},
    {0x3021, 0x09}, {0x3024, 0x8a}, {0x3025, 0x02}, {0x3038, 0x04}, {0x3039, 0x00}, {0x303a, 0x80},
    {0x303b, 0x07}, {0x3034, 0x04}, {0x3035, 0x00}, {0x3036, 0x38}, {0x3037, 0x04}, {0x3908, 0x27},
    {0x390a, 0x02}, {0x3420, 0x1f}, {0x3422, 0x57}, {0x3424, 0x2f}, {0x3426, 0x37}, {0x3428, 0x1f},
    {0x3141, 0x01}, {0x332d, 0x40},
};

static const struct sc_mode cv2003_modes[] = {
    {"1920x1080@30fps", 1920, 1080, 30, 3, CV2003_VTS, CV2003_LINE_NS, cv2003_init_regs, ARRAY_SIZE(cv2003_init_regs)},
};

static inline u32 cv2003_vts(struct sc_params *params)
{
    return params->vts_reg[0].data << 8 | params->vts_reg[1].data;
}

static inline u32 cv2003_expo_lines(struct sc_params *params)
{
    return cv2003_vts(params) - (params->expo_reg[0].data << 16 | params->expo_reg[1].data << 8 | params->expo_reg[2].data);
}

static void cv2003_put_expo(struct sc_params *params, u32 line)
{
    u32 vts   = ALIGN(sc_vts_for_line(params, line, CV2003_VTS_SPARE), 2);
    u32 start = vts - line;

    sc_put_vts(params, vts);
    params->expo_reg[0].data = (start >> 16) & 0x0f;
    params->expo_reg[1].data = (start >> 8) & 0xff;
    params->expo_reg[2].data = start & 0xff;
}

static int cv2003_get_id(ss_cus_sensor *handle, u32 *id)
{
    I2C_ARRAY regs[] = {{0x3003, 0}, {0x3002, 0}};
    int       retry;

    *id = 0;
    for (retry = 0; retry < 3; retry++)
    {
        if (SENSOR_REG_ARRAY_READ(handle, regs) == SENSOR_OK)
        {
            *id = regs[0].data << 8 | regs[1].data;
            return *id == 0x2004 ? SENSOR_OK : SENSOR_FAIL;
        }
    }

    return SENSOR_FAIL;
}

static int cv2003_set_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orien)
{
    struct sc_params *params = handle->private_data;

    if (orien <= CUS_ORIT_M1F1)
    {
        params->orien              = orien;
        params->mirror_reg[0].data = orien;
        params->orient_dirty       = true;
        handle->bayer_id           = orien & CUS_ORIT_M1F0 ? CUS_BAYER_GR : CUS_BAYER_RG;
    }

    return SENSOR_OK;
}

static int cv2003_write_orien(ss_cus_sensor *handle)
{
    struct sc_params *params = handle->private_data;

    if (SENSOR_REG_ARRAY_WRITE(handle, params->mirror_reg) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, CV2003_REG_ROW, CV2003_ROW + (params->orien >> 1)) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }
    params->orient_dirty = false;

    return SENSOR_OK;
}

static int cv2003_get_orien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orien)
{
    struct sc_params *params = handle->private_data;

    *orien = params->orien;

    return SENSOR_OK;
}

static int cv2003_ae_status_notify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    struct sc_params *params = handle->private_data;

    if (status == CUS_FRAME_ACTIVE && params->orient_dirty && cv2003_write_orien(handle) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    return sc_ae_status_notify(handle, idx, status);
}

static int cv2003_init(ss_cus_sensor *handle)
{
    struct sc_params *params = handle->private_data;

    if (sensor_write_table(handle, cv2003_init_regs, ARRAY_SIZE(cv2003_init_regs)) != SENSOR_OK
        || cv2003_write_orien(handle) != SENSOR_OK
        || SENSOR_REG_WRITE(handle, CV2003_REG_STANDBY, 0) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    cv2003_put_expo(params, cv2003_expo_lines(params));
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int cv2003_set_res(ss_cus_sensor *handle, u32 idx)
{
    struct sc_params *params = handle->private_data;

    if (idx >= handle->video_res_supported.num_res)
    {
        return SENSOR_FAIL;
    }

    handle->video_res_supported.ulcur_res = idx;
    handle->pCus_sensor_init              = cv2003_init;
    params->vts                           = cv2003_modes[idx].vts;
    params->fps                           = cv2003_modes[idx].max_fps;

    return SENSOR_OK;
}

static int cv2003_get_fps(ss_cus_sensor *handle)
{
    return sc_fps_from_vts(handle, CV2003_VTS);
}

static int cv2003_set_fps(ss_cus_sensor *handle, u32 fps)
{
    struct sc_params *params = handle->private_data;
    u32               line   = cv2003_expo_lines(params);

    if (sc_vts_for_fps(handle, CV2003_VTS, fps, &params->vts) != SENSOR_OK)
    {
        return SENSOR_FAIL;
    }

    params->fps = fps;
    cv2003_put_expo(params, line);
    params->reg_dirty = true;

    return SENSOR_OK;
}

static int cv2003_get_us(ss_cus_sensor *handle, u32 *us)
{
    *us = cv2003_expo_lines(handle->private_data) * CV2003_LINE_NS / 1000;

    return SENSOR_OK;
}

static int cv2003_set_us(ss_cus_sensor *handle, u32 us)
{
    struct sc_params *params = handle->private_data;
    u32               line   = max_t(u32, sc_limit_us(handle, us) * 1000 / CV2003_LINE_NS & ~1, CV2003_LINE_MIN);

    if (line != cv2003_expo_lines(params))
    {
        params->reg_dirty = true;
    }

    cv2003_put_expo(params, line);

    return SENSOR_OK;
}

static int cv2003_set_gain(ss_cus_sensor *handle, u32 gain)
{
    struct sc_params *params = handle->private_data;
    I2C_ARRAY         old[3];
    u32               again, dgain;

    memcpy(old, params->gain_reg, sizeof(old));
    gain  = clamp_t(u32, gain, CV2003_GAIN_MIN, CV2003_GAIN_MAX);
    again = min_t(u32, 256 - DIV_ROUND_UP(256 * 1024, gain), CV2003_AGAIN_MAX);
    dgain = gain * (256 - again) / 4096;

    params->gain = gain;
    sc_put_gain(params, again, dgain >> 8, dgain & 0xff);
    if (memcmp(old, params->gain_reg, sizeof(old)))
    {
        params->reg_dirty = true;
    }

    return SENSOR_OK;
}

static int cv2003_get_ae_info(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    *info = handle->sensor_ae_info_cfg;

    return SENSOR_OK;
}

static int cv2003_release(ss_cus_sensor *handle)
{
    return SENSOR_OK;
}

static int cv2003_init_handle(ss_cus_sensor *handle)
{
    static const struct
    {
        I2C_ARRAY vts[2], gain[3], expo[3], mirror[1];
    } regs = {
        {{0x3021, 0}, {0x3020, 0}},
        {{0x314d, 0x00}, {0x314c, 0x40}, {0x3154, 0x00}},
        {{0x304a, 0}, {0x3049, 0}, {0x3048, 0}},
        {{0x3028, 0x00}},
    };
    struct sc_params *params;

    if (!handle || !handle->private_data)
    {
        return SENSOR_FAIL;
    }

    params = handle->private_data;
    sc_init_handle(handle, cv2003_modes, ARRAY_SIZE(cv2003_modes));
    strscpy(handle->strSensorStreamName, "cv2003_MIPI", sizeof(handle->strSensorStreamName));

    memcpy(params->vts_reg, regs.vts, sizeof(regs.vts));
    memcpy(params->gain_reg, regs.gain, sizeof(regs.gain));
    memcpy(params->expo_reg, regs.expo, sizeof(regs.expo));
    memcpy(params->mirror_reg, regs.mirror, sizeof(regs.mirror));

    handle->bayer_id        = CUS_BAYER_RG;
    handle->i2c_cfg.address = 0x6a;
    handle->mclk            = CUS_CMU_CLK_24MHZ;

    params->gain = CV2003_GAIN_MIN;
    cv2003_put_expo(params, CV2003_VTS / 2);

    handle->sensor_ae_info_cfg.u32AEGain_min     = CV2003_GAIN_MIN;
    handle->sensor_ae_info_cfg.u32AEGain_max     = CV2003_GAIN_MAX;
    handle->sensor_ae_info_cfg.u32AEShutter_min  = CV2003_LINE_MIN * CV2003_LINE_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_step = CV2003_STEP_NS;
    handle->sensor_ae_info_cfg.u32AEShutter_max  = 1000000000 / cv2003_modes[0].min_fps;

    handle->pCus_sensor_init           = cv2003_init;
    handle->pCus_sensor_release        = cv2003_release;
    handle->pCus_sensor_poweron        = sensor_power_on;
    handle->pCus_sensor_poweroff       = sensor_power_off;
    handle->pCus_sensor_GetSensorID    = cv2003_get_id;
    handle->pCus_sensor_SetVideoRes    = cv2003_set_res;
    handle->pCus_sensor_GetOrien       = cv2003_get_orien;
    handle->pCus_sensor_SetOrien       = cv2003_set_orien;
    handle->pCus_sensor_GetFPS         = cv2003_get_fps;
    handle->pCus_sensor_SetFPS         = cv2003_set_fps;
    handle->pCus_sensor_AEStatusNotify = cv2003_ae_status_notify;
    handle->pCus_sensor_GetAEUSecs     = cv2003_get_us;
    handle->pCus_sensor_SetAEUSecs     = cv2003_set_us;
    handle->pCus_sensor_SetAEGain      = cv2003_set_gain;
    handle->pCus_sensor_GetAEInfo      = cv2003_get_ae_info;

    return SENSOR_OK;
}

SENSOR_DRV_MODULE("cv2003", "Sensor_cv2003", cv2003_init_handle, struct sc_params);
