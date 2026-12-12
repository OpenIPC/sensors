/* Copyright (c) 2018-2019 Sigmastar Technology Corp.
 All rights reserved.

 Unless otherwise stipulated in writing, any and all information contained
herein regardless in any format shall remain the sole proprietary of
Sigmastar Technology Corp. and be kept in strict confidence
(Sigmastar Confidential Information) by the recipient.
Any unauthorized act including without limitation unauthorized disclosure,
copying, use, reproduction, sale, distribution, modification, disassembling,
reverse engineering and compiling of the contents of Sigmastar Confidential
Information is unlawful and strictly prohibited. Sigmastar hereby reserves the
rights to any and all damages, losses, costs and expenses resulting therefrom.
*/

/*
 * GalaxyCore GC5603, 2-lane MIPI, 2960x1666 at 30 fps from a 27 MHz MCLK.
 *
 * The setting, the gain table and the temperature compensation in
 * pCus_SetAEGain are the ones the driver Anjoy ships on the MC-L18
 * (drv_ms_cus_gc5603_MIPI_print.ko, firmware V3.6.1.1, OpenIPC/firmware#3210)
 * runs. That module cannot be loaded on OpenIPC: it imports __memzero, which
 * this kernel does not export, and it was built against an older sensor
 * interface whose cus_camsensor_res is 64 bytes against this mhal's 72, so
 * every field past the resolution list would land in the wrong place.
 */

#ifdef __cplusplus
extern "C" {
#endif

#include <drv_sensor.h>
#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>

#ifdef __cplusplus
}
#endif

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(gc5603);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_MIPI_LANE_NUM (2)

#define SENSOR_ISP_TYPE ISP_EXT
#define SENSOR_IFBUS_TYPE CUS_SENIF_BUS_MIPI
#define SENSOR_MIPI_HSYNC_MODE PACKET_HEADER_EDGE1
#define SENSOR_DATAPREC CUS_DATAPRECISION_10
#define SENSOR_DATAMODE CUS_SEN_10TO12_9000
#define SENSOR_BAYERID CUS_BAYER_BG
#define SENSOR_RGBIRID CUS_RGBIR_NONE
#define SENSOR_ORIT CUS_ORIT_M0F0
/* the top analog step, 63440, times the 2x digital gain cap: the vendor
   driver advertised 128x and clamped every request above this to it */
#define SENSOR_MAX_GAIN (63440 * 2)

#define Preview_MCLK_SPEED CUS_CMU_CLK_27MHZ
#define Preview_line_period 19047 // ns: 1750 lines at 30 fps
#define vts_30fps 1750
#define Preview_WIDTH 2960
#define Preview_HEIGHT 1666
#define Preview_MAX_FPS 30
#define Preview_MIN_FPS 5

#define SENSOR_I2C_ADDR 0x62
#define SENSOR_I2C_SPEED 320000
#define SENSOR_I2C_LEGACY I2C_NORMAL_MODE
#define SENSOR_I2C_FMT I2C_FMT_A16D8

#define SENSOR_PWDN_POL CUS_CLK_POL_POS
#define SENSOR_RST_POL CUS_CLK_POL_NEG
#define SENSOR_VSYNC_POL CUS_CLK_POL_NEG
#define SENSOR_HSYNC_POL CUS_CLK_POL_NEG
#define SENSOR_PCLK_POL CUS_CLK_POL_POS

#if defined(SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e) #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char* sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif

static int pCus_SetAEGain(ms_cus_sensor* handle, u32 gain);
static int pCus_SetAEUSecs(ms_cus_sensor* handle, u32 us);
static int pCus_SetFPS(ms_cus_sensor* handle, u32 fps);

#define GAIN_STEPS 26

typedef struct {
    struct {
        u32 sclk;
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
        u32 line;
    } expo;

    bool dirty;
    bool orient_dirty;
    CUS_CAMSENSOR_ORIT orit;
    /* temperature compensation: the black-level step in force, whether it
       is engaged, and how many analog gain steps it leaves AE */
    u8 temp_level;
    u8 temp_active;
    u8 gain_steps;
    I2C_ARRAY tVts_reg[2];
    I2C_ARRAY tGain_reg[11];
    I2C_ARRAY tExpo_reg[2];
    I2C_ARRAY tMirror_reg[22];
    I2C_ARRAY tMirror_end_reg[3];
} gc5603_params;

const static I2C_ARRAY Sensor_id_table[] = {
    { 0x03f0, 0x56 },
    { 0x03f1, 0x03 },
};

typedef struct {
    u32 gain;
    u16 reg0614;
    u16 reg0615;
    u16 reg0225;
    u16 reg1467;
    u16 reg1468;
    u16 reg00b8;
    u16 reg00b9;
} Gain_ARRAY;

const static I2C_ARRAY Sensor_init_table[] = {
    { 0x03fe, 0xf0 },
    { 0x03fe, 0x00 },
    { 0x03fe, 0x10 },
    { 0x03fe, 0x00 },
    { 0x0a38, 0x02 },
    { 0x0a38, 0x03 },
    { 0x0a20, 0x07 },
    { 0x06ab, 0x03 },
    { 0x061b, 0x03 },
    { 0x061c, 0x50 },
    { 0x061d, 0x05 },
    { 0x061e, 0x70 },
    { 0x061f, 0x03 },
    { 0x0a21, 0x08 },
    { 0x0a34, 0x40 },
    { 0x0a35, 0x11 },
    { 0x0a36, 0x5e },
    { 0x0a37, 0x03 },
    { 0x0314, 0x50 },
    { 0x0315, 0x32 },
    { 0x031c, 0xce },
    { 0x0219, 0x47 },
    { 0x0342, 0x04 },
    { 0x0343, 0xb0 },
    { 0x0340, 0x06 },
    { 0x0341, 0xd6 },
    { 0x0345, 0x02 },
    { 0x0347, 0x02 },
    { 0x0348, 0x0b },
    { 0x0349, 0x98 },
    { 0x034a, 0x06 },
    { 0x034b, 0x8a },
    { 0x0094, 0x0b },
    { 0x0095, 0x90 },
    { 0x0096, 0x06 },
    { 0x0097, 0x82 },
    { 0x0099, 0x04 },
    { 0x009b, 0x04 },
    { 0x060c, 0x01 },
    { 0x060e, 0xd2 },
    { 0x060f, 0x05 },
    { 0x070c, 0x01 },
    { 0x070e, 0xd2 },
    { 0x070f, 0x05 },
    { 0x0909, 0x07 },
    { 0x0902, 0x04 },
    { 0x0904, 0x0b },
    { 0x0907, 0x54 },
    { 0x0908, 0x06 },
    { 0x0903, 0x9d },
    { 0x072a, 0x1c },
    { 0x072b, 0x1c },
    { 0x0724, 0x2b },
    { 0x0727, 0x2b },
    { 0x1466, 0x18 },
    { 0x1467, 0x08 },
    { 0x1468, 0x10 },
    { 0x1469, 0x80 },
    { 0x146a, 0xe8 },
    { 0x1412, 0x20 },
    { 0x0707, 0x07 },
    { 0x0737, 0x0f },
    { 0x0704, 0x01 },
    { 0x0706, 0x03 },
    { 0x0716, 0x03 },
    { 0x0708, 0xc8 },
    { 0x0718, 0xc8 },
    { 0x061a, 0x02 },
    { 0x1430, 0x80 },
    { 0x1407, 0x10 },
    { 0x1408, 0x16 },
    { 0x1409, 0x03 },
    { 0x1438, 0x01 },
    { 0x02ce, 0x03 },
    { 0x0245, 0xc9 },
    { 0x023a, 0x08 },
    { 0x02cd, 0x88 },
    { 0x0612, 0x02 },
    { 0x0613, 0xc7 },
    { 0x0243, 0x03 },
    { 0x0089, 0x03 },
    { 0x0002, 0xab },
    { 0x0040, 0xa3 },
    { 0x0075, 0x64 },
    { 0x0004, 0x0f },
    { 0x0053, 0x0a },
    { 0x0205, 0x0c },
    { 0x0052, 0x02 },
    { 0x0076, 0x01 },
    { 0x021a, 0x10 },
    { 0x0049, 0x0f },
    { 0x004a, 0x3c },
    { 0x004b, 0x00 },
    { 0x0430, 0x25 },
    { 0x0431, 0x25 },
    { 0x0432, 0x25 },
    { 0x0433, 0x25 },
    { 0x0434, 0x59 },
    { 0x0435, 0x59 },
    { 0x0436, 0x59 },
    { 0x0437, 0x59 },
    { 0x0a67, 0x80 },
    { 0x0a54, 0x0e },
    { 0x0a65, 0x10 },
    { 0x0a98, 0x04 },
    { 0x05be, 0x00 },
    { 0x05a9, 0x01 },
    { 0x0023, 0x00 },
    { 0x0022, 0x00 },
    { 0x0025, 0x00 },
    { 0x0024, 0x00 },
    { 0x0028, 0x0b },
    { 0x0029, 0x98 },
    { 0x002a, 0x06 },
    { 0x002b, 0x86 },
    { 0x0a83, 0xe0 },
    { 0x0a72, 0x02 },
    { 0x0a73, 0x60 },
    { 0x0a75, 0x41 },
    { 0x0a70, 0x03 },
    { 0x0a5a, 0x80 },
    { 0x0181, 0x30 },
    { 0x0182, 0x05 },
    { 0x0185, 0x01 },
    { 0x0180, 0x46 },
    { 0x0100, 0x08 },
    { 0x010d, 0x74 },
    { 0x010e, 0x0e },
    { 0x0113, 0x02 },
    { 0x0114, 0x01 },
    { 0x0115, 0x10 },
    { 0x0100, 0x09 },
    { 0xffff, 0x14 },
    { 0x0a70, 0x00 },
    { 0x0080, 0x02 },
    { 0x0a67, 0x00 },
};

const I2C_ARRAY TriggerStartTbl[] = {};

const I2C_ARRAY PatternTbl[] = {};

/* A mirror or flip change reloads the OTP-driven correction (0x0a67..0x0a5a)
   with the new readout start, then, 20 ms later, mirror_end_reg. */
const I2C_ARRAY mirror_reg[] = {
    { 0x022c, 0x00 },
    { 0x0063, 0x00 },
    { 0x0a67, 0x80 },
    { 0x0a54, 0x0e },
    { 0x0a65, 0x10 },
    { 0x0a98, 0x04 },
    { 0x05be, 0x00 },
    { 0x05a9, 0x01 },
    { 0x0022, 0x00 },
    { 0x0023, 0x00 },
    { 0x0024, 0x00 },
    { 0x0025, 0x00 },
    { 0x0028, 0x0b },
    { 0x0029, 0x98 },
    { 0x002a, 0x06 },
    { 0x002b, 0x86 },
    { 0x0a83, 0xe0 },
    { 0x0a72, 0x02 },
    { 0x0a73, 0x60 },
    { 0x0a75, 0x41 },
    { 0x0a70, 0x03 },
    { 0x0a5a, 0x80 },
};

const I2C_ARRAY mirror_end_reg[] = {
    { 0x0a70, 0x00 },
    { 0x0080, 0x02 },
    { 0x0a67, 0x00 },
};

const static I2C_ARRAY gain_reg[] = {
    { 0x031d, 0x2d },
    { 0x0614, 0x00 },
    { 0x0615, 0x00 },
    { 0x0225, 0x00 },
    { 0x031d, 0x28 },
    { 0x1467, 0x08 },
    { 0x1468, 0x19 },
    { 0x00b8, 0x01 },
    { 0x00b9, 0x00 },
    { 0x0064, 0x01 }, // digital gain [9:6]
    { 0x0065, 0x00 }, // digital gain [5:0] << 2
};

const static I2C_ARRAY expo_reg[] = {
    { 0x0203, 0xce }, // expo[7:0]
    { 0x0202, 0x06 }, // expo[13:8]
};

const static I2C_ARRAY vts_reg[] = {
    { 0x0340, 0x06 },
    { 0x0341, 0xd6 },
};

static const Gain_ARRAY gain_table[GAIN_STEPS] = {
    // gain  0614  0615  0225  1467  1468  00b8  00b9
    { 1024, 0x00, 0x00, 0x04, 0x19, 0x19, 0x01, 0x00 },
    { 1184, 0x90, 0x02, 0x04, 0x1b, 0x1b, 0x01, 0x0a },
    { 1312, 0x00, 0x00, 0x00, 0x19, 0x19, 0x01, 0x12 },
    { 1536, 0x90, 0x02, 0x00, 0x1b, 0x1b, 0x01, 0x20 },
    { 1792, 0x01, 0x00, 0x00, 0x19, 0x19, 0x01, 0x30 },
    { 2128, 0x91, 0x02, 0x00, 0x1b, 0x1b, 0x02, 0x05 },
    { 2448, 0x02, 0x00, 0x00, 0x1a, 0x1a, 0x02, 0x19 },
    { 3056, 0x92, 0x02, 0x00, 0x1c, 0x1c, 0x02, 0x3f },
    { 3584, 0x03, 0x00, 0x00, 0x1a, 0x1a, 0x03, 0x20 },
    { 4256, 0x93, 0x02, 0x00, 0x1d, 0x1d, 0x04, 0x0a },
    { 5152, 0x00, 0x00, 0x01, 0x1d, 0x1d, 0x05, 0x02 },
    { 6032, 0x90, 0x02, 0x01, 0x20, 0x20, 0x05, 0x39 },
    { 7104, 0x01, 0x00, 0x01, 0x1e, 0x1e, 0x06, 0x3c },
    { 8400, 0x91, 0x02, 0x01, 0x20, 0x20, 0x08, 0x0d },
    { 9744, 0x02, 0x00, 0x01, 0x20, 0x20, 0x09, 0x21 },
    { 11504, 0x92, 0x02, 0x01, 0x22, 0x22, 0x0b, 0x0f },
    { 13680, 0x03, 0x00, 0x01, 0x21, 0x21, 0x0d, 0x17 },
    { 16176, 0x93, 0x02, 0x01, 0x23, 0x23, 0x0f, 0x33 },
    { 19200, 0x04, 0x00, 0x01, 0x23, 0x23, 0x12, 0x30 },
    { 22784, 0x94, 0x02, 0x01, 0x25, 0x25, 0x16, 0x10 },
    { 27024, 0x05, 0x00, 0x01, 0x24, 0x24, 0x1a, 0x19 },
    { 32048, 0x95, 0x02, 0x01, 0x26, 0x26, 0x1f, 0x13 },
    { 38016, 0x06, 0x00, 0x01, 0x26, 0x26, 0x25, 0x08 },
    { 45104, 0x96, 0x02, 0x01, 0x28, 0x28, 0x2c, 0x03 },
    { 53488, 0xb6, 0x04, 0x01, 0x28, 0x28, 0x34, 0x0f },
    { 63440, 0x86, 0x06, 0x01, 0x2a, 0x2a, 0x3d, 0x3d },
};

#undef SENSOR_NAME
#define SENSOR_NAME gc5603

#define SensorReg_Read(_reg, _data) (handle->i2c_bus->i2c_rx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorReg_Write(_reg, _data) (handle->i2c_bus->i2c_tx(handle->i2c_bus, &(handle->i2c_cfg), _reg, _data))
#define SensorRegArrayW(_reg, _len) (handle->i2c_bus->i2c_array_tx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))
#define SensorRegArrayR(_reg, _len) (handle->i2c_bus->i2c_array_rx(handle->i2c_bus, &(handle->i2c_cfg), (_reg), (_len)))

static int cus_camsensor_release_handle(ms_cus_sensor* handle);

static int pCus_poweron(ms_cus_sensor* handle, u32 idx)
{
    ISensorIfAPI* sensor_if = handle->sensor_if_api;

    sensor_if->SetIOPad(idx, handle->sif_bus, handle->interface_attr.attr_mipi.mipi_lane_num);
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_216M);
    sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
    sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);

    sensor_if->PowerOff(idx, !handle->pwdn_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->Reset(idx, handle->reset_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->PowerOff(idx, handle->pwdn_POLARITY);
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

    sensor_if->PowerOff(idx, !handle->pwdn_POLARITY);
    sensor_if->Reset(idx, handle->reset_POLARITY);
    SENSOR_USLEEP(1000);
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    sensor_if->MCLK(idx, 0, handle->mclk);
    return SUCCESS;
}

static int pCus_GetSensorID(ms_cus_sensor* handle, u32* id)
{
    int i, n;
    int table_length = ARRAY_SIZE(Sensor_id_table);
    I2C_ARRAY id_from_sensor[ARRAY_SIZE(Sensor_id_table)];

    for (n = 0; n < table_length; ++n) {
        id_from_sensor[n].reg = Sensor_id_table[n].reg;
        id_from_sensor[n].data = 0;
    }

    *id = 0;
    for (n = 0; n < 3; ++n) {
        if (SensorRegArrayR((I2C_ARRAY*)id_from_sensor, table_length) == SUCCESS)
            break;
    }
    if (n == 3)
        return FAIL;

    for (i = 0; i < table_length; ++i) {
        if (id_from_sensor[i].data != Sensor_id_table[i].data)
            return FAIL;
        *id = ((*id) + id_from_sensor[i].data) << 8;
    }
    *id >>= 8;
    return SUCCESS;
}

static int gc5603_SetPatternMode(ms_cus_sensor* handle, u32 mode)
{
    return SUCCESS;
}

static int pCus_init(ms_cus_sensor* handle)
{
    int i, cnt;

    for (i = 0; i < ARRAY_SIZE(Sensor_init_table); i++) {
        if (Sensor_init_table[i].reg == 0xffff) {
            msleep(Sensor_init_table[i].data);
            continue;
        }
        cnt = 0;
        while (SensorReg_Write(Sensor_init_table[i].reg, Sensor_init_table[i].data) != SUCCESS) {
            if (++cnt >= 10)
                return FAIL;
            msleep(10);
        }
    }
    /* The table puts the readout back to its own orientation (M1F1). An
       orientation set and written before a re-init would be lost while
       GetOrien still reported it, so queue it again for the next frame. */
    if (((gc5603_params*)handle->private_data)->orit != CUS_ORIT_M1F1)
        ((gc5603_params*)handle->private_data)->orient_dirty = true;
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
    if (*cur_idx >= handle->video_res_supported.num_res)
        return FAIL;
    *res = &handle->video_res_supported.res[*cur_idx];
    return SUCCESS;
}

static int pCus_SetVideoRes(ms_cus_sensor* handle, u32 res_idx)
{
    if (res_idx >= handle->video_res_supported.num_res)
        return FAIL;
    if (res_idx == 0) {
        handle->video_res_supported.ulcur_res = 0;
        handle->pCus_sensor_init = pCus_init;
    }
    return SUCCESS;
}

/* 0x022c and 0x0063 hold mirror (bit 0) and flip (bit 1) for the array and
   the readout; the setting reads out mirrored and flipped, so M0F0 is 3. The
   vendor's GetOrien always answered M1F1; this one answers what was set. */
static int pCus_GetOrien(ms_cus_sensor* handle, CUS_CAMSENSOR_ORIT* orit)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    *orit = params->orit;
    return SUCCESS;
}

static int pCus_SetOrien(ms_cus_sensor* handle, CUS_CAMSENSOR_ORIT orit)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    u16 bits;

    switch (orit) {
    case CUS_ORIT_M0F0:
        bits = 3;
        break;
    case CUS_ORIT_M1F0:
        bits = 2;
        break;
    case CUS_ORIT_M0F1:
        bits = 1;
        break;
    case CUS_ORIT_M1F1:
        bits = 0;
        break;
    default:
        return SUCCESS;
    }
    memcpy(params->tMirror_reg, mirror_reg, sizeof(mirror_reg));
    memcpy(params->tMirror_end_reg, mirror_end_reg, sizeof(mirror_end_reg));
    params->tMirror_reg[0].data = bits; // 0x022c
    params->tMirror_reg[1].data = bits; // 0x0063
    params->tMirror_reg[18].data = 0x60 | bits; // 0x0a73
    params->orit = orit;
    params->orient_dirty = true;
    return SUCCESS;
}

static int pCus_GetFPS(ms_cus_sensor* handle)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    return params->expo.fps;
}

static void gc5603_set_vts(gc5603_params* params)
{
    u32 vts = params->expo.vts;

    if (params->expo.line > vts - 8)
        vts = params->expo.line + 8;
    params->tVts_reg[0].data = (vts >> 8) & 0x3f;
    params->tVts_reg[1].data = vts & 0xff;
}

static int pCus_SetFPS(ms_cus_sensor* handle, u32 fps)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;

    if (fps >= 5 && fps <= 30) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps * 30) / fps;
    } else if (fps >= 5000 && fps <= 30000) {
        params->expo.fps = fps;
        params->expo.vts = (vts_30fps * 30000) / fps;
    } else {
        return FAIL;
    }
    gc5603_set_vts(params);
    params->dirty = true;
    return SUCCESS;
}

static int pCus_AEStatusNotify(ms_cus_sensor* handle, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;

    int ret = SUCCESS;

    if (status != CUS_FRAME_ACTIVE)
        return SUCCESS;
    /* A batch the bus did not take stays queued and goes again next frame. */
    if (params->orient_dirty) {
        if (SensorRegArrayW((I2C_ARRAY*)params->tMirror_reg, ARRAY_SIZE(mirror_reg)) == SUCCESS) {
            msleep(20);
            if (SensorRegArrayW((I2C_ARRAY*)params->tMirror_end_reg, ARRAY_SIZE(mirror_end_reg)) == SUCCESS)
                params->orient_dirty = false;
        }
        if (params->orient_dirty)
            ret = FAIL;
    }
    if (params->dirty) {
        int ok = SensorRegArrayW((I2C_ARRAY*)params->tGain_reg, ARRAY_SIZE(gain_reg)) == SUCCESS;
        ok &= SensorRegArrayW((I2C_ARRAY*)params->tExpo_reg, ARRAY_SIZE(expo_reg)) == SUCCESS;
        ok &= SensorRegArrayW((I2C_ARRAY*)params->tVts_reg, ARRAY_SIZE(vts_reg)) == SUCCESS;
        if (ok)
            params->dirty = false;
        else
            ret = FAIL;
    }
    return ret;
}

static int pCus_GetAEUSecs(ms_cus_sensor* handle, u32* us)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    u32 lines = (params->tExpo_reg[0].data & 0xff) | ((params->tExpo_reg[1].data << 8) & 0x3f00);

    *us = (lines * Preview_line_period) / 1000;
    return SUCCESS;
}

static int pCus_SetAEUSecs(ms_cus_sensor* handle, u32 us)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    u32 lines;

    /* what GetAEMinMaxUSecs promises; past it the 14-bit exposure and
       frame-length fields would wrap */
    if (us > 1000000 / Preview_MIN_FPS)
        us = 1000000 / Preview_MIN_FPS;
    lines = (1000 * us) / Preview_line_period;
    if (lines < 1)
        lines = 1;
    params->expo.line = lines;
    params->tExpo_reg[0].data = lines & 0xff;
    params->tExpo_reg[1].data = (lines >> 8) & 0x3f;
    gc5603_set_vts(params);
    params->dirty = true;
    return SUCCESS;
}

static int pCus_GetAEGain(ms_cus_sensor* handle, u32* gain)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    u32 again = 1024, dgain;
    int i;

    for (i = 0; i < GAIN_STEPS; i++) {
        if (gain_table[i].reg00b8 == params->tGain_reg[7].data && gain_table[i].reg00b9 == params->tGain_reg[8].data) {
            again = gain_table[i].gain;
            break;
        }
    }
    dgain = ((params->tGain_reg[9].data & 0xf) << 6) + (params->tGain_reg[10].data >> 2);
    *gain = (again * dgain) >> 6;
    return SUCCESS;
}

static void gc5603_write_blc(ms_cus_sensor* handle, u16 r455, u16 r451)
{
    SensorReg_Write(0x0455, r455);
    SensorReg_Write(0x0456, r455);
    SensorReg_Write(0x0451, r451);
    SensorReg_Write(0x0452, r451);
}

/* Black-level offsets for temperature step `level` at `gain`, as the vendor
   driver sets them. Steps 3..6 are the hot ones; 0 and 2 serve the readings
   (11,27] with no step in force and (27,40]. Returns false from 80x up,
   where the vendor leaves the registers as they are. */
static bool gc5603_blc_for(u8 level, u32 gain, u16* r455, u16* r451)
{
    static const struct {
        u16 r455;
        u16 r451;
    } blc[7][3] = {
        // gain: 16x-32x     32x-64x     64x-80x      (below 16x: 4, 0)
        [0] = { { 3, 0xf0 }, { 3, 0x80 }, { 3, 0x60 } },
        [2] = { { 3, 0xe0 }, { 3, 0x60 }, { 2, 0xc0 } },
        [3] = { { 3, 0x50 }, { 3, 0x10 }, { 2, 0x90 } },
        [4] = { { 3, 0x10 }, { 2, 0xb0 }, { 2, 0x70 } },
        [5] = { { 2, 0xe0 }, { 2, 0x90 }, { 2, 0x50 } },
        [6] = { { 2, 0xc0 }, { 2, 0x50 }, { 2, 0x30 } },
    };
    int band;

    if (gain < 16 * 1024) {
        *r455 = 4;
        *r451 = 0;
        return true;
    }
    if (gain < 32 * 1024)
        band = 0;
    else if (gain < 64 * 1024)
        band = 1;
    else if (gain < 80 * 1024)
        band = 2;
    else
        return false;
    *r455 = blc[level][band].r455;
    *r451 = blc[level][band].r451;
    return true;
}

/*
 * The sensor's temperature reading is 0x0414:0x0410. Above 40 it steps the
 * black-level offsets (0x0455/0x0456, 0x0451/0x0452) through levels 3..6 with
 * the gain, and while hot (reading over 28) it takes one analog gain step a
 * call away from AE, down to 17 of the 26; cool again (15 or less) it gives
 * them back. Under 5 it drops the compensation altogether. The thresholds and
 * values are the vendor driver's; the steps between them are not documented.
 */
static void gc5603_temperature(ms_cus_sensor* handle, gc5603_params* params, u32 gain)
{
    I2C_ARRAY t[2] = { { 0x0410, 0 }, { 0x0414, 0 } };
    u16 lo, hi, temp, r455, r451;
    u8 level = 0;

    /* No reading, no change: a failed read would look like a cold sensor
       and lift the hot cap. The next gain update samples again. */
    if (SensorReg_Read(t[0].reg, &t[0].data) != SUCCESS || SensorReg_Read(t[1].reg, &t[1].data) != SUCCESS)
        return;
    lo = t[0].data;
    hi = t[1].data;
    temp = (hi << 8) | lo;

    if (hi == 1 && lo > 0x20)
        level = 6;
    else if (hi == 0 && lo > 0x45)
        level = 5;
    else if (hi == 0 && lo > 0x33)
        level = 4;
    else if (hi == 0 && lo > 0x28)
        level = 3;

    if (level) {
        params->temp_level = level;
        params->temp_active = 1;
        if (gc5603_blc_for(level, gain, &r455, &r451))
            gc5603_write_blc(handle, r455, r451);
        else
            goto limit;
    } else if (hi == 0 && lo > 27) {
        if (gc5603_blc_for(2, gain, &r455, &r451))
            gc5603_write_blc(handle, r455, r451);
    } else if (hi == 0 && lo > 11) {
        if (!params->temp_active) {
            if (gc5603_blc_for(0, gain, &r455, &r451))
                gc5603_write_blc(handle, r455, r451);
            else
                goto release;
        } else if (params->temp_level >= 3 && params->temp_level <= 6) {
            if (gc5603_blc_for(params->temp_level, gain, &r455, &r451))
                gc5603_write_blc(handle, r455, r451);
            else
                goto limit;
        } else {
            goto limit;
        }
    }

    if (params->temp_active == 1)
        goto limit;
    if (params->temp_active != 0)
        return;
release:
    if (hi == 0 && lo <= 5) {
        params->gain_steps = GAIN_STEPS;
        params->temp_level = 0;
        params->temp_active = 0;
        gc5603_write_blc(handle, 4, 0);
    }
    return;
limit:
    if (temp > 28) {
        if (params->gain_steps > 17)
            params->gain_steps--;
    } else if (temp <= 15) {
        if (params->gain_steps < GAIN_STEPS) {
            params->gain_steps++;
        } else {
            params->temp_active = 0;
            goto release;
        }
    }
}

static int pCus_SetAEGain(ms_cus_sensor* handle, u32 gain)
{
    gc5603_params* params = (gc5603_params*)handle->private_data;
    u32 dgain;
    int i, top, idx;

    params->expo.final_gain = gain;
    gc5603_temperature(handle, params, gain);

    if (gain < 0x2000)
        params->temp_active = 0;
    if (gain > SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;
    if (gain < 1024)
        gain = 1024;

    top = params->gain_steps - 1;
    idx = top;
    for (i = 0; i < top; i++) {
        if (gain >= gain_table[i].gain && gain < gain_table[i + 1].gain) {
            idx = i;
            break;
        }
    }

    dgain = (gain << 6) / gain_table[idx].gain;
    if (dgain > 128)
        dgain = 128;

    params->tGain_reg[0].data = 0x2d;
    params->tGain_reg[1].data = gain_table[idx].reg0614;
    params->tGain_reg[2].data = gain_table[idx].reg0615;
    params->tGain_reg[3].data = gain_table[idx].reg0225;
    params->tGain_reg[4].data = 0x28;
    params->tGain_reg[5].data = gain_table[idx].reg1467;
    params->tGain_reg[6].data = gain_table[idx].reg1468;
    params->tGain_reg[7].data = gain_table[idx].reg00b8;
    params->tGain_reg[8].data = gain_table[idx].reg00b9;
    params->tGain_reg[9].data = dgain >> 6;
    params->tGain_reg[10].data = (dgain << 2) & 0xff;
    params->dirty = true;
    return SUCCESS;
}

static int pCus_GetAEMinMaxUSecs(ms_cus_sensor* handle, u32* min, u32* max)
{
    *min = 30;
    *max = 1000000 / Preview_MIN_FPS;
    return SUCCESS;
}

static int pCus_GetAEMinMaxGain(ms_cus_sensor* handle, u32* min, u32* max)
{
    *min = handle->sat_mingain;
    *max = SENSOR_MAX_GAIN;
    return SUCCESS;
}

static int gc5603_GetShutterInfo(struct __ms_cus_sensor* handle, CUS_SHUTTER_INFO* info)
{
    info->max = 1000000000 / Preview_MIN_FPS;
    info->min = Preview_line_period;
    info->step = Preview_line_period;
    return SUCCESS;
}

static int pCus_setCaliData_gain_linearity(ms_cus_sensor* handle, CUS_GAIN_GAP_ARRAY* pArray, u32 num)
{
    return SUCCESS;
}

int cus_camsensor_init_handle(ms_cus_sensor* drv_handle)
{
    ms_cus_sensor* handle = drv_handle;
    gc5603_params* params;

    if (!handle)
        return FAIL;
    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }
    params = (gc5603_params*)handle->private_data;
    memcpy(params->tGain_reg, gain_reg, sizeof(gain_reg));
    memcpy(params->tExpo_reg, expo_reg, sizeof(expo_reg));
    memcpy(params->tVts_reg, vts_reg, sizeof(vts_reg));
    memcpy(params->tMirror_reg, mirror_reg, sizeof(mirror_reg));
    memcpy(params->tMirror_end_reg, mirror_end_reg, sizeof(mirror_end_reg));

    strcpy(handle->model_id, "gc5603_MIPI");

    handle->isp_type = SENSOR_ISP_TYPE;
    handle->sif_bus = SENSOR_IFBUS_TYPE;
    handle->data_prec = SENSOR_DATAPREC;
    handle->data_mode = SENSOR_DATAMODE;
    handle->bayer_id = SENSOR_BAYERID;
    handle->RGBIR_id = SENSOR_RGBIRID;
    handle->orient = SENSOR_ORIT;
    handle->interface_attr.attr_mipi.mipi_lane_num = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order = 0;
    handle->interface_attr.attr_mipi.mipi_hsync_mode = SENSOR_MIPI_HSYNC_MODE;
    handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->video_res_supported.num_res = 1;
    handle->video_res_supported.ulcur_res = 0;
    handle->video_res_supported.res[0].width = Preview_WIDTH;
    handle->video_res_supported.res[0].height = Preview_HEIGHT;
    handle->video_res_supported.res[0].max_fps = Preview_MAX_FPS;
    handle->video_res_supported.res[0].min_fps = Preview_MIN_FPS;
    handle->video_res_supported.res[0].crop_start_x = 0;
    handle->video_res_supported.res[0].crop_start_y = 0;
    handle->video_res_supported.res[0].nOutputWidth = Preview_WIDTH;
    handle->video_res_supported.res[0].nOutputHeight = Preview_HEIGHT;
    sprintf(handle->video_res_supported.res[0].strResDesc, "2960x1666@30fps");

    handle->i2c_cfg.mode = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt = SENSOR_I2C_FMT;
    handle->i2c_cfg.address = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed = SENSOR_I2C_SPEED;

    handle->mclk = Preview_MCLK_SPEED;

    handle->pwdn_POLARITY = SENSOR_PWDN_POL;
    handle->reset_POLARITY = SENSOR_RST_POL;
    handle->VSYNC_POLARITY = SENSOR_VSYNC_POL;
    handle->HSYNC_POLARITY = SENSOR_HSYNC_POL;
    handle->PCLK_POLARITY = SENSOR_PCLK_POL;

    handle->ae_gain_delay = 2;
    handle->ae_shutter_delay = 2;
    handle->ae_gain_ctrl_num = 1;
    handle->ae_shutter_ctrl_num = 1;
    handle->sat_mingain = 1024;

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
    handle->pCus_sensor_SetPatternMode = gc5603_SetPatternMode;
    handle->pCus_sensor_AEStatusNotify = pCus_AEStatusNotify;
    handle->pCus_sensor_GetAEUSecs = pCus_GetAEUSecs;
    handle->pCus_sensor_SetAEUSecs = pCus_SetAEUSecs;
    handle->pCus_sensor_GetAEGain = pCus_GetAEGain;
    handle->pCus_sensor_SetAEGain = pCus_SetAEGain;
    handle->pCus_sensor_GetAEMinMaxGain = pCus_GetAEMinMaxGain;
    handle->pCus_sensor_GetAEMinMaxUSecs = pCus_GetAEMinMaxUSecs;
    handle->pCus_sensor_setCaliData_gain_linearity = pCus_setCaliData_gain_linearity;
    handle->pCus_sensor_GetShutterInfo = gc5603_GetShutterInfo;

    params->expo.vts = vts_30fps;
    params->expo.fps = 30;
    params->expo.line = 100;
    params->dirty = false;
    params->orient_dirty = false;
    params->orit = CUS_ORIT_M1F1; // the setting's own readout, before any SetOrien
    params->gain_steps = GAIN_STEPS;
    params->temp_level = 0;
    params->temp_active = 0;
    return SUCCESS;
}

int cus_camsensor_release_handle(ms_cus_sensor* handle)
{
    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(gc5603,
    cus_camsensor_init_handle,
    NULL,
    NULL,
    gc5603_params);
