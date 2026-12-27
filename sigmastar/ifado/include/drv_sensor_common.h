#ifndef _DRV_SENSOR_COMMON_H_
#define _DRV_SENSOR_COMMON_H_

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "cam_os_wrapper.h"
#include "drv_sensor.h"

#define SENSOR_OK   0
#define SENSOR_FAIL (-1)

#define SENSOR_REG_DELAY 0xffff

#define SENSOR_INPUT_FORMAT_YUV 0
#define SENSOR_INPUT_FORMAT_RGB 1

#define SENSOR_HANDLE_VER_MAJOR 2
#define SENSOR_HANDLE_VER_MINOR 2
#define SENSOR_IF_VER_MAJOR     2
#define SENSOR_IF_VER_MINOR     1
#define SENSOR_I2C_VER_MAJOR    1
#define SENSOR_I2C_VER_MINOR    1

#define SENSOR_REG_WRITE(handle, reg, data) \
    ((handle)->i2c_bus->i2c_tx((handle)->i2c_bus, &(handle)->i2c_cfg, reg, data))
#define SENSOR_REG_ARRAY_WRITE(handle, regs) \
    ((handle)->i2c_bus->i2c_array_tx((handle)->i2c_bus, &(handle)->i2c_cfg, regs, ARRAY_SIZE(regs)))
#define SENSOR_REG_ARRAY_READ(handle, regs) \
    ((handle)->i2c_bus->i2c_array_rx((handle)->i2c_bus, &(handle)->i2c_cfg, regs, ARRAY_SIZE(regs)))

static int lane_num = 2;
module_param(lane_num, int, 0660);
MODULE_PARM_DESC(lane_num, "sensor output lane number");

static int hdr_lane_num = 4;
module_param(hdr_lane_num, int, 0660);
MODULE_PARM_DESC(hdr_lane_num, "sensor output lane number");

static ulong i2c_slave_id;
module_param(i2c_slave_id, ulong, 0660);
MODULE_PARM_DESC(i2c_slave_id, "sensor i2c slave id");

static int mipi_user_def;
module_param(mipi_user_def, int, 0660);
MODULE_PARM_DESC(mipi_user_def, "sony mipi sensor user_def 1: PDAF; 2 Gyro");

static int sensor_rst_pol = CUS_CLK_POL_POS;
module_param(sensor_rst_pol, int, 0660);
MODULE_PARM_DESC(sensor_rst_pol, "sensor reset pin level which can make sensor in reset state");

static int chmap;
module_param(chmap, int, 0660);
MODULE_PARM_DESC(chmap, "VIF channel mapping");

static char *mclk;
module_param(mclk, charp, 0660);
MODULE_PARM_DESC(mclk, "Assign MCLK instead of the one the sensor needs");

static inline CUS_MCLK_FREQ sensor_mclk(ss_cus_sensor *handle)
{
    static const struct
    {
        const char   *name;
        CUS_MCLK_FREQ freq;
    } table[] = {
        {"27M", CUS_CMU_CLK_27MHZ}, {"12M", CUS_CMU_CLK_12MHZ}, {"36M", CUS_CMU_CLK_36MHZ},
        {"48M", CUS_CMU_CLK_48MHZ}, {"54M", CUS_CMU_CLK_54MHZ}, {"24M", CUS_CMU_CLK_24MHZ},
        {"37.125M", CUS_CMU_CLK_37P125MHZ},
    };
    u32 i;

    for (i = 0; mclk && i < ARRAY_SIZE(table); i++)
    {
        if (!strcmp(mclk, table[i].name))
        {
            return table[i].freq;
        }
    }

    return handle->mclk;
}

static inline int sensor_write_table(ss_cus_sensor *handle, const I2C_ARRAY *regs, u32 count)
{
    u32 i, retry;

    for (i = 0; i < count; i++)
    {
        if (regs[i].reg == SENSOR_REG_DELAY)
        {
            CamOsMsSleep(regs[i].data);
            continue;
        }

        for (retry = 10; SENSOR_REG_WRITE(handle, regs[i].reg, regs[i].data) != SENSOR_OK; CamOsMsSleep(10))
        {
            if (!--retry)
            {
                return SENSOR_FAIL;
            }
        }
    }

    return SENSOR_OK;
}

static inline int sensor_get_res_num(ss_cus_sensor *handle, u32 *num)
{
    *num = handle->video_res_supported.num_res;
    return SENSOR_OK;
}

static inline int sensor_get_res(ss_cus_sensor *handle, u32 idx, cus_camsensor_res **res)
{
    if (idx >= handle->video_res_supported.num_res)
    {
        return SENSOR_FAIL;
    }

    *res = &handle->video_res_supported.res[idx];
    return SENSOR_OK;
}

static inline int sensor_get_cur_res(ss_cus_sensor *handle, u32 *idx, cus_camsensor_res **res)
{
    *idx = handle->video_res_supported.ulcur_res;
    return sensor_get_res(handle, *idx, res);
}

static inline int sensor_power_on(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif   = handle->sensor_if_api;
    u8            lanes = handle->interface_attr.attr_mipi.mipi_lane_num;

    sif->Reset(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);
    sif->PowerOff(idx, CUS_CLK_POL_POS);
    CamOsUsSleep(1000);

    sif->MCLK(idx, 1, sensor_mclk(handle));
    sif->SetIOPad(idx, handle->sif_bus, lanes);
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_216M);
    sif->SetCSI_Lane(idx, lanes, 1);
    sif->SetCSI_LongPacketType(idx, 0, 0x1c00, 0);

    sif->PowerOff(idx, CUS_CLK_POL_NEG);
    CamOsMsSleep(1);
    sif->Reset(idx, CUS_CLK_POL_NEG);
    CamOsMsSleep(1);

    return SENSOR_OK;
}

static inline int sensor_power_off(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sif = handle->sensor_if_api;

    sif->PowerOff(idx, CUS_CLK_POL_POS);
    CamOsMsSleep(1);
    sif->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    sif->MCLK(idx, 0, sensor_mclk(handle));

    return SENSOR_OK;
}

#define SENSOR_DRV_MODULE(sensor_name, sensor_desc, init_handle, params_type)                                   \
    static params_type *sensor_params[SENSOR_PAD_NUM];                                                          \
                                                                                                                \
    static void sensor_release_pads(void)                                                                       \
    {                                                                                                           \
        int pad;                                                                                                \
                                                                                                                \
        for (pad = 0; pad < SENSOR_PAD_NUM; pad++)                                                              \
        {                                                                                                       \
            if (sensor_params[pad])                                                                             \
            {                                                                                                   \
                DRV_SENSOR_IF_Release(pad);                                                                     \
                kfree(sensor_params[pad]);                                                                      \
                sensor_params[pad] = NULL;                                                                      \
            }                                                                                                   \
        }                                                                                                       \
    }                                                                                                           \
                                                                                                                \
    static int __init sensor_module_init(void)                                                                  \
    {                                                                                                           \
        params_type *params;                                                                                    \
        int          pad;                                                                                       \
                                                                                                                \
        if (DRV_SENSOR_IF_SensorHandleVer(SENSOR_HANDLE_VER_MAJOR, SENSOR_HANDLE_VER_MINOR) == SENSOR_FAIL      \
            || DRV_SENSOR_IF_SensorIFVer(SENSOR_IF_VER_MAJOR, SENSOR_IF_VER_MINOR) == SENSOR_FAIL               \
            || DRV_SENSOR_IF_SensorI2CVer(SENSOR_I2C_VER_MAJOR, SENSOR_I2C_VER_MINOR) == SENSOR_FAIL)           \
        {                                                                                                       \
            return -EINVAL;                                                                                     \
        }                                                                                                       \
                                                                                                                \
        for (pad = 0; pad < SENSOR_PAD_NUM; pad++)                                                              \
        {                                                                                                       \
            if (!(chmap & BIT(pad)))                                                                            \
            {                                                                                                   \
                continue;                                                                                       \
            }                                                                                                   \
                                                                                                                \
            params = kzalloc(sizeof(*params), GFP_KERNEL);                                                      \
            if (!params)                                                                                        \
            {                                                                                                   \
                sensor_release_pads();                                                                          \
                return -ENOMEM;                                                                                 \
            }                                                                                                   \
                                                                                                                \
            if (DRV_SENSOR_IF_RegisterSensorDriverEx(pad, init_handle, params) != SENSOR_OK)                    \
            {                                                                                                   \
                kfree(params);                                                                                  \
                sensor_release_pads();                                                                          \
                return -EBUSY;                                                                                  \
            }                                                                                                   \
                                                                                                                \
            sensor_params[pad] = params;                                                                        \
            DRV_SENSOR_IF_RegisterSensorI2CSlaveID(pad, (u8)(i2c_slave_id >> (pad * 8)));                       \
            pr_info("Connect " sensor_name " linear to sensor pad %d\n", pad);                                  \
        }                                                                                                       \
                                                                                                                \
        return 0;                                                                                               \
    }                                                                                                           \
                                                                                                                \
    static void __exit sensor_module_exit(void)                                                                 \
    {                                                                                                           \
        sensor_release_pads();                                                                                  \
    }                                                                                                           \
                                                                                                                \
    module_init(sensor_module_init);                                                                            \
    module_exit(sensor_module_exit);                                                                            \
    MODULE_DESCRIPTION(sensor_desc);                                                                            \
    MODULE_AUTHOR("OpenIPC");                                                                                   \
    MODULE_LICENSE("GPL")

#endif
