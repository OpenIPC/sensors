#ifndef _SENSOR_I2C_API_H_
#define _SENSOR_I2C_API_H_

#include <linux/types.h>

struct _version_info
{
    u16 major;
    u16 minor;
} __attribute__((packed));

typedef struct _version_info version_info;

struct _I2C_ARRAY
{
    u16 reg;
    u16 data;
};

typedef struct _I2C_ARRAY I2C_ARRAY;

struct _I2C_ARRAY_BURST
{
    u16 reg;
    void *data;
};

typedef struct _I2C_ARRAY_BURST I2C_ARRAY_BURST;

typedef enum
{
    I2C_RW_R = 0,
    I2C_RW_W = 1,
} I2C_RW;

struct _I2C_CPX_ARRAY
{
    I2C_RW rw;
    u16 reg;
    u16 data;
} __attribute__((packed));

typedef struct _I2C_CPX_ARRAY I2C_CPX_ARRAY;

typedef enum
{
    I2C_FMT_A8D8 = 0,
    I2C_FMT_A16D8 = 1,
    I2C_FMT_A8D16 = 2,
    I2C_FMT_A16D16 = 3,
    I2C_FMT_END = 4,
} ISP_I2C_FMT;

typedef enum
{
    I2C_LEGACY_MODE = 0,
    I2C_NORMAL_MODE = 1,
} ISP_I2C_MODE;

struct _app_i2c_cfg
{
    ISP_I2C_MODE mode;
    ISP_I2C_FMT fmt;
    u32 speed;
    u16 address;
    u16 reserved;
} __attribute__((packed));

typedef struct _app_i2c_cfg app_i2c_cfg;

struct _i2c_handle_t
{
    version_info version __attribute__((aligned(1)));
    void *pdata;
    u32 device_type;
    u32 nSensorID;
    int (*i2c_open)(struct _i2c_handle_t *, app_i2c_cfg *);
    int (*i2c_close)(struct _i2c_handle_t *);
    int (*i2c_tx)(struct _i2c_handle_t *, app_i2c_cfg *, u16, u16);
    int (*i2c_rx)(struct _i2c_handle_t *, app_i2c_cfg *, u16, volatile u16 *);
    int (*i2c_array_tx)(struct _i2c_handle_t *, app_i2c_cfg *, I2C_ARRAY *, u32);
    int (*i2c_burst_tx)(struct _i2c_handle_t *, app_i2c_cfg *, I2C_ARRAY_BURST *, u32);
    int (*i2c_burst_rx)(struct _i2c_handle_t *, app_i2c_cfg *, I2C_ARRAY_BURST *, u32);
    int (*i2c_array_rx)(struct _i2c_handle_t *, app_i2c_cfg *, I2C_ARRAY *, u32);
    int (*i2c_array_rw)(struct _i2c_handle_t *, app_i2c_cfg *, I2C_CPX_ARRAY *, u32);
} __attribute__((aligned(4)));

typedef struct _i2c_handle_t i2c_handle_t;

#endif
