/*
 * sensor_imx335_mipi.c- Sgs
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

#ifdef __cplusplus
extern "C"
{
#endif

#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>
#include <drv_sensor.h>

#ifdef __cplusplus
}
#endif

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(IMX335_HDR);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

#define SENSOR_CHANNEL_MODE            CUS_SENSOR_CHANNEL_MODE_REALTIME_NORMAL
#define SENSOR_CHANNEL_MODE_SONY_DOL   CUS_SENSOR_CHANNEL_MODE_RAW_STORE_HDR

#define ENABLE            1
#define DISABLE           0
#undef SENSOR_DBG
#define SENSOR_DBG        0

#define DEBUG_INFO        0

#if SENSOR_DBG == 1
#elif SENSOR_DBG == 0
#endif

#define SENSOR_MIPI_LANE_NUM        (lane_num)          //IMX335 Linear mode supports MIPI 2/4 Lane
#define SENSOR_MIPI_LANE_NUM_DOL    (4) //(hdr_lane_num)//IMX335 DOL mode supports MIPI 4 Lane

#define SENSOR_IFBUS_TYPE           CUS_SENIF_BUS_MIPI  //CFG //CUS_SENIF_BUS_PARL, CUS_SENIF_BUS_MIPI
#define SENSOR_DATAPREC             CUS_DATAPRECISION_10
#define SENSOR_DATAPREC_DOL         CUS_DATAPRECISION_10
#define SENSOR_BAYERID              CUS_BAYER_RG         //0h: CUS_BAYER_RG, 1h: CUS_BAYER_GR, 2h: CUS_BAYER_BG, 3h: CUS_BAYER_GB
#define SENSOR_BAYERID_HDR_DOL      CUS_BAYER_RG
#define SENSOR_RGBIRID              CUS_RGBIR_NONE
#define SENSOR_ORIT                 CUS_ORIT_M0F0        //CUS_ORIT_M0F0, CUS_ORIT_M1F0, CUS_ORIT_M0F1, CUS_ORIT_M1F1,

#define Preview_MCLK_SPEED          CUS_CMU_CLK_27MHZ    //CUS_CMU_CLK_24MHZ //CUS_CMU_CLK_37P125MHZ//CUS_CMU_CLK_27MHZ
#define Preview_MCLK_SPEED_HDR_DOL  CUS_CMU_CLK_27MHZ

#define SENSOR_I2C_ADDR              0x34                //I2C slave address
#define SENSOR_I2C_SPEED             300000              //200000 //300000 //240000                  //I2C speed, 60000~320000
#define SENSOR_I2C_LEGACY            I2C_NORMAL_MODE     //usally set CUS_I2C_NORMAL_MODE,  if use old OVT I2C protocol=> set CUS_I2C_LEGACY_MODE
#define SENSOR_I2C_FMT               I2C_FMT_A16D8       //CUS_I2C_FMT_A8D8, CUS_I2C_FMT_A8D16, CUS_I2C_FMT_A16D8, CUS_I2C_FMT_A16D16

#define SENSOR_PWDN_POL              CUS_CLK_POL_NEG     // if PWDN pin High can makes sensor in power down, set CUS_CLK_POL_POS
#define SENSOR_RST_POL               CUS_CLK_POL_NEG     // if RESET pin High can makes sensor in reset state, set CUS_CLK_POL_NEG
#define SENSOR_VSYNC_POL             CUS_CLK_POL_NEG     // if VSYNC pin High and data bus have data, set CUS_CLK_POL_POS
#define SENSOR_HSYNC_POL             CUS_CLK_POL_NEG     // if HSYNC pin High and data bus have data, set CUS_CLK_POL_POS
#define SENSOR_PCLK_POL              CUS_CLK_POL_NEG     // depend on sensor setting, sometimes need to try CUS_CLK_POL_POS or CUS_CLK_POL_NEG

#undef SENSOR_NAME
#define SENSOR_NAME     IMX335

static struct {     // LINEAR
    enum {LINEAR_RES_1 = 0, LINEAR_RES_2, LINEAR_RES_END}mode;
    struct _senout{
        s32 width, height, min_fps, max_fps;
    }senout;
    struct _sensif{
        s32 crop_start_X, crop_start_y, preview_w, preview_h;
    }senif;
    struct _senstr{
        const char* strResDesc;
    }senstr;
}imx335_mipi_linear[] = {
    {LINEAR_RES_1, {2592, 1944, 3, 25}, {0, 0, 2592, 1944}, {"2592x1944@25fps"}},
    {LINEAR_RES_2, {2592, 1944, 3, 30}, {0, 0, 2592, 1944}, {"2592x1944@30fps"}}, // Modify it
};

static struct {     // HDR
    enum {HDR_RES_1 = 0, HDR_RES_2, HDR_RES_3, HDR_RES_END}mode;
    struct _hsenout{
        s32 width, height, min_fps, max_fps;
    }senout;
    struct _hsensif{
        s32 crop_start_X, crop_start_y, preview_w, preview_h;
    }senif;
    struct _hsenstr{
        const char* strResDesc;
    }senstr;
}imx335_mipi_hdr[] = {
    {HDR_RES_1, {2592, 1944, 3, 25}, {4, 0, 2592, 1944}, {"2592x1944@25fps_HDR"}}, // Modify it
    {HDR_RES_2, {2592, 1944, 3, 20}, {4, 0, 2592, 1944}, {"2592x1944@20fps_HDR"}}, // Modify it
    {HDR_RES_3, {2592, 1944, 3, 30}, {4, 0, 2592, 1944}, {"2592x1944@30fps_HDR"}}, // Modify it
};

#define IMX335_HDR_BRL                              2228

static u32 imx335_mipi_vts_30fps = 4950;
static u32 Preview_MAX_FPS = 25;
u32 imx335_mipi_Preview_line_period = 8080;
u32 imx335_mipi_Preview_line_period_HDR_DOL = 9411;
static u32 imx335_mipi_vts_30fps_HDR_DOL = 4250;

#define SENSOR_MAX_GAIN                             (1412 * 1024)        // max sensor again, a-gain * conversion-gain*d-gain
#define SENSOR_MIN_GAIN                             (1 * 1024)
#define SENSOR_GAIN_DELAY_FRAME_COUNT               (2)
#define SENSOR_SHUTTER_DELAY_FRAME_COUNT            (2)
#define SENSOR_GAIN_DELAY_FRAME_COUNT_HDR_DOL       (1)
#define SENSOR_SHUTTER_DELAY_FRAME_COUNT_HDR_DOL    (2)

#define REG_MIRROR                                  0x304E
#define REG_FLIP                                    0x304F
#define SENSOR_NOR                                  0x0
#define MIRROR_EN                                   0x1 << (0)
#define FLIP_EN                                     0x1 << (0)

#if defined (SENSOR_MODULE_VERSION)
#define TO_STR_NATIVE(e) #e
#define TO_STR_PROXY(m, e) m(e)
#define MACRO_TO_STRING(e) TO_STR_PROXY(TO_STR_NATIVE, e)
static char *sensor_module_version = MACRO_TO_STRING(SENSOR_MODULE_VERSION);
module_param(sensor_module_version, charp, S_IRUGO);
#endif

static int pCus_SetAEUSecs(ss_cus_sensor *handle, u32 us);
static int pCus_SetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit);
static int pCus_SetAEUSecsHDR_DOL_SEF1(ss_cus_sensor *handle, u32 us);
static int pCus_SetAEUSecsHDR_DOL_LEF(ss_cus_sensor *handle, u32 us);

typedef struct {
    struct {
        u16 pre_div0;
        u16 div124;
        u16 div_cnt7b;
        u16 sdiv0;
        u16 mipi_div0;
        u16 r_divp;
        u16 sdiv1;
        u16 r_seld5;
        u16 r_sclk_dac;
        u16 sys_sel;
        u16 pdac_sel;
        u16 adac_sel;
        u16 pre_div_sp;
        u16 r_div_sp;
        u16 div_cnt5b;
        u16 sdiv_sp;
        u16 div12_sp;
        u16 mipi_lane_sel;
        u16 div_dac;
    } clk_tree;
    struct {
        bool bVideoMode;
        u16 res_idx;
        CUS_CAMSENSOR_ORIT  orit;
    } res;
    struct {
        float sclk;
        u32 hts;
        u32 vts;
        u32 ho;
        u32 xinc;
        u32 line_freq;
        u32 us_per_line;
        u32 final_us;
        u32 final_gain;
        u32 final_gain_sef;
        u32 back_pv_us;
        u32 fps;
        u32 preview_fps;
        u32 expo_lines;
        u32 expo_lef_us;
        u32 expo_sef_us;
    } expo;
    u32 max_rhs1;
    int sen_init;
    int still_min_fps;
    int video_min_fps;
    bool dirty;
    bool orien_dirty;
    I2C_ARRAY tVts_reg[3];
    I2C_ARRAY tGain_reg[2];
    I2C_ARRAY tExpo_reg[3];
    I2C_ARRAY tExpo_shr_dol1_reg[3];
    I2C_ARRAY tExpo_rhs1_reg[3];
    I2C_ARRAY tGain_hdr_dol_lef_reg[2];
    I2C_ARRAY tGain_hdr_dol_sef_reg[2];
    CUS_CLK_POL pwdn_POLARITY;
    CUS_CLK_POL reset_POLARITY;
} imx335_params;

const static I2C_ARRAY imx335_mipi_Sensor_init_table_2lane_5m25fps[] =
{
    /*"IMX335LQN All-pixel scan CSI-2_2lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode 25fps"*/
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},  //BCWAIT_TIME
    {0x300D,0x2E},  //CPWAIT_TIME
    {0x3030,0x56},  //VMAX //101Dh: 4125 //1518h: 5400
    {0x3031,0x13},  //VMAX
    {0x3032,0x00},  //VMAX
    {0x3034,0x58},  //HMAX //2D0h: 720  //226h: 550
    {0x3035,0x02},  //HMAX
    {0x3050,0x00},  //ADBIT
    {0x314C,0xB0},  //INCKSEL1
    {0x315A,0x02},  //INCKSEL2
    {0x3168,0x8F},  //INCKSEL3
    {0x316A,0x7E},  //INCKSEL4
    {0x319D,0x00},  //MDBIT 0:10Bit  1:12Bit
    {0x31A0,0x2A},  //XH&VSOUTSEL
    {0x31A1,0x00},  //XVS/XHS pin setting
    {0x31A4,0x00},  //PULSE1_UP
    {0x31A5,0x00},  //PULSE1_UP
    {0x31A6,0x00},  //PULSE1_UP
    {0x31A8,0x00},  //PULSE1EN/PULSE1_POL
    {0x31AC,0x00},  //PULSE1_DN
    {0x31AD,0x00},  //PULSE1_DN
    {0x31AE,0x00},  //PULSE1_DN
    {0x31D4,0x00},  //XVSLNG
    {0x31D5,0x00},  //XHSLNG
    {0x31D7,0x00},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341C,0xFF},  //ADBIT1 10Bit:0x01FF  12Bit:0x0047
    {0x341D,0x01},  //ADBIT1 10Bit:0x01FF  12Bit:0x0047
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375D,0x00},
    {0x375E,0x00},
    {0x375F,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3A01,0x01},  //LANEMODE 0x03:4Lane  0x01:2Lane
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_2lane_5m30fps[] =
{
    /*"IMX335LQN All-pixel scan CSI-2_2lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode 30fps"*/
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},  //BCWAIT_TIME
    {0x300D,0x2E},  //CPWAIT_TIME
    {0x3030,0x1D},  //VMAX //1194 :4500 //101D: 4125
    {0x3031,0x10},  //VMAX
    {0x3032,0x00},  //VMAX
    {0x3034,0x58},  //HMAX //2D0h: 720  //226h: 550
    {0x3035,0x02},  //HMAX
    {0x3050,0x00},  //ADBIT
    {0x314C,0xB0},  //INCKSEL1
    {0x315A,0x02},  //INCKSEL2
    {0x3168,0x8F},  //INCKSEL3
    {0x316A,0x7E},  //INCKSEL4
    {0x319D,0x00},  //MDBIT 0:10Bit  1:12Bit
    {0x31A0,0x2A},  //XH&VSOUTSEL
    {0x31A1,0x00},  //XVS/XHS pin setting
    {0x31A4,0x00},  //PULSE1_UP
    {0x31A5,0x00},  //PULSE1_UP
    {0x31A6,0x00},  //PULSE1_UP
    {0x31A8,0x00},  //PULSE1EN/PULSE1_POL
    {0x31AC,0x00},  //PULSE1_DN
    {0x31AD,0x00},  //PULSE1_DN
    {0x31AE,0x00},  //PULSE1_DN
    {0x31D4,0x00},  //XVSLNG
    {0x31D5,0x00},  //XHSLNG
    {0x31D7,0x00},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341C,0xFF},  //ADBIT1 10Bit:0x01FF  12Bit:0x0047
    {0x341D,0x01},  //ADBIT1 10Bit:0x01FF  12Bit:0x0047
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375D,0x00},
    {0x375E,0x00},
    {0x375F,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3A01,0x01},  //LANEMODE 0x03:4Lane  0x01:2Lane
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_4lane_5m25fps[] =
{
/* "IMX335LQN All-pixel scan CSI-2_4lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode 25fps" */
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},
    {0x300D,0x2E},
    {0x3030,0x56},  //VMAX //101Dh: 4125 //1518h: 5400
    {0x3031,0x13},  //VMAX
    {0x3032,0x00},  //VMAX
    {0x3034,0x58},  //HMAX //2D0h: 720  //226h: 550
    {0x3035,0x02},  //HMAX
    {0x314C,0xB0},
    {0x315A,0x02},
    {0x3168,0x8F},
    {0x316A,0x7E},
    {0x319D,0x00},  //MDBIT 0:10Bit  1:12Bit
    {0x31A0,0x2A},
    {0x31A1,0x00},
    {0x31A4,0x00},
    {0x31A5,0x00},
    {0x31A6,0x00},
    {0x31A8,0x00},
    {0x31AC,0x00},
    {0x31AD,0x00},
    {0x31AE,0x00},
    {0x31D4,0x00},
    {0x31D5,0x00},
    {0x31D7,0x00},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341c,0xFF},  //0x47--12-bit   0xff--10bit
    {0x341d,0x01},  //0x00--12-bit   0x01--10bit
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375D,0x00},
    {0x375E,0x00},
    {0x375F,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_4lane_5m30fps[] =
{
/* "IMX335LQN All-pixel scan CSI-2_4lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode 30fps" */
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},
    {0x300D,0x2E},
    {0x3030,0x1D},  //VMAX //1194 :4500 //101D: 4125
    {0x3031,0x10},  //VMAX
    {0x3032,0x00},  //VMAX
    {0x3034,0x58},  //HMAX //2D0h: 720  //226h: 550
    {0x3035,0x02},  //HMAX
    {0x314C,0xB0},
    {0x315A,0x02},
    {0x3168,0x8F},
    {0x316A,0x7E},
    {0x319D,0x00},  //MDBIT 0:10Bit  1:12Bit
    {0x31A0,0x2A},
    {0x31A1,0x00},
    {0x31A4,0x00},
    {0x31A5,0x00},
    {0x31A6,0x00},
    {0x31A8,0x00},
    {0x31AC,0x00},
    {0x31AD,0x00},
    {0x31AE,0x00},
    {0x31D4,0x00},
    {0x31D5,0x00},
    {0x31D7,0x00},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341c,0xFF},  //0x47--12-bit   0xff--10bit
    {0x341d,0x01},  //0x00--12-bit   0x01--10bit
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375D,0x00},
    {0x375E,0x00},
    {0x375F,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps[] =
{
/*"IMX335LQN All-pixel scan CSI-2_4lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode DOL HDR 2frameLI 25fps" */
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},
    {0x300D,0x2E},
    {0x3030,0x9A}, //VMAX 1518: 5400 //4500 1194 //4250 109A
    {0x3031,0x10},
    {0x3032,0x00},
    {0x3034,0x5D}, //HMAX 113: 275  14A          //15Dh 349
    {0x3035,0x01},
    {0x3048,0x01},
    {0x3049,0x01},
    {0x304A,0x04},
    {0x304B,0x03},
    {0x304C,0x00},
    {0x3050,0x00},
    {0x3056,0x07}, //Y_OUT_SIZE[7:0]
    {0x3057,0x08}, //Y_OUT_SIZE[12:8]
    {0x3058,0x88},
    {0x3059,0x1D},
    {0x305A,0x00},
    {0x305C,0x12},
    {0x305D,0x00},
    {0x305E,0x00},
    {0x3068,0x22},
    {0x3069,0x01},
    {0x306A,0x00},
    {0x314C,0xB0},
    {0x315A,0x02},
    {0x3168,0x8F},
    {0x316A,0x7E},
    {0x319D,0x00},
    {0x319F,0x00}, //0x2
    {0x31A0,0x2A},
    {0x31A1,0x00},
    {0x31A4,0x00},
    {0x31A5,0x00},
    {0x31A6,0x00},
    {0x31A8,0x00},
    {0x31AC,0x00},
    {0x31AD,0x00},
    {0x31AE,0x00},
    {0x31D4,0x00},
    {0x31D5,0x00},
    {0x31D7,0x01},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3300,0x00},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341C,0xFF},//0x47--12-bit   0xff--10bit
    {0x341D,0x01},//
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375d,0x00},
    {0x375e,0x00},
    {0x375f,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps[] =
{
/*"IMX335LQN All-pixel scan CSI-2_4lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode DOL HDR 2frameLI 25fps" */
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},
    {0x300D,0x2E},
    {0x3030,0xC0}, //VMAX 1518: 5400 //4500 1194 //4250 109A
    {0x3031,0x14},
    {0x3032,0x00},
    {0x3034,0x5D}, //HMAX 113: 275  14A          //15Dh 349
    {0x3035,0x01},
    {0x3048,0x01},
    {0x3049,0x01},
    {0x304A,0x04},
    {0x304B,0x03},
    {0x304C,0x00},
    {0x3050,0x00},
    {0x3056,0x07}, //Y_OUT_SIZE[7:0]
    {0x3057,0x08}, //Y_OUT_SIZE[12:8]
    {0x3058,0x88},
    {0x3059,0x1D},
    {0x305A,0x00},
    {0x305C,0x12},
    {0x305D,0x00},
    {0x305E,0x00},
    {0x3068,0x22},
    {0x3069,0x01},
    {0x306A,0x00},
    {0x314C,0xB0},
    {0x315A,0x02},
    {0x3168,0x8F},
    {0x316A,0x7E},
    {0x319D,0x00},
    {0x319F,0x00}, //0x2
    {0x31A0,0x2A},
    {0x31A1,0x00},
    {0x31A4,0x00},
    {0x31A5,0x00},
    {0x31A6,0x00},
    {0x31A8,0x00},
    {0x31AC,0x00},
    {0x31AD,0x00},
    {0x31AE,0x00},
    {0x31D4,0x00},
    {0x31D5,0x00},
    {0x31D7,0x01},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3300,0x00},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341C,0xFF},//0x47--12-bit   0xff--10bit
    {0x341D,0x01},//
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375d,0x00},
    {0x375e,0x00},
    {0x375f,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3000,0x00},
    {0x3002,0x00},
};

const static I2C_ARRAY imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps[] =
{
/*"IMX335LQN All-pixel scan CSI-2_4lane 1188Mbps AD:10bit Output:10bit 27MHz Master Mode DOL HDR 2frameLI 30fps"*/
    {0x3002,0x01},  //Master mode stop
    {0xffff,0x14},  //delay
    {0x3000,0x01},  //standby
    {0xffff,0x14},  //delay
    {0x300C,0x42},
    {0x300D,0x2E},
    {0x3030,0x9A},  //VMAX 4506 x119A //4096 1000h
    {0x3031,0x11},
    {0x3032,0x00},
    {0x3034,0x13},  //HMAX 275 x113 //300 : 12Ch
    {0x3035,0x01},
    {0x3048,0x01},
    {0x3049,0x01},
    {0x304A,0x04},
    {0x304B,0x03},
    {0x304C,0x00},
    {0x3050,0x00},
    {0x3056,0x07}, //Y_OUT_SIZE[7:0]
    {0x3057,0x08}, //Y_OUT_SIZE[12:8]
    {0x3058,0x1C},
    {0x3059,0x22},
    {0x305A,0x00},
    {0x305C,0x12},
    {0x305D,0x00},
    {0x305E,0x00},
    {0x3068,0x22},
    {0x3069,0x01},
    {0x306A,0x00},
    {0x314C,0xB0},
    {0x315A,0x02},
    {0x3168,0x8F},
    {0x316A,0x7E},
    {0x319D,0x00},
    {0x319F,0x00}, //0x2
    {0x31A0,0x2A},
    {0x31A1,0x00},
    {0x31A4,0x00},
    {0x31A5,0x00},
    {0x31A6,0x00},
    {0x31A8,0x00},
    {0x31AC,0x00},
    {0x31AD,0x00},
    {0x31AE,0x00},
    {0x31D4,0x00},
    {0x31D5,0x00},
    {0x31D7,0x01},
    {0x31E4,0x01},
    {0x31F3,0x01},
    {0x3288,0x21},
    {0x328A,0x02},
    {0x3300,0x00},
    {0x3414,0x05},
    {0x3416,0x18},
    {0x341C,0xFF},//0x47--12-bit   0xff--10bit
    {0x341D,0x01},//
    {0x3648,0x01},
    {0x364A,0x04},
    {0x364C,0x04},
    {0x3678,0x01},
    {0x367C,0x31},
    {0x367E,0x31},
    {0x3706,0x10},
    {0x3708,0x03},
    {0x3714,0x02},
    {0x3715,0x02},
    {0x3716,0x01},
    {0x3717,0x03},
    {0x371C,0x3D},
    {0x371D,0x3F},
    {0x372C,0x00},
    {0x372D,0x00},
    {0x372E,0x46},
    {0x372F,0x00},
    {0x3730,0x89},
    {0x3731,0x00},
    {0x3732,0x08},
    {0x3733,0x01},
    {0x3734,0xFE},
    {0x3735,0x05},
    {0x3740,0x02},
    {0x375d,0x00},
    {0x375e,0x00},
    {0x375f,0x11},
    {0x3760,0x01},
    {0x3768,0x1B},
    {0x3769,0x1B},
    {0x376A,0x1B},
    {0x376B,0x1B},
    {0x376C,0x1A},
    {0x376D,0x17},
    {0x376E,0x0F},
    {0x3776,0x00},
    {0x3777,0x00},
    {0x3778,0x46},
    {0x3779,0x00},
    {0x377A,0x89},
    {0x377B,0x00},
    {0x377C,0x08},
    {0x377D,0x01},
    {0x377E,0x23},
    {0x377F,0x02},
    {0x3780,0xD9},
    {0x3781,0x03},
    {0x3782,0xF5},
    {0x3783,0x06},
    {0x3784,0xA5},
    {0x3788,0x0F},
    {0x378A,0xD9},
    {0x378B,0x03},
    {0x378C,0xEB},
    {0x378D,0x05},
    {0x378E,0x87},
    {0x378F,0x06},
    {0x3790,0xF5},
    {0x3792,0x43},
    {0x3794,0x7A},
    {0x3796,0xA1},
    {0x3000,0x00},
    {0x3002,0x00},
};

static I2C_ARRAY imx335_mipi_PatternTbl[] = {
    {0x308c,0x20}, //colorbar pattern , bit 0 to enable
};

const static I2C_ARRAY gain_HDR_DOL_LEF_reg[] =
{
    {0x30E8, 0x00},// bit0-7 low
    {0x30E9, 0x00},// bit0-2(8-10)
};

const static I2C_ARRAY gain_HDR_DOL_SEF1_reg[] =
{
    {0x30EA, 0x00},// bit0-7 low
    {0x30EB, 0x00},// bit0-2(8-10)
};

const static I2C_ARRAY imx335_mipi_expo_shr_dol1_reg[] =
{ //SEL
   {0x305e, 0x00},  // bit0-3(16-18)
   {0x305d, 0x00},  // bit0-7(8-15)
   {0x305c, 0x12},  // bit0-7
};

const I2C_ARRAY imx335_mipi_expo_rhs1_reg[] =
{ //SEL
   {0x306a, 0x00},  // bit0-3(16-18)
   {0x3069, 0x00},  // bit0-7(8-15)
   {0x3068, 0xCE},  // bit0-7
};

const static I2C_ARRAY imx335_mipi_mirr_flip_table[] =
{
    {0x304e, 0x00},     //M0F0
    {0x304f, 0x00},     //M0F0
    {0x3081, 0x02},
    {0x3083, 0x02},
    {0x30b6, 0x00},
    {0x30b7, 0x00},
    {0x3016, 0x08},

    {0x304e, 0x01},     //M1F0
    {0x304f, 0x00},     //M1F0
    {0x3081, 0x02},
    {0x3083, 0x02},
    {0x30b6, 0x00},
    {0x30b7, 0x00},
    {0x3016, 0x08},

    {0x304e, 0x00},     //M0F1
    {0x304f, 0x01},     //M0F1
    {0x3081, 0xfe},
    {0x3083, 0xfe},
    {0x30b6, 0xfa},
    {0x30b7, 0x01},
    {0x3016, 0x02},

    {0x304e, 0x01},     //M1F1
    {0x304f, 0x01},     //M1F1
    {0x3081, 0xfe},
    {0x3083, 0xfe},
    {0x30b6, 0xfa},
    {0x30b7, 0x01},
    {0x3016, 0x02},
};

const static I2C_ARRAY imx335_mipi_gain_reg[] = {
    {0x30E8, 0x00},// bit0-7 low
    {0x30E9, 0x00},// bit0-2(8-10)
};

static CUS_GAIN_GAP_ARRAY gain_gap_compensate[16] = {  //compensate  gain gap
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0},
    {0, 0}
};

const static I2C_ARRAY imx335_mipi_expo_reg[] = {
   {0x305a, 0x00},  // bit0-3(16-18)
   {0x3059, 0x00},  // bit0-7(8-15)
   {0x3058, 0x09},  // bit0-7
};

const static I2C_ARRAY imx335_mipi_vts_reg[] = {
   {0x3032, 0x00},  // bit0-3(16-18)
   {0x3031, 0x11},  // bit0-7(8-15)
   {0x3030, 0x94},  // bit0-7
};

#define SensorReg_Read(_reg,_data)     (handle->i2c_bus->i2c_rx(handle->i2c_bus, &(handle->i2c_cfg),_reg,_data))
#define SensorReg_Write(_reg,_data)    (handle->i2c_bus->i2c_tx(handle->i2c_bus, &(handle->i2c_cfg),_reg,_data))
#define SensorRegArrayW(_reg,_len)  (handle->i2c_bus->i2c_array_tx(handle->i2c_bus, &(handle->i2c_cfg),(_reg),(_len)))
#define SensorRegArrayR(_reg,_len)  (handle->i2c_bus->i2c_array_rx(handle->i2c_bus, &(handle->i2c_cfg),(_reg),(_len)))

/*******I5/I6 Support MCLK List*******
 *    CUS_CMU_CLK_27MHZ,
 *    CUS_CMU_CLK_21P6MHZ,
 *    CUS_CMU_CLK_12MHZ,
 *    CUS_CMU_CLK_5P4MHZ,
 *    CUS_CMU_CLK_36MHZ,
 *    CUS_CMU_CLK_54MHZ,
 *    CUS_CMU_CLK_43P2MHZ,
 *    CUS_CMU_CLK_61P7MHZ,
 *    CUS_CMU_CLK_72MHZ,
 *    CUS_CMU_CLK_48MHZ,
 *    CUS_CMU_CLK_24MHZ,
 *    CUS_CMU_CLK_37P125MHZ,
 ******End of Support MCLK List*******/
static int pCus_sensor_GetAEInfo(ss_cus_sensor *handle, CUS_SENSOR_AE_INFO_t *info)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    info->u8AEGainDelay                      = handle->sensor_ae_info_cfg.u8AEGainDelay;
    info->u8AEShutterDelay                   = handle->sensor_ae_info_cfg.u8AEShutterDelay;
    info->u8AEGainCtrlNum                    = handle->sensor_ae_info_cfg.u8AEGainCtrlNum;
    info->u8AEShutterCtrlNum                 = handle->sensor_ae_info_cfg.u8AEShutterCtrlNum;
    info->u32AEGain_min                      = handle->sensor_ae_info_cfg.u32AEGain_min;
    info->u32AEGain_max                      = handle->sensor_ae_info_cfg.u32AEGain_max;
    if(handle->interface_attr.attr_mipi.mipi_hdr_mode==CUS_HDR_MODE_NONE)
    {
        info->u32AEShutter_min                   = imx335_mipi_Preview_line_period * 9;
        info->u32AEShutter_step                  = imx335_mipi_Preview_line_period;
        info->u32AEShutter_max                   = handle->sensor_ae_info_cfg.u32AEShutter_max;
    }
    else
    {
        info->u32AEShutter_min                   = imx335_mipi_Preview_line_period_HDR_DOL * 4;
        info->u32AEShutter_step                  = imx335_mipi_Preview_line_period_HDR_DOL;
        if (handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num == 1)
        {
            info->u32AEShutter_max                   = imx335_mipi_Preview_line_period_HDR_DOL * params->max_rhs1;
        }
        else
        {
            info->u32AEShutter_max                   = handle->sensor_ae_info_cfg.u32AEShutter_max;
        }
    }
    return SUCCESS;
}

static int pCus_poweron(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sensor_if = handle->sensor_if_api;
    imx335_params *params = (imx335_params *)handle->private_data;
    SENSOR_DMSG("[%s] ", __FUNCTION__);

    sensor_if->PowerOff(idx, !params->pwdn_POLARITY);
    sensor_if->Reset(idx, !params->reset_POLARITY);
    sensor_if->SetIOPad(idx, handle->sif_bus, handle->interface_attr.attr_mipi.mipi_lane_num);
    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_288M);
    sensor_if->SetCSI_Lane(idx, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
    sensor_if->SetCSI_LongPacketType(idx, 0, 0x1C00, 0);

    if (handle->interface_attr.attr_mipi.mipi_hdr_mode == CUS_HDR_MODE_SONY_DOL) {
        sensor_if->SetCSI_hdr_mode(idx, handle->interface_attr.attr_mipi.mipi_hdr_mode, 1);
    }

    sensor_if->PowerOff(idx, !params->pwdn_POLARITY);
    SENSOR_MSLEEP(31);
    sensor_if->Reset(idx, !params->reset_POLARITY);
    SENSOR_UDELAY(1);
    sensor_if->MCLK(idx, 1, handle->mclk);
    SENSOR_DMSG("Sensor Power On finished\n");
    return SUCCESS;
}

static int pCus_poweroff(ss_cus_sensor *handle, u32 idx)
{
    ISensorIfAPI *sensor_if = handle->sensor_if_api;
    imx335_params *params = (imx335_params *)handle->private_data;

    SENSOR_DMSG("[%s] reset low\n", __FUNCTION__);
    sensor_if->Reset(idx, params->reset_POLARITY);
    sensor_if->MCLK(idx, 0, handle->mclk);

    sensor_if->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
    if (handle->interface_attr.attr_mipi.mipi_hdr_mode == CUS_HDR_MODE_SONY_DOL) {
        sensor_if->SetCSI_hdr_mode(idx, handle->interface_attr.attr_mipi.mipi_hdr_mode, 0);
    }
    params->res.orit = SENSOR_ORIT;

    return SUCCESS;
}

static int imx335_SetPatternMode(ss_cus_sensor *handle,u32 mode)
{
    int i;
    switch(mode)
    {
    case 1:
        imx335_mipi_PatternTbl[0].data = 0x21; //enable
        break;
    case 0:
        imx335_mipi_PatternTbl[0].data &= 0xFE; //disable
        break;
    default:
        imx335_mipi_PatternTbl[0].data &= 0xFE; //disable
        break;
      }

    for(i=0;i< ARRAY_SIZE(imx335_mipi_PatternTbl);i++)
    {
        if(SensorReg_Write(imx335_mipi_PatternTbl[i].reg,imx335_mipi_PatternTbl[i].data) != SUCCESS)
        {
            return FAIL;
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi2lane_5m25fps_linear(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_2lane_5m25fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_2lane_5m25fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_2lane_5m25fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_2lane_5m25fps[i].reg,imx335_mipi_Sensor_init_table_2lane_5m25fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi2lane_5m30fps_linear(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_2lane_5m30fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_2lane_5m30fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_2lane_5m30fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_2lane_5m30fps[i].reg,imx335_mipi_Sensor_init_table_2lane_5m30fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi4lane_5m30fps_linear(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_4lane_5m30fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_4lane_5m30fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_4lane_5m30fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_4lane_5m30fps[i].reg,imx335_mipi_Sensor_init_table_4lane_5m30fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi4lane_5m25fps_linear(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_4lane_5m25fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_4lane_5m25fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_4lane_5m25fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_4lane_5m25fps[i].reg,imx335_mipi_Sensor_init_table_4lane_5m25fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi4lane5m25fps_HDR_DOL(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps[i].reg,imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m25fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi4lane5m20fps_HDR_DOL(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps[i].reg,imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m20fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_init_mipi4lane5m30fps_HDR_DOL(ss_cus_sensor *handle)
{
    int i,cnt=0;

    SENSOR_DMSG("\n[%s]", __FUNCTION__);

    for(i=0;i< ARRAY_SIZE(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps);i++)
    {
        if(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps[i].reg==0xffff)
        {
            SENSOR_MSLEEP(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps[i].data);
        }
        else
        {
            cnt = 0;
            while(SensorReg_Write(imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps[i].reg,imx335_mipi_Sensor_init_table_HDR_DOL_4lane5m30fps[i].data) != SUCCESS)
            {
                cnt++;
                if(cnt>=10)
                {
                    return FAIL;
                }
            }
        }
    }
    return SUCCESS;
}

static int pCus_GetVideoResNum( ss_cus_sensor *handle, u32 *ulres_num)
{
    *ulres_num = handle->video_res_supported.num_res;
    return SUCCESS;
}

static int pCus_GetVideoRes(ss_cus_sensor *handle, u32 res_idx, cus_camsensor_res **res)
{
    u32 num_res = handle->video_res_supported.num_res;

    if (res_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[res_idx];

    return SUCCESS;
}

static int pCus_GetCurVideoRes(ss_cus_sensor *handle, u32 *cur_idx, cus_camsensor_res **res)
{
    u32 num_res = handle->video_res_supported.num_res;

    *cur_idx = handle->video_res_supported.ulcur_res;

    if (*cur_idx >= num_res) {
        return FAIL;
    }

    *res = &handle->video_res_supported.res[*cur_idx];

    return SUCCESS;
}

static int pCus_SetVideoRes(ss_cus_sensor *handle, u32 res_idx)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 num_res = handle->video_res_supported.num_res;

    if (res_idx >= num_res) {
        return FAIL;
    }

    switch (res_idx) {
        case 0:
            handle->video_res_supported.ulcur_res = 0;
            if(lane_num == 2){
                handle->pCus_sensor_init = pCus_init_mipi2lane_5m25fps_linear;
            }
            else if (lane_num == 4){
                handle->pCus_sensor_init = pCus_init_mipi4lane_5m25fps_linear;
            }
            else{
                handle->pCus_sensor_init = pCus_init_mipi4lane_5m25fps_linear;
            }
            imx335_mipi_vts_30fps = 4950;
            Preview_MAX_FPS = 25;
            imx335_mipi_Preview_line_period  = 8080;
            break;
        case 1:
            handle->video_res_supported.ulcur_res = 1;
            if(lane_num == 2){
                handle->pCus_sensor_init = pCus_init_mipi2lane_5m30fps_linear;
            }
            else if (lane_num == 4){
                handle->pCus_sensor_init = pCus_init_mipi4lane_5m30fps_linear;
            }
            else{
                handle->pCus_sensor_init = pCus_init_mipi4lane_5m30fps_linear;
            }

            imx335_mipi_vts_30fps  = 4125;
            Preview_MAX_FPS = 30;
            imx335_mipi_Preview_line_period = 8080;
            break;
        default:
            break;
    }
    params->expo.vts = imx335_mipi_vts_30fps;
    params->expo.fps = Preview_MAX_FPS;
    params->tVts_reg[0].data = (params->expo.vts >> 16) & 0x000f;
    params->tVts_reg[1].data = (params->expo.vts >> 8) & 0x00ff;
    params->tVts_reg[2].data = (params->expo.vts >> 0) & 0x00ff;
    pCus_sensor_GetAEInfo(handle, &handle->sensor_ae_info_cfg);
    return SUCCESS;
}

static int pCus_SetVideoRes_HDR_DOL(ss_cus_sensor *handle, u32 res_idx)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 num_res = handle->video_res_supported.num_res;
    if (res_idx >= num_res) {
        return FAIL;
    }
    switch (res_idx) {

        case 0:
            handle->video_res_supported.ulcur_res = 0;
            handle->pCus_sensor_init = pCus_init_mipi4lane5m25fps_HDR_DOL;
            imx335_mipi_vts_30fps_HDR_DOL = 4250;
            params->expo.vts = imx335_mipi_vts_30fps_HDR_DOL;
            Preview_MAX_FPS = 25;
            params->expo.fps=Preview_MAX_FPS;
            imx335_mipi_Preview_line_period_HDR_DOL = 9411; //8889
            params->max_rhs1 = 290;
            break;
        case 1:
            handle->video_res_supported.ulcur_res = 1;
            handle->pCus_sensor_init = pCus_init_mipi4lane5m20fps_HDR_DOL;
            imx335_mipi_vts_30fps_HDR_DOL = 5312;
            params->expo.vts = imx335_mipi_vts_30fps_HDR_DOL;
            Preview_MAX_FPS = 20;
            params->expo.fps=Preview_MAX_FPS;
            imx335_mipi_Preview_line_period_HDR_DOL = 9411;
            params->max_rhs1 = 290;
            break;
        case 2:
            handle->video_res_supported.ulcur_res = 2;
            handle->pCus_sensor_init = pCus_init_mipi4lane5m30fps_HDR_DOL;
            imx335_mipi_vts_30fps_HDR_DOL = 4506; // R0x3030 ~ R0x3032
            params->expo.vts = imx335_mipi_vts_30fps_HDR_DOL;
            Preview_MAX_FPS = 30;
            params->expo.fps= Preview_MAX_FPS;
            imx335_mipi_Preview_line_period_HDR_DOL = 7398; // (1/30)/4506
            params->max_rhs1 = 290;
            break;
        default:
            break;
    }
    params->tVts_reg[0].data = (params->expo.vts >> 16) & 0x000f;
    params->tVts_reg[1].data = (params->expo.vts >> 8) & 0x00ff;
    params->tVts_reg[2].data = (params->expo.vts >> 0) & 0x00ff;
    pCus_sensor_GetAEInfo(handle, &handle->sensor_ae_info_cfg);
    return SUCCESS;
}

static int pCus_GetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orit)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    *orit = params->res.orit;

    return SUCCESS;
}

static int pCus_SetOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    params->res.orit = orit;
    params->orien_dirty = true;

    return SUCCESS;
}

static int DoOrien(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    int table_length = ARRAY_SIZE(imx335_mipi_mirr_flip_table);
    int seg_length = table_length/4;
    int i,j;

    switch(orit)
    {
        case CUS_ORIT_M0F0:
            params->res.orit = CUS_ORIT_M0F0;
            for(i = 0, j = 0; i < seg_length; i++, j++){
                SensorReg_Write(imx335_mipi_mirr_flip_table[i].reg,imx335_mipi_mirr_flip_table[i].data);
            }
            break;
        case CUS_ORIT_M1F0:
            for(i = seg_length, j = 0; i < seg_length*2; i++, j++){
                params->res.orit = CUS_ORIT_M1F0;
                SensorReg_Write(imx335_mipi_mirr_flip_table[i].reg,imx335_mipi_mirr_flip_table[i].data);
            }
            break;
        case CUS_ORIT_M0F1:
            for(i = seg_length * 2, j = 0; i < seg_length*3; i++, j++){
                params->res.orit = CUS_ORIT_M0F1;
                SensorReg_Write(imx335_mipi_mirr_flip_table[i].reg,imx335_mipi_mirr_flip_table[i].data);
            }
            break;
        case CUS_ORIT_M1F1:
            for(i = seg_length * 3, j = 0; i < seg_length*4; i++, j++){
                params->res.orit = CUS_ORIT_M1F1;
                SensorReg_Write(imx335_mipi_mirr_flip_table[i].reg,imx335_mipi_mirr_flip_table[i].data);
            }
            break;
        default :
            params->res.orit = CUS_ORIT_M0F0;
            break;
    }
    return SUCCESS;
}

static int pCus_GetFPS(ss_cus_sensor *handle)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 tVts = (params->tVts_reg[0].data << 16) | (params->tVts_reg[1].data << 8) | (params->tVts_reg[2].data << 0);

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (imx335_mipi_vts_30fps*max_fps*1000)/tVts;
    else
        params->expo.preview_fps = (imx335_mipi_vts_30fps*max_fps)/tVts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS(ss_cus_sensor *handle, u32 fps)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    SENSOR_DMSG("\n\n[%s]", __FUNCTION__);

    if(fps>=min_fps && fps <= max_fps){
        params->expo.fps = fps;
        params->expo.vts=  (imx335_mipi_vts_30fps*(max_fps*1000) + fps * 500 )/ (fps * 1000);
    }else if((fps>=(min_fps*1000)) && (fps <= (max_fps*1000))){
        params->expo.fps = fps;
        params->expo.vts = (imx335_mipi_vts_30fps*(max_fps*1000) + (fps>>1))/fps;
    }else{
        SENSOR_DMSG("[%s] FPS %d out of range.\n",__FUNCTION__,fps);
        return FAIL;
    }

    pCus_SetAEUSecs(handle, params->expo.expo_lef_us);

    params->dirty = true;
    return SUCCESS;
}

static int pCus_GetFPS_HDR_DOL_SEF1(ss_cus_sensor *handle)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 tVts = (params->tVts_reg[0].data << 16) | (params->tVts_reg[1].data << 8) | (params->tVts_reg[2].data << 0);

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (imx335_mipi_vts_30fps_HDR_DOL*max_fps*1000)/tVts;
    else
        params->expo.preview_fps = (imx335_mipi_vts_30fps_HDR_DOL*max_fps)/tVts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS_HDR_DOL_SEF1(ss_cus_sensor *handle, u32 fps)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    if(fps>=min_fps && fps <= max_fps){
        params->expo.fps = fps;
        params->expo.vts = (imx335_mipi_vts_30fps_HDR_DOL*(max_fps*1000) + fps * 500 )/ (fps * 1000);
    }else if((fps >= (min_fps*1000)) && (fps <= (max_fps*1000))){
        params->expo.fps = fps;
        params->expo.vts = (imx335_mipi_vts_30fps_HDR_DOL*(max_fps*1000) + (fps>>1))/fps;
    }else{
        SENSOR_DMSG("[%s] FPS %d out of range.\n",__FUNCTION__,fps);
      return FAIL;
    }
    params->dirty = true; //reg need to update = true;
    pCus_SetAEUSecsHDR_DOL_SEF1(handle, params->expo.expo_sef_us);

    return SUCCESS;
}

static int pCus_AEStatusNotify(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    switch(status)
    {
        case CUS_FRAME_INACTIVE:
             break;
        case CUS_FRAME_ACTIVE:
            if(params->dirty || params->orien_dirty) {
                SensorReg_Write(0x3001,1);
                SensorRegArrayW((I2C_ARRAY*)params->tExpo_reg, ARRAY_SIZE(imx335_mipi_expo_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tGain_reg, ARRAY_SIZE(imx335_mipi_gain_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tVts_reg, ARRAY_SIZE(imx335_mipi_vts_reg));

                if(params->orien_dirty) {
                    DoOrien(handle, params->res.orit);
                    params->orien_dirty = false;
                }
                SensorReg_Write(0x3001,0);
                params->dirty = false;
            }
            break;
        default :
             break;
    }
    return SUCCESS;
}

static int pCus_AEStatusNotifyHDR_DOL_SEF1(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    switch(status)
    {
        case CUS_FRAME_INACTIVE:
             break;
        case CUS_FRAME_ACTIVE:
            break;
        default :
             break;
    }
    return SUCCESS;
}

static int pCus_GetAEUSecs(ss_cus_sensor *handle, u32 *us)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    *us = (params->expo.expo_lines * imx335_mipi_Preview_line_period) / 1000;
    SENSOR_DMSG("[%s] sensor expo lines/us %u,%u us\n", __FUNCTION__, params->expo.expo_lines, *us);

    return SUCCESS;
}

static int pCus_SetAEUSecs(ss_cus_sensor *handle, u32 us)
{
    u32 lines = 0, vts = 0,activeline = 0;
    imx335_params *params = (imx335_params *)handle->private_data;

    params->expo.expo_lef_us = us;

    lines = (1000 * us) / imx335_mipi_Preview_line_period;
    if(lines < 9) lines = 9;
    params->expo.expo_lines = lines;

    if (lines >params->expo.vts-1)
        vts = lines +1;
    else
        vts = params->expo.vts;

    SENSOR_DMSG("[%s] us %u, lines %u, vts %u\n", __FUNCTION__,
                us,
                lines,
                params->expo.vts
                );

    activeline = vts - lines;
    if(activeline < 9) activeline = 9;

    params->tExpo_reg[0].data = (activeline>>16) & 0x000f;
    params->tExpo_reg[1].data = (activeline>>8) & 0x00ff;
    params->tExpo_reg[2].data = (activeline>>0) & 0x00ff;

    params->tVts_reg[0].data = (vts >> 16) & 0x000f;
    params->tVts_reg[1].data = (vts >> 8) & 0x00ff;
    params->tVts_reg[2].data = (vts >> 0) & 0x00ff;

    params->dirty = true;
    return SUCCESS;
}

static int pCus_SetAEUSecsHDR_DOL_SEF1(ss_cus_sensor *handle, u32 us)
{
    u32 qua_lines = 0, lines = 0, long_lines = 0,vts = 0, fsc = 0;
    u32 rhs1 = 0, shs1 = 0, shs0 = 0;
    imx335_params *params = (imx335_params *)handle->private_data;

    params->expo.expo_sef_us = us;
    qua_lines = (1000 * us) / imx335_mipi_Preview_line_period_HDR_DOL /4;
    vts = params->expo.vts;
    shs0 = (params->tExpo_reg[0].data << 16) | (params->tExpo_reg[1].data << 8) | (params->tExpo_reg[2].data << 0);
    fsc = vts * 2;
    long_lines = fsc - shs0;
    params->expo.expo_lines = long_lines;

    rhs1 = params->max_rhs1;//(params->tExpo_rhs1_reg[0].data << 16) | (params->tExpo_rhs1_reg[1].data << 8) | (params->tExpo_rhs1_reg[2].data << 0);

    if(qua_lines <= 1)
        qua_lines = 1;
    if((4*qua_lines) > (rhs1- 18))
        qua_lines = (rhs1 - 18)/4;

    lines = 4*qua_lines;
    if((rhs1 - 18) <= lines){
        shs1 = 18;
    }
    else if((rhs1 <= params->max_rhs1) && (rhs1 <= shs0 - 18)){
        shs1 = rhs1 - lines;
        if((shs1 < 18) || (shs1 > (rhs1 - 4))){ //Check boundary
        }
    }
    else{
    }

    params->tExpo_shr_dol1_reg[0].data = (shs1 >> 16) & 0x000f;
    params->tExpo_shr_dol1_reg[1].data = (shs1 >> 8) & 0x00ff;
    params->tExpo_shr_dol1_reg[2].data = (shs1 >> 0) & 0x00ff;
    params->tExpo_rhs1_reg[0].data = (rhs1 >> 16) & 0x000f;
    params->tExpo_rhs1_reg[1].data = (rhs1 >> 8) & 0x00ff;
    params->tExpo_rhs1_reg[2].data = (rhs1 >> 0) & 0x00ff;

    return SUCCESS;
}

static int pCus_GetAEGain(ss_cus_sensor *handle, u32* gain)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    *gain = params->expo.final_gain;

    return SUCCESS;
}
static int pCus_SetAEGain(ss_cus_sensor *handle, u32 gain)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 i=0;
    CUS_GAIN_GAP_ARRAY* Sensor_Gain_Linearity;
    u64 gain_double;

    if(gain < SENSOR_MIN_GAIN)
        gain = SENSOR_MIN_GAIN;
    else if(gain >= SENSOR_MAX_GAIN)
        gain = SENSOR_MAX_GAIN;
    params->expo.final_gain = gain;
    Sensor_Gain_Linearity = gain_gap_compensate;

    for(i = 0; i < sizeof(gain_gap_compensate)/sizeof(CUS_GAIN_GAP_ARRAY); i++){

        if (Sensor_Gain_Linearity[i].gain == 0)
            break;
        if((gain>Sensor_Gain_Linearity[i].gain) && (gain < (Sensor_Gain_Linearity[i].gain + Sensor_Gain_Linearity[i].offset))){
              gain=Sensor_Gain_Linearity[i].gain;
              break;
        }
    }

    gain_double = 20*(intlog10(gain)-intlog10(1024));
    params->tGain_reg[0].data=(u16)(((gain_double*10)>> 24)/3) & 0x00ff;
    params->tGain_reg[1].data=(u16)((((gain_double*10)>> 24)/3) >> 8) & 0x0007;

    SENSOR_DMSG("[%s] set gain/reg=%u/0x%x\n", __FUNCTION__, gain,params->tGain_reg[0].data);
    params->dirty = true;
    return SUCCESS;
}

static void pCus_SetAEGainHDR_DOL_Calculate(u32 gain, u16 *imx335_mipi_gain_reg)
{
    u64 gain_double;

    if(gain < SENSOR_MIN_GAIN){
      gain = SENSOR_MIN_GAIN;
    }
    else if(gain >= SENSOR_MAX_GAIN){
      gain = SENSOR_MAX_GAIN;
    }
    gain_double = 20*(intlog10(gain)-intlog10(1024));
    *imx335_mipi_gain_reg=(u16)(((gain_double*10)>> 24)/3) & 0x07ff;
}

static int pCus_GetAEUSecsHDR_DOL_SEF1(ss_cus_sensor *handle, u32 *us)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    *us = params->expo.expo_sef_us;

    return SUCCESS;
}

static int pCus_GetAEGainHDR_DOL_SEF1(ss_cus_sensor *handle, u32* gain)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    *gain = params->expo.final_gain_sef;

    return SUCCESS;
}

static int pCus_SetAEGainHDR_DOL_SEF1(ss_cus_sensor *handle, u32 gain)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u16 imx335_mipi_gain_reg = 0;

    pCus_SetAEGainHDR_DOL_Calculate(gain, &imx335_mipi_gain_reg);
    params->tGain_hdr_dol_sef_reg[0].data = imx335_mipi_gain_reg & 0x00ff;
    params->tGain_hdr_dol_sef_reg[1].data = (imx335_mipi_gain_reg>>8) & 0x0007;

    SENSOR_DMSG("[%s] set gain/reg=%u/0x%x\n", __FUNCTION__, gain, params->tGain_hdr_dol_sef_reg[0].data);

    params->expo.final_gain_sef = gain;
    params->dirty = true;
    return SUCCESS;
}

static int pCus_init_HDR_DOL_LEF(ss_cus_sensor *handle)
{
    return SUCCESS;
}

static int pCus_poweron_HDR_DOL_LEF(ss_cus_sensor *handle, u32 idx)
{
    return SUCCESS;
}

static int pCus_poweroff_HDR_DOL_LEF(ss_cus_sensor *handle, u32 idx)
{
    return SUCCESS;
}
static int pCus_GetOrien_HDR_DOL_LEF(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orit)
{
    *orit = CUS_ORIT_M0F0;
    return SUCCESS;
}

static int pCus_SetOrien_HDR_DOL_LEF(ss_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit)
{
    return SUCCESS;
}

static int pCus_GetFPS_HDR_DOL_LEF(ss_cus_sensor *handle)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 tVts = (params->tVts_reg[0].data << 16) | (params->tVts_reg[1].data << 8) | (params->tVts_reg[2].data << 0);

    if (params->expo.fps >= 1000)
        params->expo.preview_fps = (imx335_mipi_vts_30fps_HDR_DOL*max_fps*1000)/tVts;
    else
        params->expo.preview_fps = (imx335_mipi_vts_30fps_HDR_DOL*max_fps)/tVts;

    return params->expo.preview_fps;
}

static int pCus_SetFPS_HDR_DOL_LEF(ss_cus_sensor *handle, u32 fps)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16max_fps;
    u32 min_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].u16min_fps;

    if(fps>=min_fps && fps <= max_fps){
        params->expo.fps = fps;
        params->expo.vts=  (imx335_mipi_vts_30fps_HDR_DOL*max_fps)/fps;
    }else if((fps >= (min_fps*1000)) && (fps <= (max_fps*1000))){
        params->expo.fps = fps;
        params->expo.vts=  (imx335_mipi_vts_30fps_HDR_DOL*(max_fps*1000))/fps;
    }else{
        SENSOR_DMSG("[%s] FPS %d out of range.\n",__FUNCTION__,fps);
        return FAIL;
    }

    pCus_SetAEUSecsHDR_DOL_LEF(handle, params->expo.expo_lef_us);

    return SUCCESS;
}
static int imx335_SetPatternMode_hdr_dol_lef(ss_cus_sensor *handle,u32 mode)
{
    return SUCCESS;
}

static int pCus_AEStatusNotifyHDR_DOL_LEF(ss_cus_sensor *handle, u32 idx, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
    imx335_params *params = (imx335_params *)handle->private_data;

    switch(status)
    {
        case CUS_FRAME_INACTIVE:
             break;
        case CUS_FRAME_ACTIVE:
            if(params->dirty || params->orien_dirty)
            {
                SensorReg_Write(0x3001,1);
                SensorRegArrayW((I2C_ARRAY*)params->tExpo_shr_dol1_reg, ARRAY_SIZE(imx335_mipi_expo_shr_dol1_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tVts_reg, ARRAY_SIZE(imx335_mipi_vts_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tExpo_reg, ARRAY_SIZE(imx335_mipi_expo_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tExpo_rhs1_reg, ARRAY_SIZE(imx335_mipi_expo_rhs1_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tGain_hdr_dol_lef_reg, ARRAY_SIZE(gain_HDR_DOL_LEF_reg));
                SensorRegArrayW((I2C_ARRAY*)params->tGain_hdr_dol_sef_reg, ARRAY_SIZE(gain_HDR_DOL_SEF1_reg));

                if(params->orien_dirty) {
                    DoOrien(handle, params->res.orit);
                    params->orien_dirty = false;
                }
                SensorReg_Write(0x3001,0);
            }
            break;
        default :
             break;
    }
    return SUCCESS;
}

static int pCus_GetAEUSecs_HDR_DOL_LEF(ss_cus_sensor *handle, u32 *us)
{
    *us = 0;
    return SUCCESS;
}

static int pCus_SetAEUSecsHDR_DOL_LEF(ss_cus_sensor *handle, u32 us)
{
    u32 qua_lines = 0,lines = 0, half_vts = 0, vts = 0, shr_dol0 = 0, fsc = 0;
    imx335_params *params = (imx335_params *)handle->private_data;

    qua_lines = (1000 * us) / imx335_mipi_Preview_line_period_HDR_DOL / 4;
    params->expo.expo_lef_us = us;

    if (4 * qua_lines > 2 * params->expo.vts - params->max_rhs1 - 18) { // shs2 > max_rhs1 +2
        half_vts = (4 * qua_lines + params->max_rhs1 + 19) / 4;
    }
    else{
        half_vts = params->expo.vts / 2;
    }

    SENSOR_DMSG("[%s] us %u, qua_lines %u, vts %u\n", __FUNCTION__,
                us,
                qua_lines,
                params->expo.vts
                );

    vts = half_vts * 2;
    fsc = half_vts * 4;
    if(qua_lines < 1)  // shs2 < fsc - 2
        qua_lines = 1;
    if(4 * qua_lines > fsc - params->max_rhs1 - 18)
        qua_lines = (fsc - params->max_rhs1 - 18) / 4;

    lines = 4*qua_lines;
    params->expo.expo_lines = lines;

    shr_dol0 = fsc - lines;
    params->tExpo_reg[0].data = (shr_dol0 >> 16) & 0x000f;
    params->tExpo_reg[1].data = (shr_dol0 >> 8) & 0x00ff;
    params->tExpo_reg[2].data = (shr_dol0 >> 0) & 0x00ff;

    params->tVts_reg[0].data = (vts >> 16) & 0x000f;
    params->tVts_reg[1].data = (vts >> 8) & 0x00ff;
    params->tVts_reg[2].data = (vts >> 0) & 0x00ff;

    params->dirty = true;
    return SUCCESS;
}

static int pCus_GetAEGain_HDR_DOL_LEF(ss_cus_sensor *handle, u32* gain)
{
    *gain = 0;
    return SUCCESS;
}

static int pCus_SetAEGainHDR_DOL_LEF(ss_cus_sensor *handle, u32 gain)
{
    imx335_params *params = (imx335_params *)handle->private_data;
    u16 imx335_mipi_gain_reg = 0;

    pCus_SetAEGainHDR_DOL_Calculate(gain, &imx335_mipi_gain_reg);
    params->tGain_hdr_dol_lef_reg[0].data = imx335_mipi_gain_reg & 0x00ff;
    params->tGain_hdr_dol_lef_reg[1].data = (imx335_mipi_gain_reg>>8) & 0x0007;

    SENSOR_DMSG("[%s] set gain/reg=%u/0x%x\n", __FUNCTION__, gain, params->tGain_hdr_dol_lef_reg[0].data);

    params->dirty = true;
    return SUCCESS;
}

int imx335_mipi_cus_camsensor_init_handle_linear(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor *handle = drv_handle;
    imx335_params *params;
    int res, ret;

    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }
    SENSOR_DMSG("[%s]", __FUNCTION__);
    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }

    params = (imx335_params *)handle->private_data;
    memcpy(params->tVts_reg, imx335_mipi_vts_reg, sizeof(imx335_mipi_vts_reg));
    memcpy(params->tGain_reg, imx335_mipi_gain_reg, sizeof(imx335_mipi_gain_reg));
    memcpy(params->tExpo_reg, imx335_mipi_expo_reg, sizeof(imx335_mipi_expo_reg));

    ret = sprintf(handle->strSensorStreamName,"IMX335_MIPI");
    if(ret < 0)
    {
        SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
        return FAIL;
    }

    handle->sif_bus                                               = SENSOR_IFBUS_TYPE;
    handle->data_prec                                             = SENSOR_DATAPREC;
    handle->bayer_id                                              = SENSOR_BAYERID;
    handle->RGBIR_id                                              = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num                = SENSOR_MIPI_LANE_NUM;
    handle->interface_attr.attr_mipi.mipi_data_format             = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order               = 0; //don't care in RGB pattern.
    handle->interface_attr.attr_mipi.mipi_hdr_mode                = CUS_HDR_MODE_NONE;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->i2c_cfg.mode                                          = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt                                           = SENSOR_I2C_FMT;
    handle->i2c_cfg.address                                       = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed                                         = SENSOR_I2C_SPEED;

    handle->pCus_sensor_poweron                                   = pCus_poweron;
    handle->pCus_sensor_poweroff                                  = pCus_poweroff;

    handle->mclk                                                  = Preview_MCLK_SPEED;

    handle->video_res_supported.ulcur_res                         = 0;
    for (res = 0; res < LINEAR_RES_END; res++) {
        handle->video_res_supported.num_res = res+1;
        handle->video_res_supported.res[res].u16width             = imx335_mipi_linear[res].senif.preview_w;
        handle->video_res_supported.res[res].u16height            = imx335_mipi_linear[res].senif.preview_h;
        handle->video_res_supported.res[res].u16max_fps           = imx335_mipi_linear[res].senout.max_fps;
        handle->video_res_supported.res[res].u16min_fps           = imx335_mipi_linear[res].senout.min_fps;
        handle->video_res_supported.res[res].u16crop_start_x      = imx335_mipi_linear[res].senif.crop_start_X;
        handle->video_res_supported.res[res].u16crop_start_y      = imx335_mipi_linear[res].senif.crop_start_y;
        handle->video_res_supported.res[res].u16OutputWidth       = imx335_mipi_linear[res].senout.width;
        handle->video_res_supported.res[res].u16OutputHeight      = imx335_mipi_linear[res].senout.height;
        ret = sprintf(handle->video_res_supported.res[res].strResDesc, imx335_mipi_linear[res].senstr.strResDesc);
        if(ret < 0)
        {
            SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
            return FAIL;
        }
    }

    handle->pCus_sensor_init                                      = pCus_init_mipi4lane_5m30fps_linear;
    handle->pCus_sensor_GetVideoResNum                            = pCus_GetVideoResNum;
    handle->pCus_sensor_GetVideoRes                               = pCus_GetVideoRes;
    handle->pCus_sensor_GetCurVideoRes                            = pCus_GetCurVideoRes;
    handle->pCus_sensor_SetVideoRes                               = pCus_SetVideoRes;

    handle->pCus_sensor_GetOrien                                  = pCus_GetOrien;
    handle->pCus_sensor_SetOrien                                  = pCus_SetOrien;
    handle->pCus_sensor_GetFPS                                    = pCus_GetFPS;
    handle->pCus_sensor_SetFPS                                    = pCus_SetFPS;
    handle->pCus_sensor_SetPatternMode                            = imx335_SetPatternMode;
    handle->pCus_sensor_GetAEInfo                                 = pCus_sensor_GetAEInfo;
    handle->pCus_sensor_AEStatusNotify                            = pCus_AEStatusNotify;
    handle->pCus_sensor_GetAEUSecs                                = pCus_GetAEUSecs;
    handle->pCus_sensor_SetAEUSecs                                = pCus_SetAEUSecs;
    handle->pCus_sensor_GetAEGain                                 = pCus_GetAEGain;
    handle->pCus_sensor_SetAEGain                                 = pCus_SetAEGain;

    imx335_mipi_Preview_line_period = 8080;
    imx335_mipi_Preview_line_period_HDR_DOL = 9411;
    handle->sensor_ae_info_cfg.u8AEGainDelay                      = SENSOR_GAIN_DELAY_FRAME_COUNT;
    handle->sensor_ae_info_cfg.u8AEShutterDelay                   = SENSOR_SHUTTER_DELAY_FRAME_COUNT;
    handle->sensor_ae_info_cfg.u8AEGainCtrlNum                    = 1;
    handle->sensor_ae_info_cfg.u8AEShutterCtrlNum                 = 1;
    handle->sensor_ae_info_cfg.u32AEGain_min                      = SENSOR_MIN_GAIN;
    handle->sensor_ae_info_cfg.u32AEGain_max                      = SENSOR_MAX_GAIN;
    handle->sensor_ae_info_cfg.u32AEShutter_min                   = imx335_mipi_Preview_line_period * 9;
    handle->sensor_ae_info_cfg.u32AEShutter_max                   = 1000000000/imx335_mipi_linear[0].senout.min_fps;
    handle->sensor_ae_info_cfg.u32AEShutter_step                  = imx335_mipi_Preview_line_period;

    params->res.orit                                              = SENSOR_ORIT;
    params->expo.vts                                              = imx335_mipi_vts_30fps;
    params->dirty                                                 = false;
    params->expo.expo_lines                                       = 4000;
    params->expo.expo_lef_us                                      = 32320;
    params->expo.final_gain                                       = SENSOR_MIN_GAIN;
    params->expo.fps                                              = Preview_MAX_FPS;
    params->pwdn_POLARITY                                         = SENSOR_PWDN_POL;  //CUS_CLK_POL_NEG;
    params->reset_POLARITY                                        = SENSOR_RST_POL;   //CUS_CLK_POL_NEG;

    return SUCCESS;
}

int imx335_mipi_cus_camsensor_init_handle_hdr_dol_sef(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor *handle = drv_handle;
    imx335_params *params = NULL;
    int res, ret;

    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }
    SENSOR_DMSG("[%s]", __FUNCTION__);
    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }

    params = (imx335_params *)handle->private_data;
    memcpy(params->tVts_reg, imx335_mipi_vts_reg, sizeof(imx335_mipi_vts_reg));
    memcpy(params->tExpo_rhs1_reg, imx335_mipi_expo_rhs1_reg, sizeof(imx335_mipi_expo_rhs1_reg));
    memcpy(params->tExpo_shr_dol1_reg, imx335_mipi_expo_shr_dol1_reg, sizeof(imx335_mipi_expo_shr_dol1_reg));
    memcpy(params->tGain_hdr_dol_sef_reg, gain_HDR_DOL_SEF1_reg, sizeof(gain_HDR_DOL_SEF1_reg));

    ret = sprintf(handle->strSensorStreamName,"IMX335_MIPI_HDR_SEF");
    if(ret < 0)
    {
        SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
        return FAIL;
    }

    handle->sif_bus                                               = SENSOR_IFBUS_TYPE;
    handle->data_prec                                             = SENSOR_DATAPREC_DOL;
    handle->bayer_id                                              = SENSOR_BAYERID_HDR_DOL;
    handle->RGBIR_id                                              = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num                = SENSOR_MIPI_LANE_NUM_DOL;
    handle->interface_attr.attr_mipi.mipi_data_format             = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_hdr_mode                = CUS_HDR_MODE_SONY_DOL;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 1;

    handle->i2c_cfg.mode                                          = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt                                           = SENSOR_I2C_FMT;
    handle->i2c_cfg.address                                       = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed                                         = SENSOR_I2C_SPEED;

    handle->pCus_sensor_poweron                                   = pCus_poweron;
    handle->pCus_sensor_poweroff                                  = pCus_poweroff;

    handle->mclk                                                  = Preview_MCLK_SPEED_HDR_DOL;

    handle->video_res_supported.ulcur_res                         = 0;
    for (res = 0; res < HDR_RES_END; res++) {
        handle->video_res_supported.num_res = res+1;
        handle->video_res_supported.res[res].u16width             = imx335_mipi_hdr[res].senif.preview_w;
        handle->video_res_supported.res[res].u16height            = imx335_mipi_hdr[res].senif.preview_h;
        handle->video_res_supported.res[res].u16max_fps           = imx335_mipi_hdr[res].senout.max_fps;
        handle->video_res_supported.res[res].u16min_fps           = imx335_mipi_hdr[res].senout.min_fps;
        handle->video_res_supported.res[res].u16crop_start_x      = imx335_mipi_hdr[res].senif.crop_start_X;
        handle->video_res_supported.res[res].u16crop_start_y      = imx335_mipi_hdr[res].senif.crop_start_y;
        handle->video_res_supported.res[res].u16OutputWidth       = imx335_mipi_hdr[res].senout.width;
        handle->video_res_supported.res[res].u16OutputHeight      = imx335_mipi_hdr[res].senout.height;
        ret = sprintf(handle->video_res_supported.res[res].strResDesc, imx335_mipi_hdr[res].senstr.strResDesc);
        if(ret < 0)
        {
            SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
            return FAIL;
        }
    }

    handle->pCus_sensor_init                                      = pCus_init_mipi4lane5m25fps_HDR_DOL;
    handle->pCus_sensor_GetVideoResNum                            = pCus_GetVideoResNum;
    handle->pCus_sensor_GetVideoRes                               = pCus_GetVideoRes;
    handle->pCus_sensor_GetCurVideoRes                            = pCus_GetCurVideoRes;
    handle->pCus_sensor_SetVideoRes                               = pCus_SetVideoRes_HDR_DOL;

    handle->pCus_sensor_GetOrien                                  = pCus_GetOrien;
    handle->pCus_sensor_SetOrien                                  = pCus_SetOrien;
    handle->pCus_sensor_GetFPS                                    = pCus_GetFPS_HDR_DOL_SEF1;
    handle->pCus_sensor_SetFPS                                    = pCus_SetFPS_HDR_DOL_SEF1;

    handle->pCus_sensor_AEStatusNotify                            = pCus_AEStatusNotifyHDR_DOL_SEF1;
    handle->pCus_sensor_GetAEUSecs                                = pCus_GetAEUSecsHDR_DOL_SEF1;
    handle->pCus_sensor_SetAEUSecs                                = pCus_SetAEUSecsHDR_DOL_SEF1;
    handle->pCus_sensor_GetAEGain                                 = pCus_GetAEGainHDR_DOL_SEF1;
    handle->pCus_sensor_SetAEGain                                 = pCus_SetAEGainHDR_DOL_SEF1;
    handle->pCus_sensor_GetAEInfo                                 = pCus_sensor_GetAEInfo;
    imx335_mipi_Preview_line_period_HDR_DOL = 9411;
    params->max_rhs1 = 290;
    handle->sensor_ae_info_cfg.u8AEGainDelay                      = SENSOR_GAIN_DELAY_FRAME_COUNT_HDR_DOL;
    handle->sensor_ae_info_cfg.u8AEShutterDelay                   = SENSOR_SHUTTER_DELAY_FRAME_COUNT_HDR_DOL;
    handle->sensor_ae_info_cfg.u8AEGainCtrlNum                    = 2;
    handle->sensor_ae_info_cfg.u8AEShutterCtrlNum                 = 2;
    handle->sensor_ae_info_cfg.u32AEGain_min                      = SENSOR_MIN_GAIN;
    handle->sensor_ae_info_cfg.u32AEGain_max                      = SENSOR_MAX_GAIN;
    handle->sensor_ae_info_cfg.u32AEShutter_min                   = imx335_mipi_Preview_line_period_HDR_DOL * 4;
    handle->sensor_ae_info_cfg.u32AEShutter_max                   = imx335_mipi_Preview_line_period_HDR_DOL * params->max_rhs1;
    handle->sensor_ae_info_cfg.u32AEShutter_step                  = imx335_mipi_Preview_line_period_HDR_DOL;

    params->expo.vts                                              = imx335_mipi_vts_30fps_HDR_DOL;
    params->expo.expo_lines                                       = 4250;
    params->pwdn_POLARITY                                         = SENSOR_PWDN_POL;  //CUS_CLK_POL_NEG;
    params->reset_POLARITY                                        = SENSOR_RST_POL;   //CUS_CLK_POL_NEG;

    return SUCCESS;
}
static int imx335_mipi_cus_camsensor_init_handle_hdr_dol_lef(ss_cus_sensor* drv_handle)
{
    ss_cus_sensor *handle = drv_handle;
    imx335_params *params;
    s32 res, ret;
    if (!handle) {
        SENSOR_DMSG("[%s] not enough memory!\n", __FUNCTION__);
        return FAIL;
    }

    if (handle->private_data == NULL) {
        SENSOR_EMSG("[%s] Private data is empty!\n", __FUNCTION__);
        return FAIL;
    }
    params = (imx335_params *)handle->private_data;
    memcpy(params->tVts_reg, imx335_mipi_vts_reg, sizeof(imx335_mipi_vts_reg));
    memcpy(params->tExpo_reg, imx335_mipi_expo_reg, sizeof(imx335_mipi_expo_reg));
    memcpy(params->tGain_hdr_dol_lef_reg, gain_HDR_DOL_LEF_reg, sizeof(gain_HDR_DOL_LEF_reg));

    ret = sprintf(handle->strSensorStreamName,"IMX335_MIPI_HDR_LEF");
    if(ret < 0)
    {
        SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
        return FAIL;
    }

    handle->sif_bus                                               = SENSOR_IFBUS_TYPE;
    handle->data_prec                                             = SENSOR_DATAPREC_DOL;
    handle->bayer_id                                              = SENSOR_BAYERID_HDR_DOL;
    handle->RGBIR_id                                              = SENSOR_RGBIRID;

    handle->interface_attr.attr_mipi.mipi_lane_num                = SENSOR_MIPI_LANE_NUM_DOL;
    handle->interface_attr.attr_mipi.mipi_data_format             = CUS_SEN_INPUT_FORMAT_RGB;
    handle->interface_attr.attr_mipi.mipi_yuv_order               = 0; //don't care in RGB pattern.
    handle->interface_attr.attr_mipi.mipi_hdr_mode                = CUS_HDR_MODE_SONY_DOL;
    handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

    handle->i2c_cfg.mode                                          = SENSOR_I2C_LEGACY;
    handle->i2c_cfg.fmt                                           = SENSOR_I2C_FMT;
    handle->i2c_cfg.address                                       = SENSOR_I2C_ADDR;
    handle->i2c_cfg.speed                                         = SENSOR_I2C_SPEED;

    handle->pCus_sensor_poweron                                   = pCus_poweron_HDR_DOL_LEF;
    handle->pCus_sensor_poweroff                                  = pCus_poweroff_HDR_DOL_LEF;

    handle->mclk                                                  = Preview_MCLK_SPEED_HDR_DOL;

    handle->video_res_supported.ulcur_res                         = 0;
    for (res = 0; res < HDR_RES_END; res++) {
        handle->video_res_supported.num_res = res+1;
        handle->video_res_supported.res[res].u16width             = imx335_mipi_hdr[res].senif.preview_w;
        handle->video_res_supported.res[res].u16height            = imx335_mipi_hdr[res].senif.preview_h;
        handle->video_res_supported.res[res].u16max_fps           = imx335_mipi_hdr[res].senout.max_fps;
        handle->video_res_supported.res[res].u16min_fps           = imx335_mipi_hdr[res].senout.min_fps;
        handle->video_res_supported.res[res].u16crop_start_x      = imx335_mipi_hdr[res].senif.crop_start_X;
        handle->video_res_supported.res[res].u16crop_start_y      = imx335_mipi_hdr[res].senif.crop_start_y;
        handle->video_res_supported.res[res].u16OutputWidth       = imx335_mipi_hdr[res].senout.width;
        handle->video_res_supported.res[res].u16OutputHeight      = imx335_mipi_hdr[res].senout.height;
        ret = sprintf(handle->video_res_supported.res[res].strResDesc, imx335_mipi_hdr[res].senstr.strResDesc);
        if(ret < 0)
        {
            SENSOR_EMSG("[%s][%d] String format FAIL!\n", __FUNCTION__, __LINE__);
            return FAIL;
        }
    }

    handle->pCus_sensor_init                                      = pCus_init_HDR_DOL_LEF;
    handle->pCus_sensor_GetVideoResNum                            = NULL;
    handle->pCus_sensor_GetVideoRes                               = NULL;
    handle->pCus_sensor_GetCurVideoRes                            = NULL;
    handle->pCus_sensor_SetVideoRes                               = NULL;

    handle->pCus_sensor_GetOrien                                  = pCus_GetOrien_HDR_DOL_LEF;
    handle->pCus_sensor_SetOrien                                  = pCus_SetOrien_HDR_DOL_LEF;
    handle->pCus_sensor_GetFPS                                    = pCus_GetFPS_HDR_DOL_LEF;
    handle->pCus_sensor_SetFPS                                    = pCus_SetFPS_HDR_DOL_LEF;
    handle->pCus_sensor_SetPatternMode                            = imx335_SetPatternMode_hdr_dol_lef;

    handle->pCus_sensor_AEStatusNotify                            = pCus_AEStatusNotifyHDR_DOL_LEF;
    handle->pCus_sensor_GetAEUSecs                                = pCus_GetAEUSecs_HDR_DOL_LEF;
    handle->pCus_sensor_SetAEUSecs                                = pCus_SetAEUSecsHDR_DOL_LEF;
    handle->pCus_sensor_GetAEGain                                 = pCus_GetAEGain_HDR_DOL_LEF;
    handle->pCus_sensor_SetAEGain                                 = pCus_SetAEGainHDR_DOL_LEF;
    handle->pCus_sensor_GetAEInfo                                 = pCus_sensor_GetAEInfo;
    imx335_mipi_Preview_line_period_HDR_DOL = 9411;
    handle->sensor_ae_info_cfg.u8AEGainDelay                      = SENSOR_GAIN_DELAY_FRAME_COUNT_HDR_DOL;
    handle->sensor_ae_info_cfg.u8AEShutterDelay                   = SENSOR_SHUTTER_DELAY_FRAME_COUNT_HDR_DOL;
    handle->sensor_ae_info_cfg.u8AEGainCtrlNum                    = 2;
    handle->sensor_ae_info_cfg.u8AEShutterCtrlNum                 = 2;
    handle->sensor_ae_info_cfg.u32AEGain_min                      = SENSOR_MIN_GAIN;
    handle->sensor_ae_info_cfg.u32AEGain_max                      = SENSOR_MAX_GAIN;
    handle->sensor_ae_info_cfg.u32AEShutter_min                   = imx335_mipi_Preview_line_period_HDR_DOL * 4;
    handle->sensor_ae_info_cfg.u32AEShutter_max                   = 1000000000/imx335_mipi_hdr[0].senout.min_fps;
    handle->sensor_ae_info_cfg.u32AEShutter_step                  = imx335_mipi_Preview_line_period_HDR_DOL;

    params->res.orit                                              = SENSOR_ORIT;
    params->expo.vts                                              = imx335_mipi_vts_30fps_HDR_DOL;
    params->expo.expo_lines                                       = 673;
    params->dirty                                                 = false;
    params->pwdn_POLARITY                                         = SENSOR_PWDN_POL;  //CUS_CLK_POL_NEG;
    params->reset_POLARITY                                        = SENSOR_RST_POL;   //CUS_CLK_POL_NEG;

    return SUCCESS;
}

SENSOR_DRV_ENTRY_IMPL_END_EX(IMX335_HDR,
                            imx335_mipi_cus_camsensor_init_handle_linear,
                            imx335_mipi_cus_camsensor_init_handle_hdr_dol_sef,
                            imx335_mipi_cus_camsensor_init_handle_hdr_dol_lef,
                            imx335_params
                         );
