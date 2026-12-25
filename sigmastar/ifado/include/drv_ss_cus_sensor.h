#ifndef _DRV_SS_CUS_SENSOR_H_
#define _DRV_SS_CUS_SENSOR_H_

#include "sensor_i2c_api.h"
#include <linux/types.h>

struct _cus_camsensor_res
{
    u16 u16width;
    u16 u16height;
    u16 u16max_fps;
    u16 u16min_fps;
    u16 u16crop_start_x;
    u16 u16crop_start_y;
    u16 u16OutputWidth;
    u16 u16OutputHeight;
    u16 u16MinFrameLengthLine;
    u16 u16RowTime;
    char strResDesc[32];
} __attribute__((aligned(4)));

typedef struct _cus_camsensor_res cus_camsensor_res;

struct _cus_camsensor_res_list
{
    u32 num_res;
    u32 ulcur_res;
    cus_camsensor_res res[31] __attribute__((aligned(1)));
} __attribute__((aligned(4)));

typedef struct _cus_camsensor_res_list cus_camsensor_res_list;

typedef enum
{
    CUS_BAYER_RG = 0,
    CUS_BAYER_GR = 1,
    CUS_BAYER_BG = 2,
    CUS_BAYER_GB = 3,
} CUS_SEN_BAYER;

typedef enum
{
    CUS_RGBIR_NONE = 0,
    CUS_RGBIR_R0 = 1,
    CUS_RGBIR_G0 = 2,
    CUS_RGBIR_B0 = 3,
    CUS_RGBIR_G1 = 4,
    CUS_RGBIR_G2 = 5,
    CUS_RGBIR_I0 = 6,
    CUS_RGBIR_G3 = 7,
    CUS_RGBIR_I1 = 8,
} CUS_SEN_RGBIR;

typedef enum
{
    CUS_ORIT_M0F0 = 0,
    CUS_ORIT_M1F0 = 1,
    CUS_ORIT_M0F1 = 2,
    CUS_ORIT_M1F1 = 3,
} CUS_CAMSENSOR_ORIT;

typedef enum
{
    CUS_SNR_ANADEC_STATUS_NO_READY = 0,
    CUS_SNR_ANADEC_STATUS_DISCNT = 1,
    CUS_SNR_ANADEC_STATUS_CONNECT = 2,
    CUS_SNR_ANADEC_STATUS_NUM = 3,
} CUS_SNR_Anadec_Status_e;

typedef enum
{
    CUS_SNR_ANADEC_TRANSFERMODE_CVBS = 0,
    CUS_SNR_ANADEC_TRANSFERMODE_CVI = 1,
    CUS_SNR_ANADEC_TRANSFERMODE_TVI = 2,
    CUS_SNR_ANADEC_TRANSFERMODE_AHD = 3,
    CUS_SNR_ANADEC_TRANSFERMODE_NUM = 4,
} CUS_SNR_Anadec_TransferMode_e;

typedef enum
{
    CUS_SNR_IR_NONE = 0,
    CUS_SNR_IR_WITH_GLOBALSHUTTER_SENSOR = 1,
    CUS_SNR_IR_WITH_ROLLINGSHUTTER_SENSOR = 2,
    CUS_SNR_IR_ALWAYS = 3,
} CUS_SNR_IR_WITH_SHUTTER_TYPE_e;

typedef struct
{
    u8 bLedEn;
    u8 nPwm_Id;
    u8 nPwm_Inv;
    u64 nPwm_period;
    u64 nPwm_Duty;
    CUS_SNR_IR_WITH_SHUTTER_TYPE_e eShutterType;
} CUS_SNR_IR_Attr_t;

typedef enum
{
    CUS_SNR_ANADEC_FORMAT_NTSC = 0,
    CUS_SNR_ANADEC_FORMAT_PAL = 1,
    CUS_SNR_ANADEC_FORMAT_NUM = 2,
} CUS_SNR_Anadec_Format_e;

typedef enum
{
    CUS_SNR_ANADEC_SRC_NO_READY = 0,
    CUS_SNR_ANADEC_SRC_DISCNT = 1,
    CUS_SNR_ANADEC_SRC_PAL = 2,
    CUS_SNR_ANADEC_SRC_NTSC = 3,
    CUS_SNR_ANADEC_SRC_HD_25P = 4,
    CUS_SNR_ANADEC_SRC_HD_30P = 5,
    CUS_SNR_ANADEC_SRC_HD_50P = 6,
    CUS_SNR_ANADEC_SRC_HD_60P = 7,
    CUS_SNR_ANADEC_SRC_FHD_25P = 8,
    CUS_SNR_ANADEC_SRC_FHD_30P = 9,
} CUS_SNR_ANADEC_SRC_TYPE;

struct CUS_SNR_Anadec_SrcAttr_s
{
    CUS_SNR_Anadec_Status_e eStatus;
    CUS_SNR_Anadec_TransferMode_e eTransferMode;
    CUS_SNR_Anadec_Format_e eFormat;
    u32 width;
    u32 height;
    u32 u32Fps;
};

typedef struct CUS_SNR_Anadec_SrcAttr_s CUS_SNR_Anadec_SrcAttr_t;

typedef enum
{
    CUS_FRAME_INACTIVE = 0,
    CUS_FRAME_ACTIVE = 1,
} CUS_CAMSENSOR_AE_STATUS_NOTIFY;

typedef enum
{
    CUS_DATAPRECISION_8 = 0,
    CUS_DATAPRECISION_10 = 1,
    CUS_DATAPRECISION_16 = 2,
    CUS_DATAPRECISION_12 = 3,
    CUS_DATAPRECISION_14 = 4,
} CUS_DATAPRECISION;

typedef enum
{
    CUS_SENIF_BUS_PARL = 0,
    CUS_SENIF_BUS_MIPI = 1,
    CUS_SENIF_BUS_BT601 = 2,
    CUS_SENIF_BUS_BT656 = 3,
    CUS_SENIF_BUS_BT1120 = 4,
    CUS_SENIF_BUS_LVDS = 5,
    CUS_SENIF_BUS_MAX = 6,
} CUS_SENIF_BUS;

typedef enum
{
    CUS_CLK_POL_NEG = 0,
    CUS_CLK_POL_POS = 1,
} CUS_CLK_POL;

typedef enum
{
    CUS_CMU_CLK_27MHZ = 0,
    CUS_CMU_CLK_21P6MHZ = 1,
    CUS_CMU_CLK_12MHZ = 2,
    CUS_CMU_CLK_5P4MHZ = 3,
    CUS_CMU_CLK_36MHZ = 4,
    CUS_CMU_CLK_54MHZ = 5,
    CUS_CMU_CLK_43P2MHZ = 6,
    CUS_CMU_CLK_61P7MHZ = 7,
    CUS_CMU_CLK_72MHZ = 8,
    CUS_CMU_CLK_48MHZ = 9,
    CUS_CMU_CLK_24MHZ = 10,
    CUS_CMU_CLK_37P125MHZ = 11,
    CUS_CMU_CLK_LPLL_DIV1 = 12,
    CUS_CMU_CLK_LPLL_DIV2 = 13,
    CUS_CMU_CLK_LPLL_DIV4 = 14,
    CUS_CMU_CLK_LPLL_DIV8 = 15,
} CUS_MCLK_FREQ;

typedef enum
{
    CUS_VIF_BT656_EAV_DETECT = 0,
    CUS_VIF_BT656_SAV_DETECT = 1,
} CUS_VIF_BT656_CHANNEL_SELECT;

typedef enum
{
    CUS_VIF_BT656_VSYNC_DELAY_1LINE = 0,
    CUS_VIF_BT656_VSYNC_DELAY_2LINE = 1,
    CUS_VIF_BT656_VSYNC_DELAY_0LINE = 2,
    CUS_VIF_BT656_VSYNC_DELAY_AUTO = 3,
} CUS_VIF_BT656_VSYNC_DELAY;

typedef enum
{
    CUS_BT656_CLK_EDGE_SINGLE_UP = 0,
    CUS_BT656_CLK_EDGE_SINGLE_DOWN = 1,
    CUS_BT656_CLK_EDGE_DOUBLE = 2,
    CUS_BT656_CLK_EDGE_MAX = 3,
} CUS_BT656_ClkEdge_e;

typedef enum
{
    CUS_SENSOR_MASTER_MODE = 0,
    CUS_SENSOR_SLAVE_MODE = 1,
} CUS_SENSOR_MODE;

typedef enum
{
    CUS_SENSOR_SUSPEND = 0,
    CUS_SENSOR_RESUME = 1,
} CUS_SENSOR_STR_MODE;

typedef enum
{
    CUS_FASTAE_EXEC_TYPE_OFF = 0,
    CUS_FASTAE_EXEC_TYPE_SYSTEM = 1,
    CUS_FASTAE_EXEC_TYPE_SENSOR = 2,
} CUS_FASTAE_EXEC_TYPE_e;

typedef struct
{
    u8 u8AEGainDelay;
    u8 u8AEShutterDelay;
    u8 u8AEGainCtrlNum;
    u8 u8AEShutterCtrlNum;
    u32 u32PixelSize;
    u32 u32AEShutter_length;
    u32 u32AEShutter_max;
    u32 u32AEShutter_min;
    u32 u32AEShutter_step;
    u32 u32AEGain_max;
    u32 u32AEGain_min;
    CUS_FASTAE_EXEC_TYPE_e enType;
} __attribute__((aligned(4))) CUS_SENSOR_AE_INFO_t;

typedef struct
{
    u32 length;
    u32 version;
} CUS_CAMSENSOR_CAP;

typedef enum
{
    CUS_CSI_CLK_DISABLE = -1,
    CUS_CSI_CLK_432M = 0,
    CUS_CSI_CLK_384M = 1,
    CUS_CSI_CLK_320M = 2,
    CUS_CSI_CLK_288M = 3,
    CUS_CSI_CLK_240M = 4,
    CUS_CSI_CLK_216M = 5,
    CUS_CSI_CLK_172M = 6,
    CUS_CSI_CLK_144M = 7,
} CUS_CSI_CLK;

typedef enum
{
    CUS_CSI_CTRL_ID_RESET = 0,
    CUS_CSI_CTRL_ID_VC_EN = 1,
    CUS_CSI_CTRL_ID_VC_PD = 2,
    CUS_CSI_CTRL_ID_MAX = 3,
} CUS_CSI_CTRL_ID_e;

typedef enum
{
    CUS_HDR_MODE_NONE = 0,
    CUS_HDR_MODE_SONY_DOL = 1,
    CUS_HDR_MODE_DCG = 2,
    CUS_HDR_MODE_EMBEDDED_RAW8 = 3,
    CUS_HDR_MODE_EMBEDDED_RAW10 = 4,
    CUS_HDR_MODE_EMBEDDED_RAW12 = 5,
    CUS_HDR_MODE_EMBEDDED_RAW14 = 6,
    CUS_HDR_MODE_EMBEDDED_RAW16 = 7,
    CUS_HDR_MODE_COMP = 8,
    CUS_HDR_MODE_LI = 9,
    CUS_HDR_MODE_COMP_VS = 10,
    CUS_HDR_MODE_VC = 11,
    CUS_HDR_MODE_MAX = 12,
} CUS_HDR_MODE;

typedef enum
{
    CUS_HDR_FUSION_TYPE_NONE = 0,
    CUS_HDR_FUSION_TYPE_2T1 = 1,
    CUS_HDR_FUSION_TYPE_3T1 = 2,
    CUS_HDR_FUSION_TYPE_MAX = 3,
} CUS_HDR_FUSION_TYPE;

typedef enum
{
    CUS_LVDS_CTRL_ID_INIT = 0,
    CUS_LVDS_CTRL_ID_DEINIT = 1,
    CUS_LVDS_CTRL_ID_SET_CLK = 2,
    CUS_LVDS_CTRL_ID_SET_NUM_VC = 3,
    CUS_LVDS_CTRL_ID_SET_LANE = 4,
    CUS_LVDS_CTRL_ID_SET_BPP = 5,
    CUS_LVDS_CTRL_ID_SET_SYNC_CODE = 6,
    CUS_LVDS_CTRL_ID_SET_L0_2LANE_SEL = 7,
    CUS_LVDS_CTRL_ID_SET_L1_2LANE_SEL = 8,
    CUS_LVDS_CTRL_ID_SET_2LANE_PN_SWAP = 9,
    CUS_LVDS_CTRL_ID_SET_L0_4LANE_SEL = 10,
    CUS_LVDS_CTRL_ID_SET_L1_4LANE_SEL = 11,
    CUS_LVDS_CTRL_ID_SET_4LANE_PN_SWAP = 12,
    CUS_LVDS_CTRL_ID_SET_L0_8LANE_SEL = 13,
    CUS_LVDS_CTRL_ID_SET_L1_8LANE_SEL = 14,
    CUS_LVDS_CTRL_ID_SET_8LANE_PN_SWAP = 15,
    CUS_LVDS_CTRL_ID_SET_L0_16LANE_SEL = 16,
    CUS_LVDS_CTRL_ID_SET_L1_16LANE_SEL = 17,
    CUS_LVDS_CTRL_ID_SET_16LANE_PN_SWAP = 18,
    CUS_LVDS_CTRL_ID_SET_SYNC_CODE_FRONT = 19,
    CUS_LVDS_CTRL_ID_SET_LVDS_MAC_RST = 20,
    CUS_LVDS_CTRL_ID_MAX = 21,
} CUS_LVDS_CTRL_ID_e;

typedef struct
{
    u8 uVc;
    u16 uValidSav;
    u16 uValidEav;
    u16 uInvalidSav;
    u16 uInvalidEav;
    u16 uMask;
} CUS_LVDS_MODE0_SYNC_CODE_PARAM_t;

typedef struct
{
    u16 usav_eav_1st;
    u16 usav_eav_2nd;
    u16 usav_eav_3rd;
} CUS_LVDS_SYNC_CODE_FRONT_PARAM_t;

typedef struct
{
    u8 uVc;
    u16 uSol;
    u16 uEol;
    u16 uSof;
    u16 uEof;
    u16 uMask;
} CUS_LVDS_MODE1_SYNC_CODE_PARAM_t;

typedef enum
{
    CUS_SLAVE_MODE_CTRL_ID_INIT = 0,
    CUS_SLAVE_MODE_CTRL_ID_DEINIT = 1,
    CUS_SLAVE_MODE_CTRL_ID_ENABLE_XVS = 2,
    CUS_SLAVE_MODE_CTRL_ID_ENABLE_XHS = 3,
    CUS_SLAVE_MODE_CTRL_ID_SET_XVS = 4,
    CUS_SLAVE_MODE_CTRL_ID_SET_XHS = 5,
    CUS_SLAVE_MODE_CTRL_ID_RESET = 6,
} CUS_SLAVE_MODE_CTRL_ID_e;

typedef struct
{
    u32 uLoSt;
    u32 uLoEnd;
    u32 uPeriod;
    u32 uParam;
} CUS_SSM_TIMING_CFG;

typedef struct
{
    CUS_MCLK_FREQ eSrcSck;
    CUS_CLK_POL ePolHsync;
    CUS_CLK_POL ePolVsync;
    u32 uHsyncStartT;
    u32 uHsyncEndT;
    u32 uHsyncPeriod;
    u32 uVsyncStartT;
    u32 uVsyncPeriod;
    u32 uXTrigPeriod;
} CUS_SLAVE_MODE_ATTR_t;

typedef enum
{
    CUS_NUC_MODE_CTRL_ID_INIT = 0,
    CUS_NUC_MODE_CTRL_ID_DEINIT = 1,
    CUS_NUC_MODE_CTRL_ID_SYNCWORD = 2,
    CUS_NUC_MODE_CTRL_ID_CLK = 3,
    CUS_NUC_MODE_CTRL_ID_CFG = 4,
    CUS_NUC_MODE_CTRL_ID_ARRT = 5,
} CUS_NUC_MODE_CTRL_ID_e;

typedef struct
{
    u32 u32Sav_eav_1st;
    u32 u32Sav_eav_2nd;
    u32 u32Sav_eav_3rd;
    u32 u32Valid_sav_4th;
    u32 u32Valid_eav_4th;
    u32 u32Invalid_sav_4th;
    u32 u32Invalid_eav_4th;
    u32 u32SetMode;
} CUS_SYNCCODE_TBALE_t;

typedef struct
{
    u32 ulImageW;
    u32 ulImageH;
    u32 ulImagePack;
    u8 bSnrSleep;
    u8 bLastFrame;
} CUS_UserDefSnrInfo_t;

struct __ISensorIfAPI
{
    version_info version __attribute__((aligned(1)));
    void *pdata;
    int (*PowerOff)(u32, CUS_CLK_POL);
    int (*Reset)(u32, CUS_CLK_POL);
    int (*MCLK)(u32, u8, CUS_MCLK_FREQ);
    int (*SetVIF_ParPinPol)(u32, CUS_CLK_POL, CUS_CLK_POL);
    int (*SetIOPad)(u32, CUS_SENIF_BUS, u32);
    int (*SetUserDefInfo)(u32, CUS_UserDefSnrInfo_t);
    int (*SetCSI_Clk)(u32, CUS_CSI_CLK);
    int (*SetCSI_Lane)(u32, u16, u8);
    int (*SetCSI_LongPacketType)(u32, u16, u16, u16);
    int (*SetCSI_hdr_mode)(u32, CUS_HDR_MODE, u8);
    int (*SetCSI_yuv_order_swap)(u32, u8);
    int (*SetCSI_waveform_calib)(u32, u8, u32);
    int (*SetCSI_User_def)(u32, u8, u8);
    int (*SetCSI_PatternGen)(u32, u16, u8);
    int (*SetSkipFrame)(u32, u32, u32);
    int (*GetCurHDRType)(u32, CUS_HDR_MODE *);
    int (*GetFrameID)(u32, u64 *);
    int (*SetLVDS_Clk)(u32, CUS_CSI_CLK);
    int (*SetLVDS_Lane)(u32, u16, u8);
    int (*SetLVDS_NumVC)(u32, u8);
    int (*SetLVDS_SyncCode)(u32, u8, u16, u16, u16, u16, u16);
    int (*SetLVDS_SyncCode_Front)(u32, u16, u16, u16);
    int (*SetLVDS_BitPerPixel)(u32, u8);
    int (*SetLVDS_Init)(u32, u16);
    int (*SetLVDS_Deinit)(u32);
    s32 (*SetSSM_Init)(u32, u32, CUS_SSM_TIMING_CFG *, CUS_SSM_TIMING_CFG *);
    s32 (*SetSSM_Deinit)(u32);
    s32 (*SetSSM_EnableXvs)(u32, u8);
    s32 (*LvdsCtrl)(u32, CUS_LVDS_CTRL_ID_e, void *);
    s32 (*SlaveModeCtrl)(u32, CUS_SLAVE_MODE_CTRL_ID_e, void *);
    s32 (*NucModeCtrl)(u32, CUS_NUC_MODE_CTRL_ID_e, void *);
    s32 (*CsiCtrl)(u32, CUS_CSI_CTRL_ID_e, void *);
    s32 (*SensorIrCtrl)(u32, CUS_SNR_IR_Attr_t *);
} __attribute__((aligned(4)));

typedef struct __ISensorIfAPI ISensorIfAPI;

typedef union
{
    struct
    {
        u8 paral_data_format;
        u8 paral_yuv_order;
    } attr_parallel;
    struct
    {
        u8 mipi_lane_num;
        u8 mipi_data_format;
        u8 mipi_yuv_order;
        CUS_HDR_MODE mipi_hdr_mode;
        CUS_HDR_FUSION_TYPE mipi_hdr_fusion_type;
        u8 mipi_hdr_virtual_channel_num;
        u32 mipi_user_def;
    } attr_mipi;
    struct
    {
        u32 bt656_total_ch;
        u32 bt656_cur_ch;
        u32 bt656_ch_det_en;
        CUS_VIF_BT656_CHANNEL_SELECT bt656_ch_det_sel;
        u32 bt656_bit_swap;
        u32 bt656_8bit_mode;
        CUS_VIF_BT656_VSYNC_DELAY bt656_vsync_delay;
        u32 bt656_hsync_inv;
        u32 bt656_vsync_inv;
        u32 bt656_clamp_en;
        CUS_BT656_ClkEdge_e bt656_clkedge;
    } attr_bt656;
    struct
    {
        u32 lvds_lane_num;
        u32 lvds_data_format;
        u32 lvds_yuv_order;
        u32 lvds_hsync_mode;
        u32 lvds_sampling_delay;
        CUS_HDR_MODE lvds_hdr_mode;
        u32 lvds_hdr_virtual_channel_num;
        union
        {
            CUS_LVDS_MODE0_SYNC_CODE_PARAM_t sync_code_mode0[4];
            CUS_LVDS_MODE1_SYNC_CODE_PARAM_t sync_code_mode1[4];
        };
        CUS_LVDS_SYNC_CODE_FRONT_PARAM_t sync_code_front[1];
    } attr_lvds;
} InterfaceAttr_u;

struct __ss_cus_sensor
{
    version_info version __attribute__((aligned(1)));
    char strSensorStreamName[32];
    void *private_data;
    void *slave_mode_set;
    app_i2c_cfg i2c_cfg __attribute__((aligned(1)));
    i2c_handle_t *i2c_bus;
    ISensorIfAPI *sensor_if_api;
    CUS_SENSOR_AE_INFO_t sensor_ae_info_cfg __attribute__((aligned(4)));
    CUS_SENIF_BUS sif_bus;
    CUS_SEN_BAYER bayer_id;
    CUS_SEN_RGBIR RGBIR_id;
    CUS_DATAPRECISION data_prec;
    CUS_SENSOR_MODE snr_pad_mode;
    cus_camsensor_res_list video_res_supported __attribute__((aligned(4)));
    InterfaceAttr_u interface_attr;
    CUS_SLAVE_MODE_ATTR_t slave_mode_attr;
    int mclk;
    int (*pCus_sensor_poweron)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_poweroff)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_str)(struct __ss_cus_sensor *, u32, CUS_SENSOR_STR_MODE);
    int (*pCus_sensor_init)(struct __ss_cus_sensor *);
    int (*pCus_sensor_post_init)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_release)(struct __ss_cus_sensor *);
    int (*pCus_sensor_suspend)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_resume)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_reopen)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_streamon)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_SetPatternMode)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_GetSensorID)(struct __ss_cus_sensor *, u32 *);
    int (*pCus_sensor_GetVideoRes)(struct __ss_cus_sensor *, u32, cus_camsensor_res **);
    int (*pCus_sensor_GetCurVideoRes)(struct __ss_cus_sensor *, u32 *, cus_camsensor_res **);
    int (*pCus_sensor_SetVideoRes)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_GetOrien)(struct __ss_cus_sensor *, CUS_CAMSENSOR_ORIT *);
    int (*pCus_sensor_SetOrien)(struct __ss_cus_sensor *, CUS_CAMSENSOR_ORIT);
    int (*pCus_sensor_GetSensorCap)(struct __ss_cus_sensor *, CUS_CAMSENSOR_CAP *);
    int (*pCus_sensor_AEStatusNotify)(struct __ss_cus_sensor *, u32, CUS_CAMSENSOR_AE_STATUS_NOTIFY);
    int (*pCus_sensor_GetAEUSecs)(struct __ss_cus_sensor *, u32 *);
    int (*pCus_sensor_SetAEUSecs)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_GetAEGain)(struct __ss_cus_sensor *, u32 *);
    int (*pCus_sensor_SetAEGain)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_GetAEInfo)(struct __ss_cus_sensor *, CUS_SENSOR_AE_INFO_t *);
    int (*pCus_sensor_GetFPS)(struct __ss_cus_sensor *);
    int (*pCus_sensor_SetFPS)(struct __ss_cus_sensor *, u32);
    u32 (*pCus_sensor_Get_ShutterGainShare)(struct __ss_cus_sensor *, int);
    int (*pCus_sensor_GetVideoResNum)(struct __ss_cus_sensor *, u32 *);
    int (*pCus_sensor_CustDefineFunction)(struct __ss_cus_sensor *, u32, void *);
    int (*pCus_sensor_GetSrcType)(struct __ss_cus_sensor *, u32, CUS_SNR_ANADEC_SRC_TYPE *);
    int (*pCus_sensor_GetSrcAttr)(struct __ss_cus_sensor *, u32, CUS_SNR_Anadec_SrcAttr_t *);
    int (*pCus_sensor_SetSrcAttr)(struct __ss_cus_sensor *, u32, CUS_SNR_Anadec_SrcAttr_t *);
    u32 (*pCus_sensor_TryAEGain)(struct __ss_cus_sensor *, u32);
    u32 (*pCus_sensor_TryAEShutter)(struct __ss_cus_sensor *, u32);
    int (*pCus_sensor_GetCurSwtichSensorId)(struct __ss_cus_sensor *, u32 *);
    int (*pCus_sensor_SetSyncCode)(struct __ss_cus_sensor *, CUS_SYNCCODE_TBALE_t);
    int (*pCus_sensor_SetISPConverStatus)(struct __ss_cus_sensor *, u8);
    int (*pCus_sensor_WarmBootInit)(struct __ss_cus_sensor *, u32);
} __attribute__((aligned(4)));

typedef struct __ss_cus_sensor ss_cus_sensor;

#endif
