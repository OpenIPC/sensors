#ifndef _DRV_SENSOR_H_
#define _DRV_SENSOR_H_

#include "drv_ss_cus_sensor.h"

#define SENSOR_PAD_NUM 4

typedef int (*SensorInitHandle)(ss_cus_sensor *);

s32 DRV_SENSOR_IF_SensorHandleVer(u16 nMajVer, u16 nMinVer);
s32 DRV_SENSOR_IF_SensorIFVer(u16 nMajVer, u16 nMinVer);
s32 DRV_SENSOR_IF_SensorI2CVer(u16 nMajVer, u16 nMinVer);
s32 DRV_SENSOR_IF_RegisterSensorDriverEx(u32 nSNRPadID, SensorInitHandle pfnSensorInitHandle, void *pPrivateData);
s32 DRV_SENSOR_IF_RegisterSensorI2CSlaveID(u32 nSNRPadID, u32 nSlaveID);
s32 DRV_SENSOR_IF_Release(u32 nSNRPadID);

#endif
