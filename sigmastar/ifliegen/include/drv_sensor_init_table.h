/*
 * drv_sensor_init_table.h- Sgs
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

#ifndef _DRV_SENSOR_INIT_H_
#define _DRV_SENSOR_INIT_H_

//#define SENSOR_INIT_CMDQ_MODE
#define SENSOR_INIT_DRV_MODE

/* for sensor driver */
#define I2C_1A1B_W(reg,val) {(reg),(val)}
#define CMDQ_DELAY_MS(ms) {(0xFFFF),(ms)}

#define I2CM_1A1D_W(slave_addr,reg,val) \
        {(reg),(val)}

#define I2CM_1A1D_W_BURST2(slave_addr,reg,d0,d1) \
        {(reg),(d0)},\
        {(reg)+1,(d1)}

#define I2CM_1A1D_W_BURST3(slave_addr,reg,d0,d1,d2) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)}

#define I2CM_1A1D_W_BURST4(slave_addr,reg,d0,d1,d2,d3) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)}

#define I2CM_1A1D_W_BURST5(slave_addr,reg,d0,d1,d2,d3,d4) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)},\
        {(reg)+4,(d4)}

#define I2CM_1A1D_W_BURST6(slave_addr,reg,d0,d1,d2,d3,d4,d5) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)},\
        {(reg)+4,(d4)},\
        {(reg)+5,(d5)}

#define I2CM_1A1D_W_BURST7(slave_addr,reg,d0,d1,d2,d3,d4,d5,d6) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)},\
        {(reg)+4,(d4)},\
        {(reg)+5,(d5)},\
        {(reg)+6,(d6)}

#define I2CM_2A1D_W(slave_addr,reg,val) \
        {(reg),(val)}

#define I2CM_2A1D_W_BURST2(slave_addr,reg,d0,d1) \
        {(reg),(d0)},\
        {(reg)+1,(d1)}

#define I2CM_2A1D_W_BURST3(slave_addr,reg,d0,d1,d2) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)}

#define I2CM_2A1D_W_BURST4(slave_addr,reg,d0,d1,d2,d3) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)}

#define I2CM_2A1D_W_BURST5(slave_addr,reg,d0,d1,d2,d3,d4) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)},\
        {(reg)+4,(d4)}

#define I2CM_2A1D_W_BURST6(slave_addr,reg,d0,d1,d2,d3,d4,d5) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)},\
        {(reg)+3,(d3)},\
        {(reg)+4,(d4)},\
        {(reg)+5,(d5)}

#define I2CM_2A2D_W(slave_addr,reg,val) \
        {(reg),(val)}

#define I2CM_2A2D_W_BURST2(slave_addr,reg,d0,d1) \
        {(reg),(d0)},\
        {(reg)+1,(d1)}

#define I2CM_2A2D_W_BURST3(slave_addr,reg,d0,d1,d2) \
        {(reg),(d0)},\
        {(reg)+1,(d1)},\
        {(reg)+2,(d2)}

#define SENSOR_INIT_TABLE I2C_ARRAY

#endif
