// SPDX-License-Identifier: GPL-2.0
/*
 * SmartSens SC2231 driver for SigmaStar infinity6 (SSC325).
 *
 * The register map, the 1920x1080@20fps power-up sequence, the exposure
 * encoding (20 bits in 0x3e00-0x3e02, four of them fractional, one count per
 * half line), the gain ladder (0x3e06-0x3e09 with the 0x3630/0x3632 pair the
 * top digital step switches) and the 0x3812 group hold follow Allwinner's
 * sunxi-vin sc2231_mipi.c; the sequence is that file's sensor_1080p20_regs[],
 * bytes unchanged:
 *
 *     Copyright (c) 2017 by Allwinnertech Co., Ltd.
 *     http://www.allwinnertech.com
 *     Authors: Zhao Wei <zhaowei@allwinnertech.com>
 *              Liang WeiJie <liangweijie@allwinnertech.com>
 *
 *     This program is free software; you can redistribute it and/or modify
 *     it under the terms of the GNU General Public License version 2 as
 *     published by the Free Software Foundation.
 *
 * The HAL glue -- which callbacks exist -- is written against
 * include/drv_ms_cus_sensor.h. The SigmaStar-specific part of it still
 * follows sensor_sc2239_mipi.c in this directory: the exposure arithmetic
 * (half lines from microseconds, the floor of 2, the frame growing to
 * (half_lines + 9) / 2 when the exposure needs it), get_fps/set_fps, the
 * power-on sequence, the CSI setup (216 MHz, LongPacketType 0x1C00, the 50 ms
 * wait), the 29630 ns line period, and the shutter-info and AE-range
 * callbacks. That file's header is a SigmaStar notice.
 *
 * Values that come from the board rather than from a document: the MIPI link
 * is two lanes (0x3018 = 0x33 in the sequence agrees), and the line is 2200
 * HTS at a 74.25 MHz pixel clock, 29.63 us either way.
 */

#ifdef __cplusplus
extern "C" {
#endif

#include <drv_sensor.h>
#include <drv_sensor_common.h>
#include <sensor_i2c_api.h>
#include <linux/ratelimit.h>

#ifdef __cplusplus
}
#endif

SENSOR_DRV_ENTRY_IMPL_BEGIN_EX(SC2231);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE CAM_OS_ARRAY_SIZE
#endif

/* ---- what the part is and how it is wired ------------------------------ */

#define SC2231_MODEL_ID "sc2231_MIPI"
#define SC2231_I2C_ADDR 0x60
#define SC2231_I2C_SPEED 240000
#define SC2231_I2C_FMT I2C_FMT_A16D8
#define SC2231_MCLK CUS_CMU_CLK_27MHZ
#define SC2231_MIPI_LANES 2
/* Gain is 1x = 1024, the way the ISP hands it over. Allwinner's ladder
 * counts in sixteenths (16 = 1x) and tops out at 0x2000, 512x. */
#define SC2231_GAIN_MAX 512
#define SC2231_MIN_GAIN 1024

/* 2200 HTS at a 74.25 MHz pixel clock: 29.63 us a line, both ways. */
#define SC2231_LINE_NS 29630

/* 1080p20 -- the only mode the sequence below brings up. */
#define SC2231_WIDTH 1920
#define SC2231_HEIGHT 1080
#define SC2231_FPS_MAX 20
#define SC2231_FPS_MIN 3

/* What the sequence leaves in the sensor: the frame length at 0x320e/0x320f
 * and the exposure at 0x3e00-0x3e02. The register shadows and the frame
 * arithmetic start from the same two numbers, so nothing can come up
 * disagreeing with the bytes that were actually written. */
#define SC2231_VTS 1687
#define SC2231_EXPO_HALF_LINES 3366

/* 0x3e00-0x3e02 carries a 20-bit value with four fractional bits, so the
 * half-line count inside it is 16 bits and 0xffff is all the encoder holds. */
#define SC2231_EXPO_HALF_LINES_MAX 0xffffu

/* ---- registers the driver keeps a shadow of ---------------------------- */

static I2C_ARRAY sc2231_id_regs[] = {
	/* 0x3107/0x3108: the die answers 0x2232. */
	{ 0x3107, 0x22 },
	{ 0x3108, 0x32 },
};

static I2C_ARRAY sc2231_init_seq[] = {
    /* sensor_1080p20_regs[] from Allwinner's sunxi-vin sc2231_mipi.c, bytes
     * unchanged. The VTS and exposure entries are the two constants above so
     * they cannot drift away from the shadows this file keeps. */
    { 0x0103, 0x01 },
    { 0x0100, 0x00 },
    { 0x3039, 0x52 },
    { 0x303B, 0x14 },
    { 0x303D, 0x10 },
    { 0x3221, 0x00 },
    { 0x391E, 0x00 },
    { 0x5780, 0x7F },
    { 0x5781, 0x04 },
    { 0x5782, 0x04 },
    { 0x5783, 0x02 },
    { 0x5784, 0x01 },
    { 0x57A0, 0x00 },
    { 0x57A2, 0x01 },
    { 0x57A4, 0x60 },
    { 0x3002, 0x80 },
    { 0x3000, 0x00 },
    { 0x3001, 0x00 },
    { 0x303F, 0x01 },
    { 0x3018, 0x33 },
    { 0x301A, 0xF0 },
    { 0x301C, 0x78 },
    { 0x3037, 0x20 },
    { 0x4603, 0x00 },
    { 0x3635, 0x1C },
    { 0x363B, 0x16 },
    { 0x3306, 0x50 },
    { 0x330A, 0x00 },
    { 0x330B, 0xD0 },
    { 0x3F00, 0x0F },
    { 0x3F04, 0x04 },
    { 0x3F05, 0x28 },
    { 0x3631, 0x88 },
    { 0x3638, 0x24 },
    { 0x330D, 0x36 },
    { 0x33B3, 0x32 },
    { 0x33B4, 0x32 },
    { 0x3338, 0x37 },
    { 0x33AE, 0x32 },
    { 0x3339, 0x37 },
    { 0x333A, 0x33 },
    { 0x3314, 0x14 },
    { 0x330F, 0x01 },
    { 0x3310, 0x23 },
    { 0x330E, 0x18 },
    { 0x3367, 0x08 },
    { 0x335D, 0x20 },
    { 0x3637, 0x2C },
    { 0x3303, 0x38 },
    { 0x331E, 0x31 },
    { 0x3309, 0x70 },
    { 0x331F, 0x69 },
    { 0x3038, 0x6E },
    { 0x3614, 0x80 },
    { 0x3364, 0x1D },
    { 0x33B6, 0x0F },
    { 0x33B7, 0x3E },
    { 0x33B8, 0x08 },
    { 0x33B9, 0x80 },
    { 0x33BA, 0xC0 },
    { 0x360F, 0x05 },
    { 0x367A, 0x38 },
    { 0x367B, 0x38 },
    { 0x3671, 0xF6 },
    { 0x3672, 0x16 },
    { 0x3673, 0x16 },
    { 0x366E, 0x04 },
    { 0x3670, 0x48 },
    { 0x369C, 0x38 },
    { 0x369D, 0x38 },
    { 0x3690, 0x24 },
    { 0x3691, 0x44 },
    { 0x3692, 0x44 },
    { 0x36A2, 0x00 },
    { 0x36A3, 0x3F },
    { 0x3699, 0x80 },
    { 0x369A, 0x80 },
    { 0x369B, 0x9F },
    { 0x4837, 0x35 },
    { 0x3641, 0x01 },
    { 0x3902, 0xC5 },
    { 0x33AA, 0x00 },
    { 0x3E26, 0x20 },
    { 0x57A1, 0x72 },
    { 0x57A3, 0xF2 },
    { 0x363C, 0x06 },
    { 0x4800, 0x64 },
    { 0x5988, 0x02 },
    { 0x598E, 0x08 },
    { 0x598F, 0x50 },
    { 0x3940, 0x64 },
    { 0x3933, 0x0A },
    { 0x3934, 0x0C },
    { 0x3942, 0x02 },
    { 0x3943, 0x15 },
    { 0x3E00, 0x00 },
    { 0x3E01, 0x8C },
    { 0x3E02, 0x20 },
    { 0x3E03, 0x0B },
    { 0x3E06, 0x00 },
    { 0x3E07, 0x80 },
    { 0x3E08, 0x03 },
    { 0x3E09, 0x20 },
    { 0x3633, 0x24 },
    { 0x3622, 0xF6 },
    { 0x3301, 0x08 },
    { 0x363A, 0x80 },
    { 0x3630, 0x40 },
    { 0x3632, 0x88 },
    { 0x3200, 0x00 },
    { 0x3201, 0x00 },
    { 0x3202, 0x00 },
    { 0x3203, 0x00 },
    { 0x3204, 0x07 },
    { 0x3205, 0x8F },
    { 0x3206, 0x04 },
    { 0x3207, 0x47 },
    { 0x3208, 0x07 },
    { 0x3209, 0x88 },
    { 0x320A, 0x04 },
    { 0x320B, 0x40 },
    { 0x3210, 0x00 },
    { 0x3211, 0x04 },
    { 0x3212, 0x00 },
    { 0x3213, 0x04 },
    { 0x320E, (SC2231_VTS >> 8) & 0xff },
    { 0x320F, SC2231_VTS & 0xff },
    { 0x3E01, ((SC2231_EXPO_HALF_LINES << 4) >> 8) & 0xff },
    { 0x3E02, (SC2231_EXPO_HALF_LINES << 4) & 0xf0 },
    { 0x0100, 0x01 },
    { 0xffff, 0x10 }, // mdelay(10)
};

/* What the sequence above leaves in the sensor, built from the same two
 * constants, so the first frame callback cannot push an exposure or a frame
 * length the sensor was never programmed for. These are only the defaults:
 * every pad keeps its own copy in sc2231_state. */
static const I2C_ARRAY sc2231_expo_defaults[] = {
	{ 0x3e00, ((SC2231_EXPO_HALF_LINES << 4) >> 16) & 0x0f },
	{ 0x3e01, ((SC2231_EXPO_HALF_LINES << 4) >> 8) & 0xff },
	{ 0x3e02, (SC2231_EXPO_HALF_LINES << 4) & 0xf0 },
};

static const I2C_ARRAY sc2231_vts_defaults[] = {
	{ 0x320e, (SC2231_VTS >> 8) & 0xff },
	{ 0x320f, SC2231_VTS & 0xff },
};

/* What the sequence sets for 1x. The last pair is the one Allwinner's gain
 * ladder flips at its top digital step: 0x40/0x88 below 512x, 0x4f/0xc8 from
 * there on. */
static const I2C_ARRAY sc2231_gain_defaults[] = {
	{ 0x3e06, 0x00 },	/* digital gain, high bits */
	{ 0x3e07, 0x80 },	/* digital gain, low bits */
	{ 0x3e08, 0x03 },	/* coarse analogue gain */
	{ 0x3e09, 0x20 },	/* fine analogue gain, 0x20..0x3f */
	{ 0x3630, 0x40 },
	{ 0x3632, 0x88 },
};

/* Mirror and flip share one register. */
static const I2C_ARRAY sc2231_orient_defaults[] = {
	{ 0x3221, 0x00 },
};

static const I2C_ARRAY sc2231_pattern_defaults[] = {
	{ 0x4501, 0xc0 },	/* bit 3 enables the test pattern */
};

/* ---- per-pad state ----------------------------------------------------- */

typedef struct {
	u32 vts;	/* frame length in lines the AE works against */
	u32 fps;
	u32 exposure;	/* half lines, the last value packed into 0x3e00..0x3e02 */
	bool orient_pending;	/* 0x3221 changed, not pushed at a frame start */
	bool window_pending;	/* exposure / gain / vts changed, not pushed yet */
	CUS_CAMSENSOR_ORIT orit;
	u32 gain_value;	/* what the AE last asked for, in 1x = 1024 */
	u32 exposure_us;	/* ...and its exposure, in microseconds */
	u32 pad;	/* the pad this handle drives, from power on */

	/* What this pad's sensor was last told, one copy per pad: chmap can put
	 * more than one sensor on this module, and a shadow shared between them
	 * would write one head's exposure, gain or frame length into the other. */
	I2C_ARRAY expo[ARRAY_SIZE(sc2231_expo_defaults)];
	I2C_ARRAY gain[ARRAY_SIZE(sc2231_gain_defaults)];
	I2C_ARRAY vts_regs[ARRAY_SIZE(sc2231_vts_defaults)];
	I2C_ARRAY orient[ARRAY_SIZE(sc2231_orient_defaults)];
	I2C_ARRAY pattern[ARRAY_SIZE(sc2231_pattern_defaults)];
} sc2231_state;

/* ---- talking to the sensor --------------------------------------------- */

#define SC2231_WRITE(_reg, _val) \
	(handle->i2c_bus->i2c_tx(handle->i2c_bus, handle->i2c_cfg, (_reg), (_val)))
#define SC2231_WRITE_ALL(_arr, _n) \
	(handle->i2c_bus->i2c_array_tx(handle->i2c_bus, handle->i2c_cfg, (_arr), (_n)))
#define SC2231_READ_ALL(_arr, _n) \
	(handle->i2c_bus->i2c_array_rx(handle->i2c_bus, handle->i2c_cfg, (_arr), (_n)))

/* One line, one half line, in microseconds. */
static u32 sc2231_half_line_us(u32 half_lines)
{
	return (u32)(((u64)half_lines * SC2231_LINE_NS) / 2000);
}

/* Pack a half-line count into the 20-bit field: 0x3e00 takes bits 19:16,
 * 0x3e01 bits 15:8 and 0x3e02 bits 7:0 with the low nibble fractional. */
static void sc2231_pack_exposure(sc2231_state *st, u32 half_lines)
{
	u32 value = half_lines << 4;

	st->expo[0].data = (value >> 16) & 0x0f;
	st->expo[1].data = (value >> 8) & 0xff;
	st->expo[2].data = value & 0xf0;
}

static u32 sc2231_unpack_exposure(const sc2231_state *st)
{
	u32 value = 0;

	value |= (u32)(st->expo[0].data & 0x0f) << 16;
	value |= (u32)(st->expo[1].data & 0xff) << 8;
	value |= (u32)(st->expo[2].data & 0xf0);
	return value >> 4;
}

/* Did any byte of this group move since it was last sent? */
static bool sc2231_group_changed(const I2C_ARRAY *was, const I2C_ARRAY *now, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		if (was[i].data != now[i].data)
			return true;
	return false;
}

/* The bytes of one group, leaving the register addresses where they are. */
static void sc2231_group_copy(I2C_ARRAY *to, const I2C_ARRAY *from, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		to[i].data = from[i].data;
}

/* A pad starts from what the power-up sequence leaves behind. */
static void sc2231_shadow_init(sc2231_state *st)
{
	memcpy(st->expo, sc2231_expo_defaults, sizeof(st->expo));
	memcpy(st->gain, sc2231_gain_defaults, sizeof(st->gain));
	memcpy(st->vts_regs, sc2231_vts_defaults, sizeof(st->vts_regs));
	memcpy(st->orient, sc2231_orient_defaults, sizeof(st->orient));
	memcpy(st->pattern, sc2231_pattern_defaults, sizeof(st->pattern));
}

/* ---- forward declarations ---------------------------------------------- */

static int sc2231_start(ms_cus_sensor *handle);
static int sc2231_set_orient(ms_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit);
static int sc2231_set_fps(ms_cus_sensor *handle, u32 fps);
static int sc2231_set_gain(ms_cus_sensor *handle, u32 gain);
static int sc2231_set_exposure_us(ms_cus_sensor *handle, u32 us);

/* ---- power ------------------------------------------------------------- */

static int sc2231_power_on(ms_cus_sensor *handle, u32 idx)
{
	ISensorIfAPI *sif = &handle->sensor_if_api;
	sc2231_state *st = (sc2231_state *)handle->private_data;

	/* The pad this handle drives; sc2231_start() needs it for the CSI
	 * calls, which take the same index. */
	st->pad = idx;

	sif->PowerOff(idx, handle->pwdn_POLARITY);
	sif->Reset(idx, handle->reset_POLARITY);
	CamOsMsSleep(1);

	sif->MCLK(idx, 1, handle->mclk);
	sif->SetIOPad(idx, handle->sif_bus,
		      handle->interface_attr.attr_mipi.mipi_lane_num);
	CamOsMsSleep(2);

	sif->Reset(idx, !handle->reset_POLARITY);
	CamOsMsSleep(1);

	sif->PowerOff(idx, !handle->pwdn_POLARITY);
	CamOsMsSleep(5);

	return SUCCESS;
}

static int sc2231_power_off(ms_cus_sensor *handle, u32 idx)
{
	ISensorIfAPI *sif = &handle->sensor_if_api;
	sc2231_state *st = (sc2231_state *)handle->private_data;

	sif->PowerOff(idx, handle->pwdn_POLARITY);
	sif->Reset(idx, handle->reset_POLARITY);
	CamOsMsSleep(1);

	sif->SetCSI_Clk(idx, CUS_CSI_CLK_DISABLE);
	sif->MCLK(idx, 0, handle->mclk);

	st->orit = CUS_ORIT_M0F0;
	return SUCCESS;
}

/* ---- identification ---------------------------------------------------- */

static int sc2231_get_id(ms_cus_sensor *handle, u32 *id)
{
	I2C_ARRAY read_back[ARRAY_SIZE(sc2231_id_regs)];
	u32 i, tries;
	int rc;

	for (i = 0; i < ARRAY_SIZE(sc2231_id_regs); i++) {
		read_back[i].reg = sc2231_id_regs[i].reg;
		read_back[i].data = 0;
	}

	/* I2C can still be settling right after power-on; give it a few goes. */
	for (tries = 0; tries < 4; tries++) {
		rc = SC2231_READ_ALL(read_back, ARRAY_SIZE(read_back));
		if (rc == SUCCESS)
			break;
		CamOsMsSleep(1);
	}
	if (rc != SUCCESS)
		return FAIL;

	*id = 0;
	for (i = 0; i < ARRAY_SIZE(read_back); i++) {
		if (read_back[i].data != sc2231_id_regs[i].data)
			return FAIL;
		*id = (*id << 8) | read_back[i].data;
	}

	return SUCCESS;
}

static int sc2231_set_pattern(ms_cus_sensor *handle, u32 mode)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;

	st->pattern[0].data = mode ? 0xc8 : 0xc0;

	return SC2231_WRITE(st->pattern[0].reg, st->pattern[0].data);
}

/* ---- start the stream -------------------------------------------------- */

static int sc2231_start(ms_cus_sensor *handle)
{
	ISensorIfAPI *sif = &handle->sensor_if_api;
	sc2231_state *st = (sc2231_state *)handle->private_data;
	u32 i, tries;

	for (i = 0; i < ARRAY_SIZE(sc2231_init_seq); i++) {
		I2C_ARRAY *r = &sc2231_init_seq[i];

		/* The stream-on entry also needs the CSI link up, on the pad this
		 * handle drives. */
		if (r->reg == 0x0100 && r->data == 0x01) {
			sif->SetCSI_Clk(st->pad, CUS_CSI_CLK_216M);
			sif->SetCSI_Lane(st->pad, handle->interface_attr.attr_mipi.mipi_lane_num, 1);
			sif->SetCSI_LongPacketType(st->pad, 0, 0x1C00, 0);
			SENSOR_MSLEEP(50);
		}

		if (r->reg == 0xffff) {	/* a delay, not a register */
			SENSOR_MSLEEP(r->data);
			continue;
		}

		for (tries = 0; SC2231_WRITE(r->reg, r->data) != SUCCESS; tries++) {
			if (tries >= 10)
				return FAIL;
			SENSOR_MSLEEP(10);
		}
	}

	/* The sequence has just rewritten exposure, gain (both registers the
	 * ladder moves) and VTS, so every shadow goes back to what the table
	 * left in the sensor -- and then the AE's last request goes back on top
	 * of that. Without the second half, a re-init with the handle still
	 * alive leaves the sensor at 1x and the default exposure until the AE
	 * happens to call again (it may well not: the value it would ask for
	 * is the one the ISP already thinks is in force), and a frame rate the
	 * user lowered quietly reverts to SC2231_FPS_MAX. The setters also set
	 * window_pending, so the first CUS_FRAME_ACTIVE pushes all of it. */
	sc2231_shadow_init(st);
	st->vts = SC2231_VTS;
	st->exposure = SC2231_EXPO_HALF_LINES;
	sc2231_set_fps(handle, st->fps);
	sc2231_set_exposure_us(handle, st->exposure_us);
	sc2231_set_gain(handle, st->gain_value);
	sc2231_set_orient(handle, st->orit);
	st->window_pending = true;

	return SUCCESS;
}

/* ---- resolution -------------------------------------------------------- */

static int sc2231_res_count(ms_cus_sensor *handle, u32 *count)
{
	*count = handle->video_res_supported.num_res;
	return SUCCESS;
}

static int sc2231_res_get(ms_cus_sensor *handle, u32 idx, cus_camsensor_res **res)
{
	if (idx >= handle->video_res_supported.num_res)
		return FAIL;

	*res = &handle->video_res_supported.res[idx];
	return SUCCESS;
}

static int sc2231_res_cur(ms_cus_sensor *handle, u32 *idx, cus_camsensor_res **res)
{
	u32 cur = handle->video_res_supported.ulcur_res;

	*idx = cur;
	if (cur >= handle->video_res_supported.num_res)
		return FAIL;

	*res = &handle->video_res_supported.res[cur];
	return SUCCESS;
}

static int sc2231_res_set(ms_cus_sensor *handle, u32 idx)
{
	if (idx >= handle->video_res_supported.num_res)
		return FAIL;

	handle->video_res_supported.ulcur_res = 0;
	handle->pCus_sensor_init = sc2231_start;
	return SUCCESS;
}

/* ---- orientation ------------------------------------------------------- */

static int sc2231_get_orient(ms_cus_sensor *handle, CUS_CAMSENSOR_ORIT *orit)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;

	switch (st->orient[0].data) {
	case 0x00:
		*orit = CUS_ORIT_M0F0;
		break;
	case 0x06:
		*orit = CUS_ORIT_M1F0;
		break;
	case 0xe0:
		*orit = CUS_ORIT_M0F1;
		break;
	case 0xe6:
		*orit = CUS_ORIT_M1F1;
		break;
	default:
		break;
	}

	return SUCCESS;
}

static int sc2231_set_orient(ms_cus_sensor *handle, CUS_CAMSENSOR_ORIT orit)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;

	switch (orit) {
	case CUS_ORIT_M0F0:
		st->orient[0].data = 0x00;
		break;
	case CUS_ORIT_M1F0:
		st->orient[0].data = 0x06;
		break;
	case CUS_ORIT_M0F1:
		st->orient[0].data = 0xe0;
		break;
	case CUS_ORIT_M1F1:
		st->orient[0].data = 0xe6;
		break;
	default:
		return SUCCESS;
	}

	st->orit = orit;
	st->orient_pending = true;
	return SUCCESS;
}

/* ---- frame rate -------------------------------------------------------- */

static int sc2231_get_fps(ms_cus_sensor *handle)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;
	u32 max_fps = handle->video_res_supported.res[handle->video_res_supported.ulcur_res].max_fps;
	u32 vts = ((u32)st->vts_regs[0].data << 8) | st->vts_regs[1].data;

	if (st->fps >= 1000)
		return (SC2231_VTS * max_fps * 1000) / vts;

	return (SC2231_VTS * max_fps) / vts;
}

static int sc2231_set_fps(ms_cus_sensor *handle, u32 fps)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;
	u32 cur = handle->video_res_supported.ulcur_res;
	u32 max_fps = handle->video_res_supported.res[cur].max_fps;
	u32 min_fps = handle->video_res_supported.res[cur].min_fps;
	u32 vts;

	if (fps >= min_fps && fps <= max_fps) {
		st->vts = (SC2231_VTS * max_fps) / fps;
	} else if (fps >= min_fps * 1000 && fps <= max_fps * 1000) {
		st->vts = (SC2231_VTS * (max_fps * 1000)) / fps;
	} else {
		return FAIL;
	}
	st->fps = fps;

	/* Slow shutter: the frame has to grow to hold the exposure. */
	if (st->exposure > 2 * st->vts - 8)
		vts = (st->exposure + 9) / 2;
	else
		vts = st->vts;

	st->vts_regs[0].data = (vts >> 8) & 0xff;
	st->vts_regs[1].data = vts & 0xff;
	st->window_pending = true;

	return SUCCESS;
}

/* ---- pushing what changed, once a frame -------------------------------- */

static int sc2231_frame_notify(ms_cus_sensor *handle, CUS_CAMSENSOR_AE_STATUS_NOTIFY status)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;
	int rc, hold;

	if (status != CUS_FRAME_ACTIVE)
		return SUCCESS;

	if (st->orient_pending) {
		rc = SC2231_WRITE_ALL(st->orient, ARRAY_SIZE(st->orient));
		if (rc == SUCCESS)
			st->orient_pending = false;
		else
			printk_ratelimited(KERN_ERR "sc2231: mirror/flip write failed (%d), kept\n", rc);
	}

	if (st->window_pending) {
		/* 0x3812 holds the writes that follow it so they land in one
		 * frame: exposure, gain and frame length written separately show
		 * up as single-frame brightness steps. Held open only around the
		 * writes, and released whether they went out or not -- a hold
		 * left on stops the sensor taking anything else. */
		SC2231_WRITE(0x3812, 0x00);
		rc = SC2231_WRITE_ALL(st->expo, ARRAY_SIZE(st->expo));
		if (rc == SUCCESS)
			rc = SC2231_WRITE_ALL(st->gain, ARRAY_SIZE(st->gain));
		if (rc == SUCCESS)
			rc = SC2231_WRITE_ALL(st->vts_regs, ARRAY_SIZE(st->vts_regs));
		hold = SC2231_WRITE(0x3812, 0x30);
		if (rc == SUCCESS && hold == SUCCESS)
			st->window_pending = false;
		else
			printk_ratelimited(KERN_ERR "sc2231: exposure/gain write failed (%d/%d), kept\n",
					   rc, hold);
	}

	return SUCCESS;
}

/* ---- exposure ---------------------------------------------------------- */

static int sc2231_get_exposure_us(ms_cus_sensor *handle, u32 *us)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;

	*us = sc2231_half_line_us(sc2231_unpack_exposure(st));
	return SUCCESS;
}

static int sc2231_set_exposure_us(ms_cus_sensor *handle, u32 us)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;
	I2C_ARRAY was[ARRAY_SIZE(st->expo)];
	u64 want;
	u32 half_lines, vts;

	sc2231_group_copy(was, st->expo, ARRAY_SIZE(st->expo));

	/* us is what the AE asks for, in microseconds; the register counts half
	 * lines and the field is 16 bits of them, so the count is clamped here
	 * before anything is derived from it -- packing a larger one would drop
	 * the top bits and shorten the exposure in silence. 64 bits because us
	 * times 2000 does not fit in 32. */
	want = ((u64)us * 2000) / SC2231_LINE_NS;
	if (want < 2)
		want = 2;
	else if (want > SC2231_EXPO_HALF_LINES_MAX)
		want = SC2231_EXPO_HALF_LINES_MAX;
	half_lines = (u32)want;

	/* The frame leaves four lines between the longest exposure and the next
	 * one; past that the frame itself has to grow. */
	if (half_lines > 2 * st->vts - 8)
		vts = (half_lines + 9) / 2;
	else
		vts = st->vts;

	st->exposure = half_lines;
	st->exposure_us = sc2231_half_line_us(half_lines);
	sc2231_pack_exposure(st, half_lines);
	st->vts_regs[0].data = (vts >> 8) & 0xff;
	st->vts_regs[1].data = vts & 0xff;

	if (sc2231_group_changed(was, st->expo, ARRAY_SIZE(st->expo)))
		st->window_pending = true;

	return SUCCESS;
}

/* ---- gain -------------------------------------------------------------- */

/* Gain is 1x = 1024. */
static int sc2231_get_gain(ms_cus_sensor *handle, u32 *gain)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;

	*gain = st->gain_value;
	return SUCCESS;
}

/* Allwinner's sensor_s_gain() ladder, in the units the ISP uses: theirs
 * counts gain in sixteenths (16 = 1x, 0x20 ... 0x2000), so a sixteenth is 64
 * here. The analogue part is one coarse nibble at 0x3e08 and a fine byte at
 * 0x3e09; past 16x the digital half at 0x3e06/0x3e07 takes over, and the last
 * step also moves 0x3630/0x3632. */
static int sc2231_set_gain(ms_cus_sensor *handle, u32 gain)
{
	sc2231_state *st = (sc2231_state *)handle->private_data;
	I2C_ARRAY was[ARRAY_SIZE(st->gain)];
	u32 ana, coarse, fine_analog, digital_high, fine_digital;
	bool top = false;

	sc2231_group_copy(was, st->gain, ARRAY_SIZE(st->gain));

	if (gain < SC2231_MIN_GAIN)
		gain = SC2231_MIN_GAIN;
	else if (gain > SC2231_GAIN_MAX * 1024)
		gain = SC2231_GAIN_MAX * 1024;

	ana = gain / 64;
	fine_digital = 0x80;
	digital_high = 0x00;

	if (ana < 0x20) {
		coarse = 0x03;
		fine_analog = ana << 1;
	} else if (ana < 0x40) {
		coarse = 0x07;
		fine_analog = ana;
	} else if (ana < 0x80) {
		coarse = 0x0f;
		fine_analog = ana >> 1;
	} else if (ana < 0x100) {
		coarse = 0x1f;
		fine_analog = ana >> 2;
	} else {
		coarse = 0x1f;
		fine_analog = 0x3f;
		if (ana < 0x200) {
			digital_high = 0x00;
			fine_digital = ana >> 1;
		} else if (ana < 0x400) {
			digital_high = 0x01;
			fine_digital = ana >> 2;
		} else if (ana < 0x800) {
			digital_high = 0x03;
			fine_digital = ana >> 3;
		} else if (ana < 0x1000) {
			digital_high = 0x07;
			fine_digital = ana >> 4;
		} else if (ana < 0x2000) {
			digital_high = 0x0f;
			fine_digital = ana >> 5;
		} else {
			digital_high = 0x0f;
			fine_digital = 0xfc;
			top = true;
		}
	}

	st->gain[0].data = digital_high & 0x0f;
	st->gain[1].data = fine_digital;
	st->gain[2].data = coarse;
	st->gain[3].data = fine_analog;
	st->gain[4].data = top ? 0x4f : 0x40;
	st->gain[5].data = top ? 0xc8 : 0x88;
	st->gain_value = gain;

	if (sc2231_group_changed(was, st->gain, ARRAY_SIZE(st->gain)))
		st->window_pending = true;

	return SUCCESS;
}

/* ---- the ranges the AE is told about ----------------------------------- */

/* Microseconds: the range the AE may ask for, from the shortest exposure the
 * register takes up to one frame at SC2231_FPS_MIN. */
static int sc2231_exposure_range(ms_cus_sensor *handle, u32 *min, u32 *max)
{
	*min = 1;
	*max = 1000000 / SC2231_FPS_MIN;
	return SUCCESS;
}

static int sc2231_gain_range(ms_cus_sensor *handle, u32 *min, u32 *max)
{
	*min = SC2231_MIN_GAIN;
	*max = SC2231_GAIN_MAX * 1024;
	return SUCCESS;
}

/* Nanoseconds, as the ISP reads this struct: a line is SC2231_LINE_NS and
 * the exposure register counts half lines, so the step is half a line. */
static int sc2231_shutter_info(struct __ms_cus_sensor *handle, CUS_SHUTTER_INFO *info)
{
	info->max = 1000000000 / SC2231_FPS_MIN;
	info->min = SC2231_LINE_NS;
	info->step = SC2231_LINE_NS / 2;
	return SUCCESS;
}

/* ---- the calibration hooks the ISP offers but nothing here needs ------- */

static int sc2231_set_gain_cal(ms_cus_sensor *handle, u32 gain)
{
	return SUCCESS;
}

static int sc2231_set_gain_linearity(ms_cus_sensor *handle, CUS_GAIN_GAP_ARRAY *array, u32 num)
{
	return SUCCESS;
}

static int sc2231_release_handle(ms_cus_sensor *handle)
{
	return SUCCESS;
}

/* ---- binding this driver into a sensor handle -------------------------- */

int cus_camsensor_init_handle_linear(ms_cus_sensor *handle)
{
	sc2231_state *st;

	if (!handle || handle->private_data == NULL) {
		SENSOR_EMSG("[%s] no handle or no private data\n", __FUNCTION__);
		return FAIL;
	}
	st = (sc2231_state *)handle->private_data;

	strcpy(handle->model_id, SC2231_MODEL_ID);

	handle->isp_type = ISP_EXT;
	handle->sif_bus = CUS_SENIF_BUS_MIPI;
	handle->data_prec = CUS_DATAPRECISION_10;
	handle->data_mode = CUS_SEN_10TO12_9000;
	handle->bayer_id = CUS_BAYER_BG;	/* the die starts its Bayer on B */
	handle->RGBIR_id = CUS_RGBIR_NONE;
	handle->orient = CUS_ORIT_M0F0;

	handle->interface_attr.attr_mipi.mipi_lane_num = SC2231_MIPI_LANES;
	handle->interface_attr.attr_mipi.mipi_data_format = CUS_SEN_INPUT_FORMAT_RGB;
	handle->interface_attr.attr_mipi.mipi_yuv_order = 0;
	handle->interface_attr.attr_mipi.mipi_hsync_mode = PACKET_HEADER_EDGE1;
	handle->interface_attr.attr_mipi.mipi_hdr_mode = CUS_HDR_MODE_NONE;
	handle->interface_attr.attr_mipi.mipi_hdr_virtual_channel_num = 0;

	handle->video_res_supported.num_res = 1;
	handle->video_res_supported.ulcur_res = 0;
	handle->video_res_supported.res[0].width = SC2231_WIDTH;
	handle->video_res_supported.res[0].height = SC2231_HEIGHT;
	handle->video_res_supported.res[0].max_fps = SC2231_FPS_MAX;
	handle->video_res_supported.res[0].min_fps = SC2231_FPS_MIN;
	handle->video_res_supported.res[0].crop_start_x = 0;
	handle->video_res_supported.res[0].crop_start_y = 0;
	handle->video_res_supported.res[0].nOutputWidth = SC2231_WIDTH;
	handle->video_res_supported.res[0].nOutputHeight = SC2231_HEIGHT;
	sprintf(handle->video_res_supported.res[0].strResDesc, "%dx%d@%dfps",
		SC2231_WIDTH, SC2231_HEIGHT, SC2231_FPS_MAX);

	handle->i2c_cfg.mode = I2C_NORMAL_MODE;
	handle->i2c_cfg.fmt = SC2231_I2C_FMT;
	handle->i2c_cfg.address = SC2231_I2C_ADDR;
	handle->i2c_cfg.speed = SC2231_I2C_SPEED;

	handle->mclk = SC2231_MCLK;

	handle->pwdn_POLARITY = CUS_CLK_POL_NEG;
	handle->reset_POLARITY = CUS_CLK_POL_NEG;
	handle->VSYNC_POLARITY = CUS_CLK_POL_NEG;
	handle->HSYNC_POLARITY = CUS_CLK_POL_POS;
	handle->PCLK_POLARITY = CUS_CLK_POL_POS;

	handle->ae_gain_delay = 2;
	handle->ae_shutter_delay = 2;
	handle->ae_gain_ctrl_num = 1;
	handle->ae_shutter_ctrl_num = 1;
	handle->sat_mingain = SC2231_MIN_GAIN;

	handle->pCus_sensor_release = sc2231_release_handle;
	handle->pCus_sensor_init = sc2231_start;
	handle->pCus_sensor_poweron = sc2231_power_on;
	handle->pCus_sensor_poweroff = sc2231_power_off;
	handle->pCus_sensor_GetSensorID = sc2231_get_id;
	handle->pCus_sensor_GetVideoResNum = sc2231_res_count;
	handle->pCus_sensor_GetVideoRes = sc2231_res_get;
	handle->pCus_sensor_GetCurVideoRes = sc2231_res_cur;
	handle->pCus_sensor_SetVideoRes = sc2231_res_set;
	handle->pCus_sensor_GetOrien = sc2231_get_orient;
	handle->pCus_sensor_SetOrien = sc2231_set_orient;
	handle->pCus_sensor_GetFPS = sc2231_get_fps;
	handle->pCus_sensor_SetFPS = sc2231_set_fps;
	handle->pCus_sensor_SetPatternMode = sc2231_set_pattern;
	handle->pCus_sensor_AEStatusNotify = sc2231_frame_notify;
	handle->pCus_sensor_GetAEUSecs = sc2231_get_exposure_us;
	handle->pCus_sensor_SetAEUSecs = sc2231_set_exposure_us;
	handle->pCus_sensor_GetAEGain = sc2231_get_gain;
	handle->pCus_sensor_SetAEGain = sc2231_set_gain;
	handle->pCus_sensor_GetAEMinMaxGain = sc2231_gain_range;
	handle->pCus_sensor_GetAEMinMaxUSecs = sc2231_exposure_range;
	handle->pCus_sensor_SetAEGain_cal = sc2231_set_gain_cal;
	handle->pCus_sensor_setCaliData_gain_linearity = sc2231_set_gain_linearity;
	handle->pCus_sensor_GetShutterInfo = sc2231_shutter_info;

	/* Each pad starts from what the power-up sequence leaves behind, in its
	 * own copy -- nothing here is shared with another pad. */
	sc2231_shadow_init(st);
	st->vts = SC2231_VTS;
	st->fps = SC2231_FPS_MAX;
	st->exposure = SC2231_EXPO_HALF_LINES;
	st->orit = CUS_ORIT_M0F0;
	st->orient_pending = false;
	st->window_pending = false;
	st->gain_value = SC2231_MIN_GAIN;
	st->exposure_us = sc2231_half_line_us(SC2231_EXPO_HALF_LINES);
	st->pad = 0;

	return SUCCESS;
}

/* ---- module ------------------------------------------------------------ */

/* The pads this module actually registered. The exit path walks this and not
 * chmap: chmap is writable from sysfs once the module is loaded, so an exit
 * driven by its current value can release a pad this module never took, or
 * drop one it did and leave mhal pointing at freed private data. */
static sc2231_state *sc2231_pads[4] = { 0, 0, 0, 0 };
static u32 sc2231_pads_registered;

static int __init SC2231_init_driver(void)
{
	int pad;

	for (pad = 0; pad < 4; pad++) {
		sc2231_state *st;

		if (!((chmap >> pad) & 0x1))
			continue;

		st = (sc2231_state *)CamOsMemAlloc(sizeof(*st));
		if (st == NULL) {
			pr_err("SC2231: no memory for sensor pad %d\n", pad);
			continue;
		}
		memset(st, 0, sizeof(*st));

		if (DrvRegisterSensorDriverEx(pad, cus_camsensor_init_handle_linear, st) != SUCCESS) {
			pr_err("SC2231: sensor pad %d refused the driver\n", pad);
			CamOsMemRelease(st);
			continue;
		}

		sc2231_pads[pad] = st;
		sc2231_pads_registered |= 1u << pad;
		pr_info("Connect %s linear to sensor pad %d\n", __FUNCTION__, pad);
	}

	return 0;
}

static void __exit SC2231_exit_driver(void)
{
	int pad;

	for (pad = 0; pad < 4; pad++) {
		if (!(sc2231_pads_registered & (1u << pad)))
			continue;

		DrvSensorRelease(pad);
		CamOsMemRelease(sc2231_pads[pad]);
		sc2231_pads[pad] = NULL;
		sc2231_pads_registered &= ~(1u << pad);
	}

	pr_info("sensordrv exit");
}

subsys_initcall(SC2231_init_driver);
module_exit(SC2231_exit_driver);
MODULE_DESCRIPTION("Sensor_SC2231");
MODULE_AUTHOR("OpenIPC");
MODULE_LICENSE("GPL");
