/*
 * Meizu M6T camera sensors: the part that is the same for all of them.
 *
 * Frame rates are in frames per 10 seconds, exposures in lines, and a gain of
 * 64 is a gain of 1, as the vendor's camera library has them.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include "m6t_sensor.h"

extern int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u8 *a_pRecvData, u16 a_sizeRecvData, u16 i2cId);
extern int iWriteRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u16 i2cId);

/* The value, or a negative number. */
int m6t_read(struct m6t_sensor *s, u16 addr)
{
	u8 reg[2] = { addr >> 8, addr & 0xff };
	u8 len = s->desc->addr_len;
	u8 val = 0;

	if (iReadRegI2C(reg + 2 - len, len, &val, 1, s->desc->i2c_id) < 0)
		return -EIO;
	return val;
}

void m6t_write(struct m6t_sensor *s, u16 addr, u8 val)
{
	u8 buf[3] = { addr >> 8, addr & 0xff, val };
	u8 len = s->desc->addr_len;

	iWriteRegI2C(buf + 2 - len, len + 1, s->desc->i2c_id);
}

/* In one transfer, so the sensor never sees half of the value. */
void m6t_write16(struct m6t_sensor *s, u16 addr, u16 val)
{
	u8 buf[4] = { addr >> 8, addr & 0xff, val >> 8, val & 0xff };

	iWriteRegI2C(buf, sizeof(buf), s->desc->i2c_id);
}

void m6t_write_regs(struct m6t_sensor *s, const struct m6t_reg *regs, int nr)
{
	int i;

	for (i = 0; i < nr; i++)
		m6t_write(s, regs[i].addr, regs[i].val);
}

void m6t_smia_write_frame(struct m6t_sensor *s, bool with_line)
{
	m6t_write(s, 0x0340, s->frame_length >> 8);
	m6t_write(s, 0x0341, s->frame_length & 0xff);
	if (with_line) {
		m6t_write(s, 0x0342, s->line_length >> 8);
		m6t_write(s, 0x0343, s->line_length & 0xff);
	}
}

void m6t_smia_write_shutter(struct m6t_sensor *s, u32 shutter)
{
	m6t_write(s, 0x0202, (shutter >> 8) & 0xff);
	m6t_write(s, 0x0203, shutter & 0xff);
}

static void set_mode(struct m6t_sensor *s, const struct m6t_mode *mode)
{
	s->pclk = mode->pclk;
	s->line_length = mode->line_length;
	s->frame_length = mode->frame_length;
	s->min_frame_length = mode->frame_length;
	s->autoflicker = false;
}

static u32 frame_length_for(u32 pclk, u32 line_length, u32 fps)
{
	return pclk / fps * 10 / line_length;
}

/* Never faster than the mode allows. */
static void set_max_framerate(struct m6t_sensor *s, u32 fps, bool keep)
{
	u32 frame = frame_length_for(s->pclk, s->line_length, fps);

	s->frame_length = min(max(frame, s->min_frame_length), s->desc->max_frame_length);
	if (keep)
		s->min_frame_length = s->frame_length;
	if (s->desc->write_frame)
		s->desc->write_frame(s, true);
}

/* Just off the rates at which mains light flickers. */
static u32 flicker_free_fps(struct m6t_sensor *s, u32 fps)
{
	if (s->autoflicker && fps == 300)
		return 296;
	if (s->autoflicker && fps == 150)
		return 146;
	return fps;
}

static void set_shutter(struct m6t_sensor *s, u32 shutter)
{
	const struct m6t_sensor_desc *d = s->desc;
	u32 fps = 0;

	s->shutter = shutter;
	if (d->long_shutter && d->long_shutter(s, shutter))
		return;

	/* An exposure that does not fit makes the frame longer. */
	s->frame_length = s->min_frame_length;
	if (shutter > s->min_frame_length - d->margin)
		s->frame_length = shutter < d->max_frame_length ? shutter + d->margin : d->max_frame_length;
	s->frame_length = min(s->frame_length, d->max_frame_length);
	shutter = clamp(shutter, d->min_shutter, d->max_frame_length - d->margin);

	if (d->write_frame) {
		if (s->autoflicker)
			fps = s->pclk / s->line_length * 10 / s->frame_length;
		if (fps >= 297 && fps <= 305)
			set_max_framerate(s, 296, false);
		else if (fps >= 147 && fps <= 150)
			set_max_framerate(s, 146, false);
		else
			d->write_frame(s, false);
	}
	d->write_shutter(s, shutter);
}

static enum m6t_mode_index mode_of(struct m6t_sensor *s, u32 scenario)
{
	switch (scenario) {
	case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
		if (s->current_fps == 300)
			return M6T_CAPTURE;
		if (s->current_fps == 150)
			return M6T_CAPTURE_15;
		if (s->current_fps == 240 || s->desc->capture_default_24)
			return M6T_CAPTURE_24;
		return M6T_CAPTURE;
	case MSDK_SCENARIO_ID_VIDEO_PREVIEW:
		return M6T_VIDEO;
	case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:
		return M6T_HS_VIDEO;
	case MSDK_SCENARIO_ID_SLIM_VIDEO:
		return M6T_SLIM_VIDEO;
	default:
		return M6T_PREVIEW;
	}
}

static void set_max_framerate_by_scenario(struct m6t_sensor *s, u32 scenario, u32 fps)
{
	const struct m6t_mode *mode = &s->desc->modes[mode_of(s, scenario)];
	u32 frame;

	if (!fps)
		return;
	frame = frame_length_for(mode->pclk, mode->line_length, fps);
	s->frame_length = min_t(u32, max_t(u32, frame, mode->frame_length), s->desc->max_frame_length);
	s->min_frame_length = s->frame_length;
	/* With a longer exposure the frame is longer still; set_shutter() sees to that. */
	if (s->desc->write_frame && s->frame_length > s->shutter)
		s->desc->write_frame(s, true);
}

static u32 check_id(struct m6t_sensor *s)
{
	u32 id = 0;
	int i;

	for (i = 0; i < 2; i++) {
		id = s->desc->read_id(s);
		if (id == s->desc->id)
			return id;
	}
	pr_debug("camera: no %s, its ID reads as 0x%x\n", s->desc->name, id);
	return 0xFFFFFFFF;
}

kal_uint32 m6t_open(struct m6t_sensor *s)
{
	const struct m6t_sensor_desc *d = s->desc;

	if (check_id(s) != d->id)
		return ERROR_SENSOR_CONNECT_FAIL;

	m6t_write_regs(s, d->init_regs, d->nr_init_regs);
	if (d->initialised)
		d->initialised(s);

	set_mode(s, &d->modes[M6T_PREVIEW]);
	s->shutter = 0x3D0;
	s->current_fps = 300;
	s->long_exposure = false;
	s->start_on_gain = false;
	return ERROR_NONE;
}

kal_uint32 m6t_control(struct m6t_sensor *s, MSDK_SCENARIO_ID_ENUM scenario)
{
	enum m6t_mode_index index = mode_of(s, scenario);
	const struct m6t_mode *mode = &s->desc->modes[index];

	set_mode(s, mode);
	s->start_on_gain = false;
	s->desc->start(s, index);

	if (index == M6T_PREVIEW && scenario != MSDK_SCENARIO_ID_CAMERA_PREVIEW)
		return ERROR_INVALID_SCENARIO_ID;
	return ERROR_NONE;
}

kal_uint32 m6t_get_resolution(struct m6t_sensor *s, MSDK_SENSOR_RESOLUTION_INFO_STRUCT *res)
{
	const struct m6t_mode *m = s->desc->modes;

	res->SensorPreviewWidth = m[M6T_PREVIEW].width;
	res->SensorPreviewHeight = m[M6T_PREVIEW].height;
	res->SensorFullWidth = m[M6T_CAPTURE].width;
	res->SensorFullHeight = m[M6T_CAPTURE].height;
	res->SensorVideoWidth = m[M6T_VIDEO].width;
	res->SensorVideoHeight = m[M6T_VIDEO].height;
	res->SensorHighSpeedVideoWidth = m[M6T_HS_VIDEO].width;
	res->SensorHighSpeedVideoHeight = m[M6T_HS_VIDEO].height;
	res->SensorSlimVideoWidth = m[M6T_SLIM_VIDEO].width;
	res->SensorSlimVideoHeight = m[M6T_SLIM_VIDEO].height;
	return ERROR_NONE;
}

kal_uint32 m6t_get_info(struct m6t_sensor *s, MSDK_SENSOR_INFO_STRUCT *info)
{
	const struct m6t_sensor_desc *d = s->desc;

	info->SensorClockPolarity = SENSOR_CLOCK_POLARITY_LOW;
	info->SensorClockFallingPolarity = SENSOR_CLOCK_POLARITY_LOW;
	info->SensorHsyncPolarity = SENSOR_CLOCK_POLARITY_LOW;
	info->SensorVsyncPolarity = SENSOR_CLOCK_POLARITY_LOW;
	info->SensorInterruptDelayLines = d->interrupt_delay;
	info->SensorResetActiveHigh = FALSE;
	info->SensorResetDelayCount = 5;

	info->SensroInterfaceType = SENSOR_INTERFACE_TYPE_MIPI;
	info->MIPIsensorType = MIPI_OPHY_NCSI2;
	info->SettleDelayMode = d->settle_mode;
	info->SensorOutputDataFormat = d->data_format;

	info->CaptureDelayFrame = d->delay_frames[0];
	info->PreviewDelayFrame = d->delay_frames[1];
	info->VideoDelayFrame = d->delay_frames[2];
	info->HighSpeedVideoDelayFrame = d->delay_frames[3];
	info->SlimVideoDelayFrame = d->delay_frames[4];

	info->SensorMasterClockSwitch = 0;
	info->SensorDrivingCurrent = d->driving_current;

	info->AEShutDelayFrame = 0;
	info->AESensorGainDelayFrame = 0;
	info->AEISPGainDelayFrame = 2;
	info->IHDR_Support = 0;
	info->IHDR_LE_FirstLine = 0;
	info->SensorModeNum = M6T_NR_SCENARIOS;

	info->SensorMIPILaneNumber = d->lanes;
	info->SensorClockFreq = 24;
	info->SensorClockDividCount = d->clock_divider;
	info->SensorClockRisingCount = 0;
	info->SensorClockFallingCount = 2;
	info->SensorPixelClockCount = 3;
	info->SensorDataLatchCount = 2;

	info->MIPIDataLowPwr2HighSpeedTermDelayCount = 0;
	info->MIPICLKLowPwr2HighSpeedTermDelayCount = 0;
	info->MIPIDataLowPwr2HighSpeedSettleDelayCount = 85;
	info->SensorWidthSampling = 0;
	info->SensorHightSampling = 0;
	info->SensorPacketECCOrder = 1;
	info->SensorGrabStartX = 0;
	info->SensorGrabStartY = 0;
	return ERROR_NONE;
}

static const SENSOR_WINSIZE_INFO_STRUCT *crop_of(struct m6t_sensor *s, u32 scenario)
{
	switch (scenario) {
	case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
		return &s->desc->crop[1];
	case MSDK_SCENARIO_ID_VIDEO_PREVIEW:
		return &s->desc->crop[2];
	case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:
		return &s->desc->crop[3];
	case MSDK_SCENARIO_ID_SLIM_VIDEO:
		return &s->desc->crop[4];
	default:
		return &s->desc->crop[0];
	}
}

/* 0 for a scenario the sensors do not have. */
static u32 default_fps(struct m6t_sensor *s, u32 scenario)
{
	switch (scenario) {
	case MSDK_SCENARIO_ID_CAMERA_PREVIEW:
	case MSDK_SCENARIO_ID_CAMERA_CAPTURE_JPEG:
	case MSDK_SCENARIO_ID_VIDEO_PREVIEW:
	case MSDK_SCENARIO_ID_SLIM_VIDEO:
		return s->desc->modes[M6T_PREVIEW].max_fps;
	case MSDK_SCENARIO_ID_HIGH_SPEED_VIDEO:
		return s->desc->modes[M6T_HS_VIDEO].max_fps;
	default:
		return 0;
	}
}

kal_uint32 m6t_feature(struct m6t_sensor *s, MSDK_SENSOR_FEATURE_ENUM id, UINT8 *para, UINT32 *len)
{
	const struct m6t_sensor_desc *d = s->desc;
	MSDK_SENSOR_REG_INFO_STRUCT *reg = (MSDK_SENSOR_REG_INFO_STRUCT *)para;
	unsigned long long *data = (unsigned long long *)para;
	UINT16 *data16 = (UINT16 *)para;
	UINT32 *data32 = (UINT32 *)para;
	int val;

	switch (id) {
	case SENSOR_FEATURE_GET_PERIOD:
		data16[0] = s->line_length;
		data16[1] = s->frame_length;
		*len = 4;
		break;
	case SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ:
		*data32 = s->pclk;
		*len = 4;
		break;
	case SENSOR_FEATURE_SET_ESHUTTER:
		set_shutter(s, min_t(unsigned long long, *data, 0xFFFFFFFF));
		break;
	case SENSOR_FEATURE_SET_GAIN:
		d->write_gain(s, clamp_t(u16, *data, d->min_gain, d->max_gain));
		break;
	case SENSOR_FEATURE_SET_REGISTER:
		m6t_write(s, reg->RegAddr, reg->RegData);
		break;
	case SENSOR_FEATURE_GET_REGISTER:
		val = m6t_read(s, reg->RegAddr);
		reg->RegData = val < 0 ? 0 : val;
		break;
	case SENSOR_FEATURE_GET_LENS_DRIVER_ID:
		*data32 = LENS_DRIVER_ID_DO_NOT_CARE;
		*len = 4;
		break;
	case SENSOR_FEATURE_SET_VIDEO_MODE:
		if (!*data16)
			break;
		s->current_fps = flicker_free_fps(s, *data16);
		set_max_framerate(s, s->current_fps, true);
		break;
	case SENSOR_FEATURE_CHECK_SENSOR_ID:
		*data32 = check_id(s);
		if (*data32 == d->id && d->identified)
			d->identified(s);
		break;
	case SENSOR_FEATURE_SET_AUTO_FLICKER_MODE:
		s->autoflicker = !!(data16[0] & 0xff);
		break;
	case SENSOR_FEATURE_SET_TEST_PATTERN:
		d->test_pattern(s, !!(*data & 0xff));
		break;
	case SENSOR_FEATURE_SET_MAX_FRAME_RATE_BY_SCENARIO:
		set_max_framerate_by_scenario(s, data[0], data[1]);
		break;
	case SENSOR_FEATURE_GET_DEFAULT_FRAME_RATE_BY_SCENARIO:
		val = default_fps(s, data[0]);
		if (val)
			*(MUINT32 *)(uintptr_t)data[1] = val;
		break;
	case SENSOR_FEATURE_GET_TEST_PATTERN_CHECKSUM_VALUE:
		*data32 = d->checksum;
		*len = 4;
		break;
	case SENSOR_FEATURE_SET_FRAMERATE:
		s->current_fps = *data;
		break;
	case SENSOR_FEATURE_GET_CROP_INFO:
		*(SENSOR_WINSIZE_INFO_STRUCT *)(uintptr_t)data[1] = *crop_of(s, data[0]);
		break;
	default:
		break;
	}
	return ERROR_NONE;
}
