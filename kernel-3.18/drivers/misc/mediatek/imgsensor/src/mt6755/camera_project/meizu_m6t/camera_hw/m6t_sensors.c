/*
 * Meizu M6T camera sensors: Sony IMX278 (rear), Samsung S5K4H7 (front) and
 * GalaxyCore GC2375 (second rear), as the stock kernel drives them.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/delay.h>

#include "m6t_sensor.h"
#include "m6t_sensor_tables.h"

/* ---- IMX278 ---- */

#define IMX278_LONG_SHUTTER	0xffff
#define IMX278_MAX_SHUTTER	1920000

static u32 imx278_read_id(struct m6t_sensor *s)
{
	int hi, lo;

	/* The ID is in the sensor's one-time programmable memory. */
	m6t_write(s, 0x0a02, 0x13);
	m6t_write(s, 0x0a00, 0x01);
	m6t_write(s, 0x0a01, 0x01);
	hi = m6t_read(s, 0x0a28);
	lo = m6t_read(s, 0x0a29);
	return hi < 0 || lo < 0 ? 0 : (hi << 4) | (lo >> 4);
}

static void imx278_start(struct m6t_sensor *s, enum m6t_mode_index index)
{
	const struct m6t_mode *mode = &s->desc->modes[index];
	int val;

	m6t_write_regs(s, mode->regs, mode->nr_regs);
	/* A picture must not start before its exposure and gain are set. */
	if (index == M6T_CAPTURE || index == M6T_CAPTURE_24 || index == M6T_CAPTURE_15)
		s->start_on_gain = true;
	else
		m6t_write(s, 0x0100, 0x01);

	/* no mirroring */
	val = m6t_read(s, 0x0101);
	if (val >= 0)
		m6t_write(s, 0x0101, val & 0xfc);
}

/* Beyond 16 bits the sensor counts the exposure in 2^n lines. */
static bool imx278_long_shutter(struct m6t_sensor *s, u32 shutter)
{
	u8 shift = 0;

	if (shutter < IMX278_LONG_SHUTTER) {
		if (s->long_exposure)
			m6t_write(s, 0x0100, 0x00);
		return false;
	}

	shutter = min_t(u32, shutter, IMX278_MAX_SHUTTER);
	do {
		shutter >>= 1;
		shift++;
	} while (shutter > s->desc->max_frame_length - s->desc->margin - 1);
	s->long_exposure = true;
	s->frame_length = shutter + s->desc->margin;

	m6t_write(s, 0x0100, 0x00);
	m6t_write(s, 0x3002, shift);
	m6t_smia_write_frame(s, false);
	m6t_smia_write_shutter(s, shutter);
	m6t_write(s, 0x0100, 0x01);
	return true;
}

static void imx278_write_shutter(struct m6t_sensor *s, u32 shutter)
{
	if (!s->long_exposure) {
		m6t_smia_write_shutter(s, shutter);
		return;
	}
	/* back from a long exposure */
	m6t_write(s, 0x3002, 0x00);
	m6t_smia_write_frame(s, false);
	m6t_smia_write_shutter(s, shutter);
	s->long_exposure = false;
	m6t_write(s, 0x0100, 0x01);
}

static void imx278_write_gain(struct m6t_sensor *s, u16 gain)
{
	u16 val = 512 - 512 * 64 / gain;

	m6t_write(s, 0x0204, val >> 8);
	m6t_write(s, 0x0205, val & 0xff);
	if (s->start_on_gain) {
		m6t_write(s, 0x0100, 0x01);
		s->start_on_gain = false;
	}
}

static void imx278_test_pattern(struct m6t_sensor *s, bool on)
{
	m6t_write(s, 0x0601, on ? 0x04 : 0x00);
}

static const struct m6t_sensor_desc imx278_desc = {
	.name = "imx278",
	.id = IMX278_SENSOR_ID,
	.i2c_id = 0x34,
	.addr_len = 2,
	.init_regs = imx278_init_regs,
	.nr_init_regs = ARRAY_SIZE(imx278_init_regs),
	.modes = imx278_modes,
	.crop = imx278_crop,
	.min_shutter = 1,
	.max_frame_length = 0xffff,
	.margin = 10,
	.min_gain = 64,
	.max_gain = 512,
	.capture_default_24 = true,
	.data_format = SENSOR_OUTPUT_FORMAT_RAW_R,
	.lanes = SENSOR_MIPI_4_LANE,
	.driving_current = ISP_DRIVING_4MA,
	.clock_divider = 5,
	.interrupt_delay = 1,
	.settle_mode = 0,
	.delay_frames = { 2, 2, 5, 5, 5 },
	.checksum = 0x6b3a163d,
	.read_id = imx278_read_id,
	.start = imx278_start,
	.write_frame = m6t_smia_write_frame,
	.write_shutter = imx278_write_shutter,
	.long_shutter = imx278_long_shutter,
	.write_gain = imx278_write_gain,
	.test_pattern = imx278_test_pattern,
};

M6T_SENSOR(imx278, IMX278_MIPI_RAW_SensorInit)

/* ---- S5K4H7 ---- */

#define S5K4H7_OTP_VALID 0x55

static u32 s5k4h7_read_id(struct m6t_sensor *s)
{
	int hi = m6t_read(s, 0x0000);
	int lo = m6t_read(s, 0x0001);

	return hi < 0 || lo < 0 ? 0 : (hi << 8) | lo;
}

static u16 s5k4h7_otp_word(struct m6t_sensor *s, u16 addr)
{
	int lo = m6t_read(s, addr);
	int hi = m6t_read(s, addr + 1);

	return hi < 0 || lo < 0 ? 0 : (hi << 8) | lo;
}

/*
 * What the module needs to match the reference module, whose ratios of red and
 * blue to green are next to its own. The smallest of the gains is 1 (0x100).
 */
static void s5k4h7_awb_from_otp(struct m6t_sensor *s, u16 addr)
{
	u16 red = s5k4h7_otp_word(s, addr);
	u16 blue = s5k4h7_otp_word(s, addr + 2);
	u16 ref_red = s5k4h7_otp_word(s, addr + 4);
	u16 ref_blue = s5k4h7_otp_word(s, addr + 6);
	u32 r, b, lowest;

	if (!red || !blue || !ref_red || !ref_blue)
		return;
	r = min_t(u32, (ref_red << 9) / red, 0xffff);
	b = min_t(u32, (ref_blue << 9) / blue, 0xffff);
	lowest = min3(r, b, 512U);
	if (!lowest)
		return;
	s->awb_gain[0] = min_t(u32, (r << 8) / lowest, 0xffff);
	s->awb_gain[1] = min_t(u32, (512 << 8) / lowest, 0xffff);
	s->awb_gain[2] = min_t(u32, (b << 8) / lowest, 0xffff);
	s->lens_shading = true;
	pr_info("camera: s5k4h7 white balance 0x%x 0x%x 0x%x\n",
		s->awb_gain[0], s->awb_gain[1], s->awb_gain[2]);
}

/* Page 21 of the OTP memory has the calibration, the second of two copies when it is valid. */
static void s5k4h7_read_otp(struct m6t_sensor *s)
{
	int i;

	s->lens_shading = false;
	m6t_write_regs(s, s->desc->init_regs, s->desc->nr_init_regs);
	m6t_write(s, 0x0100, 0x01);
	mdelay(2);
	m6t_write(s, 0x0a02, 0x15);
	m6t_write(s, 0x0a00, 0x01);
	for (i = 0; i < 12; i++) {
		msleep(10);
		if (m6t_read(s, 0x0a01) == 1)
			break;
	}
	if (m6t_read(s, 0x0a20) == S5K4H7_OTP_VALID)
		s5k4h7_awb_from_otp(s, 0x0a21);
	else if (m6t_read(s, 0x0a16) == S5K4H7_OTP_VALID)
		s5k4h7_awb_from_otp(s, 0x0a17);
	m6t_write(s, 0x0a00, 0x00);
	m6t_write(s, 0x0100, 0x00);
}

static void s5k4h7_apply_otp(struct m6t_sensor *s)
{
	if (!s->lens_shading)
		return;
	m6t_write(s, 0x3c0f, 0x00);
	if (s->awb_gain[0] > 0x100)
		m6t_write16(s, 0x0210, s->awb_gain[0]);
	if (s->awb_gain[2] > 0x100)
		m6t_write16(s, 0x0212, s->awb_gain[2]);
	if (s->awb_gain[1] > 0x100) {
		m6t_write16(s, 0x020e, s->awb_gain[1]);
		m6t_write16(s, 0x0214, s->awb_gain[1]);
	}
	m6t_write(s, 0x3400, 0x00);
	m6t_write(s, 0x0b00, 0x01);
}

static void s5k4h7_start(struct m6t_sensor *s, enum m6t_mode_index index)
{
	const struct m6t_mode *mode = &s->desc->modes[index];
	int i;

	m6t_write(s, 0x0100, 0x00);
	/* The frame counter reads as 0xff once the sensor has stopped. */
	for (i = 0; i < 100 && m6t_read(s, 0x0005) != 0xff; i++)
		mdelay(1);
	m6t_write_regs(s, mode->regs, mode->nr_regs);
	m6t_write(s, 0x3400, s->lens_shading ? 0x00 : 0x01);
	m6t_write(s, 0x0100, 0x01);
	mdelay(1);
}

static void s5k4h7_write_gain(struct m6t_sensor *s, u16 gain)
{
	m6t_write(s, 0x0204, gain >> 9);
	m6t_write(s, 0x0205, (gain >> 1) & 0xff);
}

static void s5k4h7_test_pattern(struct m6t_sensor *s, bool on)
{
	m6t_write(s, 0x0601, on ? 0x02 : 0x00);
	m6t_write(s, 0x3200, 0x00);
}

static const struct m6t_sensor_desc s5k4h7_desc = {
	.name = "s5k4h7",
	.id = S5K4H7_SENSOR_ID,
	.i2c_id = 0x5a,
	.addr_len = 2,
	.init_regs = s5k4h7_init_regs,
	.nr_init_regs = ARRAY_SIZE(s5k4h7_init_regs),
	.modes = s5k4h7_modes,
	.crop = s5k4h7_crop,
	.min_shutter = 4,
	.max_frame_length = 0xfffa,
	.margin = 4,
	.min_gain = 64,
	.max_gain = 1024,
	.data_format = SENSOR_OUTPUT_FORMAT_RAW_Gr,
	.lanes = SENSOR_MIPI_4_LANE,
	.driving_current = ISP_DRIVING_6MA,
	.clock_divider = 3,
	.interrupt_delay = 4,
	.settle_mode = 1,
	.delay_frames = { 3, 3, 3, 3, 3 },
	.checksum = 0x91f55fe8,
	.read_id = s5k4h7_read_id,
	.identified = s5k4h7_read_otp,
	.initialised = s5k4h7_apply_otp,
	.start = s5k4h7_start,
	.write_frame = m6t_smia_write_frame,
	.write_shutter = m6t_smia_write_shutter,
	.write_gain = s5k4h7_write_gain,
	.test_pattern = s5k4h7_test_pattern,
};

M6T_SENSOR(s5k4h7, S5K4H7_MIPI_RAW_SensorInit)

/* ---- GC2375 ---- */

static u32 gc2375_read_id(struct m6t_sensor *s)
{
	int hi = m6t_read(s, 0xf0);
	int lo = m6t_read(s, 0xf1);

	return hi < 0 || lo < 0 ? 0 : (hi << 8) | lo;
}

static void gc2375_start(struct m6t_sensor *s, enum m6t_mode_index index)
{
	const struct m6t_mode *mode = &s->desc->modes[index];

	/* It has one mode, and runs since it was initialised. */
	m6t_write_regs(s, mode->regs, mode->nr_regs);
}

static void gc2375_write_shutter(struct m6t_sensor *s, u32 shutter)
{
	u16 blank = shutter < 0x66e ? 0x1d : s->frame_length - 0x650;

	m6t_write(s, 0x07, (blank >> 8) & 0x1f);
	m6t_write(s, 0x08, blank & 0xff);
	m6t_write(s, 0xfe, 0x00);
	m6t_write(s, 0x03, shutter >> 8);
	m6t_write(s, 0x04, shutter & 0xff);
}

/* The analog gains it has, and what to set for each. A digital gain adds the rest. */
static const struct {
	u16 gain;
	u8 reg20;
	u8 reg22;
} gc2375_gains[] = {
	{ 64, 0x0b, 0x0c }, { 92, 0x0c, 0x0e }, { 128, 0x0c, 0x0e },
	{ 182, 0x0c, 0x0e }, { 254, 0x0c, 0x0e }, { 363, 0x0e, 0x0e },
	{ 521, 0x0c, 0x0c }, { 725, 0x0e, 0x0e }, { 1038, 0x0c, 0x0e },
};

static void gc2375_write_gain(struct m6t_sensor *s, u16 gain)
{
	u32 digital;
	int i = ARRAY_SIZE(gc2375_gains) - 1;

	while (i > 0 && gain < gc2375_gains[i].gain)
		i--;
	digital = gain * 64 / gc2375_gains[i].gain;

	m6t_write(s, 0x20, gc2375_gains[i].reg20);
	m6t_write(s, 0x22, gc2375_gains[i].reg22);
	m6t_write(s, 0x26, 0x0e);
	m6t_write(s, 0xb6, i);
	m6t_write(s, 0xb1, digital >> 6);
	m6t_write(s, 0xb2, (digital << 2) & 0xfc);
}

static void gc2375_test_pattern(struct m6t_sensor *s, bool on)
{
	m6t_write(s, 0xfe, 0x00);
	m6t_write(s, 0x8c, on ? 0x11 : 0x10);
}

static const struct m6t_sensor_desc gc2375_desc = {
	.name = "gc2375",
	.id = GC2375_SENSOR_ID,
	.i2c_id = 0x6e,
	.addr_len = 1,
	.init_regs = gc2375_init_regs,
	.nr_init_regs = ARRAY_SIZE(gc2375_init_regs),
	.modes = gc2375_modes,
	.crop = gc2375_crop,
	.min_shutter = 1,
	.max_frame_length = 0x3fff,
	.margin = 5,
	.min_gain = 64,
	.max_gain = 0xffff,
	.data_format = SENSOR_OUTPUT_FORMAT_RAW_B,
	.lanes = SENSOR_MIPI_1_LANE,
	.driving_current = ISP_DRIVING_6MA,
	.clock_divider = 3,
	.interrupt_delay = 4,
	.settle_mode = 0,
	.delay_frames = { 2, 2, 2, 2, 2 },
	.checksum = 0x4f7ebe1e,
	.read_id = gc2375_read_id,
	.start = gc2375_start,
	.write_shutter = gc2375_write_shutter,
	.write_gain = gc2375_write_gain,
	.test_pattern = gc2375_test_pattern,
};

M6T_SENSOR(gc2375, GC2375_MIPI_RAW_SensorInit)
