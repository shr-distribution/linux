/*
 * Meizu M6T camera sensors: what the sensors have in common.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef M6T_SENSOR_H
#define M6T_SENSOR_H

#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/platform_device.h>

#include "kd_camera_typedef.h"
#include "kd_camera_hw.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_imgsensor_errcode.h"

/* Order of the modes, and of the crop tables. */
enum m6t_mode_index {
	M6T_PREVIEW,
	M6T_CAPTURE,
	M6T_CAPTURE_24,
	M6T_CAPTURE_15,
	M6T_VIDEO,
	M6T_HS_VIDEO,
	M6T_SLIM_VIDEO,
	M6T_NR_MODES
};
#define M6T_NR_SCENARIOS 5

struct m6t_reg {
	u16 addr;
	u8 val;
};

struct m6t_mode {
	u32 pclk;
	u16 line_length;
	u16 frame_length;
	u16 width;
	u16 height;
	u16 max_fps;		/* frames per 10 seconds, as all rates here */
	const struct m6t_reg *regs;
	u16 nr_regs;
};

#define REGS(table) table, ARRAY_SIZE(table)

struct m6t_sensor;

struct m6t_sensor_desc {
	const char *name;
	u32 id;
	u8 i2c_id;
	u8 addr_len;			/* bytes in a register address */

	const struct m6t_reg *init_regs;
	u16 nr_init_regs;
	const struct m6t_mode *modes;	/* M6T_NR_MODES of them */
	const SENSOR_WINSIZE_INFO_STRUCT *crop;	/* M6T_NR_SCENARIOS of them */

	u32 min_shutter;
	u32 max_frame_length;
	u16 min_gain;			/* 64 is a gain of 1 */
	u16 max_gain;
	u8 margin;			/* lines between exposure and frame length */
	bool capture_default_24;	/* the capture mode for a rate that has none */

	u8 data_format;
	u8 lanes;
	u8 driving_current;
	u8 clock_divider;
	u8 interrupt_delay;	/* lines */
	u8 settle_mode;
	u8 delay_frames[M6T_NR_SCENARIOS];
	u32 checksum;			/* of the test pattern, for the vendor's self test */

	u32 (*read_id)(struct m6t_sensor *s);
	void (*identified)(struct m6t_sensor *s);	/* optional */
	void (*initialised)(struct m6t_sensor *s);	/* optional */
	void (*start)(struct m6t_sensor *s, enum m6t_mode_index mode);
	/* Writes frame and line length; not set when only the exposure changes them. */
	void (*write_frame)(struct m6t_sensor *s, bool with_line);
	void (*write_shutter)(struct m6t_sensor *s, u32 shutter);
	/* Optional, true when it has dealt with the exposure. */
	bool (*long_shutter)(struct m6t_sensor *s, u32 shutter);
	void (*write_gain)(struct m6t_sensor *s, u16 gain);
	void (*test_pattern)(struct m6t_sensor *s, bool on);
};

/* kd_sensorlist.c calls the sensor drivers with its kdCam_Mutex held. */
struct m6t_sensor {
	const struct m6t_sensor_desc *desc;
	u32 shutter;
	u32 pclk;
	u32 frame_length;
	u32 min_frame_length;
	u16 line_length;
	u16 current_fps;
	bool autoflicker;
	bool long_exposure;	/* imx278: the exposure is scaled */
	bool start_on_gain;	/* imx278: capture starts with the first gain */
	u16 awb_gain[3];	/* s5k4h7: red, green, blue from the module's OTP */
	bool lens_shading;	/* s5k4h7: the module's OTP has a correction */
};

int m6t_read(struct m6t_sensor *s, u16 addr);
void m6t_write(struct m6t_sensor *s, u16 addr, u8 val);
void m6t_write16(struct m6t_sensor *s, u16 addr, u16 val);
void m6t_write_regs(struct m6t_sensor *s, const struct m6t_reg *regs, int nr);

/* For the sensors with the registers of the SMIA standard. */
void m6t_smia_write_frame(struct m6t_sensor *s, bool with_line);
void m6t_smia_write_shutter(struct m6t_sensor *s, u32 shutter);

kal_uint32 m6t_open(struct m6t_sensor *s);
kal_uint32 m6t_get_info(struct m6t_sensor *s, MSDK_SENSOR_INFO_STRUCT *info);
kal_uint32 m6t_get_resolution(struct m6t_sensor *s, MSDK_SENSOR_RESOLUTION_INFO_STRUCT *res);
kal_uint32 m6t_feature(struct m6t_sensor *s, MSDK_SENSOR_FEATURE_ENUM id, UINT8 *para, UINT32 *len);
kal_uint32 m6t_control(struct m6t_sensor *s, MSDK_SCENARIO_ID_ENUM scenario);

/* The functions kd_sensorlist.c calls have no argument for the sensor. */
#define M6T_SENSOR(sname, init)								\
static struct m6t_sensor sname##_sensor = { .desc = &sname##_desc };			\
static kal_uint32 sname##_open(void)							\
{											\
	return m6t_open(&sname##_sensor);						\
}											\
static kal_uint32 sname##_get_info(MSDK_SCENARIO_ID_ENUM scenario,			\
				   MSDK_SENSOR_INFO_STRUCT *info,			\
				   MSDK_SENSOR_CONFIG_STRUCT *config)			\
{											\
	return m6t_get_info(&sname##_sensor, info);					\
}											\
static kal_uint32 sname##_get_resolution(MSDK_SENSOR_RESOLUTION_INFO_STRUCT *res)	\
{											\
	return m6t_get_resolution(&sname##_sensor, res);				\
}											\
static kal_uint32 sname##_feature(MSDK_SENSOR_FEATURE_ENUM id, UINT8 *para, UINT32 *len) \
{											\
	return m6t_feature(&sname##_sensor, id, para, len);				\
}											\
static kal_uint32 sname##_control(MSDK_SCENARIO_ID_ENUM scenario,			\
				  MSDK_SENSOR_EXPOSURE_WINDOW_STRUCT *window,		\
				  MSDK_SENSOR_CONFIG_STRUCT *config)			\
{											\
	return m6t_control(&sname##_sensor, scenario);					\
}											\
static kal_uint32 sname##_close(void)							\
{											\
	return ERROR_NONE;								\
}											\
static SENSOR_FUNCTION_STRUCT sname##_func = {						\
	sname##_open, sname##_get_info, sname##_get_resolution,				\
	sname##_feature, sname##_control, sname##_close					\
};											\
UINT32 init(PSENSOR_FUNCTION_STRUCT *func)						\
{											\
	if (func)									\
		*func = &sname##_func;							\
	return ERROR_NONE;								\
}

#endif
