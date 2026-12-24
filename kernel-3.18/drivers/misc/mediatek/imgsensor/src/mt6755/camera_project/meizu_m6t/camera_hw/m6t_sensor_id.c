/*
 * Meizu M6T: sensors the stock kernel knows and this one has no driver for.
 * They keep their place in the sensor list, and are reported when present.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/platform_device.h>

#include "kd_camera_typedef.h"
#include "kd_camera_hw.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_imgsensor_errcode.h"

extern int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u8 *a_pRecvData, u16 a_sizeRecvData, u16 i2cId);
extern int iWriteRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u16 i2cId);

static kal_uint32 id_open(void)
{
	return ERROR_SENSOR_CONNECT_FAIL;
}

static kal_uint32 id_close(void)
{
	return ERROR_NONE;
}

static kal_uint32 id_get_info(MSDK_SCENARIO_ID_ENUM scenario, MSDK_SENSOR_INFO_STRUCT *info,
			      MSDK_SENSOR_CONFIG_STRUCT *config)
{
	return ERROR_SENSOR_CONNECT_FAIL;
}

static kal_uint32 id_get_resolution(MSDK_SENSOR_RESOLUTION_INFO_STRUCT *resolution)
{
	return ERROR_SENSOR_CONNECT_FAIL;
}

static kal_uint32 id_control(MSDK_SCENARIO_ID_ENUM scenario, MSDK_SENSOR_EXPOSURE_WINDOW_STRUCT *window,
			     MSDK_SENSOR_CONFIG_STRUCT *config)
{
	return ERROR_SENSOR_CONNECT_FAIL;
}

/* The ID is in two registers of 8 bits, at hi and hi + 1; the register address has addr_len bytes. */
static void id_check(const char *name, u16 i2c_id, u8 addr_len, u8 hi, u32 want)
{
	u8 reg[2] = { 0, hi };
	u8 val[2] = { 0, 0 };
	int i, ret = 0;

	for (i = 0; i < 2 && ret >= 0; i++) {
		reg[1] = hi + i;
		ret = iReadRegI2C(reg + 2 - addr_len, addr_len, &val[i], 1, i2c_id);
	}
	if (ret >= 0 && ((val[0] << 8) | val[1]) == want)
		pr_err("camera: found a %s, for which there is no driver\n", name);
}

static kal_uint32 id_feature(MSDK_SENSOR_FEATURE_ENUM feature, UINT8 *para, UINT32 *len,
			     void (*check)(void))
{
	if (feature == SENSOR_FEATURE_CHECK_SENSOR_ID) {
		check();
		*(UINT32 *)para = 0xFFFFFFFF;
	}
	return ERROR_SENSOR_CONNECT_FAIL;
}

#define ID_ONLY_SENSOR(fn, init, ...)							\
static void fn##_check(void)								\
{											\
	__VA_ARGS__									\
}											\
static kal_uint32 fn##_feature(MSDK_SENSOR_FEATURE_ENUM feature, UINT8 *para, UINT32 *len) \
{											\
	return id_feature(feature, para, len, fn##_check);				\
}											\
static SENSOR_FUNCTION_STRUCT fn##_func = {						\
	id_open, id_get_info, id_get_resolution, fn##_feature, id_control, id_close	\
};											\
UINT32 init(PSENSOR_FUNCTION_STRUCT *func)						\
{											\
	if (func)									\
		*func = &fn##_func;							\
	return ERROR_NONE;								\
}

ID_ONLY_SENSOR(sp2509, SP2509_MIPI_RAW_SensorInit,
	u8 page0[2] = { 0xfd, 0x00 };

	iWriteRegI2C(page0, 2, 0x7a);
	id_check("sp2509", 0x7a, 1, 0x02, SP2509_SENSOR_ID);
)

ID_ONLY_SENSOR(c2590, C2590_MIPI_RAW_SensorInit,
	id_check("c2590", 0x6c, 2, 0x00, C2590_SENSOR_ID);
)
