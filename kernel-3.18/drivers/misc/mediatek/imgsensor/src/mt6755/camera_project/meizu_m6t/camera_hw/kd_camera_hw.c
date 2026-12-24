/*
 * Meizu M6T: power for the image sensors, with the sequences of the stock kernel.
 *
 * The analogue supply of the main and the front sensor is switched with a GPIO each; the second rear sensor
 * has the regulator. That one and the front sensor share a MIPI port through a switch, which runs off the
 * same regulator. There are no power-down pins.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#include "kd_camera_hw.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"

#define PFX "[kd_camera_hw] "

extern void ISP_MCLK1_EN(BOOL En);
extern void ISP_MCLK2_EN(BOOL En);

enum { SOCKET_MAIN, SOCKET_SUB, SOCKET_MAIN2, SOCKET_COUNT };

enum cam_pin { PIN_RST_MAIN, PIN_RST_SUB, PIN_RST_MAIN2, PIN_AVDD_MAIN, PIN_AVDD_SUB, PIN_MIPI_SEL, PIN_COUNT };

static const char * const pin_state_names[PIN_COUNT][2] = {
	[PIN_RST_MAIN] = { "cam0_rst0", "cam0_rst1" },
	[PIN_RST_SUB] = { "cam1_rst0", "cam1_rst1" },
	[PIN_RST_MAIN2] = { "cam2_rst0", "cam2_rst1" },
	[PIN_AVDD_MAIN] = { "cam_ldo_vcama_0", "cam_ldo_vcama_1" },
	[PIN_AVDD_SUB] = { "cam_ldo_sub_vcama_0", "cam_ldo_sub_vcama_1" },
	[PIN_MIPI_SEL] = { "cam_mipi_switch_sel_0", "cam_mipi_switch_sel_1" },
};

static struct pinctrl *camctrl;
static struct pinctrl_state *pin_states[PIN_COUNT][2];

static const PowerSequence power_on_list[] = {
	{ SENSOR_DRVNAME_IMX278_MIPI_RAW, {
		{ RST, Vol_Low, 1 },
		{ AVDD, Vol_High, 4 },
		{ DOVDD, Vol_1800, 4 },
		{ DVDD, Vol_1100, 5 },
		{ SensorMCLK, Vol_High, 1 },
		{ AFVDD, Vol_2800, 7 },
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 1 },
	} },
	{ SENSOR_DRVNAME_OV13855_MIPI_RAW, {
		{ SensorMCLK, Vol_High, 0 },
		{ RST, Vol_Low, 0 },
		{ DOVDD, Vol_1800, 0 },
		{ AVDD, Vol_High, 0 },
		{ DVDD, Vol_1200, 0 },
		{ AFVDD, Vol_2800, 7 },
		{ RST, Vol_Low, 2 },
		{ RST, Vol_High, 1 },
	} },
	{ SENSOR_DRVNAME_S5K4H7_MIPI_RAW, {
		{ SensorMCLK, Vol_High, 0 },
		{ RST, Vol_Low, 1 },
		{ MIPISWITCH_VCC, Vol_2800, 1 },
		{ MIPI_SEL, Vol_Low, 1 },
		{ DOVDD, Vol_1800, 0 },
		{ AVDD, Vol_High, 0 },
		{ DVDD, Vol_1200, 6 },
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 1 },
	} },
	{ SENSOR_DRVNAME_HI846_MIPI_RAW, {
		{ RST, Vol_Low, 1 },
		{ MIPISWITCH_VCC, Vol_2800, 1 },
		{ MIPI_SEL, Vol_Low, 1 },
		{ DOVDD, Vol_1800, 1 },
		{ AVDD, Vol_High, 1 },
		{ DVDD, Vol_1200, 5 },
		{ SensorMCLK, Vol_High, 1 },
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 1 },
	} },
	{ SENSOR_DRVNAME_GC2375_MIPI_RAW, {
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 2 },
		{ DOVDD, Vol_1800, 1 },
		{ AVDD, Vol_2800, 1 },
		{ SensorMCLK, Vol_High, 2 },
		{ RST, Vol_High, 1 },
		{ MIPI_SEL, Vol_High, 2 },
		{ RST, Vol_Low, 1 },
	} },
	{ SENSOR_DRVNAME_SP2509_MIPI_RAW, {
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 2 },
		{ DOVDD, Vol_1800, 0 },
		{ AVDD, Vol_2800, 2 },
		{ RST, Vol_High, 1 },
		{ SensorMCLK, Vol_High, 2 },
		{ MIPI_SEL, Vol_High, 2 },
		{ RST, Vol_Low, 1 },
	} },
	{ SENSOR_DRVNAME_C2590_MIPI_RAW, {
		{ RST, Vol_Low, 1 },
		{ DOVDD, Vol_1800, 1 },
		{ AVDD, Vol_2800, 4 },
		{ MIPI_SEL, Vol_High, 2 },
		{ RST, Vol_Low, 1 },
		{ RST, Vol_High, 1 },
		{ SensorMCLK, Vol_High, 2 },
	} },
};

int mtkcam_gpio_init(struct platform_device *pdev)
{
	int pin, val, ret = 0;

	camctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(camctrl)) {
		dev_err(&pdev->dev, "no camera pinctrl\n");
		return PTR_ERR(camctrl);
	}
	for (pin = 0; pin < PIN_COUNT; pin++) {
		for (val = 0; val < 2; val++) {
			pin_states[pin][val] = pinctrl_lookup_state(camctrl, pin_state_names[pin][val]);
			if (IS_ERR(pin_states[pin][val])) {
				ret = PTR_ERR(pin_states[pin][val]);
				dev_err(&pdev->dev, "no pin state %s\n", pin_state_names[pin][val]);
			}
		}
	}
	return ret;
}

static bool set_pin(enum cam_pin pin, bool high)
{
	int ret;

	if (IS_ERR_OR_NULL(camctrl) || IS_ERR_OR_NULL(pin_states[pin][high])) {
		pr_err(PFX "no pin state %s\n", pin_state_names[pin][high]);
		return false;
	}
	ret = pinctrl_select_state(camctrl, pin_states[pin][high]);
	if (ret)
		pr_err(PFX "%s failed: %d\n", pin_state_names[pin][high], ret);
	return ret == 0;
}

static bool set_regulator(PowerType type, int voltage, bool on)
{
	return on ? _hwPowerOn(type, voltage) : _hwPowerDown(type);
}

static bool set_power(int socket, const PowerInformation *info, bool on)
{
	switch (info->PowerType) {
	case RST:
		return set_pin(PIN_RST_MAIN + socket, info->Voltage == Vol_High);
	case SensorMCLK:
		if (socket == SOCKET_MAIN)
			ISP_MCLK1_EN(on);
		else
			ISP_MCLK2_EN(on);
		return true;
	case AVDD:
		if (socket == SOCKET_MAIN2)
			return set_regulator(AVDD, Vol_2800, on);
		return set_pin(socket == SOCKET_MAIN ? PIN_AVDD_MAIN : PIN_AVDD_SUB, on);
	case DVDD:
		/* For the main sensor _hwPowerOn() makes 1.22 V of 1.2 V, and calibrates it. */
		if (socket != SOCKET_MAIN && info->Voltage == Vol_1200)
			return set_regulator(DVDD, Vol_1220, on);
		return set_regulator(DVDD, info->Voltage, on);
	case DOVDD:
	case AFVDD:
		return set_regulator(info->PowerType, info->Voltage, on);
	case MIPISWITCH_VCC:
		return set_regulator(AVDD, info->Voltage, on);
	case MIPI_SEL:
		return set_pin(PIN_MIPI_SEL, on && info->Voltage == Vol_High);
	default:
		pr_err(PFX "power type %d?\n", info->PowerType);
		return false;
	}
}

int kdCISModulePowerOn(CAMERA_DUAL_CAMERA_SENSOR_ENUM SensorIdx, char *currSensorName, BOOL On,
		       char *mode_name)
{
	const PowerInformation *info = NULL;
	int i, socket, count = 0;

	if (SensorIdx == DUAL_CAMERA_MAIN_SENSOR)
		socket = SOCKET_MAIN;
	else if (SensorIdx == DUAL_CAMERA_SUB_SENSOR)
		socket = SOCKET_SUB;
	else if (SensorIdx == DUAL_CAMERA_MAIN_2_SENSOR)
		socket = SOCKET_MAIN2;
	else
		return -EINVAL;

	for (i = 0; currSensorName && i < ARRAY_SIZE(power_on_list); i++) {
		if (!strcmp(power_on_list[i].SensorName, currSensorName))
			info = power_on_list[i].PowerInfo;
	}
	if (!info) {
		pr_err(PFX "no power sequence for %s\n", currSensorName ? currSensorName : "(none)");
		return -EIO;
	}
	while (count < ARRAY_SIZE(power_on_list[0].PowerInfo) && info[count].PowerType != VDD_None)
		count++;

	if (On) {
		for (i = 0; i < count; i++) {
			if (!set_power(socket, &info[i], true)) {
				pr_err(PFX "%s: power on failed at step %d\n", currSensorName, i);
				/* The steps before this one are undone, or the regulators stay on. */
				while (--i >= 0)
					set_power(socket, &info[i], false);
				return -EIO;
			}
			mdelay(info[i].Delay);
		}
	} else {
		for (i = count - 1; i >= 0; i--) {
			if (!set_power(socket, &info[i], false))
				pr_err(PFX "%s: power off failed at step %d\n", currSensorName, i);
			if (i > 0)
				mdelay(info[i - 1].Delay);
		}
	}
	return 0;
}
EXPORT_SYMBOL(kdCISModulePowerOn);
