// SPDX-License-Identifier: GPL-2.0-only
/*
 * "Hill" three-channel white LED flash driver, as fitted to the Microsoft
 * Lumia 950 (talkman) for its triple-LED flash.
 *
 * Hill is the name the phone's Windows flash driver (Nokia's
 * WhiteLEDFlashDriver, qccamflash8992.sys) gives the part that answers ID
 * 0x16 at 7-bit address 0x30.  It sits on master 0 of the camera control
 * interface (CCI), and its bus pull-ups hang off the 1.8 V camera I/O rail,
 * so nothing on the bus answers until that rail is up.
 *
 * Register map (from the Windows driver, and measured by the Android4Lumia950
 * port):
 *   0x00      chip ID (0x16)
 *   0x01      revision
 *   0x02-0x04 LED1-LED3 current; level 0-7 in bits [7:5]
 *   0x05      mode: 0x00 power on, 0x04 power off, 0x19 normal operation
 *   0x06      VPH_PWR droop compensation (0 below ~1.75 A total)
 *   0x07      flash safety timer, (ms - 4) / 4 + 1, five bits
 *   0x08      enable: 3 standby, 6 torch, 7 flash
 *
 * Nothing below level 1 emits.  This driver offers the continuous (torch)
 * mode only, at levels 1-4: the higher levels are meant for timed flash
 * pulses, not for a light that stays on.
 *
 * Copyright (C) 2026 Mishael Stephenson
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define HILL_REG_ID		0x00
#define HILL_REG_REV		0x01
#define HILL_REG_CURRENT(n)	(0x02 + (n))
#define HILL_REG_MODE		0x05
#define HILL_REG_DROOP		0x06
#define HILL_REG_TIMER		0x07
#define HILL_REG_ENABLE		0x08

#define HILL_ID			0x16
#define HILL_NUM_LEDS		3

#define HILL_MODE_POWER_ON	0x00
#define HILL_MODE_POWER_OFF	0x04
#define HILL_MODE_NORMAL	0x19

#define HILL_EN_STANDBY		0x03
#define HILL_EN_TORCH		0x06

#define HILL_TORCH_MAX_LEVEL	4
#define HILL_CURRENT(level)	((level) << 5)

struct hill {
	struct regmap *regmap;
	struct regulator *vio;
	struct led_classdev cdev;
	struct mutex lock;
	bool powered;
};

static const struct regmap_config hill_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = HILL_REG_ENABLE,
	.cache_type = REGCACHE_NONE,
};

static int hill_power_on(struct hill *hill)
{
	int ret;

	if (hill->powered)
		return 0;

	ret = regulator_enable(hill->vio);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_POWER_ON);
	if (ret) {
		regulator_disable(hill->vio);
		return ret;
	}

	hill->powered = true;
	return 0;
}

static void hill_power_off(struct hill *hill)
{
	if (!hill->powered)
		return;

	/* Standby first, then drop the mode, as the Windows driver does. */
	regmap_write(hill->regmap, HILL_REG_ENABLE, HILL_EN_STANDBY);
	regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_POWER_OFF);
	regulator_disable(hill->vio);
	hill->powered = false;
}

static int hill_torch_on(struct hill *hill, unsigned int level)
{
	int i, ret;

	ret = hill_power_on(hill);
	if (ret)
		return ret;

	for (i = 0; i < HILL_NUM_LEDS; i++) {
		ret = regmap_write(hill->regmap, HILL_REG_CURRENT(i),
				   HILL_CURRENT(level));
		if (ret)
			return ret;
	}

	ret = regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_NORMAL);
	if (!ret)
		ret = regmap_write(hill->regmap, HILL_REG_DROOP, 0);
	if (!ret)
		ret = regmap_write(hill->regmap, HILL_REG_TIMER, 0);
	/* Enable last, so the part never runs with a stale current. */
	if (!ret)
		ret = regmap_write(hill->regmap, HILL_REG_ENABLE, HILL_EN_TORCH);

	return ret;
}

static int hill_brightness_set(struct led_classdev *cdev,
			       enum led_brightness brightness)
{
	struct hill *hill = container_of(cdev, struct hill, cdev);
	int ret = 0;

	mutex_lock(&hill->lock);
	if (brightness != LED_OFF)
		ret = hill_torch_on(hill, brightness);
	/* Do not leave the part half set up. */
	if (brightness == LED_OFF || ret)
		hill_power_off(hill);
	mutex_unlock(&hill->lock);

	return ret;
}

static int hill_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init_data = {};
	unsigned int id, rev;
	struct hill *hill;
	int ret;

	hill = devm_kzalloc(dev, sizeof(*hill), GFP_KERNEL);
	if (!hill)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &hill->lock);
	if (ret)
		return ret;

	hill->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(hill->vio))
		return dev_err_probe(dev, PTR_ERR(hill->vio),
				     "failed to get vio supply\n");

	hill->regmap = devm_regmap_init_i2c(client, &hill_regmap_config);
	if (IS_ERR(hill->regmap))
		return dev_err_probe(dev, PTR_ERR(hill->regmap),
				     "failed to init regmap\n");

	ret = regulator_enable(hill->vio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vio supply\n");
	usleep_range(1000, 2000);

	ret = regmap_read(hill->regmap, HILL_REG_ID, &id);
	if (!ret)
		ret = regmap_read(hill->regmap, HILL_REG_REV, &rev);
	if (!ret && id == HILL_ID) {
		/* Leave the part powered down until the light is wanted. */
		regmap_write(hill->regmap, HILL_REG_ENABLE, HILL_EN_STANDBY);
		regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_POWER_OFF);
	}
	regulator_disable(hill->vio);

	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");
	if (id != HILL_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%02x\n", id);

	hill->cdev.max_brightness = HILL_TORCH_MAX_LEVEL;
	hill->cdev.brightness_set_blocking = hill_brightness_set;
	hill->cdev.flags = LED_CORE_SUSPENDRESUME;

	init_data.fwnode = dev_fwnode(dev);
	init_data.default_label = "white:flash";

	ret = devm_led_classdev_register_ext(dev, &hill->cdev, &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED\n");

	i2c_set_clientdata(client, hill);
	dev_info(dev, "Hill flash LED driver, revision 0x%02x\n", rev);
	return 0;
}

static void hill_shutdown(struct i2c_client *client)
{
	struct hill *hill = i2c_get_clientdata(client);

	if (!hill)
		return;

	mutex_lock(&hill->lock);
	hill_power_off(hill);
	mutex_unlock(&hill->lock);
}

static const struct of_device_id hill_of_match[] = {
	{ .compatible = "microsoft,talkman-hill-flash" },
	{ }
};
MODULE_DEVICE_TABLE(of, hill_of_match);

static const struct i2c_device_id hill_id[] = {
	{ "talkman-hill-flash" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hill_id);

static struct i2c_driver hill_driver = {
	.driver = {
		.name = "leds-hill",
		.of_match_table = hill_of_match,
	},
	.id_table = hill_id,
	.probe = hill_probe,
	.shutdown = hill_shutdown,
};
module_i2c_driver(hill_driver);

MODULE_AUTHOR("Mishael Stephenson <Starkka15@gmail.com>");
MODULE_DESCRIPTION("Hill triple white LED flash driver (Lumia 950)");
MODULE_LICENSE("GPL");
