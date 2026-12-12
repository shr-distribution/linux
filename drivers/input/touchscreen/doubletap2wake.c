/*
 * drivers/input/touchscreen/doubletap2wake.c
 *
 *
 * Copyright (c) 2013, Dennis Rassmann <showp1984@gmail.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
 */

/*
 * Reduced from the Nexus 5 version in showp1984/bricked-hammerhead and
 * flar2/ElementalX-N5: no sweep2wake, no vibration, no gesture device.
 * Taps are counted on the host from the normal reports of the touch
 * driver, which keeps the controller and the panel awake while armed.
 * A double tap is reported as KEY_WAKEUP on the touchscreen's own input device.
 *
 * Switch: /sys/android_touch/doubletap2wake (0 = off, 1 = on). It is
 * latched when the display starts to blank, so it has to be written
 * before the blank; it can also be left at 1 all the time, taps are only
 * counted while the display is off.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/input/doubletap2wake.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/device.h>
#include <linux/wakelock.h>

#define DRIVER_AUTHOR "Dennis Rassmann <showp1984@gmail.com>"
#define DRIVER_DESCRIPTION "Doubletap2wake for almost any device"
#define DRIVER_VERSION "1.0"
#define LOGTAG "[doubletap2wake]: "

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESCRIPTION);
MODULE_VERSION(DRIVER_VERSION);
MODULE_LICENSE("GPL");

/* Tuneables */
#define DT2W_DEFAULT		0
#define DT2W_KEY		KEY_WAKEUP
#define DT2W_KEY_DUR_MS		60
#define DT2W_FEATHER		150	/* touch units, same as pixels here */
#define DT2W_TIME_MS		500	/* release to release */
#define DT2W_HOLD_MS		1500	/* awake after a tap or a report */

/* Resources */
static int dt2w_switch = DT2W_DEFAULT;
static bool dt2w_latched;
static unsigned long tap_time_pre;
static int touch_x, touch_y, touch_nr, x_pre, y_pre;
static struct input_dev *dt2w_keydev;	/* the touchscreen */
static struct wake_lock dt2w_wakelock;
static struct kobject *dt2w_kobj;

bool dt2w_arm(void)
{
	touch_nr = 0;
	dt2w_latched = dt2w_switch > 0;
	return dt2w_latched;
}

void dt2w_disarm(void)
{
	dt2w_latched = false;
}

bool dt2w_armed(void)
{
	return dt2w_latched;
}

static void dt2w_presskey(struct work_struct *work)
{
	struct input_dev *dev = dt2w_keydev;

	if (!dev)
		return;

	input_report_key(dev, DT2W_KEY, 1);
	input_sync(dev);
	msleep(DT2W_KEY_DUR_MS);
	input_report_key(dev, DT2W_KEY, 0);
	input_sync(dev);
}
static DECLARE_WORK(dt2w_presskey_work, dt2w_presskey);

static unsigned int calc_feather(int coord, int prev_coord)
{
	int d = coord - prev_coord;

	return d < 0 ? -d : d;
}

static void new_touch(int x, int y)
{
	tap_time_pre = jiffies;
	x_pre = x;
	y_pre = y;
	touch_nr = 1;
	wake_lock_timeout(&dt2w_wakelock, msecs_to_jiffies(DT2W_HOLD_MS));
}

/* called when a finger is lifted, with its last position */
static void detect_doubletap2wake(int x, int y)
{
	if (touch_nr == 1 &&
	    calc_feather(x, x_pre) < DT2W_FEATHER &&
	    calc_feather(y, y_pre) < DT2W_FEATHER &&
	    time_before(jiffies,
			tap_time_pre + msecs_to_jiffies(DT2W_TIME_MS))) {
		pr_info(LOGTAG"double tap\n");
		touch_nr = 0;
		wake_lock_timeout(&dt2w_wakelock,
				  msecs_to_jiffies(DT2W_HOLD_MS));
		schedule_work(&dt2w_presskey_work);
		return;
	}

	new_touch(x, y);
}

static void dt2w_input_event(struct input_handle *handle, unsigned int type,
				unsigned int code, int value)
{
	if (!dt2w_latched || type != EV_ABS)
		return;

	switch (code) {
	case ABS_MT_SLOT:
		/* a second finger: not a tap */
		touch_nr = 0;
		break;
	case ABS_MT_TRACKING_ID:
		if (value == -1)
			detect_doubletap2wake(touch_x, touch_y);
		break;
	case ABS_MT_POSITION_X:
		touch_x = value;
		break;
	case ABS_MT_POSITION_Y:
		touch_y = value;
		break;
	}
}

static int dt2w_input_connect(struct input_handler *handler,
				struct input_dev *dev,
				const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	/* the LGE Synaptics drivers name their device "touch_dev" */
	if (!dev->name || !strstr(dev->name, "touch"))
		return -ENODEV;

	/* the key is reported on it, so it has to announce the key */
	if (!test_bit(DT2W_KEY, dev->keybit))
		return -ENODEV;

	handle = kzalloc(sizeof(struct input_handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "dt2w";

	error = input_register_handle(handle);
	if (error)
		goto err2;

	error = input_open_device(handle);
	if (error)
		goto err1;

	dt2w_keydev = dev;
	return 0;
err1:
	input_unregister_handle(handle);
err2:
	kfree(handle);
	return error;
}

static void dt2w_input_disconnect(struct input_handle *handle)
{
	if (dt2w_keydev == handle->dev) {
		dt2w_keydev = NULL;
		cancel_work_sync(&dt2w_presskey_work);
	}
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id dt2w_ids[] = {
	{ .driver_info = 1 },
	{ },
};

static struct input_handler dt2w_input_handler = {
	.event		= dt2w_input_event,
	.connect	= dt2w_input_connect,
	.disconnect	= dt2w_input_disconnect,
	.name		= "dt2w_inputreq",
	.id_table	= dt2w_ids,
};

static ssize_t dt2w_doubletap2wake_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", dt2w_switch);
}

static ssize_t dt2w_doubletap2wake_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	int val;

	if (sscanf(buf, "%d", &val) != 1 || val < 0 || val > 1)
		return -EINVAL;

	dt2w_switch = val;

	return count;
}

static DEVICE_ATTR(doubletap2wake, (S_IWUSR|S_IRUGO),
	dt2w_doubletap2wake_show, dt2w_doubletap2wake_store);

static int __init doubletap2wake_init(void)
{
	int rc;

	wake_lock_init(&dt2w_wakelock, WAKE_LOCK_SUSPEND, "dt2w_wakelock");

	rc = input_register_handler(&dt2w_input_handler);
	if (rc) {
		pr_err(LOGTAG"input_register_handler err=%d\n", rc);
		goto err_handler;
	}

	dt2w_kobj = kobject_create_and_add("android_touch", NULL);
	if (!dt2w_kobj) {
		rc = -ENOMEM;
		goto err_kobj;
	}

	rc = sysfs_create_file(dt2w_kobj, &dev_attr_doubletap2wake.attr);
	if (rc)
		goto err_sysfs;

	return 0;

err_sysfs:
	kobject_put(dt2w_kobj);
err_kobj:
	input_unregister_handler(&dt2w_input_handler);
err_handler:
	wake_lock_destroy(&dt2w_wakelock);
	return rc;
}

static void __exit doubletap2wake_exit(void)
{
	sysfs_remove_file(dt2w_kobj, &dev_attr_doubletap2wake.attr);
	kobject_put(dt2w_kobj);
	input_unregister_handler(&dt2w_input_handler);
	cancel_work_sync(&dt2w_presskey_work);
	wake_lock_destroy(&dt2w_wakelock);
}

module_init(doubletap2wake_init);
module_exit(doubletap2wake_exit);
