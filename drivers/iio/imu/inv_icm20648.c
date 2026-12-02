// SPDX-License-Identifier: GPL-2.0-only
/*
 * InvenSense ICM-20648 family (ICM-20630) accelerometer and gyroscope, I2C
 *
 * The register layout differs from the MPU-6050 family: four banks of 128
 * registers, selected through register 0x7f.
 *
 * Register sequence from the Android4Lumia950 talkman sensor HAL, chip
 * identification from NVIDIA's nvi_mpu driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define ICM_BANK_SIZE			0x80
#define ICM_REG(bank, reg)		((bank) * ICM_BANK_SIZE + (reg))

#define ICM_REG_WHO_AM_I		ICM_REG(0, 0x00)
#define ICM_REG_LP_CONFIG		ICM_REG(0, 0x05)
#define ICM_REG_PWR_MGMT_1		ICM_REG(0, 0x06)
#define   ICM_PWR1_RESET		BIT(7)
#define   ICM_PWR1_SLEEP		BIT(6)
#define   ICM_PWR1_CLKSEL_AUTO		0x01
#define ICM_REG_PWR_MGMT_2		ICM_REG(0, 0x07)
#define ICM_REG_ACCEL_XOUT_H		ICM_REG(0, 0x2d)
#define ICM_REG_GYRO_XOUT_H		ICM_REG(0, 0x33)
#define ICM_REG_TEMP_OUT_H		ICM_REG(0, 0x39)
#define ICM_REG_BANK_SEL		0x7f
#define   ICM_BANK_SEL_MASK		GENMASK(5, 4)

#define ICM_REG_GYRO_SMPLRT_DIV		ICM_REG(2, 0x00)
#define ICM_REG_GYRO_CONFIG_1		ICM_REG(2, 0x01)
#define ICM_REG_ACCEL_SMPLRT_DIV_1	ICM_REG(2, 0x10)
#define ICM_REG_ACCEL_SMPLRT_DIV_2	ICM_REG(2, 0x11)
#define ICM_REG_ACCEL_CONFIG		ICM_REG(2, 0x14)
/* same layout for GYRO_CONFIG_1 and ACCEL_CONFIG */
#define   ICM_CONFIG_DLPFCFG		GENMASK(5, 3)
#define   ICM_CONFIG_FS_SEL		GENMASK(2, 1)
#define   ICM_CONFIG_FCHOICE		BIT(0)

#define ICM_WHO_ICM20630		0xab
#define ICM_WHO_ICM20648		0xe0

#define ICM_DLPF_50HZ			3
#define ICM_SMPLRT_DIV_102HZ		10	/* 1125 / (1 + 10) */

#define ICM_RESET_MS			100
#define ICM_WAKE_MS			60	/* gyroscope start-up time */
#define ICM_AUTOSUSPEND_MS		2000

enum {
	ICM_SCAN_ACCEL_X,
	ICM_SCAN_ACCEL_Y,
	ICM_SCAN_ACCEL_Z,
	ICM_SCAN_GYRO_X,
	ICM_SCAN_GYRO_Y,
	ICM_SCAN_GYRO_Z,
	ICM_SCAN_TEMP,
	ICM_SCAN_TIMESTAMP,
};

struct icm20648 {
	struct regmap *regmap;
	struct iio_mount_matrix orientation;
	/* keeps a range change and its readers apart */
	struct mutex lock;
	u8 accel_fs;
	u8 gyro_fs;
	struct {
		__be16 chan[7];
		aligned_s64 timestamp;
	} scan;
};

/* +-2, 4, 8, 16 g in m/s^2; +-250, 500, 1000, 2000 dps in rad/s */
static const int icm20648_accel_scale[][2] = {
	{ 0, 598550 }, { 0, 1197101 }, { 0, 2394202 }, { 0, 4788403 },
};

static const int icm20648_gyro_scale[][2] = {
	{ 0, 133231 }, { 0, 266462 }, { 0, 532113 }, { 0, 1064225 },
};

static const struct regmap_range_cfg icm20648_ranges[] = {
	{
		.name = "banks",
		.range_min = 0,
		.range_max = ICM_REG(3, 0x7f),
		.selector_reg = ICM_REG_BANK_SEL,
		.selector_mask = ICM_BANK_SEL_MASK,
		.selector_shift = 4,
		.window_start = 0,
		.window_len = ICM_BANK_SIZE,
	},
};

static const struct regmap_config icm20648_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ICM_REG(3, 0x7f),
	.ranges = icm20648_ranges,
	.num_ranges = ARRAY_SIZE(icm20648_ranges),
};

static const struct iio_mount_matrix *
icm20648_get_mount_matrix(const struct iio_dev *indio_dev,
			  const struct iio_chan_spec *chan)
{
	struct icm20648 *st = iio_priv(indio_dev);

	return &st->orientation;
}

static const struct iio_chan_spec_ext_info icm20648_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, icm20648_get_mount_matrix),
	{ }
};

#define ICM_CHAN(_type, _axis, _index)					\
	{								\
		.type = _type,						\
		.modified = 1,						\
		.channel2 = IIO_MOD_##_axis,				\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
		.info_mask_shared_by_type_available =			\
			BIT(IIO_CHAN_INFO_SCALE),			\
		.scan_index = _index,					\
		.scan_type = {						\
			.sign = 's',					\
			.realbits = 16,					\
			.storagebits = 16,				\
			.endianness = IIO_BE,				\
		},							\
		.ext_info = icm20648_ext_info,				\
	}

static const struct iio_chan_spec icm20648_channels[] = {
	ICM_CHAN(IIO_ACCEL, X, ICM_SCAN_ACCEL_X),
	ICM_CHAN(IIO_ACCEL, Y, ICM_SCAN_ACCEL_Y),
	ICM_CHAN(IIO_ACCEL, Z, ICM_SCAN_ACCEL_Z),
	ICM_CHAN(IIO_ANGL_VEL, X, ICM_SCAN_GYRO_X),
	ICM_CHAN(IIO_ANGL_VEL, Y, ICM_SCAN_GYRO_Y),
	ICM_CHAN(IIO_ANGL_VEL, Z, ICM_SCAN_GYRO_Z),
	{
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_OFFSET),
		.scan_index = ICM_SCAN_TEMP,
		.scan_type = {
			.sign = 's',
			.realbits = 16,
			.storagebits = 16,
			.endianness = IIO_BE,
		},
	},
	IIO_CHAN_SOFT_TIMESTAMP(ICM_SCAN_TIMESTAMP),
};

/* a sample is always read whole; the core picks the enabled channels */
static const unsigned long icm20648_scan_masks[] = {
	GENMASK(ICM_SCAN_TEMP, ICM_SCAN_ACCEL_X),
	0
};

static int icm20648_read_channel(struct icm20648 *st,
				 struct iio_chan_spec const *chan, int *val)
{
	struct device *dev = regmap_get_device(st->regmap);
	unsigned int reg = ICM_REG_ACCEL_XOUT_H + 2 * chan->scan_index;
	__be16 raw;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = regmap_bulk_read(st->regmap, reg, &raw, sizeof(raw));

	pm_runtime_put_autosuspend(dev);
	if (ret)
		return ret;

	*val = (s16)be16_to_cpu(raw);

	return IIO_VAL_INT;
}

static int icm20648_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int *val, int *val2, long mask)
{
	struct icm20648 *st = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = icm20648_read_channel(st, chan, val);
		iio_device_release_direct(indio_dev);
		return ret;
	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL: {
			guard(mutex)(&st->lock);
			*val = icm20648_accel_scale[st->accel_fs][0];
			*val2 = icm20648_accel_scale[st->accel_fs][1];
			return IIO_VAL_INT_PLUS_NANO;
		}
		case IIO_ANGL_VEL: {
			guard(mutex)(&st->lock);
			*val = icm20648_gyro_scale[st->gyro_fs][0];
			*val2 = icm20648_gyro_scale[st->gyro_fs][1];
			return IIO_VAL_INT_PLUS_NANO;
		}
		case IIO_TEMP:
			/* 333.87 LSB/degree, in milli-degrees */
			*val = 2;
			*val2 = 995178;
			return IIO_VAL_INT_PLUS_MICRO;
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_OFFSET:
		/* 0 is 21 degrees C */
		*val = 7011;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int icm20648_read_avail(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       const int **vals, int *type, int *length,
			       long mask)
{
	if (mask != IIO_CHAN_INFO_SCALE)
		return -EINVAL;

	if (chan->type == IIO_ACCEL)
		*vals = (const int *)icm20648_accel_scale;
	else
		*vals = (const int *)icm20648_gyro_scale;

	*type = IIO_VAL_INT_PLUS_NANO;
	*length = 2 * ARRAY_SIZE(icm20648_accel_scale);

	return IIO_AVAIL_LIST;
}

static int icm20648_write_raw(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      int val, int val2, long mask)
{
	struct icm20648 *st = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(st->regmap);
	bool accel = chan->type == IIO_ACCEL;
	const int (*scale)[2] = accel ? icm20648_accel_scale :
					icm20648_gyro_scale;
	int i, ret;

	if (mask != IIO_CHAN_INFO_SCALE)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(icm20648_accel_scale); i++)
		if (scale[i][0] == val && scale[i][1] == val2)
			break;
	if (i == ARRAY_SIZE(icm20648_accel_scale))
		return -EINVAL;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	scoped_guard(mutex, &st->lock) {
		ret = regmap_update_bits(st->regmap,
					 accel ? ICM_REG_ACCEL_CONFIG :
						 ICM_REG_GYRO_CONFIG_1,
					 ICM_CONFIG_FS_SEL,
					 FIELD_PREP(ICM_CONFIG_FS_SEL, i));
		if (!ret && accel)
			st->accel_fs = i;
		else if (!ret)
			st->gyro_fs = i;
	}

	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int icm20648_write_raw_get_fmt(struct iio_dev *indio_dev,
				      struct iio_chan_spec const *chan,
				      long mask)
{
	return IIO_VAL_INT_PLUS_NANO;
}

static const struct iio_info icm20648_info = {
	.read_raw = icm20648_read_raw,
	.read_avail = icm20648_read_avail,
	.write_raw = icm20648_write_raw,
	.write_raw_get_fmt = icm20648_write_raw_get_fmt,
};

static irqreturn_t icm20648_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct icm20648 *st = iio_priv(indio_dev);
	int ret;

	ret = regmap_bulk_read(st->regmap, ICM_REG_ACCEL_XOUT_H,
			       st->scan.chan, sizeof(st->scan.chan));
	if (!ret)
		iio_push_to_buffers_with_ts(indio_dev, &st->scan,
					    sizeof(st->scan), pf->timestamp);

	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int icm20648_buffer_preenable(struct iio_dev *indio_dev)
{
	struct icm20648 *st = iio_priv(indio_dev);

	return pm_runtime_resume_and_get(regmap_get_device(st->regmap));
}

static int icm20648_buffer_postdisable(struct iio_dev *indio_dev)
{
	struct icm20648 *st = iio_priv(indio_dev);

	pm_runtime_put_autosuspend(regmap_get_device(st->regmap));

	return 0;
}

static const struct iio_buffer_setup_ops icm20648_buffer_ops = {
	.preenable = icm20648_buffer_preenable,
	.postdisable = icm20648_buffer_postdisable,
};

static int icm20648_set_sleep(struct icm20648 *st, bool sleep)
{
	return regmap_write(st->regmap, ICM_REG_PWR_MGMT_1,
			    ICM_PWR1_CLKSEL_AUTO |
			    (sleep ? ICM_PWR1_SLEEP : 0));
}

static int icm20648_configure(struct icm20648 *st)
{
	const u8 config = FIELD_PREP(ICM_CONFIG_DLPFCFG, ICM_DLPF_50HZ) |
			  ICM_CONFIG_FCHOICE;
	const struct reg_sequence regs[] = {
		{ ICM_REG_PWR_MGMT_2, 0x00 },
		{ ICM_REG_LP_CONFIG, 0x00 },
		{ ICM_REG_GYRO_SMPLRT_DIV, ICM_SMPLRT_DIV_102HZ },
		{ ICM_REG_GYRO_CONFIG_1, config },
		{ ICM_REG_ACCEL_SMPLRT_DIV_1, 0 },
		{ ICM_REG_ACCEL_SMPLRT_DIV_2, ICM_SMPLRT_DIV_102HZ },
		{ ICM_REG_ACCEL_CONFIG, config },
	};
	int ret;

	ret = regmap_write(st->regmap, ICM_REG_PWR_MGMT_1, ICM_PWR1_RESET);
	if (ret)
		return ret;

	msleep(ICM_RESET_MS);

	ret = icm20648_set_sleep(st, false);
	if (ret)
		return ret;

	msleep(ICM_WAKE_MS);

	return regmap_multi_reg_write(st->regmap, regs, ARRAY_SIZE(regs));
}

static int icm20648_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd", "vddio" };
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct icm20648 *st;
	unsigned int who;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	st->regmap = devm_regmap_init_i2c(client, &icm20648_regmap_config);
	if (IS_ERR(st->regmap))
		return PTR_ERR(st->regmap);

	ret = iio_read_mount_matrix(dev, &st->orientation);
	if (ret)
		return ret;

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies),
					     supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	msleep(ICM_RESET_MS);

	ret = regmap_read(st->regmap, ICM_REG_WHO_AM_I, &who);
	if (ret)
		return dev_err_probe(dev, ret, "chip ID\n");

	if (who != ICM_WHO_ICM20630 && who != ICM_WHO_ICM20648)
		dev_info(dev, "unknown chip ID 0x%02x\n", who);

	ret = icm20648_configure(st);
	if (ret)
		return dev_err_probe(dev, ret, "configuration\n");

	indio_dev->name = client->name;
	indio_dev->info = &icm20648_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = icm20648_channels;
	indio_dev->num_channels = ARRAY_SIZE(icm20648_channels);
	indio_dev->available_scan_masks = icm20648_scan_masks;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev,
					      iio_pollfunc_store_time,
					      icm20648_trigger_handler,
					      &icm20648_buffer_ops);
	if (ret)
		return ret;

	pm_runtime_set_active(dev);
	pm_runtime_set_autosuspend_delay(dev, ICM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return ret;

	pm_runtime_mark_last_busy(dev);
	pm_request_autosuspend(dev);

	return 0;
}

static int icm20648_runtime_suspend(struct device *dev)
{
	struct icm20648 *st = iio_priv(dev_get_drvdata(dev));

	return icm20648_set_sleep(st, true);
}

static int icm20648_runtime_resume(struct device *dev)
{
	struct icm20648 *st = iio_priv(dev_get_drvdata(dev));
	int ret;

	ret = icm20648_set_sleep(st, false);
	if (ret)
		return ret;

	msleep(ICM_WAKE_MS);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(icm20648_pm_ops, icm20648_runtime_suspend,
				 icm20648_runtime_resume, NULL);

static const struct of_device_id icm20648_of_match[] = {
	{ .compatible = "invensense,icm20630" },
	{ .compatible = "invensense,icm20648" },
	{ }
};
MODULE_DEVICE_TABLE(of, icm20648_of_match);

static const struct i2c_device_id icm20648_id[] = {
	{ "icm20630" },
	{ "icm20648" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, icm20648_id);

static struct i2c_driver icm20648_driver = {
	.driver = {
		.name = "inv-icm20648",
		.of_match_table = icm20648_of_match,
		.pm = pm_ptr(&icm20648_pm_ops),
	},
	.probe = icm20648_probe,
	.id_table = icm20648_id,
};
module_i2c_driver(icm20648_driver);

MODULE_DESCRIPTION("InvenSense ICM-20648 family accelerometer and gyroscope");
MODULE_LICENSE("GPL");
