// SPDX-License-Identifier: GPL-2.0-only
/*
 * MagnaChip MXM1120 Hall effect magnetic position sensor driver
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/iopoll.h>
#include <linux/iio/magnetometer/mxm1120.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#define MXM1120_REG_PERSINT		0x00
#define MXM1120_REG_INTSRS		0x01
#define MXM1120_REG_LTHL		0x02
#define MXM1120_REG_LTHH		0x03
#define MXM1120_REG_HTHL		0x04
#define MXM1120_REG_HTHH		0x05
#define MXM1120_REG_SRST		0x07
#define MXM1120_REG_OPF			0x08
#define MXM1120_REG_DID			0x09
#define MXM1120_REG_ST1			0x10
#define MXM1120_REG_HSL			0x11
#define MXM1120_REG_HSH			0x12

#define MXM1120_SRST_RESET		0x01
#define MXM1120_DID_VALUE		0x9c
#define MXM1120_ST1_DRDY		BIT(0)
#define MXM1120_PERSINT_COUNT_4		0x40
#define MXM1120_PERSINT_COUNT_15	0xf0
#define MXM1120_PERSINT_CLEAR		BIT(0)
#define MXM1120_INTSRS_IRQ_ENABLE	BIT(7)
#define MXM1120_INTSRS_SRS_0068_MT	0x00
#define MXM1120_INTSRS_POLL_0034_MT	0x01
#define MXM1120_OPF_POWER_DOWN		0x00
#define MXM1120_OPF_ACTIVE		BIT(0)
#define MXM1120_OPF_80HZ_10BIT_ACTIVE	0x41
#define MXM1120_AUTOSUSPEND_MS		200

/* Alternate OnePlus 7T slider, sharing the window and sample registers. */
#define IST8801_DID_VALUE		0x81
#define IST8801_REG_CNTL2		0x0d
#define IST8801_REG_ACTION		0x20
#define IST8801_REG_IFCNTL		0x40
#define IST8801_REG_OSRCNTL		0x6c
#define IST8801_REG_TSTCNTL		0x76
#define IST8801_OPF_20HZ		0x70
#define IST8801_PERSINT_COUNT_2		0x20
#define IST8801_GAIN_2X_10BIT		0x2c

struct mxm1120_data {
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[2];
	struct mutex lock; /* serialize status and sample register reads */
	unsigned int num_supplies;
	bool powered;
	bool window;
	bool ist8801;
};

static const struct regmap_config mxm1120_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MXM1120_REG_HSH,
};

static const struct regmap_config ist8801_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = IST8801_REG_TSTCNTL,
};

static const struct iio_chan_spec mxm1120_channels[] = {
	{
		.type = IIO_MAGN,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static int ist8801_read_sample(struct regmap *map, int *value)
{
	u8 raw[3];
	int err, ret;

	ret = read_poll_timeout(regmap_bulk_read, err, err || (raw[0] & (BIT(0) | BIT(2))),
				1000, 100000, false, map, MXM1120_REG_ST1, raw, sizeof(raw));
	if (ret || err)
		return ret ?: err;

	*value = (s16)get_unaligned_le16(raw + 1);
	return 0;
}

static int mxm1120_read_sample(struct regmap *map, int *value)
{
	unsigned int status;
	u8 sample[2];
	int ret;

	ret = regmap_read_poll_timeout(map, MXM1120_REG_ST1, status,
				       status & MXM1120_ST1_DRDY, 1000, 25000);
	if (ret)
		return ret;
	ret = regmap_bulk_read(map, MXM1120_REG_HSL, sample, sizeof(sample));
	if (ret)
		return ret;

	*value = ((sample[1] & BIT(6)) << 2) | sample[0];
	if (sample[1] & BIT(7))
		*value -= 0x200;

	return 0;
}

static int mxm1120_read_measurement(struct mxm1120_data *data, int *value)
{
	int ret;

	ret = pm_runtime_resume_and_get(data->dev);
	if (ret)
		return ret;

	scoped_guard(mutex, &data->lock) {
		if (data->ist8801)
			ret = ist8801_read_sample(data->regmap, value);
		else
			ret = mxm1120_read_sample(data->regmap, value);
	}

	pm_runtime_mark_last_busy(data->dev);
	pm_runtime_put_autosuspend(data->dev);
	return ret;
}

static int mxm1120_read_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan, int *val,
			    int *val2, long mask)
{
	struct mxm1120_data *data = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	ret = mxm1120_read_measurement(data, val);
	if (ret)
		return ret;

	return IIO_VAL_INT;
}

static const struct iio_info mxm1120_info = {
	.read_raw = mxm1120_read_raw,
};

static int ist8801_configure(struct regmap *map)
{
	/* OnePlus 40 mT profile keeps factory gain and selects a 10-bit ADC. */
	static const struct reg_sequence init[] = {
		{ IST8801_REG_TSTCNTL, 0x04 },
		{ IST8801_REG_OSRCNTL, 0x05 },
		{ MXM1120_REG_PERSINT, IST8801_PERSINT_COUNT_2 },
		{ MXM1120_REG_INTSRS, 0 },
		{ IST8801_REG_ACTION, 0, 5000 },
		{ MXM1120_REG_OPF, 0 },
	};
	int ret;

	ret = regmap_multi_reg_write(map, init, ARRAY_SIZE(init));
	if (ret)
		return ret;
	ret = regmap_set_bits(map, IST8801_REG_IFCNTL, BIT(2));
	if (ret)
		return ret;
	ret = regmap_write(map, IST8801_REG_CNTL2, IST8801_GAIN_2X_10BIT);
	if (ret)
		return ret;

	return regmap_write(map, MXM1120_REG_OPF, IST8801_OPF_20HZ);
}

static int mxm1120_configure(struct mxm1120_data *data)
{
	int ret;

	if (data->ist8801)
		return ist8801_configure(data->regmap);

	ret = regmap_write(data->regmap, MXM1120_REG_PERSINT,
			   MXM1120_PERSINT_COUNT_4);
	if (ret)
		return ret;

	/* Polling mode avoids enabling the position IRQ before calibration. */
	ret = regmap_write(data->regmap, MXM1120_REG_INTSRS,
			   MXM1120_INTSRS_POLL_0034_MT);
	if (ret)
		return ret;

	return regmap_write(data->regmap, MXM1120_REG_OPF,
			    MXM1120_OPF_80HZ_10BIT_ACTIVE);
}

static void mxm1120_put_window(void *priv)
{
	struct mxm1120_data *data = priv;

	scoped_guard(mutex, &data->lock) {
		if (data->ist8801)
			regmap_write(data->regmap, MXM1120_REG_INTSRS, 0);
		else
			mxm1120_configure(data);
		data->window = false;
	}

	pm_runtime_mark_last_busy(data->dev);
	pm_runtime_put_autosuspend(data->dev);
}

/**
 * devm_mxm1120_get_window_irq() - claim a sensor for position detection
 * @dev: device consuming the sensor interrupt
 * @chan: MXM1120 channel held by the consumer
 *
 * Keep the converter active while the consumer owns the interrupt.
 * The first mxm1120_set_window() arms the interrupt.
 *
 * Return: IRQ number or a negative error.
 */
int devm_mxm1120_get_window_irq(struct device *dev, struct iio_channel *chan)
{
	struct iio_dev *indio_dev = chan->indio_dev;
	struct device *parent = indio_dev->dev.parent;
	struct mxm1120_data *data;
	int irq, ret;

	guard(device)(parent);
	if (!device_is_bound(parent))
		return -EPROBE_DEFER;
	if (indio_dev->info != &mxm1120_info)
		return -ENODEV;

	irq = to_i2c_client(parent)->irq;
	if (irq <= 0)
		return -ENXIO;
	if (!device_link_add(dev, parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EPROBE_DEFER;

	data = iio_priv(indio_dev);
	scoped_guard(mutex, &data->lock) {
		if (data->window)
			return -EBUSY;
	}

	ret = pm_runtime_resume_and_get(parent);
	if (ret < 0)
		return ret;

	scoped_guard(mutex, &data->lock) {
		data->window = true;
		ret = regmap_write(data->regmap, MXM1120_REG_INTSRS,
				   MXM1120_INTSRS_SRS_0068_MT);
	}
	if (ret) {
		mxm1120_put_window(data);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, mxm1120_put_window, data);
	if (ret)
		return ret;

	/* Allow one conversion at 20 or 80 Hz. */
	if (data->ist8801)
		msleep(51);
	else
		usleep_range(13000, 14000);
	return irq;
}
EXPORT_SYMBOL_GPL(devm_mxm1120_get_window_irq);

static u8 mxm1120_threshold_msb(struct mxm1120_data *data, int value)
{
	if (data->ist8801)
		return (u16)value >> 8;

	/* Bits 9:8 of the signed ten-bit sample occupy bits 7:6. */
	return (value & GENMASK(9, 8)) >> 2;
}

/**
 * mxm1120_set_window() - acknowledge and rearm an out-of-window interrupt
 * @chan: channel claimed using devm_mxm1120_get_window_irq()
 * @low: lower signed threshold
 * @high: upper signed threshold
 *
 * Return: zero on success or a negative error.
 */
int mxm1120_set_window(struct iio_channel *chan, int low, int high)
{
	struct mxm1120_data *data;
	int ret;

	if (low < -512 || high > 511 || low >= high)
		return -EINVAL;
	if (chan->indio_dev->info != &mxm1120_info)
		return -ENODEV;

	data = iio_priv(chan->indio_dev);
	guard(mutex)(&data->lock);
	if (!data->window)
		return -EINVAL;

	ret = regmap_write(data->regmap, MXM1120_REG_HTHH,
			   mxm1120_threshold_msb(data, high));
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MXM1120_REG_HTHL, high & 0xff);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MXM1120_REG_LTHH,
			   mxm1120_threshold_msb(data, low));
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MXM1120_REG_LTHL, low & 0xff);
	if (ret)
		return ret;
	ret = regmap_write(data->regmap, MXM1120_REG_INTSRS,
			   MXM1120_INTSRS_IRQ_ENABLE | MXM1120_INTSRS_SRS_0068_MT);
	if (ret)
		return ret;

	if (data->ist8801) {
		ret = regmap_write(data->regmap, MXM1120_REG_PERSINT,
				   IST8801_PERSINT_COUNT_2 | MXM1120_PERSINT_CLEAR);
		if (ret)
			return ret;
		return regmap_write(data->regmap, MXM1120_REG_PERSINT,
				    IST8801_PERSINT_COUNT_2);
	}

	return regmap_write(data->regmap, MXM1120_REG_PERSINT,
			    MXM1120_PERSINT_COUNT_15 | MXM1120_PERSINT_CLEAR);
}
EXPORT_SYMBOL_GPL(mxm1120_set_window);

static int mxm1120_select_sensor(struct i2c_client *client, struct mxm1120_data *data)
{
	struct device *dev = &client->dev;
	struct i2c_client *alt;
	struct regmap *map;
	unsigned int id;
	u32 addr[2];
	int ret;

	if (device_property_match_string(dev, "reg-names", "ist8801") != 1)
		return 0;

	ret = device_property_read_u32_array(dev, "reg", addr, ARRAY_SIZE(addr));
	if (ret)
		return ret;
	if (addr[0] != client->addr || (addr[0] != 0x0c && addr[0] != 0x0d) ||
	    addr[1] != addr[0] + 0x0c)
		return -EINVAL;

	/* Only an address NACK permits trying the alternate part. */
	msleep(20);
	ret = regmap_read(data->regmap, MXM1120_REG_DID, &id);
	if (!ret)
		return id == MXM1120_DID_VALUE ? 0 : -ENODEV;
	if (ret != -ENXIO)
		return ret;

	alt = devm_i2c_new_dummy_device(dev, client->adapter, addr[1]);
	if (IS_ERR(alt))
		return PTR_ERR(alt);
	map = devm_regmap_init_i2c(alt, &ist8801_regmap_config);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, MXM1120_REG_DID, &id);
	if (ret)
		return ret;
	if (id != IST8801_DID_VALUE)
		return -ENODEV;

	data->regmap = map;
	data->ist8801 = true;
	return 0;
}

static int mxm1120_chip_init(struct device *dev, struct mxm1120_data *data)
{
	unsigned int id;
	int ret;

	ret = regmap_write(data->regmap, MXM1120_REG_SRST,
			   MXM1120_SRST_RESET);
	if (ret)
		return ret;

	if (data->ist8801)
		msleep(20);
	else
		usleep_range(5000, 6000);

	ret = regmap_read(data->regmap, MXM1120_REG_DID, &id);
	if (ret)
		return ret;

	if (id != (data->ist8801 ? IST8801_DID_VALUE : MXM1120_DID_VALUE))
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device ID 0x%02x\n", id);

	return mxm1120_configure(data);
}

static int mxm1120_power_on(struct mxm1120_data *data)
{
	int ret;

	if (data->powered)
		return 0;

	ret = regulator_bulk_enable(data->num_supplies, data->supplies);
	if (ret)
		return ret;

	data->powered = true;
	if (data->ist8801)
		msleep(20);
	else
		usleep_range(5000, 6000);
	return 0;
}

static int mxm1120_power_off(struct mxm1120_data *data)
{
	int ret;

	if (!data->powered)
		return 0;

	regmap_write(data->regmap, MXM1120_REG_OPF, MXM1120_OPF_POWER_DOWN);
	ret = regulator_bulk_disable(data->num_supplies, data->supplies);
	if (!ret)
		data->powered = false;

	return ret;
}

static void mxm1120_power_down(void *priv)
{
	mxm1120_power_off(priv);
}

static int mxm1120_runtime_suspend(struct device *dev)
{
	struct mxm1120_data *data = dev_get_drvdata(dev);

	return data->window ? 0 : mxm1120_power_off(data);
}

static int mxm1120_runtime_resume(struct device *dev)
{
	struct mxm1120_data *data = dev_get_drvdata(dev);
	int ret;

	if (data->window)
		return 0;

	ret = mxm1120_power_on(data);
	if (ret)
		return ret;

	ret = mxm1120_configure(data);
	if (ret) {
		mxm1120_power_off(data);
		return ret;
	}

	usleep_range(1000, 1500);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(mxm1120_pm_ops, mxm1120_runtime_suspend,
				 mxm1120_runtime_resume, NULL);

static int mxm1120_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mxm1120_data *data;
	struct iio_dev *indio_dev;
	const char *label;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->dev = dev;
	data->regmap = devm_regmap_init_i2c(client, &mxm1120_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to initialize regmap\n");

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->supplies[0].supply = "vdd";
	data->supplies[1].supply = "vio";
	data->num_supplies = device_property_present(dev, "vio-supply") ? 2 : 1;
	ret = devm_regulator_bulk_get(dev, data->num_supplies,
				      data->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = mxm1120_power_on(data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	ret = mxm1120_select_sensor(client, data);
	if (ret) {
		regulator_bulk_disable(data->num_supplies, data->supplies);
		return dev_err_probe(dev, ret, "failed to identify slider sensor\n");
	}

	ret = devm_add_action_or_reset(dev, mxm1120_power_down, data);
	if (ret)
		return ret;

	ret = mxm1120_chip_init(dev, data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize sensor\n");

	i2c_set_clientdata(client, data);

	pm_runtime_set_autosuspend_delay(dev, MXM1120_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return ret;

	indio_dev->name = data->ist8801 ? "ist8801" : "mxm1120";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &mxm1120_info;
	indio_dev->channels = mxm1120_channels;
	indio_dev->num_channels = ARRAY_SIZE(mxm1120_channels);
	if (!device_property_read_string(dev, "label", &label))
		indio_dev->label = label;

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return ret;

	pm_runtime_mark_last_busy(dev);
	pm_runtime_autosuspend(dev);
	return 0;
}

static const struct of_device_id mxm1120_of_match[] = {
	{ .compatible = "magnachip,mxm1120" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, mxm1120_of_match);

static const struct i2c_device_id mxm1120_id[] = {
	{ "mxm1120" },
	{ "" }
};
MODULE_DEVICE_TABLE(i2c, mxm1120_id);

static struct i2c_driver mxm1120_driver = {
	.driver = {
		.name = "mxm1120",
		.of_match_table = mxm1120_of_match,
		.pm = pm_ptr(&mxm1120_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = mxm1120_probe,
	.id_table = mxm1120_id,
};
module_i2c_driver(mxm1120_driver);

MODULE_AUTHOR("Robin Snyders <robin@snyders.xyz>");
MODULE_DESCRIPTION("MXM1120 Hall sensor with OnePlus 7T IST8801 support");
MODULE_LICENSE("GPL");
