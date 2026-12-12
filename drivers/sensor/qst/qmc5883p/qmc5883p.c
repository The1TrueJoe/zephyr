/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT qst_qmc5883p

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(QMC5883P, CONFIG_SENSOR_LOG_LEVEL);

#define QMC5883P_REG_CHIP_ID 0x00
#define QMC5883P_CHIP_ID     0x80
/* X, Y and Z (little endian), two reserved registers, then status */
#define QMC5883P_REG_DATA    0x01
#define QMC5883P_REG_STATUS  0x09
#define QMC5883P_STATUS_DRDY BIT(0)
#define QMC5883P_REG_CTRL1   0x0A
#define QMC5883P_REG_CTRL2   0x0B

/* CTRL1: OSR2 [7:6], OSR1 [5:4], ODR [3:2], MODE [1:0] */
#define QMC5883P_OSR1_SHIFT   4
#define QMC5883P_ODR_SHIFT    2
#define QMC5883P_MODE_SUSPEND 0x0
#define QMC5883P_MODE_NORMAL  0x1
#define QMC5883P_MODE_SINGLE  0x2

/* CTRL2: SOFT_RST [7], SELF_TEST [6], RNG [3:2], SET/RESET [1:0] (0: on) */
#define QMC5883P_RNG_SHIFT 2

/*
 * A conversion at OSR1 = 8 fits in the 5 ms period of the 200 Hz output
 * rate, and scales with the oversampling ratio.
 */
#define QMC5883P_CONV_US_PER_OSR 625U
#define QMC5883P_POLL_TRIES      10

struct qmc5883p_range {
	uint8_t gauss;
	uint16_t lsb_per_gauss;
};

/* Indexed by the RNG field */
static const struct qmc5883p_range qmc5883p_ranges[] = {
	{30, 1000},
	{12, 2500},
	{8, 3750},
	{2, 15000},
};

static const uint16_t qmc5883p_odrs[] = {10, 50, 100, 200};

struct qmc5883p_config {
	struct i2c_dt_spec i2c;
	uint8_t range;
	uint8_t oversampling;
	uint16_t odr;
	uint8_t status_check_interval;
};

struct qmc5883p_data {
	int16_t xyz[3];
	uint8_t rng;
	uint8_t osr1;
	uint8_t odr_idx;
	bool continuous;
	/* Single mode: check the status on one fetch in this many */
	uint8_t check_interval;
	uint8_t until_check;
};

static uint8_t qmc5883p_ctrl1(const struct qmc5883p_data *data, uint8_t mode)
{
	return (data->osr1 << QMC5883P_OSR1_SHIFT) | (data->odr_idx << QMC5883P_ODR_SHIFT) | mode;
}

static int qmc5883p_write_mode(const struct device *dev, uint8_t mode)
{
	const struct qmc5883p_config *cfg = dev->config;
	struct qmc5883p_data *data = dev->data;

	return i2c_reg_write_byte_dt(&cfg->i2c, QMC5883P_REG_CTRL1, qmc5883p_ctrl1(data, mode));
}

/* Normal mode while sampling continuously, suspend otherwise */
static int qmc5883p_set_mode(const struct device *dev)
{
	struct qmc5883p_data *data = dev->data;

	return qmc5883p_write_mode(dev,
				   data->continuous ? QMC5883P_MODE_NORMAL : QMC5883P_MODE_SUSPEND);
}

static int qmc5883p_read_data(const struct device *dev)
{
	const struct qmc5883p_config *cfg = dev->config;
	struct qmc5883p_data *data = dev->data;
	/* OSR1 field 0 is 8 times oversampling, 3 is none */
	uint32_t conv_us = QMC5883P_CONV_US_PER_OSR * (8U >> data->osr1);
	uint32_t poll_us = conv_us / 4U;
	uint8_t buf[9];
	uint8_t status;
	int ret;

	if (data->continuous) {
		/* Wait for a new sample for up to two and a half periods */
		poll_us = USEC_PER_SEC / qmc5883p_odrs[data->odr_idx] / 4U;
	} else {
		bool check = data->until_check == 0;

		if (check && data->check_interval > 1) {
			/* Clear a ready flag left over from unchecked fetches */
			ret = i2c_reg_read_byte_dt(&cfg->i2c, QMC5883P_REG_STATUS, &status);
			if (ret < 0) {
				return ret;
			}
		}

		ret = qmc5883p_write_mode(dev, QMC5883P_MODE_SINGLE);
		if (ret < 0) {
			return ret;
		}

		/* The part returns to suspend by itself after the conversion */
		k_sleep(K_USEC(conv_us));

		/* Data, and on a checked fetch the status, in one transfer */
		ret = i2c_burst_read_dt(&cfg->i2c, QMC5883P_REG_DATA, buf, check ? 9 : 6);
		if (ret < 0) {
			return ret;
		}
		if (!check) {
			data->until_check--;
			goto done;
		}
		if (buf[8] & QMC5883P_STATUS_DRDY) {
			data->until_check = data->check_interval - 1;
			goto done;
		}
		if (data->check_interval > 1) {
			LOG_WRN("not ready after the conversion wait, checking every fetch");
			data->check_interval = 1;
		}
	}

	/*
	 * Poll the status alone and read the data only once it is ready: a
	 * data transfer that races the end of a conversion can return a mix
	 * of old and new bytes.
	 */
	for (int i = 0; i < QMC5883P_POLL_TRIES; i++) {
		ret = i2c_reg_read_byte_dt(&cfg->i2c, QMC5883P_REG_STATUS, &status);
		if (ret < 0) {
			return ret;
		}
		if (status & QMC5883P_STATUS_DRDY) {
			ret = i2c_burst_read_dt(&cfg->i2c, QMC5883P_REG_DATA, buf, 6);
			if (ret < 0) {
				return ret;
			}
			goto done;
		}
		k_sleep(K_USEC(poll_us));
	}

	LOG_WRN("data not ready");
	return -EAGAIN;

done:
	for (int i = 0; i < 3; i++) {
		data->xyz[i] = sys_get_le16(&buf[2 * i]);
	}
	return 0;
}

static int qmc5883p_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	int ret;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_MAGN_XYZ && chan != SENSOR_CHAN_MAGN_X &&
	    chan != SENSOR_CHAN_MAGN_Y && chan != SENSOR_CHAN_MAGN_Z) {
		return -ENOTSUP;
	}

	ret = pm_device_runtime_get(dev);
	if (ret < 0) {
		return ret;
	}

	ret = qmc5883p_read_data(dev);

	(void)pm_device_runtime_put(dev);

	return ret;
}

static void qmc5883p_convert(const struct qmc5883p_data *data, int16_t raw,
			     struct sensor_value *val)
{
	int64_t micro = (int64_t)raw * 1000000 / qmc5883p_ranges[data->rng].lsb_per_gauss;

	(void)sensor_value_from_micro(val, micro);
}

static int qmc5883p_channel_get(const struct device *dev, enum sensor_channel chan,
				struct sensor_value *val)
{
	struct qmc5883p_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_MAGN_X:
	case SENSOR_CHAN_MAGN_Y:
	case SENSOR_CHAN_MAGN_Z:
		qmc5883p_convert(data, data->xyz[chan - SENSOR_CHAN_MAGN_X], val);
		break;
	case SENSOR_CHAN_MAGN_XYZ:
		for (int i = 0; i < 3; i++) {
			qmc5883p_convert(data, data->xyz[i], &val[i]);
		}
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

/* Smallest range that covers the requested full scale */
static int qmc5883p_range_index(int32_t gauss)
{
	for (int i = ARRAY_SIZE(qmc5883p_ranges) - 1; i >= 0; i--) {
		if (qmc5883p_ranges[i].gauss >= gauss) {
			return i;
		}
	}

	return -EINVAL;
}

/* OSR1 field for a ratio of 1, 2, 4 or 8 */
static int qmc5883p_osr1(int32_t ratio)
{
	switch (ratio) {
	case 8:
		return 0;
	case 4:
		return 1;
	case 2:
		return 2;
	case 1:
		return 3;
	default:
		return -EINVAL;
	}
}

/* ODR field, or the size of the table for single measurements (0 Hz) */
static int qmc5883p_odr_index(int32_t hz)
{
	if (hz == 0) {
		return ARRAY_SIZE(qmc5883p_odrs);
	}

	for (int i = 0; i < ARRAY_SIZE(qmc5883p_odrs); i++) {
		if (qmc5883p_odrs[i] == hz) {
			return i;
		}
	}

	return -EINVAL;
}

static int qmc5883p_attr_set(const struct device *dev, enum sensor_channel chan,
			     enum sensor_attribute attr, const struct sensor_value *val)
{
	const struct qmc5883p_config *cfg = dev->config;
	struct qmc5883p_data *data = dev->data;
	int idx;
	int ret;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_MAGN_XYZ) {
		return -ENOTSUP;
	}

	switch (attr) {
	case SENSOR_ATTR_FULL_SCALE:
		idx = qmc5883p_range_index(val->val1 + (val->val2 > 0 ? 1 : 0));
		break;
	case SENSOR_ATTR_OVERSAMPLING:
		idx = qmc5883p_osr1(val->val1);
		break;
	case SENSOR_ATTR_SAMPLING_FREQUENCY:
		idx = qmc5883p_odr_index(val->val1);
		break;
	default:
		return -ENOTSUP;
	}

	if (idx < 0) {
		return idx;
	}

	ret = pm_device_runtime_get(dev);
	if (ret < 0) {
		return ret;
	}

	switch (attr) {
	case SENSOR_ATTR_FULL_SCALE:
		data->rng = idx;
		ret = i2c_reg_write_byte_dt(&cfg->i2c, QMC5883P_REG_CTRL2,
					    data->rng << QMC5883P_RNG_SHIFT);
		break;
	case SENSOR_ATTR_OVERSAMPLING:
		data->osr1 = idx;
		ret = qmc5883p_set_mode(dev);
		break;
	default:
		data->continuous = idx < ARRAY_SIZE(qmc5883p_odrs);
		data->odr_idx = data->continuous ? idx : 0;
		ret = qmc5883p_set_mode(dev);
		break;
	}

	(void)pm_device_runtime_put(dev);

	return ret;
}

static int qmc5883p_attr_get(const struct device *dev, enum sensor_channel chan,
			     enum sensor_attribute attr, struct sensor_value *val)
{
	struct qmc5883p_data *data = dev->data;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_MAGN_XYZ) {
		return -ENOTSUP;
	}

	val->val2 = 0;

	switch (attr) {
	case SENSOR_ATTR_FULL_SCALE:
		val->val1 = qmc5883p_ranges[data->rng].gauss;
		break;
	case SENSOR_ATTR_OVERSAMPLING:
		val->val1 = 8 >> data->osr1;
		break;
	case SENSOR_ATTR_SAMPLING_FREQUENCY:
		val->val1 = data->continuous ? qmc5883p_odrs[data->odr_idx] : 0;
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

/* Check the part and write the configuration; it stays suspended */
static int qmc5883p_chip_init(const struct device *dev)
{
	const struct qmc5883p_config *cfg = dev->config;
	struct qmc5883p_data *data = dev->data;
	uint8_t id;
	int ret;

	ret = i2c_reg_read_byte_dt(&cfg->i2c, QMC5883P_REG_CHIP_ID, &id);
	if (ret < 0) {
		LOG_ERR("failed to read chip ID: %d", ret);
		return ret;
	}
	if (id != QMC5883P_CHIP_ID) {
		LOG_ERR("unexpected chip ID 0x%02x", id);
		return -ENODEV;
	}

	ret = i2c_reg_write_byte_dt(&cfg->i2c, QMC5883P_REG_CTRL2, data->rng << QMC5883P_RNG_SHIFT);
	if (ret < 0) {
		return ret;
	}

	/* Check the first fetch after power-up */
	data->until_check = 0;

	return qmc5883p_write_mode(dev, QMC5883P_MODE_SUSPEND);
}

static int qmc5883p_pm_action(const struct device *dev, enum pm_device_action action)
{
	struct qmc5883p_data *data = dev->data;

	switch (action) {
	case PM_DEVICE_ACTION_TURN_ON:
		return qmc5883p_chip_init(dev);
	case PM_DEVICE_ACTION_RESUME:
		/* Single measurements need nothing: the part is suspended */
		return data->continuous ? qmc5883p_write_mode(dev, QMC5883P_MODE_NORMAL) : 0;
	case PM_DEVICE_ACTION_SUSPEND:
		return data->continuous ? qmc5883p_write_mode(dev, QMC5883P_MODE_SUSPEND) : 0;
	case PM_DEVICE_ACTION_TURN_OFF:
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int qmc5883p_init(const struct device *dev)
{
	const struct qmc5883p_config *cfg = dev->config;
	struct qmc5883p_data *data = dev->data;
	int odr_idx = qmc5883p_odr_index(cfg->odr);

	if (!i2c_is_ready_dt(&cfg->i2c)) {
		LOG_ERR("I2C bus %s not ready", cfg->i2c.bus->name);
		return -ENODEV;
	}

	data->rng = qmc5883p_range_index(cfg->range);
	data->osr1 = qmc5883p_osr1(cfg->oversampling);
	data->continuous = odr_idx < ARRAY_SIZE(qmc5883p_odrs);
	data->odr_idx = data->continuous ? odr_idx : 0;
	data->check_interval = MAX(cfg->status_check_interval, 1);

	return pm_device_driver_init(dev, qmc5883p_pm_action);
}

static DEVICE_API(sensor, qmc5883p_api) = {
	.sample_fetch = qmc5883p_sample_fetch,
	.channel_get = qmc5883p_channel_get,
	.attr_set = qmc5883p_attr_set,
	.attr_get = qmc5883p_attr_get,
};

#define QMC5883P_DEFINE(inst)                                                                      \
	static struct qmc5883p_data qmc5883p_data_##inst;                                          \
                                                                                                   \
	static const struct qmc5883p_config qmc5883p_config_##inst = {                             \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                                                 \
		.range = DT_INST_PROP(inst, range),                                                \
		.oversampling = DT_INST_PROP(inst, oversampling),                                  \
		.odr = DT_INST_PROP(inst, odr),                                                    \
		.status_check_interval = DT_INST_PROP(inst, status_check_interval),                \
	};                                                                                         \
                                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(inst, qmc5883p_pm_action);                                        \
                                                                                                   \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, qmc5883p_init, PM_DEVICE_DT_INST_GET(inst),             \
				     &qmc5883p_data_##inst, &qmc5883p_config_##inst, POST_KERNEL,  \
				     CONFIG_SENSOR_INIT_PRIORITY, &qmc5883p_api);

DT_INST_FOREACH_STATUS_OKAY(QMC5883P_DEFINE)
