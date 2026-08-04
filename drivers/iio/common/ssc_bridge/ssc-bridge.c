// SPDX-License-Identifier: GPL-2.0
/*
 * ssc-bridge - present Snapdragon Sensor Core sensors as IIO devices.
 *
 * On this SoC the sensors are not the AP's to drive. They sit on QUP serial
 * engines whose pins the device tree reserves, and the sensor DSP owns them --
 * so there is no i2c driver to write. The only way to a reading is to ask the
 * DSP over QRTR, which means protobuf, a QMI envelope, and a userspace daemon
 * answering the DSP's file reads over FastRPC. None of that belongs in the
 * kernel.
 *
 * What does belong here is the last hop. Without it the samples exist but
 * nothing on the system can see them: no iio device, no input device, so every
 * consumer would have to speak the SSC protocol itself. This driver registers
 * ordinary IIO devices and lets the daemon feed them through a char device, so
 * the sensors become readable the same way any other sensor is.
 *
 * The kernel cannot do floating point, and the DSP reports in SI floats, so the
 * interface is fixed point: the daemon sends micro-units and each channel
 * declares the matching IIO scale. An accelerometer sample of 9.8055 m/s^2
 * arrives as 9805500 and reads back as raw 9805500, scale 0.000001.
 */

#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define SSC_MAX_CHANNELS	3

/* Keep in step with the daemon; changing it breaks the ABI. */
struct ssc_sample {
	__u32 sensor;
	__u32 count;
	__s64 timestamp;
	__s32 val[SSC_MAX_CHANNELS];
} __packed;

enum ssc_sensor_id {
	SSC_ACCEL,
	SSC_GYRO,
	SSC_MAGN,
	SSC_PROXIMITY,
	SSC_LIGHT,
	SSC_NUM_SENSORS,
};

struct ssc_sensor_desc {
	const char *name;
	enum iio_chan_type type;
	int channels;
	int scale_nano;		/* micro-units in, so 1000 nano = 1e-6 */
};

/*
 * Scales are all 1e-6 because the daemon normalises to micro-units before it
 * hands anything over -- m/s^2, rad/s, gauss, lux. Keeping one convention means
 * the daemon never has to know what a given sensor's natural unit is.
 */
static const struct ssc_sensor_desc ssc_sensors[SSC_NUM_SENSORS] = {
	[SSC_ACCEL]	= { "ssc-accel", IIO_ACCEL,  3, 1000 },
	[SSC_GYRO]	= { "ssc-gyro",  IIO_ANGL_VEL, 3, 1000 },
	[SSC_MAGN]	= { "ssc-magn",  IIO_MAGN,   3, 1000 },
	[SSC_PROXIMITY]	= { "ssc-prox",  IIO_PROXIMITY, 1, 1000 },
	[SSC_LIGHT]	= { "ssc-light", IIO_LIGHT,  1, 1000 },
};

struct ssc_dev {
	struct iio_dev *indio;
	const struct ssc_sensor_desc *desc;
	struct mutex lock;	/* guards last[] and last_ts */
	s32 last[SSC_MAX_CHANNELS];
	s64 last_ts;
	bool seen;
	/*
	 * Buffer payload: the channels, then a 64-bit timestamp the IIO core
	 * expects to be 8-byte aligned at the end of the scan.
	 */
	struct {
		s32 chan[SSC_MAX_CHANNELS];
		aligned_s64 ts;
	} scan;
};

static struct ssc_dev *ssc_devs[SSC_NUM_SENSORS];

#define SSC_CHANNEL(_idx, _mod, _type)					\
{									\
	.type = (_type),						\
	.modified = 1,							\
	.channel2 = (_mod),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.scan_index = (_idx),						\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 32,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
}

#define SSC_CHANNEL_PLAIN(_idx, _type)					\
{									\
	.type = (_type),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.scan_index = (_idx),						\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 32,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
}

static const struct iio_chan_spec ssc_accel_channels[] = {
	SSC_CHANNEL(0, IIO_MOD_X, IIO_ACCEL),
	SSC_CHANNEL(1, IIO_MOD_Y, IIO_ACCEL),
	SSC_CHANNEL(2, IIO_MOD_Z, IIO_ACCEL),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssc_gyro_channels[] = {
	SSC_CHANNEL(0, IIO_MOD_X, IIO_ANGL_VEL),
	SSC_CHANNEL(1, IIO_MOD_Y, IIO_ANGL_VEL),
	SSC_CHANNEL(2, IIO_MOD_Z, IIO_ANGL_VEL),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssc_magn_channels[] = {
	SSC_CHANNEL(0, IIO_MOD_X, IIO_MAGN),
	SSC_CHANNEL(1, IIO_MOD_Y, IIO_MAGN),
	SSC_CHANNEL(2, IIO_MOD_Z, IIO_MAGN),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssc_prox_channels[] = {
	SSC_CHANNEL_PLAIN(0, IIO_PROXIMITY),
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

static const struct iio_chan_spec ssc_light_channels[] = {
	SSC_CHANNEL_PLAIN(0, IIO_LIGHT),
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

static const struct iio_chan_spec *ssc_channels[SSC_NUM_SENSORS] = {
	[SSC_ACCEL]	= ssc_accel_channels,
	[SSC_GYRO]	= ssc_gyro_channels,
	[SSC_MAGN]	= ssc_magn_channels,
	[SSC_PROXIMITY]	= ssc_prox_channels,
	[SSC_LIGHT]	= ssc_light_channels,
};

static const int ssc_num_channels[SSC_NUM_SENSORS] = {
	[SSC_ACCEL]	= ARRAY_SIZE(ssc_accel_channels),
	[SSC_GYRO]	= ARRAY_SIZE(ssc_gyro_channels),
	[SSC_MAGN]	= ARRAY_SIZE(ssc_magn_channels),
	[SSC_PROXIMITY]	= ARRAY_SIZE(ssc_prox_channels),
	[SSC_LIGHT]	= ARRAY_SIZE(ssc_light_channels),
};

static int ssc_read_raw(struct iio_dev *indio, struct iio_chan_spec const *chan,
			int *val, int *val2, long mask)
{
	struct ssc_dev *sd = iio_priv(indio);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (chan->scan_index >= sd->desc->channels)
			return -EINVAL;
		mutex_lock(&sd->lock);
		/*
		 * Say "no data yet" rather than a confident zero -- a sensor
		 * the daemon has not started streaming reads as a perfectly
		 * plausible 0 m/s^2 otherwise.
		 */
		if (!sd->seen) {
			mutex_unlock(&sd->lock);
			return -EAGAIN;
		}
		*val = sd->last[chan->scan_index];
		mutex_unlock(&sd->lock);
		ret = IIO_VAL_INT;
		break;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = sd->desc->scale_nano;
		ret = IIO_VAL_INT_PLUS_NANO;
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static const struct iio_info ssc_iio_info = {
	.read_raw = ssc_read_raw,
};

/*
 * One sample from the daemon: cache it for sysfs reads and, if a buffer is
 * running, push it there too.
 */
static void ssc_deliver(struct ssc_dev *sd, const struct ssc_sample *s)
{
	unsigned int i, n = min_t(unsigned int, s->count, sd->desc->channels);

	mutex_lock(&sd->lock);
	for (i = 0; i < n; i++)
		sd->last[i] = s->val[i];
	sd->last_ts = s->timestamp;
	sd->seen = true;

	for (i = 0; i < SSC_MAX_CHANNELS; i++)
		sd->scan.chan[i] = i < n ? s->val[i] : 0;
	sd->scan.ts = s->timestamp;
	mutex_unlock(&sd->lock);

	if (iio_buffer_enabled(sd->indio))
		iio_push_to_buffers_with_timestamp(sd->indio, &sd->scan,
						   s->timestamp);
}

static ssize_t ssc_write(struct file *file, const char __user *buf,
			 size_t len, loff_t *off)
{
	struct ssc_sample s;
	size_t done = 0;

	if (len % sizeof(s))
		return -EINVAL;

	while (done + sizeof(s) <= len) {
		if (copy_from_user(&s, buf + done, sizeof(s)))
			return -EFAULT;
		if (s.sensor >= SSC_NUM_SENSORS || !ssc_devs[s.sensor])
			return -EINVAL;
		if (s.count > SSC_MAX_CHANNELS)
			return -EINVAL;
		ssc_deliver(ssc_devs[s.sensor], &s);
		done += sizeof(s);
	}
	return done;
}

static const struct file_operations ssc_fops = {
	.owner	= THIS_MODULE,
	.write	= ssc_write,
	.llseek	= noop_llseek,
};

static struct miscdevice ssc_miscdev = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "ssc-bridge",
	.fops	= &ssc_fops,
};

static void ssc_unregister_all(void)
{
	int i;

	for (i = 0; i < SSC_NUM_SENSORS; i++) {
		if (!ssc_devs[i])
			continue;
		iio_device_unregister(ssc_devs[i]->indio);
		iio_device_free(ssc_devs[i]->indio);
		ssc_devs[i] = NULL;
	}
}

static int __init ssc_bridge_init(void)
{
	int i, ret;

	for (i = 0; i < SSC_NUM_SENSORS; i++) {
		struct iio_dev *indio;
		struct ssc_dev *sd;

		indio = iio_device_alloc(NULL, sizeof(*sd));
		if (!indio) {
			ret = -ENOMEM;
			goto err;
		}

		sd = iio_priv(indio);
		sd->indio = indio;
		sd->desc = &ssc_sensors[i];
		mutex_init(&sd->lock);

		indio->name = ssc_sensors[i].name;
		indio->info = &ssc_iio_info;
		indio->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
		indio->channels = ssc_channels[i];
		indio->num_channels = ssc_num_channels[i];

		ret = devm_iio_kfifo_buffer_setup(&indio->dev, indio, NULL);
		if (ret) {
			iio_device_free(indio);
			goto err;
		}

		ret = iio_device_register(indio);
		if (ret) {
			iio_device_free(indio);
			goto err;
		}
		ssc_devs[i] = sd;
	}

	ret = misc_register(&ssc_miscdev);
	if (ret)
		goto err;

	pr_info("ssc-bridge: %d sensors, feed them via /dev/ssc-bridge\n",
		SSC_NUM_SENSORS);
	return 0;

err:
	ssc_unregister_all();
	return ret;
}

static void __exit ssc_bridge_exit(void)
{
	misc_deregister(&ssc_miscdev);
	ssc_unregister_all();
}

module_init(ssc_bridge_init);
module_exit(ssc_bridge_exit);

MODULE_DESCRIPTION("Expose Snapdragon Sensor Core sensors as IIO devices");
MODULE_LICENSE("GPL");
