// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K4H7 8 MP CMOS image sensor driver
 *
 * The register sequence below is the sensor's global initialisation, taken
 * from the vendor camera HAL shipped on the Xiaomi Redmi Note 8 (ginkgo),
 * where this part is the wide-angle camera. Everything else -- the frame
 * geometry, the PLL and the lane count -- is read back from the part itself
 * at its power-on defaults, which are a coherent 3280x2464 4-lane
 * configuration, rather than invented.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K4H7_XVCLK_FREQ		24000000

#define S5K4H7_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K4H7_CHIP_ID			0x487b

#define S5K4H7_REG_SOFTWARE_RESET	CCI_REG8(0x0103)
#define S5K4H7_SOFTWARE_RESET		0x01

#define S5K4H7_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K4H7_MODE_STANDBY		0x00
#define S5K4H7_MODE_STREAMING		0x01

#define S5K4H7_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K4H7_EXPOSURE_MIN		4
#define S5K4H7_EXPOSURE_MARGIN		4
#define S5K4H7_EXPOSURE_DEFAULT		0x04f0

#define S5K4H7_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K4H7_ANA_GAIN_MIN		32
#define S5K4H7_ANA_GAIN_MAX		512
#define S5K4H7_ANA_GAIN_DEFAULT		32

#define S5K4H7_REG_VTS			CCI_REG16(0x0340)

/*
 * Geometry, timing and link rate all come from the vendor mode table, not from
 * the part's reset defaults -- those differ (3280x2464 at reset against the
 * 3264x2448 the vendor actually configures) and only the latter is paired with
 * a PLL setup known to work.
 *
 * 0x0820..0x0823 is the requested link bit rate in 16.16 Mbps: 0x02bc0000 is
 * 700 Mbps per lane, so the link frequency is half that, 350 MHz DDR.
 */
#define S5K4H7_WIDTH			3264
#define S5K4H7_HEIGHT			2448
#define S5K4H7_HTS			3688
#define S5K4H7_VTS_DEF			2530
#define S5K4H7_VTS_MAX			0xfffe
#define S5K4H7_LINK_FREQ		350000000

static const s64 s5k4h7_link_freq_menu[] = {
	S5K4H7_LINK_FREQ,
};

/*
 * Global initialisation, from the vendor HAL blob. These are the analog,
 * timing and stability registers; the part's reset defaults already describe
 * the output mode, so there is no separate resolution table to apply.
 */
static const struct cci_reg_sequence s5k4h7_init[] = {
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x1f },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3200), 0x09 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3080), 0x00 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x3931), 0x02 },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x80 },
	{ CCI_REG8(0x3932), 0x84 },
	{ CCI_REG8(0x3a02), 0x14 },
};

/*
 * Mode configuration: 3264x2448, 10-bit, four lanes, 700 Mbps per lane. Taken
 * from the vendor HAL blob, which carries two of these -- this one and a 2x2
 * binned 1632x1224 -- as ordinary static tables once the search is aligned to
 * their 4-byte offset rather than to the start of .data.
 */
static const struct cci_reg_sequence s5k4h7_mode_3264x2448[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x8c },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xaf },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c1c), 0x05 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0xbc },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3906), 0x04 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xc7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x97 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe2 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x02 },
	{ CCI_REG8(0x0203), 0x08 },
	{ CCI_REG8(0x3400), 0x01 },
};

struct s5k4h7 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset_gpio;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct s5k4h7 *to_s5k4h7(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k4h7, sd);
}

static int s5k4h7_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4h7 *sensor =
		container_of(ctrl->handler, struct s5k4h7, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = S5K4H7_HEIGHT + ctrl->val - S5K4H7_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, max,
					 sensor->exposure->step, max);
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5K4H7_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5K4H7_REG_ANALOG_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, S5K4H7_REG_VTS,
			  S5K4H7_HEIGHT + ctrl->val, &ret);
		break;
	default:
		/*
		 * The read-only controls (link frequency, pixel rate,
		 * horizontal blanking) are still walked by
		 * v4l2_ctrl_handler_setup(), so failing here fails the whole
		 * setup and streaming never starts.
		 */
		break;
	}

	pm_runtime_put(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k4h7_ctrl_ops = {
	.s_ctrl = s5k4h7_set_ctrl,
};

static int s5k4h7_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5k4h7 *sensor = to_s5k4h7(sd);
	int ret;

	dev_err(sensor->dev, "S5K4H7DBG enable_streams pad=%u mask=0x%llx\n",
		pad, streams_mask);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0) {
		dev_err(sensor->dev, "S5K4H7DBG pm_runtime failed %d\n", ret);
		return ret;
	}

	/*
	 * Software reset before initialising. This is the standard SMIA
	 * sequence and the vendor library does it from code rather than from
	 * one of its register tables, so it is absent from the blob's static
	 * data -- without it the part accepts every write and still does not
	 * produce frames.
	 */
	ret = cci_write(sensor->regmap, S5K4H7_REG_SOFTWARE_RESET,
			S5K4H7_SOFTWARE_RESET, NULL);
	if (ret) {
		dev_err(sensor->dev, "S5K4H7DBG soft reset failed %d\n", ret);
		goto err;
	}
	fsleep(10000);

	ret = cci_multi_reg_write(sensor->regmap, s5k4h7_init,
				  ARRAY_SIZE(s5k4h7_init), NULL);
	if (ret) {
		dev_err(sensor->dev, "S5K4H7DBG init write failed %d\n", ret);
		goto err;
	}

	ret = cci_multi_reg_write(sensor->regmap, s5k4h7_mode_3264x2448,
				  ARRAY_SIZE(s5k4h7_mode_3264x2448), NULL);
	if (ret) {
		dev_err(sensor->dev, "S5K4H7DBG mode write failed %d\n", ret);
		goto err;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret) {
		dev_err(sensor->dev, "S5K4H7DBG ctrl setup failed %d\n", ret);
		goto err;
	}

	ret = cci_write(sensor->regmap, S5K4H7_REG_MODE_SELECT,
			S5K4H7_MODE_STREAMING, NULL);
	if (ret) {
		dev_err(sensor->dev, "S5K4H7DBG stream-on write failed %d\n",
			ret);
		goto err;
	}

	dev_err(sensor->dev, "S5K4H7DBG streaming\n");
	return 0;

err:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int s5k4h7_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5k4h7 *sensor = to_s5k4h7(sd);

	cci_write(sensor->regmap, S5K4H7_REG_MODE_SELECT,
		  S5K4H7_MODE_STANDBY, NULL);
	pm_runtime_put(sensor->dev);

	return 0;
}

static int s5k4h7_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format;

	/* Single fixed mode: the part's own power-on geometry. */
	fmt->format.width = S5K4H7_WIDTH;
	fmt->format.height = S5K4H7_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	*format = fmt->format;

	return 0;
}

static int s5k4h7_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k4h7_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = S5K4H7_WIDTH;
	fse->min_height = fse->max_height = S5K4H7_HEIGHT;
	return 0;
}

static int s5k4h7_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
	};

	return s5k4h7_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k4h7_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k4h7_pad_ops = {
	.enum_mbus_code = s5k4h7_enum_mbus_code,
	.enum_frame_size = s5k4h7_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4h7_set_fmt,
	.enable_streams = s5k4h7_enable_streams,
	.disable_streams = s5k4h7_disable_streams,
};

static const struct v4l2_subdev_ops s5k4h7_subdev_ops = {
	.video = &s5k4h7_video_ops,
	.pad = &s5k4h7_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k4h7_internal_ops = {
	.init_state = s5k4h7_init_state,
};

static int s5k4h7_identify(struct s5k4h7 *sensor)
{
	u64 id = 0;
	int ret = 0;

	cci_read(sensor->regmap, S5K4H7_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "cannot read chip id\n");

	if (id != S5K4H7_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "wrong chip id 0x%04llx, expected 0x%04x\n",
				     id, S5K4H7_CHIP_ID);

	return 0;
}

static int s5k4h7_init_ctrls(struct s5k4h7 *sensor)
{
	struct v4l2_ctrl_handler *h = &sensor->ctrls;
	struct v4l2_ctrl *hblank;
	s64 pixel_rate, exp_max;
	int ret;

	ret = v4l2_ctrl_handler_init(h, 6);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(h, &s5k4h7_ctrl_ops,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(s5k4h7_link_freq_menu) - 1, 0,
			s5k4h7_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/*
	 * 4 lanes, 10 bits per pixel, DDR. Cast first: at 350 MHz the product
	 * is 2.8e9, which overflows a 32-bit int and wraps negative -- camss
	 * then reads the control back sign-extended into a u64, computes an
	 * enormous VFE clock requirement, and refuses to power up the pipeline
	 * with "Pixel clock is too high for VFE".
	 */
	pixel_rate = div_s64((s64)S5K4H7_LINK_FREQ * 2 * 4, 10);
	sensor->pixel_rate = v4l2_ctrl_new_std(h, &s5k4h7_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, pixel_rate,
					       pixel_rate, 1, pixel_rate);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(h, &s5k4h7_ctrl_ops,
					   V4L2_CID_VBLANK,
					   S5K4H7_VTS_DEF - S5K4H7_HEIGHT,
					   S5K4H7_VTS_MAX - S5K4H7_HEIGHT, 1,
					   S5K4H7_VTS_DEF - S5K4H7_HEIGHT);

	hblank = v4l2_ctrl_new_std(h, &s5k4h7_ctrl_ops, V4L2_CID_HBLANK,
				   S5K4H7_HTS - S5K4H7_WIDTH,
				   S5K4H7_HTS - S5K4H7_WIDTH, 1,
				   S5K4H7_HTS - S5K4H7_WIDTH);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exp_max = S5K4H7_VTS_DEF - S5K4H7_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(h, &s5k4h7_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K4H7_EXPOSURE_MIN, exp_max, 1,
					     S5K4H7_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(h, &s5k4h7_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K4H7_ANA_GAIN_MIN, S5K4H7_ANA_GAIN_MAX, 1,
			  S5K4H7_ANA_GAIN_DEFAULT);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return dev_err_probe(sensor->dev, ret,
				     "failed to add controls\n");
	}

	sensor->sd.ctrl_handler = h;
	return 0;
}

static int s5k4h7_probe(struct i2c_client *client)
{
	struct s5k4h7 *sensor;
	unsigned long freq;
	int ret;

	sensor = devm_kzalloc(&client->dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = &client->dev;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI regmap\n");

	sensor->clk = devm_v4l2_sensor_clk_get(sensor->dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->clk),
				     "failed to get clock\n");

	freq = clk_get_rate(sensor->clk);
	if (freq != S5K4H7_XVCLK_FREQ)
		return dev_err_probe(sensor->dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     freq);

	/*
	 * Reset is asserted before the clock starts and released after it is
	 * running, which is the order the part expects. Holding it permanently
	 * de-asserted from boot -- as a GPIO hog does -- releases the sensor
	 * before its supplies have necessarily settled, and it never gets a
	 * clean start afterwards.
	 */
	sensor->reset_gpio = devm_gpiod_get_optional(sensor->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	ret = clk_prepare_enable(sensor->clk);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to enable clock\n");

	if (sensor->reset_gpio) {
		fsleep(1000);
		gpiod_set_value_cansleep(sensor->reset_gpio, 0);
		fsleep(10000);
	}

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k4h7_subdev_ops);
	sensor->sd.internal_ops = &s5k4h7_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = s5k4h7_identify(sensor);
	if (ret)
		goto err_clk;

	ret = s5k4h7_init_ctrls(sensor);
	if (ret)
		goto err_clk;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(sensor->dev);
	pm_runtime_enable(sensor->dev);
	pm_runtime_idle(sensor->dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(sensor->dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_clk:
	clk_disable_unprepare(sensor->clk);
	return ret;
}

static void s5k4h7_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4h7 *sensor = to_s5k4h7(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	pm_runtime_disable(sensor->dev);
	clk_disable_unprepare(sensor->clk);
}

static const struct of_device_id s5k4h7_of_match[] = {
	{ .compatible = "samsung,s5k4h7" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k4h7_of_match);

static struct i2c_driver s5k4h7_i2c_driver = {
	.driver = {
		.name = "s5k4h7",
		.of_match_table = s5k4h7_of_match,
	},
	.probe = s5k4h7_probe,
	.remove = s5k4h7_remove,
};
module_i2c_driver(s5k4h7_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K4H7 sensor driver");
MODULE_LICENSE("GPL");
