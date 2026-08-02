// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxycore GC2375H 2 MP CMOS image sensor driver
 *
 * The macro camera on the Xiaomi Redmi Note 8 (ginkgo).
 *
 * Galaxycore parts use 8-bit register addresses and a paged register map --
 * 0xfe selects the page -- and the vendor camera HAL carries the whole
 * initialisation, including the mode, as a single table. Streaming is register
 * 0x3e on page 0 rather than the SMIA 0x0100, and there is no SMIA software
 * reset, so neither of those conventions applies here.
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

#define GC2375H_XVCLK_FREQ		24000000

#define GC2375H_REG_CHIP_ID		CCI_REG16(0x00f0)
#define GC2375H_CHIP_ID			0x2375

#define GC2375H_REG_PAGE			CCI_REG8(0x00fe)
#define GC2375H_PAGE_0			0x00
#define GC2375H_PAGE_3			0x03

/*
 * MIPI output enable, on page 3. The vendor table configures the whole of page
 * 3 except this register, which is what actually starts transmission.
 */
#define GC2375H_REG_MODE_SELECT		CCI_REG8(0x0010)
#define GC2375H_MODE_STANDBY		0x00
#define GC2375H_MODE_STREAMING		0x90

#define GC2375H_REG_EXPOSURE		CCI_REG16(0x0003)
#define GC2375H_EXPOSURE_MIN		4
#define GC2375H_EXPOSURE_MARGIN		4
/*
 * Must stay below GC2375H_VTS_DEF - GC2375H_EXPOSURE_MARGIN, or
 * v4l2_ctrl_new_std() rejects the control with -ERANGE and probe fails with
 * nothing but that errno to show for it.
 */
#define GC2375H_EXPOSURE_DEFAULT		0x0258

#define GC2375H_REG_ANALOG_GAIN		CCI_REG8(0x00b6)
/* Analog gain here is a small index in an 8-bit register, not a 32-based ratio */
#define GC2375H_ANA_GAIN_MIN		0
#define GC2375H_ANA_GAIN_MAX		16
#define GC2375H_ANA_GAIN_DEFAULT		0

#define GC2375H_REG_VTS			CCI_REG16(0x000d)

/*
 * From the vendor table: the output window at 0x0095..0x0098 is 1600x1200, the
 * part's native 2 Mpixel, with 0x000d/0x000e giving the frame length and
 * 0x000f/0x0010 the line length. One MIPI data lane.
 */
#define GC2375H_WIDTH			1600
#define GC2375H_HEIGHT			1200
#define GC2375H_HTS			1608
#define GC2375H_VTS_DEF			1208
#define GC2375H_VTS_MAX			0x3fff
#define GC2375H_LINK_FREQ		336000000

static const s64 gc2375h_link_freq_menu[] = {
	GC2375H_LINK_FREQ,
};

/*
 * Global initialisation, from the vendor HAL blob. These are the analog,
 * timing and stability registers; the part's reset defaults already describe
 * the output mode, so there is no separate resolution table to apply.
 */
static const struct cci_reg_sequence gc2375h_init[] = {
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xf8), 0x0c },
	{ CCI_REG8(0xf9), 0x42 },
	{ CCI_REG8(0xfa), 0x88 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x88), 0x03 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x65 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0x5a },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x30 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x14 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xb8 },
	{ CCI_REG8(0x0f), 0x06 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x17), 0xd4 },
	{ CCI_REG8(0x1c), 0x10 },
	{ CCI_REG8(0x1d), 0x13 },
	{ CCI_REG8(0x20), 0x0b },
	{ CCI_REG8(0x21), 0x6d },
	{ CCI_REG8(0x22), 0x0c },
	{ CCI_REG8(0x25), 0xc1 },
	{ CCI_REG8(0x26), 0x0e },
	{ CCI_REG8(0x27), 0x22 },
	{ CCI_REG8(0x29), 0x5f },
	{ CCI_REG8(0x2b), 0x88 },
	{ CCI_REG8(0x2f), 0x12 },
	{ CCI_REG8(0x38), 0x86 },
	{ CCI_REG8(0x3d), 0x00 },
	{ CCI_REG8(0xcd), 0xa3 },
	{ CCI_REG8(0xce), 0x57 },
	{ CCI_REG8(0xd0), 0x09 },
	{ CCI_REG8(0xd1), 0xca },
	{ CCI_REG8(0xd2), 0x34 },
	{ CCI_REG8(0xd3), 0xbb },
	{ CCI_REG8(0xd8), 0x60 },
	{ CCI_REG8(0xe0), 0x08 },
	{ CCI_REG8(0xe1), 0x1f },
	{ CCI_REG8(0xe4), 0xf8 },
	{ CCI_REG8(0xe5), 0x0c },
	{ CCI_REG8(0xe6), 0x10 },
	{ CCI_REG8(0xe7), 0xcc },
	{ CCI_REG8(0xe8), 0x02 },
	{ CCI_REG8(0xe9), 0x01 },
	{ CCI_REG8(0xea), 0x02 },
	{ CCI_REG8(0xeb), 0x01 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x92), 0x04 },
	{ CCI_REG8(0x94), 0x04 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	{ CCI_REG8(0x18), 0x02 },
	{ CCI_REG8(0x1a), 0x18 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x3f), 0x40 },
	{ CCI_REG8(0x40), 0x26 },
	{ CCI_REG8(0x41), 0x00 },
	{ CCI_REG8(0x43), 0x03 },
	{ CCI_REG8(0x4a), 0x00 },
	{ CCI_REG8(0x4e), 0x00 },
	{ CCI_REG8(0x4f), 0x3c },
	{ CCI_REG8(0x66), 0x00 },
	{ CCI_REG8(0x67), 0x03 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0xb0), 0x58 },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x03 },
	{ CCI_REG8(0x02), 0x33 },
	{ CCI_REG8(0x03), 0x90 },
	{ CCI_REG8(0x04), 0x04 },
	{ CCI_REG8(0x05), 0x00 },
	{ CCI_REG8(0x06), 0x80 },
	{ CCI_REG8(0x11), 0x2b },
	{ CCI_REG8(0x12), 0xd0 },
	{ CCI_REG8(0x13), 0x07 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x08 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x13 },
	{ CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x25), 0x13 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x08 },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x00 },
};


struct gc2375h {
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

static inline struct gc2375h *to_gc2375h(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2375h, sd);
}

static int gc2375h_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2375h *sensor =
		container_of(ctrl->handler, struct gc2375h, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = GC2375H_HEIGHT + ctrl->val - GC2375H_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, max,
					 sensor->exposure->step, max);
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC2375H_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, GC2375H_REG_ANALOG_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC2375H_REG_VTS,
			  GC2375H_HEIGHT + ctrl->val, &ret);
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

static const struct v4l2_ctrl_ops gc2375h_ctrl_ops = {
	.s_ctrl = gc2375h_set_ctrl,
};

static int gc2375h_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct gc2375h *sensor = to_gc2375h(sd);
	int ret;

	dev_err(sensor->dev, "GC2375HDBG enable_streams pad=%u mask=0x%llx\n",
		pad, streams_mask);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0) {
		dev_err(sensor->dev, "GC2375HDBG pm_runtime failed %d\n", ret);
		return ret;
	}


	ret = cci_multi_reg_write(sensor->regmap, gc2375h_init,
				  ARRAY_SIZE(gc2375h_init), NULL);
	if (ret) {
		dev_err(sensor->dev, "GC2375HDBG init write failed %d\n", ret);
		goto err;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret) {
		dev_err(sensor->dev, "GC2375HDBG ctrl setup failed %d\n", ret);
		goto err;
	}

	cci_write(sensor->regmap, GC2375H_REG_PAGE, GC2375H_PAGE_3, &ret);
	cci_write(sensor->regmap, GC2375H_REG_MODE_SELECT,
		  GC2375H_MODE_STREAMING, &ret);
	ret = cci_write(sensor->regmap, GC2375H_REG_PAGE, GC2375H_PAGE_0, &ret);
	if (ret) {
		dev_err(sensor->dev, "GC2375HDBG stream-on write failed %d\n",
			ret);
		goto err;
	}

	dev_err(sensor->dev, "GC2375HDBG streaming\n");
	return 0;

err:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc2375h_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct gc2375h *sensor = to_gc2375h(sd);

	cci_write(sensor->regmap, GC2375H_REG_PAGE, GC2375H_PAGE_3, NULL);
	cci_write(sensor->regmap, GC2375H_REG_MODE_SELECT,
		  GC2375H_MODE_STANDBY, NULL);
	cci_write(sensor->regmap, GC2375H_REG_PAGE, GC2375H_PAGE_0, NULL);
	pm_runtime_put(sensor->dev);

	return 0;
}

static int gc2375h_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format;

	/* Single fixed mode: the part's own power-on geometry. */
	fmt->format.width = GC2375H_WIDTH;
	fmt->format.height = GC2375H_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	*format = fmt->format;

	return 0;
}

static int gc2375h_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int gc2375h_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = GC2375H_WIDTH;
	fse->min_height = fse->max_height = GC2375H_HEIGHT;
	return 0;
}

static int gc2375h_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
	};

	return gc2375h_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops gc2375h_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2375h_pad_ops = {
	.enum_mbus_code = gc2375h_enum_mbus_code,
	.enum_frame_size = gc2375h_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2375h_set_fmt,
	.enable_streams = gc2375h_enable_streams,
	.disable_streams = gc2375h_disable_streams,
};

static const struct v4l2_subdev_ops gc2375h_subdev_ops = {
	.video = &gc2375h_video_ops,
	.pad = &gc2375h_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2375h_internal_ops = {
	.init_state = gc2375h_init_state,
};

static int gc2375h_skip_id_check;
module_param_named(skip_id_check, gc2375h_skip_id_check, int, 0644);

static int gc2375h_identify(struct gc2375h *sensor)
{
	u64 id = 0;
	int ret = 0;

	cci_read(sensor->regmap, GC2375H_REG_CHIP_ID, &id, &ret);
	if (ret) {
		/*
		 * LOCAL DEBUG: binding anyway keeps MCLK3 running, which is
		 * the only way to find out whether this part is on the bus at
		 * all -- it cannot answer without its clock, and nothing
		 * drives that clock until a driver binds.
		 */
		if (gc2375h_skip_id_check) {
			dev_err(sensor->dev,
				"LOCAL DEBUG: id read failed (%d), holding the clock up\n",
				ret);
			return 0;
		}
		return dev_err_probe(sensor->dev, ret, "cannot read chip id\n");
	}

	if (id != GC2375H_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "wrong chip id 0x%04llx, expected 0x%04x\n",
				     id, GC2375H_CHIP_ID);

	return 0;
}

static int gc2375h_init_ctrls(struct gc2375h *sensor)
{
	struct v4l2_ctrl_handler *h = &sensor->ctrls;
	struct v4l2_ctrl *hblank;
	s64 pixel_rate, exp_max;
	int ret;

	ret = v4l2_ctrl_handler_init(h, 6);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(h, &gc2375h_ctrl_ops,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(gc2375h_link_freq_menu) - 1, 0,
			gc2375h_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/*
	 * 4 lanes, 10 bits per pixel, DDR. Cast first: at 350 MHz the product
	 * is 2.8e9, which overflows a 32-bit int and wraps negative -- camss
	 * then reads the control back sign-extended into a u64, computes an
	 * enormous VFE clock requirement, and refuses to power up the pipeline
	 * with "Pixel clock is too high for VFE".
	 */
	pixel_rate = div_s64((s64)GC2375H_LINK_FREQ * 2 * 1, 10);
	sensor->pixel_rate = v4l2_ctrl_new_std(h, &gc2375h_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, pixel_rate,
					       pixel_rate, 1, pixel_rate);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(h, &gc2375h_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC2375H_VTS_DEF - GC2375H_HEIGHT,
					   GC2375H_VTS_MAX - GC2375H_HEIGHT, 1,
					   GC2375H_VTS_DEF - GC2375H_HEIGHT);

	hblank = v4l2_ctrl_new_std(h, &gc2375h_ctrl_ops, V4L2_CID_HBLANK,
				   GC2375H_HTS - GC2375H_WIDTH,
				   GC2375H_HTS - GC2375H_WIDTH, 1,
				   GC2375H_HTS - GC2375H_WIDTH);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exp_max = GC2375H_VTS_DEF - GC2375H_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(h, &gc2375h_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC2375H_EXPOSURE_MIN, exp_max, 1,
					     GC2375H_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(h, &gc2375h_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC2375H_ANA_GAIN_MIN, GC2375H_ANA_GAIN_MAX, 1,
			  GC2375H_ANA_GAIN_DEFAULT);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return dev_err_probe(sensor->dev, ret,
				     "failed to add controls\n");
	}

	sensor->sd.ctrl_handler = h;
	return 0;
}

static int gc2375h_probe(struct i2c_client *client)
{
	struct gc2375h *sensor;
	unsigned long freq;
	int ret;

	sensor = devm_kzalloc(&client->dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = &client->dev;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI regmap\n");

	sensor->clk = devm_v4l2_sensor_clk_get(sensor->dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->clk),
				     "failed to get clock\n");

	freq = clk_get_rate(sensor->clk);
	if (freq != GC2375H_XVCLK_FREQ)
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

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc2375h_subdev_ops);
	sensor->sd.internal_ops = &gc2375h_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = gc2375h_identify(sensor);
	if (ret)
		goto err_clk;

	ret = gc2375h_init_ctrls(sensor);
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

static void gc2375h_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2375h *sensor = to_gc2375h(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	pm_runtime_disable(sensor->dev);
	clk_disable_unprepare(sensor->clk);
}

static const struct of_device_id gc2375h_of_match[] = {
	{ .compatible = "galaxycore,gc2375h" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc2375h_of_match);

static struct i2c_driver gc2375h_i2c_driver = {
	.driver = {
		.name = "gc2375h",
		.of_match_table = gc2375h_of_match,
	},
	.probe = gc2375h_probe,
	.remove = gc2375h_remove,
};
module_i2c_driver(gc2375h_i2c_driver);

MODULE_DESCRIPTION("Galaxycore GC2375H sensor driver");
MODULE_LICENSE("GPL");
