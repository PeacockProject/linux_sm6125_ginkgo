// SPDX-License-Identifier: GPL-2.0
/*
 * Galaxycore GC02M1 2 MP CMOS image sensor driver
 *
 * One of the two small rear cameras on the Xiaomi Redmi Note 8 (ginkgo).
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

#define GC02M1_XVCLK_FREQ		24000000

#define GC02M1_REG_CHIP_ID		CCI_REG16(0x00f0)
#define GC02M1_CHIP_ID			0x02e0

#define GC02M1_REG_PAGE			CCI_REG8(0x00fe)
#define GC02M1_PAGE_0			0x00

#define GC02M1_REG_MODE_SELECT		CCI_REG8(0x003e)
#define GC02M1_MODE_STANDBY		0x00
#define GC02M1_MODE_STREAMING		0x90

#define GC02M1_REG_EXPOSURE		CCI_REG16(0x0003)
#define GC02M1_EXPOSURE_MIN		4
#define GC02M1_EXPOSURE_MARGIN		4
/*
 * Must stay below GC02M1_VTS_DEF - GC02M1_EXPOSURE_MARGIN, or
 * v4l2_ctrl_new_std() rejects the control with -ERANGE and probe fails with
 * nothing but that errno to show for it.
 */
#define GC02M1_EXPOSURE_DEFAULT		0x0258

#define GC02M1_REG_ANALOG_GAIN		CCI_REG8(0x00b6)
/* Analog gain here is a small index in an 8-bit register, not a 32-based ratio */
#define GC02M1_ANA_GAIN_MIN		0
#define GC02M1_ANA_GAIN_MAX		16
#define GC02M1_ANA_GAIN_DEFAULT		0

#define GC02M1_REG_VTS			CCI_REG16(0x0041)

/*
 * From the vendor table: the output window is 0x0095/0x0096 = 0x04b0 high and
 * 0x0097/0x0098 = 0x0640 wide, so 1600x1200 -- the part's native 2 Mpixel.
 * One MIPI data lane at 672 Mbps, so a 336 MHz link frequency.
 */
#define GC02M1_WIDTH			1600
#define GC02M1_HEIGHT			1200
#define GC02M1_HTS			2192
#define GC02M1_VTS_DEF			1220
#define GC02M1_VTS_MAX			0x3fff
#define GC02M1_LINK_FREQ		336000000

static const s64 gc02m1_link_freq_menu[] = {
	GC02M1_LINK_FREQ,
};

/*
 * Global initialisation, from the vendor HAL blob. These are the analog,
 * timing and stability registers; the part's reset defaults already describe
 * the output mode, so there is no separate resolution table to apply.
 */
static const struct cci_reg_sequence gc02m1_init[] = {
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x41 },
	{ CCI_REG8(0xf5), 0xc0 },
	{ CCI_REG8(0xf6), 0x44 },
	{ CCI_REG8(0xf8), 0x38 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfd), 0x80 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x0b },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x87), 0x09 },
	{ CCI_REG8(0xee), 0x72 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x7d },
	{ CCI_REG8(0x41), 0x04 },
	{ CCI_REG8(0x42), 0xf4 },
	{ CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x48 },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x18 },
	{ CCI_REG8(0x9d), 0x18 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xbc },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0x19), 0x04 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x56), 0x20 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x01 },
	{ CCI_REG8(0x21), 0x3c },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0xcc), 0x01 },
	{ CCI_REG8(0x1a), 0x04 },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x27), 0x30 },
	{ CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0x53), 0x90 },
	{ CCI_REG8(0xe6), 0x50 },
	{ CCI_REG8(0x39), 0x07 },
	{ CCI_REG8(0x43), 0x04 },
	{ CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x7c), 0xa0 },
	{ CCI_REG8(0xd0), 0xbe },
	{ CCI_REG8(0xd1), 0x60 },
	{ CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xd3), 0xf3 },
	{ CCI_REG8(0xde), 0x1d },
	{ CCI_REG8(0xcd), 0x05 },
	{ CCI_REG8(0xce), 0x6f },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x44 },
	{ CCI_REG8(0x87), 0x53 },
	{ CCI_REG8(0x89), 0x03 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x74 },
	{ CCI_REG8(0xb1), 0x04 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x2a },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x19 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xd0 },
	{ CCI_REG8(0xc0), 0x2f },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 },
	{ CCI_REG8(0xc0), 0x39 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x04 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x0f },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x1a },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x25 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x2c },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x32 },
	{ CCI_REG8(0xc0), 0xc0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 },
	{ CCI_REG8(0xc0), 0x38 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x60 },
	{ CCI_REG8(0xc0), 0x3c },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0xa0 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x80 },
	{ CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0x18 },
	{ CCI_REG8(0xc0), 0x5c },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x9f), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x26), 0x20 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x40), 0x22 },
	{ CCI_REG8(0x46), 0x7f },
	{ CCI_REG8(0x49), 0x0f },
	{ CCI_REG8(0x4a), 0xf0 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x14), 0x80 },
	{ CCI_REG8(0x15), 0x80 },
	{ CCI_REG8(0x16), 0x80 },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x41), 0x20 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x0c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0x48), 0x03 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x06 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x06 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x23 },
	{ CCI_REG8(0x03), 0xce },
	{ CCI_REG8(0x04), 0x48 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x10 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x20 },
	{ CCI_REG8(0x25), 0x20 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x0a },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
};


struct gc02m1 {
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

static inline struct gc02m1 *to_gc02m1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc02m1, sd);
}

static int gc02m1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02m1 *sensor =
		container_of(ctrl->handler, struct gc02m1, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = GC02M1_HEIGHT + ctrl->val - GC02M1_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, max,
					 sensor->exposure->step, max);
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC02M1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, GC02M1_REG_ANALOG_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC02M1_REG_VTS,
			  GC02M1_HEIGHT + ctrl->val, &ret);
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

static const struct v4l2_ctrl_ops gc02m1_ctrl_ops = {
	.s_ctrl = gc02m1_set_ctrl,
};

static int gc02m1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct gc02m1 *sensor = to_gc02m1(sd);
	int ret;

	dev_err(sensor->dev, "GC02M1DBG enable_streams pad=%u mask=0x%llx\n",
		pad, streams_mask);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0) {
		dev_err(sensor->dev, "GC02M1DBG pm_runtime failed %d\n", ret);
		return ret;
	}


	ret = cci_multi_reg_write(sensor->regmap, gc02m1_init,
				  ARRAY_SIZE(gc02m1_init), NULL);
	if (ret) {
		dev_err(sensor->dev, "GC02M1DBG init write failed %d\n", ret);
		goto err;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret) {
		dev_err(sensor->dev, "GC02M1DBG ctrl setup failed %d\n", ret);
		goto err;
	}

	cci_write(sensor->regmap, GC02M1_REG_PAGE, GC02M1_PAGE_0, &ret);
	ret = cci_write(sensor->regmap, GC02M1_REG_MODE_SELECT,
			GC02M1_MODE_STREAMING, NULL);
	if (ret) {
		dev_err(sensor->dev, "GC02M1DBG stream-on write failed %d\n",
			ret);
		goto err;
	}

	dev_err(sensor->dev, "GC02M1DBG streaming\n");
	return 0;

err:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc02m1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct gc02m1 *sensor = to_gc02m1(sd);

	cci_write(sensor->regmap, GC02M1_REG_PAGE, GC02M1_PAGE_0, NULL);
	cci_write(sensor->regmap, GC02M1_REG_MODE_SELECT,
		  GC02M1_MODE_STANDBY, NULL);
	pm_runtime_put(sensor->dev);

	return 0;
}

static int gc02m1_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format;

	/* Single fixed mode: the part's own power-on geometry. */
	fmt->format.width = GC02M1_WIDTH;
	fmt->format.height = GC02M1_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	*format = fmt->format;

	return 0;
}

static int gc02m1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int gc02m1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = GC02M1_WIDTH;
	fse->min_height = fse->max_height = GC02M1_HEIGHT;
	return 0;
}

static int gc02m1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
	};

	return gc02m1_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops gc02m1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc02m1_pad_ops = {
	.enum_mbus_code = gc02m1_enum_mbus_code,
	.enum_frame_size = gc02m1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02m1_set_fmt,
	.enable_streams = gc02m1_enable_streams,
	.disable_streams = gc02m1_disable_streams,
};

static const struct v4l2_subdev_ops gc02m1_subdev_ops = {
	.video = &gc02m1_video_ops,
	.pad = &gc02m1_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc02m1_internal_ops = {
	.init_state = gc02m1_init_state,
};

static int gc02m1_identify(struct gc02m1 *sensor)
{
	u64 id = 0;
	int ret = 0;

	cci_read(sensor->regmap, GC02M1_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "cannot read chip id\n");

	if (id != GC02M1_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "wrong chip id 0x%04llx, expected 0x%04x\n",
				     id, GC02M1_CHIP_ID);

	return 0;
}

static int gc02m1_init_ctrls(struct gc02m1 *sensor)
{
	struct v4l2_ctrl_handler *h = &sensor->ctrls;
	struct v4l2_ctrl *hblank;
	s64 pixel_rate, exp_max;
	int ret;

	ret = v4l2_ctrl_handler_init(h, 6);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(h, &gc02m1_ctrl_ops,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(gc02m1_link_freq_menu) - 1, 0,
			gc02m1_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/*
	 * 4 lanes, 10 bits per pixel, DDR. Cast first: at 350 MHz the product
	 * is 2.8e9, which overflows a 32-bit int and wraps negative -- camss
	 * then reads the control back sign-extended into a u64, computes an
	 * enormous VFE clock requirement, and refuses to power up the pipeline
	 * with "Pixel clock is too high for VFE".
	 */
	pixel_rate = div_s64((s64)GC02M1_LINK_FREQ * 2 * 1, 10);
	sensor->pixel_rate = v4l2_ctrl_new_std(h, &gc02m1_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, pixel_rate,
					       pixel_rate, 1, pixel_rate);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(h, &gc02m1_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC02M1_VTS_DEF - GC02M1_HEIGHT,
					   GC02M1_VTS_MAX - GC02M1_HEIGHT, 1,
					   GC02M1_VTS_DEF - GC02M1_HEIGHT);

	hblank = v4l2_ctrl_new_std(h, &gc02m1_ctrl_ops, V4L2_CID_HBLANK,
				   GC02M1_HTS - GC02M1_WIDTH,
				   GC02M1_HTS - GC02M1_WIDTH, 1,
				   GC02M1_HTS - GC02M1_WIDTH);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exp_max = GC02M1_VTS_DEF - GC02M1_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(h, &gc02m1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC02M1_EXPOSURE_MIN, exp_max, 1,
					     GC02M1_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(h, &gc02m1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC02M1_ANA_GAIN_MIN, GC02M1_ANA_GAIN_MAX, 1,
			  GC02M1_ANA_GAIN_DEFAULT);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return dev_err_probe(sensor->dev, ret,
				     "failed to add controls\n");
	}

	sensor->sd.ctrl_handler = h;
	return 0;
}

static int gc02m1_probe(struct i2c_client *client)
{
	struct gc02m1 *sensor;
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
	if (freq != GC02M1_XVCLK_FREQ)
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

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc02m1_subdev_ops);
	sensor->sd.internal_ops = &gc02m1_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = gc02m1_identify(sensor);
	if (ret)
		goto err_clk;

	ret = gc02m1_init_ctrls(sensor);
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

static void gc02m1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02m1 *sensor = to_gc02m1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	pm_runtime_disable(sensor->dev);
	clk_disable_unprepare(sensor->clk);
}

static const struct of_device_id gc02m1_of_match[] = {
	{ .compatible = "galaxycore,gc02m1" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc02m1_of_match);

static struct i2c_driver gc02m1_i2c_driver = {
	.driver = {
		.name = "gc02m1",
		.of_match_table = gc02m1_of_match,
	},
	.probe = gc02m1_probe,
	.remove = gc02m1_remove,
};
module_i2c_driver(gc02m1_i2c_driver);

MODULE_DESCRIPTION("Galaxycore GC02M1 sensor driver");
MODULE_LICENSE("GPL");
