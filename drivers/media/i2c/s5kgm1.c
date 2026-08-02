// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5KGM1SP CMOS image sensor driver
 *
 * This is the 48 Mpixel main camera on the Xiaomi Redmi Note 8 (ginkgo). It
 * outputs 4000x3000 in Tetracell binning -- the full 8000x6000 is a software
 * remosaic and not something the sensor emits.
 *
 * Both register sequences come from the vendor camera HAL's per-sensor
 * library, which carries them as static tables. The initialisation is largely
 * a firmware upload: a page is selected through 0x6028/0x602a and the payload
 * streamed through 0x6f12, which is why it is long.
 *
 * Register values in those tables are 16 bit, and are written as such. The
 * mode-select and software-reset registers are 8 bit and are handled
 * separately.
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

#define S5KGM1_XVCLK_FREQ		24000000

#define S5KGM1_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KGM1_CHIP_ID			0x08d1

#define S5KGM1_REG_SOFTWARE_RESET	CCI_REG8(0x0103)
#define S5KGM1_SOFTWARE_RESET		0x01

#define S5KGM1_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5KGM1_MODE_STANDBY		0x00
#define S5KGM1_MODE_STREAMING		0x01

#define S5KGM1_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KGM1_EXPOSURE_MIN		4
#define S5KGM1_EXPOSURE_MARGIN		4
#define S5KGM1_EXPOSURE_DEFAULT		0x04f0

#define S5KGM1_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5KGM1_ANA_GAIN_MIN		32
#define S5KGM1_ANA_GAIN_MAX		512
#define S5KGM1_ANA_GAIN_DEFAULT		32

#define S5KGM1_REG_VTS			CCI_REG16(0x0340)

/*
 * From the vendor's 4000x3000 mode table:
 *   0x0136 = 0x1800   24.0 MHz external clock
 *   0x0114 = 0x0301   four data lanes
 *   0x034c = 0x0fa0   4000 wide     0x034e = 0x0bb8   3000 high
 *   0x0342 = 0x13a0   line length   0x0340 = 0x0c7a   frame length
 * and its output PLL, 24 MHz / 3 * 144 = 1152 MHz bit clock per lane, so a
 * 576 MHz link frequency.
 */
#define S5KGM1_WIDTH			4000
#define S5KGM1_HEIGHT			3000
#define S5KGM1_HTS			5024
#define S5KGM1_VTS_DEF			3194
#define S5KGM1_VTS_MAX			0xfffe
#define S5KGM1_LINK_FREQ		576000000

static const s64 s5kgm1_link_freq_menu[] = {
	S5KGM1_LINK_FREQ,
};

/*
 * Global initialisation, from the vendor HAL blob. These are the analog,
 * timing and stability registers; the part's reset defaults already describe
 * the output mode, so there is no separate resolution table to apply.
 */
static const struct cci_reg_sequence s5kgm1_init[] = {
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0a02), 0x0074 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3f5c },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0549 },
	{ CCI_REG16(0x6f12), 0x0448 },
	{ CCI_REG16(0x6f12), 0x054a },
	{ CCI_REG16(0x6f12), 0xc1f8 },
	{ CCI_REG16(0x6f12), 0x5005 },
	{ CCI_REG16(0x6f12), 0x101a },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x5405 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcfb9 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4470 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2e30 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x6e00 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xff5f },
	{ CCI_REG16(0x6f12), 0xf848 },
	{ CCI_REG16(0x6f12), 0x8b46 },
	{ CCI_REG16(0x6f12), 0x1746 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x9a46 },
	{ CCI_REG16(0x6f12), 0x4fea },
	{ CCI_REG16(0x6f12), 0x1049 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x8046 },
	{ CCI_REG16(0x6f12), 0x0146 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x02fa },
	{ CCI_REG16(0x6f12), 0xf24d },
	{ CCI_REG16(0x6f12), 0x95f8 },
	{ CCI_REG16(0x6f12), 0x6d00 },
	{ CCI_REG16(0x6f12), 0x0228 },
	{ CCI_REG16(0x6f12), 0x35d0 },
	{ CCI_REG16(0x6f12), 0x0224 },
	{ CCI_REG16(0x6f12), 0xf04e },
	{ CCI_REG16(0x6f12), 0x5346 },
	{ CCI_REG16(0x6f12), 0xb6f8 },
	{ CCI_REG16(0x6f12), 0xb802 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf4f0 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0xb802 },
	{ CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0x1411 },
	{ CCI_REG16(0x6f12), 0x06f5 },
	{ CCI_REG16(0x6f12), 0x2e76 },
	{ CCI_REG16(0x6f12), 0x6143 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x1411 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x8c11 },
	{ CCI_REG16(0x6f12), 0x411a },
	{ CCI_REG16(0x6f12), 0x89b2 },
	{ CCI_REG16(0x6f12), 0x25f8 },
	{ CCI_REG16(0x6f12), 0x981b },
	{ CCI_REG16(0x6f12), 0x35f8 },
	{ CCI_REG16(0x6f12), 0x142c },
	{ CCI_REG16(0x6f12), 0x6243 },
	{ CCI_REG16(0x6f12), 0x521e },
	{ CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x0210 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0xf210 },
	{ CCI_REG16(0x6f12), 0x07fb },
	{ CCI_REG16(0x6f12), 0x04f2 },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0xf800 },
	{ CCI_REG16(0x6f12), 0x5946 },
	{ CCI_REG16(0x6f12), 0x0098 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xdbf9 },
	{ CCI_REG16(0x6f12), 0x3088 },
	{ CCI_REG16(0x6f12), 0x4146 },
	{ CCI_REG16(0x6f12), 0x6043 },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0xe86f },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf4f0 },
	{ CCI_REG16(0x6f12), 0xe867 },
	{ CCI_REG16(0x6f12), 0x04b0 },
	{ CCI_REG16(0x6f12), 0x4846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf05f },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc7b9 },
	{ CCI_REG16(0x6f12), 0x0124 },
	{ CCI_REG16(0x6f12), 0xc8e7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x8046 },
	{ CCI_REG16(0x6f12), 0xd148 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4168 },
	{ CCI_REG16(0x6f12), 0x0d0c },
	{ CCI_REG16(0x6f12), 0x8eb2 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb9f9 },
	{ CCI_REG16(0x6f12), 0xd04c },
	{ CCI_REG16(0x6f12), 0xce4f },
	{ CCI_REG16(0x6f12), 0x2078 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x8b12 },
	{ CCI_REG16(0x6f12), 0x10fb },
	{ CCI_REG16(0x6f12), 0x01f0 },
	{ CCI_REG16(0x6f12), 0x2070 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb8f9 },
	{ CCI_REG16(0x6f12), 0x2078 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x8b12 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0x2070 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa1b9 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xff47 },
	{ CCI_REG16(0x6f12), 0x8146 },
	{ CCI_REG16(0x6f12), 0xbf48 },
	{ CCI_REG16(0x6f12), 0x1746 },
	{ CCI_REG16(0x6f12), 0x8846 },
	{ CCI_REG16(0x6f12), 0x8068 },
	{ CCI_REG16(0x6f12), 0x1c46 },
	{ CCI_REG16(0x6f12), 0x85b2 },
	{ CCI_REG16(0x6f12), 0x060c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x92f9 },
	{ CCI_REG16(0x6f12), 0x2346 },
	{ CCI_REG16(0x6f12), 0x3a46 },
	{ CCI_REG16(0x6f12), 0x4146 },
	{ CCI_REG16(0x6f12), 0x4846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9bf9 },
	{ CCI_REG16(0x6f12), 0xba4a },
	{ CCI_REG16(0x6f12), 0x9088 },
	{ CCI_REG16(0x6f12), 0xf0b3 },
	{ CCI_REG16(0x6f12), 0xb748 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xba10 },
	{ CCI_REG16(0x6f12), 0xd1b3 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0x2801 },
	{ CCI_REG16(0x6f12), 0x1168 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x00d3 },
	{ CCI_REG16(0x6f12), 0x0846 },
	{ CCI_REG16(0x6f12), 0x010a },
	{ CCI_REG16(0x6f12), 0xb1fa },
	{ CCI_REG16(0x6f12), 0x81f0 },
	{ CCI_REG16(0x6f12), 0xc0f1 },
	{ CCI_REG16(0x6f12), 0x1700 },
	{ CCI_REG16(0x6f12), 0xc140 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xc9b2 },
	{ CCI_REG16(0x6f12), 0x0389 },
	{ CCI_REG16(0x6f12), 0xc288 },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4b43 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0x0092 },
	{ CCI_REG16(0x6f12), 0x438a },
	{ CCI_REG16(0x6f12), 0x028a },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4b43 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0x0192 },
	{ CCI_REG16(0x6f12), 0x838b },
	{ CCI_REG16(0x6f12), 0x428b },
	{ CCI_REG16(0x6f12), 0x9b1a },
	{ CCI_REG16(0x6f12), 0x4b43 },
	{ CCI_REG16(0x6f12), 0x8033 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x2322 },
	{ CCI_REG16(0x6f12), 0x0292 },
	{ CCI_REG16(0x6f12), 0xc28c },
	{ CCI_REG16(0x6f12), 0x808c },
	{ CCI_REG16(0x6f12), 0x121a },
	{ CCI_REG16(0x6f12), 0x4a43 },
	{ CCI_REG16(0x6f12), 0x8032 },
	{ CCI_REG16(0x6f12), 0x00eb },
	{ CCI_REG16(0x6f12), 0x2220 },
	{ CCI_REG16(0x6f12), 0x0390 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x6846 },
	{ CCI_REG16(0x6f12), 0x54f8 },
	{ CCI_REG16(0x6f12), 0x2210 },
	{ CCI_REG16(0x6f12), 0x50f8 },
	{ CCI_REG16(0x6f12), 0x2230 },
	{ CCI_REG16(0x6f12), 0x5943 },
	{ CCI_REG16(0x6f12), 0x090b },
	{ CCI_REG16(0x6f12), 0x44f8 },
	{ CCI_REG16(0x6f12), 0x2210 },
	{ CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x01e0 },
	{ CCI_REG16(0x6f12), 0x042a },
	{ CCI_REG16(0x6f12), 0xf2d3 },
	{ CCI_REG16(0x6f12), 0x04b0 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf047 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x3fb9 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x954c },
	{ CCI_REG16(0x6f12), 0x9349 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6970 },
	{ CCI_REG16(0x6f12), 0x8988 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x8120 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xc1b1 },
	{ CCI_REG16(0x6f12), 0x2146 },
	{ CCI_REG16(0x6f12), 0xd1f8 },
	{ CCI_REG16(0x6f12), 0x9410 },
	{ CCI_REG16(0x6f12), 0x72b1 },
	{ CCI_REG16(0x6f12), 0x8fb1 },
	{ CCI_REG16(0x6f12), 0x0846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x3ff9 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0xe06f },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x3bf9 },
	{ CCI_REG16(0x6f12), 0x8542 },
	{ CCI_REG16(0x6f12), 0x02d2 },
	{ CCI_REG16(0x6f12), 0xd4f8 },
	{ CCI_REG16(0x6f12), 0x9400 },
	{ CCI_REG16(0x6f12), 0x26e0 },
	{ CCI_REG16(0x6f12), 0xe06f },
	{ CCI_REG16(0x6f12), 0x24e0 },
	{ CCI_REG16(0x6f12), 0x002f },
	{ CCI_REG16(0x6f12), 0xfbd1 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x6f12), 0x24d0 },
	{ CCI_REG16(0x6f12), 0x0846 },
	{ CCI_REG16(0x6f12), 0x1ee0 },
	{ CCI_REG16(0x6f12), 0x8149 },
	{ CCI_REG16(0x6f12), 0x0d8e },
	{ CCI_REG16(0x6f12), 0x496b },
	{ CCI_REG16(0x6f12), 0x4b42 },
	{ CCI_REG16(0x6f12), 0x77b1 },
	{ CCI_REG16(0x6f12), 0x8148 },
	{ CCI_REG16(0x6f12), 0x806f },
	{ CCI_REG16(0x6f12), 0x10e0 },
	{ CCI_REG16(0x6f12), 0x4242 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0246 },
	{ CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0x0fdb },
	{ CCI_REG16(0x6f12), 0x8a42 },
	{ CCI_REG16(0x6f12), 0x0fdd },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1fb9 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x6f12), 0x0cd0 },
	{ CCI_REG16(0x6f12), 0x7848 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0x8c00 },
	{ CCI_REG16(0x6f12), 0x25b1 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0xedda },
	{ CCI_REG16(0x6f12), 0xeae7 },
	{ CCI_REG16(0x6f12), 0x1946 },
	{ CCI_REG16(0x6f12), 0xede7 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x17f9 },
	{ CCI_REG16(0x6f12), 0xe060 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf35f },
	{ CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0xb0a1 },
	{ CCI_REG16(0x6f12), 0x0c46 },
	{ CCI_REG16(0x6f12), 0xbaf8 },
	{ CCI_REG16(0x6f12), 0xbe04 },
	{ CCI_REG16(0x6f12), 0x08b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0ef9 },
	{ CCI_REG16(0x6f12), 0x6c4e },
	{ CCI_REG16(0x6f12), 0x3088 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x06d1 },
	{ CCI_REG16(0x6f12), 0x002c },
	{ CCI_REG16(0x6f12), 0x04d1 },
	{ CCI_REG16(0x6f12), 0x684d },
	{ CCI_REG16(0x6f12), 0x2889 },
	{ CCI_REG16(0x6f12), 0x18b1 },
	{ CCI_REG16(0x6f12), 0x401e },
	{ CCI_REG16(0x6f12), 0x2881 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xfc9f },
	{ CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0x9891 },
	{ CCI_REG16(0x6f12), 0xd9f8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xd602 },
	{ CCI_REG16(0x6f12), 0x38b1 },
	{ CCI_REG16(0x6f12), 0x3089 },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x3081 },
	{ CCI_REG16(0x6f12), 0xff28 },
	{ CCI_REG16(0x6f12), 0x01d9 },
	{ CCI_REG16(0x6f12), 0xe889 },
	{ CCI_REG16(0x6f12), 0x3081 },
	{ CCI_REG16(0x6f12), 0x6048 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x6f12), 0xc6f8 },
	{ CCI_REG16(0x6f12), 0x0c80 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x5eb0 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0xff31 },
	{ CCI_REG16(0x6f12), 0x0b20 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xebf8 },
	{ CCI_REG16(0x6f12), 0xd9f8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0027 },
	{ CCI_REG16(0x6f12), 0x3c46 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xd412 },
	{ CCI_REG16(0x6f12), 0x21b1 },
	{ CCI_REG16(0x6f12), 0x0098 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xd602 },
	{ CCI_REG16(0x6f12), 0x40b1 },
	{ CCI_REG16(0x6f12), 0x3089 },
	{ CCI_REG16(0x6f12), 0xe989 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x04d3 },
	{ CCI_REG16(0x6f12), 0x0098 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x6eff },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x0124 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0xd9f8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xd602 },
	{ CCI_REG16(0x6f12), 0x08b9 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x0280 },
	{ CCI_REG16(0x6f12), 0xc7b3 },
	{ CCI_REG16(0x6f12), 0x4746 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcdf8 },
	{ CCI_REG16(0x6f12), 0xf068 },
	{ CCI_REG16(0x6f12), 0x3061 },
	{ CCI_REG16(0x6f12), 0x688d },
	{ CCI_REG16(0x6f12), 0x50b3 },
	{ CCI_REG16(0x6f12), 0xa88d },
	{ CCI_REG16(0x6f12), 0x50bb },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcaf8 },
	{ CCI_REG16(0x6f12), 0xa889 },
	{ CCI_REG16(0x6f12), 0x20b3 },
	{ CCI_REG16(0x6f12), 0x1cb3 },
	{ CCI_REG16(0x6f12), 0x706b },
	{ CCI_REG16(0x6f12), 0xaa88 },
	{ CCI_REG16(0x6f12), 0xdaf8 },
	{ CCI_REG16(0x6f12), 0x0815 },
	{ CCI_REG16(0x6f12), 0xcab1 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x0cdb },
	{ CCI_REG16(0x6f12), 0x90fb },
	{ CCI_REG16(0x6f12), 0xf1f3 },
	{ CCI_REG16(0x6f12), 0x90fb },
	{ CCI_REG16(0x6f12), 0xf1f2 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x1303 },
	{ CCI_REG16(0x6f12), 0xb3eb },
	{ CCI_REG16(0x6f12), 0x610f },
	{ CCI_REG16(0x6f12), 0x00dd },
	{ CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x6f12), 0x91fb },
	{ CCI_REG16(0x6f12), 0xf0f3 },
	{ CCI_REG16(0x6f12), 0x91fb },
	{ CCI_REG16(0x6f12), 0xf0f2 },
	{ CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x1313 },
	{ CCI_REG16(0x6f12), 0xb3eb },
	{ CCI_REG16(0x6f12), 0x600f },
	{ CCI_REG16(0x6f12), 0x00dd },
	{ CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x5043 },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0xf168 },
	{ CCI_REG16(0x6f12), 0x01eb },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xf060 },
	{ CCI_REG16(0x6f12), 0xa88d },
	{ CCI_REG16(0x6f12), 0x10b1 },
	{ CCI_REG16(0x6f12), 0xf089 },
	{ CCI_REG16(0x6f12), 0x3087 },
	{ CCI_REG16(0x6f12), 0xaf85 },
	{ CCI_REG16(0x6f12), 0x5846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xfc5f },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9eb8 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x2349 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xc1f8 },
	{ CCI_REG16(0x6f12), 0x3005 },
	{ CCI_REG16(0x6f12), 0x1e48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc168 },
	{ CCI_REG16(0x6f12), 0x0d0c },
	{ CCI_REG16(0x6f12), 0x8eb2 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x53f8 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x49b8 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x9731 },
	{ CCI_REG16(0x6f12), 0x1c48 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x88f8 },
	{ CCI_REG16(0x6f12), 0x114c },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x0d31 },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x1948 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xd121 },
	{ CCI_REG16(0x6f12), 0x6060 },
	{ CCI_REG16(0x6f12), 0x1648 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x79f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x1d21 },
	{ CCI_REG16(0x6f12), 0xa060 },
	{ CCI_REG16(0x6f12), 0x1448 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x72f8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x9511 },
	{ CCI_REG16(0x6f12), 0x1248 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6cf8 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7b01 },
	{ CCI_REG16(0x6f12), 0x1048 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x66f8 },
	{ CCI_REG16(0x6f12), 0xe060 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4460 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2c30 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2e30 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2580 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x6000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2ba0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x3600 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0890 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x7000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x24a7 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x1af3 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x09bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x576b },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x57ed },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xbf8d },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0x293c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0xa74c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x41f6 },
	{ CCI_REG16(0x6f12), 0xf32c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0xbd1c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0x532c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f2 },
	{ CCI_REG16(0x6f12), 0x377c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f2 },
	{ CCI_REG16(0x6f12), 0xd56c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f2 },
	{ CCI_REG16(0x6f12), 0xc91c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0xab2c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x44f6 },
	{ CCI_REG16(0x6f12), 0x897c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f2 },
	{ CCI_REG16(0x6f12), 0xa56c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f2 },
	{ CCI_REG16(0x6f12), 0xef6c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x6d7c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf6 },
	{ CCI_REG16(0x6f12), 0x8d7c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0xab4c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x08d1 },
	{ CCI_REG16(0x6f12), 0x008b },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0067 },
};

/*
 * Mode configuration: 3264x2448, 10-bit, four lanes, 700 Mbps per lane. Taken
 * from the vendor HAL blob, which carries two of these -- this one and a 2x2
 * binned 1632x1224 -- as ordinary static tables once the search is aligned to
 * their 4-byte offset rather than to the start of .data.
 */
static const struct cci_reg_sequence s5kgm1_mode_4000x3000[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x0fa7 },
	{ CCI_REG16(0x034a), 0x0bbf },
	{ CCI_REG16(0x034c), 0x0fa0 },
	{ CCI_REG16(0x034e), 0x0bb8 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0340), 0x0c7a },
	{ CCI_REG16(0x0342), 0x13a0 },
	{ CCI_REG16(0x0900), 0x0111 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x00f1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0008 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x0090 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 },
	{ CCI_REG16(0x6f12), 0x0078 },
	{ CCI_REG16(0x602a), 0x0e4e },
	{ CCI_REG16(0x6f12), 0x007a },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0118), 0x0004 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2126 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1168 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x2db6 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1668 },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x602a), 0x166a },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x602a), 0x118a },
	{ CCI_REG16(0x6f12), 0x0802 },
	{ CCI_REG16(0x602a), 0x151e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x217e },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1520 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x2522 },
	{ CCI_REG16(0x6f12), 0x0804 },
	{ CCI_REG16(0x602a), 0x2524 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x602a), 0x2568 },
	{ CCI_REG16(0x6f12), 0x5500 },
	{ CCI_REG16(0x602a), 0x2588 },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x258c },
	{ CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x25a6 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x252c },
	{ CCI_REG16(0x6f12), 0x0601 },
	{ CCI_REG16(0x602a), 0x252e },
	{ CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x25a8 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25ac },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x25b0 },
	{ CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25b4 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x15a4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15a6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15a8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15aa },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15ac },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ae },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15b0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15b2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15b4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15b6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15b8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15ba },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15bc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15be },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15c0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15c2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x15c4 },
	{ CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15c6 },
	{ CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15c8 },
	{ CCI_REG16(0x6f12), 0x0649 },
	{ CCI_REG16(0x602a), 0x15ca },
	{ CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15cc },
	{ CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ce },
	{ CCI_REG16(0x6f12), 0x0555 },
	{ CCI_REG16(0x602a), 0x15d0 },
	{ CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15d2 },
	{ CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15d4 },
	{ CCI_REG16(0x6f12), 0x0161 },
	{ CCI_REG16(0x602a), 0x15d6 },
	{ CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15d8 },
	{ CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15da },
	{ CCI_REG16(0x6f12), 0x026d },
	{ CCI_REG16(0x602a), 0x15dc },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15de },
	{ CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x0679 },
	{ CCI_REG16(0x602a), 0x15e2 },
	{ CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1a50 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1a54 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0114), 0x0301 },
};

struct s5kgm1 {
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

static inline struct s5kgm1 *to_s5kgm1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kgm1, sd);
}

static int s5kgm1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgm1 *sensor =
		container_of(ctrl->handler, struct s5kgm1, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = S5KGM1_HEIGHT + ctrl->val - S5KGM1_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, max,
					 sensor->exposure->step, max);
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5KGM1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5KGM1_REG_ANALOG_GAIN, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, S5KGM1_REG_VTS,
			  S5KGM1_HEIGHT + ctrl->val, &ret);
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

static const struct v4l2_ctrl_ops s5kgm1_ctrl_ops = {
	.s_ctrl = s5kgm1_set_ctrl,
};

static int s5kgm1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5kgm1 *sensor = to_s5kgm1(sd);
	int ret;

	dev_err(sensor->dev, "S5KGM1DBG enable_streams pad=%u mask=0x%llx\n",
		pad, streams_mask);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0) {
		dev_err(sensor->dev, "S5KGM1DBG pm_runtime failed %d\n", ret);
		return ret;
	}

	/*
	 * Software reset before initialising. This is the standard SMIA
	 * sequence and the vendor library does it from code rather than from
	 * one of its register tables, so it is absent from the blob's static
	 * data -- without it the part accepts every write and still does not
	 * produce frames.
	 */
	ret = cci_write(sensor->regmap, S5KGM1_REG_SOFTWARE_RESET,
			S5KGM1_SOFTWARE_RESET, NULL);
	if (ret) {
		dev_err(sensor->dev, "S5KGM1DBG soft reset failed %d\n", ret);
		goto err;
	}
	fsleep(10000);

	ret = cci_multi_reg_write(sensor->regmap, s5kgm1_init,
				  ARRAY_SIZE(s5kgm1_init), NULL);
	if (ret) {
		dev_err(sensor->dev, "S5KGM1DBG init write failed %d\n", ret);
		goto err;
	}

	ret = cci_multi_reg_write(sensor->regmap, s5kgm1_mode_4000x3000,
				  ARRAY_SIZE(s5kgm1_mode_4000x3000), NULL);
	if (ret) {
		dev_err(sensor->dev, "S5KGM1DBG mode write failed %d\n", ret);
		goto err;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret) {
		dev_err(sensor->dev, "S5KGM1DBG ctrl setup failed %d\n", ret);
		goto err;
	}

	ret = cci_write(sensor->regmap, S5KGM1_REG_MODE_SELECT,
			S5KGM1_MODE_STREAMING, NULL);
	if (ret) {
		dev_err(sensor->dev, "S5KGM1DBG stream-on write failed %d\n",
			ret);
		goto err;
	}

	dev_err(sensor->dev, "S5KGM1DBG streaming\n");
	return 0;

err:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int s5kgm1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5kgm1 *sensor = to_s5kgm1(sd);

	cci_write(sensor->regmap, S5KGM1_REG_MODE_SELECT,
		  S5KGM1_MODE_STANDBY, NULL);
	pm_runtime_put(sensor->dev);

	return 0;
}

static int s5kgm1_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format;

	/* Single fixed mode: the part's own power-on geometry. */
	fmt->format.width = S5KGM1_WIDTH;
	fmt->format.height = S5KGM1_HEIGHT;
	fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	*format = fmt->format;

	return 0;
}

static int s5kgm1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5kgm1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = S5KGM1_WIDTH;
	fse->min_height = fse->max_height = S5KGM1_HEIGHT;
	return 0;
}

static int s5kgm1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
	};

	return s5kgm1_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5kgm1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kgm1_pad_ops = {
	.enum_mbus_code = s5kgm1_enum_mbus_code,
	.enum_frame_size = s5kgm1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kgm1_set_fmt,
	.enable_streams = s5kgm1_enable_streams,
	.disable_streams = s5kgm1_disable_streams,
};

static const struct v4l2_subdev_ops s5kgm1_subdev_ops = {
	.video = &s5kgm1_video_ops,
	.pad = &s5kgm1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kgm1_internal_ops = {
	.init_state = s5kgm1_init_state,
};

static int s5kgm1_identify(struct s5kgm1 *sensor)
{
	u64 id = 0;
	int ret = 0;

	cci_read(sensor->regmap, S5KGM1_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "cannot read chip id\n");

	if (id != S5KGM1_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "wrong chip id 0x%04llx, expected 0x%04x\n",
				     id, S5KGM1_CHIP_ID);

	return 0;
}

static int s5kgm1_init_ctrls(struct s5kgm1 *sensor)
{
	struct v4l2_ctrl_handler *h = &sensor->ctrls;
	struct v4l2_ctrl *hblank;
	s64 pixel_rate, exp_max;
	int ret;

	ret = v4l2_ctrl_handler_init(h, 6);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(h, &s5kgm1_ctrl_ops,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(s5kgm1_link_freq_menu) - 1, 0,
			s5kgm1_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/*
	 * 4 lanes, 10 bits per pixel, DDR. Cast first: at 576 MHz the product
	 * is 4.6e9, well past a 32-bit int, and wrapping it makes camss read
	 * the control back sign-extended into a u64 and refuse the pipeline
	 * with "Pixel clock is too high for VFE".
	 */
	pixel_rate = div_s64((s64)S5KGM1_LINK_FREQ * 2 * 4, 10);
	sensor->pixel_rate = v4l2_ctrl_new_std(h, &s5kgm1_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, pixel_rate,
					       pixel_rate, 1, pixel_rate);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(h, &s5kgm1_ctrl_ops,
					   V4L2_CID_VBLANK,
					   S5KGM1_VTS_DEF - S5KGM1_HEIGHT,
					   S5KGM1_VTS_MAX - S5KGM1_HEIGHT, 1,
					   S5KGM1_VTS_DEF - S5KGM1_HEIGHT);

	hblank = v4l2_ctrl_new_std(h, &s5kgm1_ctrl_ops, V4L2_CID_HBLANK,
				   S5KGM1_HTS - S5KGM1_WIDTH,
				   S5KGM1_HTS - S5KGM1_WIDTH, 1,
				   S5KGM1_HTS - S5KGM1_WIDTH);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exp_max = S5KGM1_VTS_DEF - S5KGM1_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(h, &s5kgm1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5KGM1_EXPOSURE_MIN, exp_max, 1,
					     S5KGM1_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(h, &s5kgm1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5KGM1_ANA_GAIN_MIN, S5KGM1_ANA_GAIN_MAX, 1,
			  S5KGM1_ANA_GAIN_DEFAULT);

	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return dev_err_probe(sensor->dev, ret,
				     "failed to add controls\n");
	}

	sensor->sd.ctrl_handler = h;
	return 0;
}

static int s5kgm1_probe(struct i2c_client *client)
{
	struct s5kgm1 *sensor;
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
	if (freq != S5KGM1_XVCLK_FREQ)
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

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5kgm1_subdev_ops);
	sensor->sd.internal_ops = &s5kgm1_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = s5kgm1_identify(sensor);
	if (ret)
		goto err_clk;

	ret = s5kgm1_init_ctrls(sensor);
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

static void s5kgm1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgm1 *sensor = to_s5kgm1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	pm_runtime_disable(sensor->dev);
	clk_disable_unprepare(sensor->clk);
}

static const struct of_device_id s5kgm1_of_match[] = {
	{ .compatible = "samsung,s5kgm1" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kgm1_of_match);

static struct i2c_driver s5kgm1_i2c_driver = {
	.driver = {
		.name = "s5kgm1",
		.of_match_table = s5kgm1_of_match,
	},
	.probe = s5kgm1_probe,
	.remove = s5kgm1_remove,
};
module_i2c_driver(s5kgm1_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KGM1SP sensor driver");
MODULE_LICENSE("GPL");
