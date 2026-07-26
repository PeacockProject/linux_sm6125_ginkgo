// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the Novatek NT36672A SPI touchscreen controller, as found on the
 * Xiaomi Redmi Note 8 (ginkgo) and other SM6125 devices.
 *
 * The NT36672A is a "host download" TDDI part: it has no flash of its own, so
 * the touch firmware must be streamed into its SRAM over SPI on every boot.
 * The register space is 24-bit and accessed via a page-select command followed
 * by a 7-bit offset read/write.
 *
 * This is a clean re-implementation of the wire protocol from the Novatek/Xiaomi
 * downstream driver; only the pieces needed for touch reporting (chip detect,
 * firmware download, and the point-report path) are implemented.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

/* SPI framing: bit7 of the offset byte selects write; 0xff is the page cmd. */
#define NVT_WRITE_MASK(a)		((a) | 0x80)
#define NVT_READ_MASK(a)		((a) & 0x7f)
#define NVT_DUMMY_BYTES			1
#define NVT_XFER_LEN			(63 * 1024)	/* SRAM write chunk */

/* SPI-reset registers */
#define NVT_ENG_RST_ADDR		0x7fff80
#define NVT_SWRST_N8_ADDR		0x03f0fe
#define NVT_SPI_RD_FAST_ADDR		0x03f310

/* NT36672A memory map */
#define NVT_EVENT_BUF_ADDR		0x21c00
#define NVT_BOOT_RDY_ADDR		0x3f10d
#define NVT_ILM_LENGTH_ADDR		0x3f118
#define NVT_DLM_LENGTH_ADDR		0x3f130
#define NVT_ILM_DES_ADDR		0x3f128
#define NVT_DLM_DES_ADDR		0x3f12c
#define NVT_G_ILM_CHECKSUM_ADDR		0x3f100
#define NVT_G_DLM_CHECKSUM_ADDR		0x3f104
#define NVT_BLD_CRC_EN_ADDR		0x3f30e

/* EVENT_BUF offsets */
#define NVT_EVENT_MAP_HOST_CMD		0x50
#define NVT_EVENT_MAP_RESET_COMPLETE	0x60
#define NVT_EVENT_MAP_FWINFO		0x78

/* firmware reset-complete states (read from EVENT_BUF + RESET_COMPLETE) */
#define NVT_RESET_STATE_INIT		0xa0
#define NVT_RESET_STATE_MAX		0xaf

/* chip-id trim ROM: 6 bytes at 0x1f600 + 0x4e */
#define NVT_CHIP_ID_ADDR		(0x1f600 + 0x4e)

/* touch report */
#define NVT_POINT_DATA_LEN		65
#define NVT_MAX_FINGERS			10
#define NVT_FINGER_ENTER		0x01
#define NVT_FINGER_MOVING		0x02

#define NVT_DEFAULT_WIDTH		1080
#define NVT_DEFAULT_HEIGHT		2340
#define NVT_MAX_PRESSURE		1000
#define NVT_MAX_MAJOR			255

#define NVT_ILM_DLM_NUM			2

struct nvt_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[3];
	const char *fw_name;
	u32 abs_x_max;
	u32 abs_y_max;
	u8 *xbuf;	/* DMA-safe tx (also holds SRAM chunks) */
	u8 *rbuf;	/* DMA-safe rx */
};

/* one firmware partition (ILM/DLM/info/overlay) */
struct nvt_fw_bin {
	u32 bin_addr;
	u32 sram_addr;
	u32 size;
	u32 crc;
};

/* --- low level SPI --------------------------------------------------------- */

/* tx-only transfer of the first @len bytes of xbuf */
static int nvt_spi_write_raw(struct nvt_ts *ts, size_t len)
{
	struct spi_transfer t = { .tx_buf = ts->xbuf, .len = len };
	struct spi_message m;

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(ts->spi, &m);
}

/* full-duplex transfer; @len is the command length, +1 dummy byte is added */
static int nvt_spi_read_raw(struct nvt_ts *ts, size_t len)
{
	struct spi_transfer t = {
		.tx_buf = ts->xbuf,
		.rx_buf = ts->rbuf,
		.len = len + NVT_DUMMY_BYTES,
	};
	struct spi_message m;

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(ts->spi, &m);
}

/* select the high bits of a 24-bit address */
static int nvt_set_page(struct nvt_ts *ts, u32 addr)
{
	ts->xbuf[0] = 0xff;			/* set-index command (bit7 already set) */
	ts->xbuf[1] = (addr >> 15) & 0xff;
	ts->xbuf[2] = (addr >> 7) & 0xff;
	return nvt_spi_write_raw(ts, 3);
}

/* write @count bytes to register @addr */
static int nvt_reg_write(struct nvt_ts *ts, u32 addr, const u8 *data, size_t count)
{
	int ret;

	ret = nvt_set_page(ts, addr);
	if (ret)
		return ret;

	ts->xbuf[0] = NVT_WRITE_MASK(addr & 0x7f);
	memcpy(ts->xbuf + 1, data, count);
	return nvt_spi_write_raw(ts, count + 1);
}

/* read @count bytes from register @addr */
static int nvt_reg_read(struct nvt_ts *ts, u32 addr, u8 *data, size_t count)
{
	static const u8 zero;
	int ret;

	/*
	 * Keep SPI fast-read disabled: when the running firmware turns it on it
	 * inserts an extra read dummy bit, which misaligns every subsequent read
	 * by one bit. Clearing it before each read keeps the single-dummy-byte
	 * framing byte-aligned.
	 */
	nvt_reg_write(ts, NVT_SPI_RD_FAST_ADDR, &zero, 1);

	ret = nvt_set_page(ts, addr);
	if (ret)
		return ret;

	ts->xbuf[0] = NVT_READ_MASK(addr & 0x7f);
	ret = nvt_spi_read_raw(ts, count + 1);
	if (ret)
		return ret;

	/* the chip returns two leading bytes (offset echo + dummy) */
	memcpy(data, ts->rbuf + 2, count);
	return 0;
}

static int nvt_write_byte(struct nvt_ts *ts, u32 addr, u8 val)
{
	return nvt_reg_write(ts, addr, &val, 1);
}

/* --- resets ---------------------------------------------------------------- */

static void nvt_eng_reset(struct nvt_ts *ts)
{
	nvt_write_byte(ts, NVT_ENG_RST_ADDR, 0x5a);
	mdelay(1);
}

static void nvt_bootloader_reset(struct nvt_ts *ts)
{
	nvt_write_byte(ts, NVT_SWRST_N8_ADDR, 0x69);
	mdelay(5);
	nvt_write_byte(ts, NVT_SPI_RD_FAST_ADDR, 0x00);
}

/* --- chip detection -------------------------------------------------------- */

static int nvt_check_chip_id(struct nvt_ts *ts)
{
	u8 id[6];
	int ret, retry;

	for (retry = 5; retry > 0; retry--) {
		nvt_bootloader_reset(ts);

		ret = nvt_reg_read(ts, NVT_CHIP_ID_ADDR, id, sizeof(id));
		if (ret)
			continue;

		dev_dbg(&ts->spi->dev,
			"chip id: %02x %02x %02x %02x %02x %02x\n",
			id[0], id[1], id[2], id[3], id[4], id[5]);

		/* NT36672A family signature: id[5]=0x03, id[4]=0x65/0x66 */
		if (id[5] == 0x03 && (id[4] == 0x66 || id[4] == 0x65))
			return 0;

		msleep(10);
	}

	return -ENODEV;
}

/* --- firmware download ----------------------------------------------------- */

/* stream one partition into SRAM in NVT_XFER_LEN chunks */
static int nvt_write_sram(struct nvt_ts *ts, const u8 *fw,
			  u32 sram_addr, u32 bin_addr, u32 size)
{
	int ret;

	while (size) {
		u32 len = min_t(u32, size, NVT_XFER_LEN);

		ret = nvt_reg_write(ts, sram_addr, &fw[bin_addr], len);
		if (ret)
			return ret;

		sram_addr += len;
		bin_addr += len;
		size -= len;
	}

	return 0;
}

/* program one CRC register bank (destination / length / golden checksum) */
static int nvt_set_crc_bank(struct nvt_ts *ts, u32 des_addr, u32 sram_addr,
			    u32 length_addr, u32 size,
			    u32 checksum_addr, u32 crc)
{
	u8 buf[4];
	int ret;

	buf[0] = sram_addr & 0xff;
	buf[1] = (sram_addr >> 8) & 0xff;
	buf[2] = (sram_addr >> 16) & 0xff;
	ret = nvt_reg_write(ts, des_addr, buf, 3);
	if (ret)
		return ret;

	buf[0] = size & 0xff;
	buf[1] = (size >> 8) & 0xff;
	ret = nvt_reg_write(ts, length_addr, buf, 2);
	if (ret)
		return ret;

	put_unaligned_le32(crc, buf);
	return nvt_reg_write(ts, checksum_addr, buf, 4);
}

/*
 * Enable the bootloader HW-CRC check. Downstream RMWs bit7 into what it reads
 * back, but reads of this register are not reliable before the firmware runs
 * (instrumented boots on ginkgo read a constant 0xff here, which an RMW would
 * turn into writing 1s to all seven unknown low bits). Write the known reset
 * value with only bit7 set instead.
 */
static int nvt_bld_crc_enable(struct nvt_ts *ts)
{
	return nvt_write_byte(ts, NVT_BLD_CRC_EN_ADDR, BIT(7));
}

/* clear reset status and issue the "enable fw crc" host command */
static int nvt_fw_crc_enable(struct nvt_ts *ts)
{
	int ret;

	ret = nvt_write_byte(ts, NVT_EVENT_BUF_ADDR + NVT_EVENT_MAP_RESET_COMPLETE, 0x00);
	if (ret)
		return ret;

	return nvt_write_byte(ts, NVT_EVENT_BUF_ADDR + NVT_EVENT_MAP_HOST_CMD, 0xae);
}

static int nvt_boot_ready(struct nvt_ts *ts)
{
	int ret;

	ret = nvt_write_byte(ts, NVT_BOOT_RDY_ADDR, 1);
	mdelay(5);
	return ret;
}

static int nvt_wait_reset_state(struct nvt_ts *ts, u8 min_state)
{
	u8 state = 0;
	int ret, retry;

	for (retry = 0; retry < 50; retry++) {
		ret = nvt_reg_read(ts,
				   NVT_EVENT_BUF_ADDR + NVT_EVENT_MAP_RESET_COMPLETE,
				   &state, 1);
		if (!ret && state >= min_state && state <= NVT_RESET_STATE_MAX)
			return 0;

		usleep_range(10000, 11000);
	}

	dev_err(&ts->spi->dev, "reset state stuck at 0x%02x\n", state);
	return -EIO;
}

/*
 * Parse the firmware bin header and download every partition to SRAM, then
 * arm the bootloader CRC check and boot the firmware. NT36672A uses the
 * hardware-CRC path (golden CRCs are embedded in the bin header).
 */
static int nvt_download_firmware(struct nvt_ts *ts, const struct firmware *fw)
{
	const u8 *data = fw->data;
	struct nvt_fw_bin *map;
	u32 header_size, pos, i;
	u32 info_num = 0, ovly_num = 0, ovly_info, partitions;
	int ret, retry;

	if (fw->size < 0x30)
		return -EINVAL;

	header_size = get_unaligned_le32(data);
	if (header_size > fw->size)
		return -EINVAL;

	/* count 16-byte info records from 0x30 up to the header end */
	for (pos = 0x30; pos < header_size; pos += 0x10)
		info_num++;

	ovly_info = (data[0x28] & 0x10) >> 4;
	if (ovly_info)
		ovly_num = data[0x28] & 0x0f;

	partitions = NVT_ILM_DLM_NUM + info_num + ovly_num;

	map = kcalloc(partitions, sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	for (i = 0; i < partitions; i++) {
		if (i < NVT_ILM_DLM_NUM) {
			/* ILM (0) and DLM (1): BIN:SRAM:size (12B), CRC at 0x18 */
			map[i].bin_addr  = get_unaligned_le32(&data[0 + i * 12]);
			map[i].sram_addr = get_unaligned_le32(&data[4 + i * 12]);
			map[i].size      = get_unaligned_le32(&data[8 + i * 12]);
			map[i].crc       = get_unaligned_le32(&data[0x18 + i * 4]);
		} else if (i < NVT_ILM_DLM_NUM + info_num) {
			pos = 0x30 + 0x10 * (i - NVT_ILM_DLM_NUM);
			map[i].sram_addr = get_unaligned_le32(&data[pos]);
			map[i].size      = get_unaligned_le32(&data[pos + 4]);
			map[i].bin_addr  = get_unaligned_le32(&data[pos + 8]);
			map[i].crc       = get_unaligned_le32(&data[pos + 12]);
		} else {
			pos = map[1].bin_addr +
			      0x10 * (i - NVT_ILM_DLM_NUM - info_num);
			if (pos + 16 > fw->size)
				goto err_range;
			map[i].sram_addr = get_unaligned_le32(&data[pos]);
			map[i].size      = get_unaligned_le32(&data[pos + 4]);
			map[i].bin_addr  = get_unaligned_le32(&data[pos + 8]);
			map[i].crc       = get_unaligned_le32(&data[pos + 12]);
		}

		if ((u64)map[i].bin_addr + map[i].size > fw->size)
			goto err_range;
	}

	for (retry = 3; retry > 0; retry--) {
		nvt_bootloader_reset(ts);

		for (i = 0; i < partitions; i++) {
			if (!map[i].size)
				continue;
			/* downstream writes size+1 bytes */
			ret = nvt_write_sram(ts, data, map[i].sram_addr,
					     map[i].bin_addr, map[i].size + 1);
			if (ret)
				break;
		}
		if (ret)
			continue;

		ret = nvt_set_crc_bank(ts, NVT_ILM_DES_ADDR, map[0].sram_addr,
				       NVT_ILM_LENGTH_ADDR, map[0].size,
				       NVT_G_ILM_CHECKSUM_ADDR, map[0].crc);
		if (ret)
			continue;
		ret = nvt_set_crc_bank(ts, NVT_DLM_DES_ADDR, map[1].sram_addr,
				       NVT_DLM_LENGTH_ADDR, map[1].size,
				       NVT_G_DLM_CHECKSUM_ADDR, map[1].crc);
		if (ret)
			continue;

		ret = nvt_bld_crc_enable(ts);
		if (ret)
			continue;
		ret = nvt_fw_crc_enable(ts);
		if (ret)
			continue;
		ret = nvt_boot_ready(ts);
		if (ret)
			continue;

		ret = nvt_wait_reset_state(ts, NVT_RESET_STATE_INIT);
		if (!ret)
			break;
	}

	kfree(map);
	return ret;

err_range:
	kfree(map);
	return -EINVAL;
}

/* --- touch reporting ------------------------------------------------------- */

static irqreturn_t nvt_ts_irq(int irq, void *dev_id)
{
	struct nvt_ts *ts = dev_id;
	u8 point[NVT_POINT_DATA_LEN];
	bool active[NVT_MAX_FINGERS] = { };
	int finger_cnt = 0;
	int i, ret;

	ret = nvt_reg_read(ts, NVT_EVENT_BUF_ADDR, point, sizeof(point));
	if (ret)
		return IRQ_HANDLED;

	for (i = 0; i < NVT_MAX_FINGERS; i++) {
		int p = i * 6;			/* point[] is 0-based data here */
		u8 status = point[p] & 0x07;
		int id = point[p] >> 3;
		int slot, x, y, w, pressure;

		if (id == 0 || id > NVT_MAX_FINGERS)
			continue;
		if (status != NVT_FINGER_ENTER && status != NVT_FINGER_MOVING)
			continue;

		slot = id - 1;
		x = (point[p + 1] << 4) | (point[p + 3] >> 4);
		y = (point[p + 2] << 4) | (point[p + 3] & 0x0f);
		if (x > ts->abs_x_max || y > ts->abs_y_max)
			continue;

		w = point[p + 4];
		if (!w)
			w = 1;

		pressure = point[p + 5];
		if (i < 2)
			pressure |= point[62 + i] << 8;
		if (!pressure)
			pressure = 1;
		pressure = min(pressure, NVT_MAX_PRESSURE);

		input_mt_slot(ts->input, slot);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		input_report_abs(ts->input, ABS_MT_POSITION_X, x);
		input_report_abs(ts->input, ABS_MT_POSITION_Y, y);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, w);
		input_report_abs(ts->input, ABS_MT_PRESSURE, pressure);
		active[slot] = true;
		finger_cnt++;
	}

	for (i = 0; i < NVT_MAX_FINGERS; i++) {
		if (active[i])
			continue;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}

	input_report_key(ts->input, BTN_TOUCH, finger_cnt > 0);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

/*
 * The point buffer is read from EVENT_BUF_ADDR whose low 7 bits are 0, so the
 * per-finger offsets computed in the ISR are 0-based into the returned data.
 * (point[0] there corresponds to the downstream point_data[1].)
 */

/* --- probe ----------------------------------------------------------------- */

static void nvt_ts_disable_regulators(void *data)
{
	struct nvt_ts *ts = data;

	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
}

static int nvt_ts_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	const struct firmware *fw;
	struct nvt_ts *ts;
	int ret, i;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi setup failed\n");

	/*
	 * Downstream pins the GENI serial engine awake for the lifetime of the
	 * driver (pm_runtime_get on the SPI master in nvt_ts_probe): the
	 * NT36672A misbehaves when the controller runtime-suspends and the bus
	 * pins drop to their sleep state between transfers. Mirror that.
	 */
	pm_runtime_get_sync(spi->controller->dev.parent);

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->abs_x_max = NVT_DEFAULT_WIDTH - 1;
	ts->abs_y_max = NVT_DEFAULT_HEIGHT - 1;
	spi_set_drvdata(spi, ts);

	/* xbuf must hold a full SRAM chunk; rbuf only ever holds small reads */
	ts->xbuf = devm_kzalloc(dev, NVT_XFER_LEN + 2, GFP_KERNEL);
	ts->rbuf = devm_kzalloc(dev, 1088, GFP_KERNEL);
	if (!ts->xbuf || !ts->rbuf)
		return -ENOMEM;

	ret = device_property_read_string(dev, "firmware-name", &ts->fw_name);
	if (ret)
		ts->fw_name = "novatek/nt36672a-ginkgo.fw";

	ts->supplies[0].supply = "vddio";
	ts->supplies[1].supply = "lab";
	ts->supplies[2].supply = "ibb";
	/* downstream display-stack load votes; without them the RPM can leave
	 * vddio in low-power mode during the firmware download */
	ts->supplies[0].init_load_uA = 62000;
	ts->supplies[1].init_load_uA = 100000;
	ts->supplies[2].init_load_uA = 100000;
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	/*
	 * NT36672A is a TDDI part whose reset line couples to the display side.
	 * Request it deasserted (released) and reset over SPI instead.
	 *
	 * NB: an earlier version of this comment claimed downstream never pulses
	 * the reset line. That is wrong -- nvt_gpio_config() requests it
	 * GPIOF_OUT_INIT_LOW and later drives it high. Pulsing it here the same
	 * way was tried (hold asserted across regulator enable, release, 20ms
	 * settle) and did NOT fix the post-download reset-state poll, so the
	 * simpler SPI-only reset is kept. Do not re-try the pulse expecting a fix.
	 */
	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	ret = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable regulators\n");
	ret = devm_add_action_or_reset(dev, nvt_ts_disable_regulators, ts);
	if (ret)
		return ret;
	msleep(10);

	/* reset over SPI (engine reset), then let the controller settle */
	nvt_eng_reset(ts);
	msleep(10);

	ret = nvt_check_chip_id(ts);
	if (ret)
		return dev_err_probe(dev, ret, "no NT36672A found\n");

	ret = request_firmware(&fw, ts->fw_name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n", ts->fw_name);

	/* retry a few times to ride out any transient SPI/power hiccup at boot */
	for (i = 0; i < 4; i++) {
		ret = nvt_download_firmware(ts, fw);
		if (!ret)
			break;
		dev_dbg(dev, "fw download attempt %d failed (%d)\n", i, ret);
		msleep(300);
	}
	release_firmware(fw);
	if (ret)
		return dev_err_probe(dev, ret, "firmware download failed\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "NVT36672A Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_capability(ts->input, EV_KEY, BTN_TOUCH);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ts->abs_x_max, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ts->abs_y_max, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, NVT_MAX_MAJOR, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, NVT_MAX_PRESSURE, 0, 0);

	ret = input_mt_init_slots(ts->input, NVT_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init mt slots\n");

	/* leave the page pointed at the event buffer for the report path */
	ret = nvt_set_page(ts, NVT_EVENT_BUF_ADDR);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, nvt_ts_irq,
					IRQF_ONESHOT, "nt36672a-ts", ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	ret = input_register_device(ts->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input\n");

	return 0;
}

static const struct of_device_id nvt_ts_of_match[] = {
	{ .compatible = "novatek,nt36672a-ts" },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_ts_of_match);

static const struct spi_device_id nvt_ts_spi_id[] = {
	{ "nt36672a-ts" },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt_ts_spi_id);

static struct spi_driver nvt_ts_driver = {
	.driver = {
		.name = "nt36672a-ts",
		.of_match_table = nvt_ts_of_match,
	},
	.id_table = nvt_ts_spi_id,
	.probe = nvt_ts_probe,
};
module_spi_driver(nvt_ts_driver);

MODULE_DESCRIPTION("Novatek NT36672A SPI touchscreen driver");
MODULE_LICENSE("GPL");
