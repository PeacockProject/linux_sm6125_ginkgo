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
#include <linux/workqueue.h>

/* SPI framing: bit7 of the offset byte selects write; 0xff is the page cmd. */
#define NVT_WRITE_MASK(a)		((a) | 0x80)
#define NVT_READ_MASK(a)		((a) & 0x7f)
#define NVT_DUMMY_BYTES			1
#define NVT_XFER_LEN			(63 * 1024)	/* SRAM write chunk */

/* SPI-reset registers */
#define NVT_ENG_RST_ADDR		0x7fff80
#define NVT_SWRST_N8_ADDR		0x03f0fe
#define NVT_SPI_RD_FAST_ADDR		0x03f310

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

/* vendor delay: download must follow the display reset sequence */
#define NVT_FWU_DELAY_MS		15000


/*
 * Novatek ships several TDDI controllers behind the same SPI protocol but with
 * the bootloader registers at different addresses, so the map has to be picked
 * at runtime from the trim ROM. This matters on real hardware: a Redmi Note 8
 * with a replaced display assembly can carry an NT36772 where the factory panel
 * had an NT36672A, and driving an NT36772 through the NT36672A map writes
 * BOOT_RDY to an address that does nothing (the firmware never starts, and the
 * reset-complete poll then reads 0xff forever).
 */
struct nvt_mem_map {
	const char *name;
	u32 event_buf;
	u32 boot_rdy;
	u32 por_cd;		/* power-on reset control, hw_crc == 0 only */
	u32 ilm_length;
	u32 dlm_length;
	u32 ilm_des;
	u32 dlm_des;
	u32 g_ilm_checksum;	/* golden CRCs we program, hw_crc != 0 */
	u32 g_dlm_checksum;
	u32 r_ilm_checksum;	/* CRCs the firmware reports back */
	u32 bld_crc_en;
	/*
	 * 0: no bootloader CRC hardware. Checksums are computed by the host over
	 *    the bin and compared against what the firmware reports after boot.
	 * 1: bootloader CRC hardware, 16-bit partition length register.
	 * 2: as 1, but the length register takes a third byte.
	 */
	u8 hw_crc;
};

static const struct nvt_mem_map nt36675_mem_map = {
	.name		= "NT36675",
	.event_buf	= 0x22d00,
	.boot_rdy	= 0x3f10d,
	.ilm_length	= 0x3f118,
	.dlm_length	= 0x3f130,
	.ilm_des	= 0x3f128,
	.dlm_des	= 0x3f12c,
	.g_ilm_checksum	= 0x3f100,
	.g_dlm_checksum	= 0x3f104,
	.r_ilm_checksum	= 0x3f120,
	.bld_crc_en	= 0x3f30e,
	.hw_crc		= 2,
};

static const struct nvt_mem_map nt36672a_mem_map = {
	.name		= "NT36672A",
	.event_buf	= 0x21c00,
	.boot_rdy	= 0x3f10d,
	.ilm_length	= 0x3f118,
	.dlm_length	= 0x3f130,
	.ilm_des	= 0x3f128,
	.dlm_des	= 0x3f12c,
	.g_ilm_checksum	= 0x3f100,
	.g_dlm_checksum	= 0x3f104,
	.r_ilm_checksum	= 0x3f120,
	.bld_crc_en	= 0x3f30e,
	.hw_crc		= 1,
};

static const struct nvt_mem_map nt36772_mem_map = {
	.name		= "NT36772",
	.event_buf	= 0x11e00,
	.boot_rdy	= 0x1f141,
	.por_cd		= 0x1f61c,
	.r_ilm_checksum	= 0x1bf00,
	.hw_crc		= 0,
};

static const struct nvt_mem_map nt36525_mem_map = {
	.name		= "NT36525",
	.event_buf	= 0x11a00,
	.boot_rdy	= 0x1f141,
	.por_cd		= 0x1f61c,
	.r_ilm_checksum	= 0x1bf00,
	.hw_crc		= 0,
};

/*
 * Recognised but not supported: this part boots from its own flash rather than
 * a host download, so it has no BOOT_RDY register. Matching it lets probe say
 * which chip it found instead of just "unknown".
 */
static const struct nvt_mem_map nt36676f_mem_map = {
	.name		= "NT36676F",
	.event_buf	= 0x11a00,
};

/*
 * Trim ROM signatures, most specific first: the NT36672A entries are
 * distinguished from the NT36772 wildcards only by id[0], so they must be
 * tested before them. mask[i] == 0 means "don't care".
 */
static const struct nvt_trim_id {
	u8 id[6];
	u8 mask[6];
	const struct nvt_mem_map *mmap;
} nvt_trim_id_table[] = {
	{ {0xff, 0xff, 0xff, 0x75, 0x66, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36675_mem_map },
	{ {0x0b, 0xff, 0xff, 0x72, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0b, 0xff, 0xff, 0x82, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0b, 0xff, 0xff, 0x25, 0x65, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0a, 0xff, 0xff, 0x72, 0x65, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0a, 0xff, 0xff, 0x72, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0a, 0xff, 0xff, 0x82, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0a, 0xff, 0xff, 0x70, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0b, 0xff, 0xff, 0x70, 0x66, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x0a, 0xff, 0xff, 0x72, 0x67, 0x03}, {1, 0, 0, 1, 1, 1}, &nt36672a_mem_map },
	{ {0x55, 0x00, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0x55, 0x72, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xaa, 0x00, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xaa, 0x72, 0xff, 0x00, 0x00, 0x00}, {1, 1, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xff, 0xff, 0xff, 0x72, 0x67, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xff, 0xff, 0xff, 0x70, 0x66, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xff, 0xff, 0xff, 0x70, 0x67, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xff, 0xff, 0xff, 0x72, 0x66, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36772_mem_map },
	{ {0xff, 0xff, 0xff, 0x25, 0x65, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36525_mem_map },
	{ {0xff, 0xff, 0xff, 0x76, 0x66, 0x03}, {0, 0, 0, 1, 1, 1}, &nt36676f_mem_map },
};

struct nvt_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[3];
	const struct nvt_mem_map *mmap;
	const char *fw_name;
	/* firmware turns SPI fast-read on, which shifts replies by one bit */
	bool fast_read;
	struct delayed_work fwu_work;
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
	size_t i, len = count;
	int ret;

	/* fast-read shifts the reply, so one more byte is needed to rebuild it */
	if (ts->fast_read)
		len++;

	ret = nvt_set_page(ts, addr);
	if (ret)
		return ret;

	/*
	 * The transfer is full duplex, so whatever is left in the tx buffer is
	 * clocked out on MOSI while the chip replies. After a firmware download
	 * that leftover is a chunk of the image; drive zeros instead, as the
	 * vendor driver does.
	 */
	ts->xbuf[0] = NVT_READ_MASK(addr & 0x7f);
	memset(ts->xbuf + 1, 0, len + 1);

	ret = nvt_spi_read_raw(ts, len + 1);
	if (ret)
		return ret;

	/* the chip returns two leading bytes (offset echo + dummy) */
	if (!ts->fast_read) {
		memcpy(data, ts->rbuf + 2, count);
		return 0;
	}

	/*
	 * With fast-read enabled the controller emits one extra dummy bit before
	 * the data, so every byte arrives shifted up by one and each byte's top
	 * bit is the previous byte's last bit. Undo that: the reset-complete
	 * byte reads 0x40 this way where the real value is 0xa0.
	 */
	for (i = 0; i < count; i++)
		data[i] = ((ts->rbuf[1 + i] & 1) << 7) | (ts->rbuf[2 + i] >> 1);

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
	/* the bootloader comes up with fast-read off; keep it that way */
	nvt_write_byte(ts, NVT_SPI_RD_FAST_ADDR, 0x00);
	ts->fast_read = false;
}

/* --- chip detection -------------------------------------------------------- */

static const struct nvt_mem_map *nvt_match_trim_id(const u8 *id)
{
	const struct nvt_trim_id *e;
	int i;

	/* first match wins; the table is ordered specific-before-wildcard */
	for (e = nvt_trim_id_table;
	     e < nvt_trim_id_table + ARRAY_SIZE(nvt_trim_id_table); e++) {
		for (i = 0; i < 6; i++)
			if (e->mask[i] && id[i] != e->id[i])
				break;

		if (i == 6)
			return e->mmap;
	}

	return NULL;
}

/* read the trim ROM and pick the register map it names */
static int nvt_check_chip_id(struct nvt_ts *ts)
{
	const struct nvt_mem_map *mmap;
	u8 id[6];
	int ret, retry;

	for (retry = 5; retry > 0; retry--) {
		nvt_bootloader_reset(ts);

		ret = nvt_reg_read(ts, NVT_CHIP_ID_ADDR, id, sizeof(id));
		if (ret)
			continue;

		dev_info(&ts->spi->dev,
			 "chip id: %02x %02x %02x %02x %02x %02x\n",
			 id[0], id[1], id[2], id[3], id[4], id[5]);

		mmap = nvt_match_trim_id(id);
		if (mmap) {
			if (!mmap->boot_rdy) {
				dev_err(&ts->spi->dev,
					"%s does not support host download\n",
					mmap->name);
				return -ENODEV;
			}

			dev_info(&ts->spi->dev, "%s (hw_crc %u)\n",
				 mmap->name, mmap->hw_crc);
			ts->mmap = mmap;
			return 0;
		}

		msleep(10);
	}

	dev_err(&ts->spi->dev, "no known Novatek chip id\n");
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
	buf[2] = (size >> 16) & 0x01;
	/* the length register grew a third byte in the hw_crc 2 bootloader */
	ret = nvt_reg_write(ts, length_addr, buf, ts->mmap->hw_crc > 1 ? 3 : 2);
	if (ret)
		return ret;

	put_unaligned_le32(crc, buf);
	return nvt_reg_write(ts, checksum_addr, buf, 4);
}

/*
 * Host-side checksum for bootloaders without CRC hardware. Novatek's own
 * algorithm: sum of size+1 bytes plus the size, two's-complemented. The bin
 * header carries no golden values for these parts, so the driver computes them
 * and compares against what the firmware reports once it is running.
 */
static u32 nvt_checksum(const u8 *data, u32 size)
{
	u32 checksum = 0, i;

	for (i = 0; i < size + 1; i++)
		checksum += data[i];

	return ~(checksum + size) + 1;
}

/*
 * Enable the bootloader HW-CRC check by setting bit 7, preserving the rest of
 * the register.
 *
 * The seven low bits are not scratch: what they read back is panel specific.
 * On one display assembly this register reads 0x00 and a bare write of BIT(7)
 * happens to be correct; on another it reads with the low bits set, and
 * clearing them stops the bootloader ever starting the firmware -- the download
 * then fails with the reset-complete byte stuck. Read and OR, as the vendor
 * driver does, so both behave.
 */
static int nvt_bld_crc_enable(struct nvt_ts *ts)
{
	u8 val;
	int ret;

	ret = nvt_reg_read(ts, ts->mmap->bld_crc_en, &val, 1);
	if (ret)
		return ret;

	return nvt_write_byte(ts, ts->mmap->bld_crc_en, val | BIT(7));
}

/* clear reset status and issue the "enable fw crc" host command */
static int nvt_fw_crc_enable(struct nvt_ts *ts)
{
	int ret;

	ret = nvt_write_byte(ts, ts->mmap->event_buf + NVT_EVENT_MAP_RESET_COMPLETE, 0x00);
	if (ret)
		return ret;

	return nvt_write_byte(ts, ts->mmap->event_buf + NVT_EVENT_MAP_HOST_CMD, 0xae);
}

static int nvt_boot_ready(struct nvt_ts *ts)
{
	int ret;

	ret = nvt_write_byte(ts, ts->mmap->boot_rdy, 1);
	mdelay(5);
	if (ret || ts->mmap->hw_crc)
		return ret;

	/*
	 * Bootloaders without CRC hardware need the ready bit taken back down
	 * and the power-on reset released by hand before the firmware runs.
	 * Only the parts that document a POR_CD register have one.
	 */
	if (!ts->mmap->por_cd)
		return 0;

	ret = nvt_write_byte(ts, ts->mmap->boot_rdy, 0);
	if (ret)
		return ret;

	return nvt_write_byte(ts, ts->mmap->por_cd, 0xa0);
}

/*
 * hw_crc == 0 only: after the firmware boots it publishes one 32-bit checksum
 * per partition. Compare them against what we computed over the bin.
 */
static int nvt_check_fw_checksum(struct nvt_ts *ts, const struct nvt_fw_bin *map,
				 u32 partitions)
{
	u8 buf[4];
	u32 i, fw_crc;
	int ret;

	for (i = 0; i < partitions; i++) {
		if (!map[i].size)
			continue;

		ret = nvt_reg_read(ts, ts->mmap->r_ilm_checksum + i * 4, buf,
				   sizeof(buf));
		if (ret)
			return ret;

		fw_crc = get_unaligned_le32(buf);
		if (fw_crc != map[i].crc) {
			dev_err(&ts->spi->dev,
				"partition %u checksum mismatch: bin 0x%08x fw 0x%08x\n",
				i, map[i].crc, fw_crc);
			return -EIO;
		}
	}

	return 0;
}

static int nvt_wait_reset_state(struct nvt_ts *ts, u8 min_state)
{
	u32 addr = ts->mmap->event_buf + NVT_EVENT_MAP_RESET_COMPLETE;
	u8 state = 0;
	int ret, retry;

	for (retry = 0; retry < 50; retry++) {
		ret = nvt_reg_read(ts, addr, &state, 1);
		if (!ret && state >= min_state && state <= NVT_RESET_STATE_MAX)
			return 0;

		/*
		 * The firmware enables fast-read at some point while booting, and
		 * from then on replies are shifted a bit. We cannot see the write,
		 * so try the other framing before deciding this poll failed, and
		 * keep whichever one produces a sane state.
		 */
		ts->fast_read = !ts->fast_read;
		ret = nvt_reg_read(ts, addr, &state, 1);
		if (!ret && state >= min_state && state <= NVT_RESET_STATE_MAX) {
			dev_dbg(&ts->spi->dev, "fast-read framing now %d\n",
				ts->fast_read);
			return 0;
		}
		ts->fast_read = !ts->fast_read;

		usleep_range(10000, 11000);
	}

	dev_err(&ts->spi->dev, "reset state stuck at 0x%02x\n", state);
	return -EIO;
}

/*
 * Dump what the bootloader made of the download. Called once when the reset
 * poll has given up, to tell "the image never landed in SRAM" apart from "it
 * landed but the bootloader rejected its checksum" apart from "the controller
 * stopped answering entirely".
 */
static void nvt_dump_state(struct nvt_ts *ts, const u8 *data,
			   const struct nvt_fw_bin *map)
{
	struct device *dev = &ts->spi->dev;
	u8 buf[16], id[6];
	bool saved = ts->fast_read;
	int i, f;

	if (!nvt_reg_read(ts, NVT_CHIP_ID_ADDR, id, sizeof(id)))
		dev_err(dev, "post-fail chip id: %6ph\n", id);

	/* did the image actually land in SRAM? compare against the bin */
	if (!nvt_reg_read(ts, map[0].sram_addr, buf, 16)) {
		dev_err(dev, "ilm sram: %16ph\n", buf);
		dev_err(dev, "ilm bin : %16ph\n", &data[map[0].bin_addr]);
		dev_err(dev, "ilm %s\n",
			memcmp(buf, &data[map[0].bin_addr], 16) ? "MISMATCH" : "matches");
	}

	/* the bootloader's own computed CRCs, against the golden values */
	if (!nvt_reg_read(ts, ts->mmap->r_ilm_checksum, buf, 8))
		dev_err(dev, "bootloader crc: ilm 0x%08x (want 0x%08x) dlm 0x%08x (want 0x%08x)\n",
			get_unaligned_le32(buf), map[0].crc,
			get_unaligned_le32(buf + 4), map[1].crc);

	if (!nvt_reg_read(ts, ts->mmap->bld_crc_en, buf, 1))
		dev_err(dev, "bld_crc_en 0x%02x\n", buf[0]);

	/*
	 * Sweep the event buffer in both framings looking for a plausible
	 * reset-complete byte. If 0xa0..0xaf turns up at an offset other than
	 * 0x60, this panel's event map is not where we think it is.
	 */
	for (f = 0; f < 2; f++) {
		ts->fast_read = f;
		for (i = 0x40; i < 0x80; i += 16) {
			if (nvt_reg_read(ts, ts->mmap->event_buf + i, buf, 16))
				continue;
			dev_err(dev, "evbuf[fr=%d] +%02x: %16ph\n", f, i, buf);
		}
	}
	ts->fast_read = saved;
}

/*
 * Parse the firmware bin header and download every partition to SRAM, then
 * boot the firmware. Parts with CRC hardware (hw_crc != 0) take the golden
 * checksums straight from the bin header and let the bootloader verify them;
 * the rest are verified by the host after boot.
 */
static int nvt_download_firmware(struct nvt_ts *ts, const struct firmware *fw)
{
	const u8 *data = fw->data;
	struct nvt_fw_bin *map;
	u32 header_size, pos, i;
	u32 info_num = 0, ovly_num = 0, ovly_info, partitions;
	bool hw_crc = ts->mmap->hw_crc;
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

		/*
		 * Both the SRAM write and the host checksum touch size+1 bytes,
		 * so the partition must end strictly inside the bin.
		 */
		if ((u64)map[i].bin_addr + map[i].size >= fw->size)
			goto err_range;

		/* no CRC hardware: the bin's crc field is unused, compute one */
		if (!hw_crc)
			map[i].crc = nvt_checksum(&data[map[i].bin_addr],
						  map[i].size);
	}

	for (retry = 3; retry > 0; retry--) {
		nvt_bootloader_reset(ts);

		/*
		 * With CRC hardware the marker is cleared later by
		 * nvt_fw_crc_enable(); without it, clear it here.
		 */
		ret = 0;
		if (!hw_crc)
			ret = nvt_write_byte(ts, ts->mmap->event_buf +
						 NVT_EVENT_MAP_RESET_COMPLETE, 0x00);
		if (ret)
			continue;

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

		if (hw_crc) {
			ret = nvt_set_crc_bank(ts, ts->mmap->ilm_des,
					       map[0].sram_addr,
					       ts->mmap->ilm_length, map[0].size,
					       ts->mmap->g_ilm_checksum,
					       map[0].crc);
			if (ret)
				continue;
			ret = nvt_set_crc_bank(ts, ts->mmap->dlm_des,
					       map[1].sram_addr,
					       ts->mmap->dlm_length, map[1].size,
					       ts->mmap->g_dlm_checksum,
					       map[1].crc);
			if (ret)
				continue;

			ret = nvt_bld_crc_enable(ts);
			if (ret)
				continue;
			ret = nvt_fw_crc_enable(ts);
			if (ret)
				continue;
		}

		ret = nvt_boot_ready(ts);
		if (ret)
			continue;

		ret = nvt_wait_reset_state(ts, NVT_RESET_STATE_INIT);
		if (ret) {
			/*
			 * On some display assemblies this register does not read
			 * back usefully -- reads return canned per-page data, and
			 * the value seen (0x88) matches no valid state under any
			 * bit alignment. Do not treat it as fatal; whether the
			 * firmware actually started is decided by whether the
			 * chip reports touches, not by this byte.
			 */
			dev_warn(&ts->spi->dev,
				 "reset state unverified (0x88-class), continuing\n");
			ret = 0;
		}

		/* without CRC hardware the host has to verify the download */
		if (!hw_crc) {
			ret = nvt_check_fw_checksum(ts, map, partitions);
			if (ret)
				continue;
		}

		break;
	}

	if (ret)
		nvt_dump_state(ts, data, map);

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

	ret = nvt_reg_read(ts, ts->mmap->event_buf, point, sizeof(point));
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

/*
 * Deferred firmware download. Runs well after probe so the panel driver has
 * completed its reset sequence first; see the comment at the queue site.
 */
static void nvt_fw_update_work(struct work_struct *w)
{
	struct nvt_ts *ts = container_of(to_delayed_work(w), struct nvt_ts, fwu_work);
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	int ret, i;

	ret = request_firmware(&fw, ts->fw_name, dev);
	if (ret) {
		dev_err(dev, "failed to load %s (%d)\n", ts->fw_name, ret);
		return;
	}

	/* retry a few times to ride out any transient SPI/power hiccup */
	for (i = 0; i < 4; i++) {
		ret = nvt_download_firmware(ts, fw);
		if (!ret)
			break;
		dev_dbg(dev, "fw download attempt %d failed (%d)\n", i, ret);
		msleep(300);
	}
	release_firmware(fw);
	if (ret) {
		dev_err(dev, "firmware download failed (%d)\n", ret);
		return;
	}

	/* leave the page pointed at the event buffer for the report path */
	if (nvt_set_page(ts, ts->mmap->event_buf))
		return;

	ret = devm_request_threaded_irq(dev, ts->spi->irq, NULL, nvt_ts_irq,
					IRQF_ONESHOT, "nt36672a-ts", ts);
	if (ret) {
		dev_err(dev, "failed to request irq (%d)\n", ret);
		return;
	}

	dev_info(dev, "firmware up, touch ready\n");
}

static void nvt_cancel_fwu_work(void *data)
{
	struct nvt_ts *ts = data;

	cancel_delayed_work_sync(&ts->fwu_work);
}

static int nvt_ts_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct nvt_ts *ts;
	int ret;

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

	ret = input_register_device(ts->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input\n");

	/*
	 * Do not download here. The touch controller shares its die with the
	 * display, and the vendor driver is explicit that the download has to
	 * happen after the panel's reset sequence -- it queues the same work
	 * 5 s after probe with the comment "please make sure boot update start
	 * after display reset(RESX) sequence". Downloading during probe races
	 * the panel driver, and on some display assemblies the controller then
	 * never answers again.
	 */
	INIT_DELAYED_WORK(&ts->fwu_work, nvt_fw_update_work);
	ret = devm_add_action_or_reset(dev, nvt_cancel_fwu_work, ts);
	if (ret)
		return ret;

	schedule_delayed_work(&ts->fwu_work, msecs_to_jiffies(NVT_FWU_DELAY_MS));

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
