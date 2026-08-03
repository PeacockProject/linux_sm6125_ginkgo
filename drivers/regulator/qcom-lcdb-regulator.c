// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019, The Linux Foundation. All rights reserved.
 * Copyright (c) 2026, Yunus Emre YOLDAŞ <admin@peacockos.org>
 *
 * Driver for the "LCD Bias" (LCDB) regulator block found in Qualcomm PMICs
 * such as PMI632 and PM8150L. The block integrates a boost converter feeding
 * a positive LDO output (LAB) and a negative charge pump (NCP) used to bias
 * TFT LCD panels. Only the LDO and NCP outputs are consumer-facing; the boost
 * comes up automatically with the module. This is a minimal port covering
 * enable and voltage control, which is all a panel needs.
 */

#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

/* Register offsets from the peripheral base (e.g. 0xec00 on PMI632) */
#define LCDB_MODULE_RDY_REG		0x45
#define  LCDB_MODULE_RDY_BIT		BIT(7)

#define LCDB_ENABLE_CTL1_REG		0x46
#define  LCDB_MODULE_EN_BIT		BIT(7)

#define LCDB_LDO_OUTPUT_VOLTAGE_REG	0x71
#define LCDB_NCP_OUTPUT_VOLTAGE_REG	0x81
#define  LCDB_VOLTAGE_SET_MASK		GENMASK(4, 0)

/*
 * Output voltage encoding (shared by LDO and NCP):
 *   selectors 0..9   -> 4.00 .. 4.90 V in 100 mV steps
 *   selectors 10..31 -> 4.95 .. 6.00 V in 50 mV steps
 * The NCP output magnitude uses the same table; like the downstream driver we
 * describe it with positive microvolts.
 */
static const struct linear_range lcdb_voltage_ranges[] = {
	REGULATOR_LINEAR_RANGE(4000000, 0, 9, 100000),
	REGULATOR_LINEAR_RANGE(4950000, 10, 31, 50000),
};

struct lcdb_regulator_data {
	const char *name;
	unsigned int vsel_off;
};

/* Both outputs are gated by the single module-enable bit at ENABLE_CTL1. */
static const struct lcdb_regulator_data lcdb_regulators[] = {
	{ "ldo", LCDB_LDO_OUTPUT_VOLTAGE_REG },
	{ "ncp", LCDB_NCP_OUTPUT_VOLTAGE_REG },
};

static const struct regulator_ops lcdb_ops = {
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.list_voltage		= regulator_list_voltage_linear_range,
};

static int qcom_lcdb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = {};
	struct regmap *regmap;
	u32 base;
	int i, ret;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV,
				     "Couldn't get parent's regmap\n");

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Couldn't read peripheral base\n");

	/* The module must be marked ready before its outputs will regulate. */
	ret = regmap_update_bits(regmap, base + LCDB_MODULE_RDY_REG,
				 LCDB_MODULE_RDY_BIT, LCDB_MODULE_RDY_BIT);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Couldn't set module ready\n");

	for (i = 0; i < ARRAY_SIZE(lcdb_regulators); i++) {
		const struct lcdb_regulator_data *data = &lcdb_regulators[i];
		struct regulator_desc *desc;
		struct regulator_dev *rdev;

		desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
		if (!desc)
			return -ENOMEM;

		desc->name = data->name;
		desc->of_match = data->name;
		desc->regulators_node = "regulators";
		desc->owner = THIS_MODULE;
		desc->type = REGULATOR_VOLTAGE;
		desc->ops = &lcdb_ops;
		desc->linear_ranges = lcdb_voltage_ranges;
		desc->n_linear_ranges = ARRAY_SIZE(lcdb_voltage_ranges);
		desc->n_voltages = 32;
		desc->vsel_reg = base + data->vsel_off;
		desc->vsel_mask = LCDB_VOLTAGE_SET_MASK;
		desc->enable_reg = base + LCDB_ENABLE_CTL1_REG;
		desc->enable_mask = LCDB_MODULE_EN_BIT;

		cfg.dev = dev;
		cfg.driver_data = NULL;
		cfg.regmap = regmap;

		rdev = devm_regulator_register(dev, desc, &cfg);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "Couldn't register %s regulator\n",
					     data->name);
	}

	return 0;
}

static const struct of_device_id qcom_lcdb_match_table[] = {
	{ .compatible = "qcom,pmi632-lcdb" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_lcdb_match_table);

static struct platform_driver qcom_lcdb_driver = {
	.driver = {
		.name = "qcom-lcdb-regulator",
		.of_match_table = qcom_lcdb_match_table,
	},
	.probe = qcom_lcdb_probe,
};
module_platform_driver(qcom_lcdb_driver);

MODULE_DESCRIPTION("Qualcomm LCDB LCD bias regulator driver");
MODULE_LICENSE("GPL");
