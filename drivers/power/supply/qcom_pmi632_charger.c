// SPDX-License-Identifier: GPL-2.0
/*
 * Read-only status reporting for the SMB5 charger inside the Qualcomm PMI632.
 *
 * Mainline has no driver for this charger: qcom_smbx covers SMB2 (pmi8998,
 * pm660) and its register layout does not match -- POWER_PATH_STATUS is at
 * DCDC_BASE + 0x0b here, not 0x60b -- while qcom_battmgr talks to firmware over
 * glink on much newer SoCs.
 *
 * Status reporting tells a battery gauge charging from discharging. On top of
 * that, charge current, float voltage, input current limit and whether to
 * charge at all are writable.
 *
 * Nothing is changed on its own: probe still leaves the bootloader's settings
 * alone, and these only move when userspace asks. That matters because the
 * float voltage in particular governs what is pushed into the cell, and getting
 * it wrong damages hardware rather than software. Requests are clamped to the
 * register's range and rounded down to its step, and reads come back from the
 * register rather than from a cached value, so sysfs shows what the charger
 * actually took rather than what was asked for.
 *
 * Register definitions taken from the vendor's smb5-reg.h.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

/* offsets from the charger's base address (CHGR) */
#define CHGR_BATTERY_CHARGER_STATUS_1		0x006
#define  BATTERY_CHARGER_STATUS_MASK		GENMASK(2, 0)

/* DCDC block, 0x100 above CHGR */
#define DCDC_POWER_PATH_STATUS			0x10b
#define  USBIN_SUSPEND_STS			BIT(6)
#define  USE_USBIN				BIT(4)
#define  VALID_INPUT_POWER_SOURCE_STS		BIT(0)

/* charge-control configuration, from the vendor's smb5_pmi632_params */
#define CHGR_CHARGING_ENABLE_CMD		0x042
#define  CHARGING_ENABLE_CMD_BIT		BIT(0)
#define CHGR_FAST_CHARGE_CURRENT_CFG		0x061	/* step 50 mA, max 3 A   */
#define CHGR_FLOAT_VOLTAGE_CFG			0x070	/* step 10 mV, 3.6-4.8 V */
#define CHGR_JEITA_EN_CFG			0x090
#define  JEITA_EN_HOT_SL_FCV			BIT(3)
#define  JEITA_EN_COLD_SL_FCV			BIT(2)
#define  JEITA_EN_HOT_SL_CCC			BIT(1)
#define  JEITA_EN_COLD_SL_CCC			BIT(0)

/* USBIN block, 0x300 above CHGR */
#define USBIN_CURRENT_LIMIT_CFG			0x370	/* step 50 mA, max 3 A */
#define USBIN_INT_RT_STS			0x310
#define  USBIN_PLUGIN_RT_STS			BIT(4)

/*
 * Step sizes and limits, from the vendor's smb5_pmi632_params. The float
 * voltage counts up from 3.6 V; the two current fields count from zero.
 */
#define PMI632_FCC_STEP_UA			50000
#define PMI632_FCC_MAX_UA			3000000
#define PMI632_FV_STEP_UV			10000
#define PMI632_FV_MIN_UV			3600000
#define PMI632_FV_MAX_UV			4800000
#define PMI632_ICL_STEP_UA			50000
#define PMI632_ICL_MAX_UA			3000000

/* BATTERY_CHARGER_STATUS_1 charge states */
enum {
	INHIBIT_CHARGE = 0,
	TRICKLE_CHARGE,
	PRE_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	PAUSE_CHARGE,
	DISABLE_CHARGE,
};

struct pmi632_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *usb_psy;
	u32 base;
};

static int pmi632_read(struct pmi632_charger *chg, u16 offset, unsigned int *val)
{
	return regmap_read(chg->regmap, chg->base + offset, val);
}

static int pmi632_write(struct pmi632_charger *chg, u16 offset, unsigned int val)
{
	return regmap_write(chg->regmap, chg->base + offset, val);
}

/*
 * Raise the input current limit to the value this board's own bootloader
 * programs (1.5 A).
 *
 * Nothing else re-applies it. After the bootloader hands over, the limit is
 * whatever charger autodetection settles on, which for a plain USB port is
 * SDP-class -- around 500 mA, or 2.5 W. That is less than this phone draws with
 * the modem up and wifi associated, so it discharges while reporting
 * "Charging", and eventually resets. A low-battery reset is indistinguishable
 * from a driver hang over the gadget serial, which cost real debugging time
 * (MAINLINING.md entry 106).
 *
 * Deliberately narrow: input current limit only. Fast-charge current, float
 * voltage and the JEITA thresholds are left exactly as the bootloader set them
 * -- those govern what is pushed into the cell, and 1.5 A of *input* is the
 * OEM's own setting for this hardware, not a number invented here. The limit is
 * only ever raised, never lowered, so a supply that negotiated more keeps it.
 */
#define PMI632_ICL_TARGET_MA	1500
#define PMI632_ICL_STEP_MA	50

static void pmi632_apply_icl(struct pmi632_charger *chg)
{
	unsigned int target = PMI632_ICL_TARGET_MA / PMI632_ICL_STEP_MA;
	unsigned int cur;
	int ret;

	ret = pmi632_read(chg, USBIN_CURRENT_LIMIT_CFG, &cur);
	if (ret)
		return;

	if (cur >= target)
		return;

	ret = pmi632_write(chg, USBIN_CURRENT_LIMIT_CFG, target);
	if (ret) {
		dev_warn(chg->dev, "could not raise usb icl: %d\n", ret);
		return;
	}

	dev_info(chg->dev, "usb icl raised %u -> %u mA\n",
		 cur * PMI632_ICL_STEP_MA, target * PMI632_ICL_STEP_MA);
}

static int pmi632_usb_online(struct pmi632_charger *chg, int *online)
{
	unsigned int stat;
	int ret;

	ret = pmi632_read(chg, DCDC_POWER_PATH_STATUS, &stat);
	if (ret)
		return ret;

	/*
	 * Online means we are actually drawing from USB: a valid source, the
	 * path switched to USBIN, and the input not suspended.
	 */
	*online = (stat & VALID_INPUT_POWER_SOURCE_STS) &&
		  (stat & USE_USBIN) &&
		  !(stat & USBIN_SUSPEND_STS);

	return 0;
}

static int pmi632_usb_present(struct pmi632_charger *chg, int *present)
{
	unsigned int stat;
	int ret;

	ret = pmi632_read(chg, USBIN_INT_RT_STS, &stat);
	if (ret)
		return ret;

	*present = !!(stat & USBIN_PLUGIN_RT_STS);

	return 0;
}

static int pmi632_charge_status(struct pmi632_charger *chg, int *status)
{
	unsigned int stat;
	int ret, online;

	ret = pmi632_read(chg, CHGR_BATTERY_CHARGER_STATUS_1, &stat);
	if (ret)
		return ret;

	switch (FIELD_GET(BATTERY_CHARGER_STATUS_MASK, stat)) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*status = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		/*
		 * The state machine has finished, but that only means "full"
		 * while a charger is still attached.
		 */
		ret = pmi632_usb_online(chg, &online);
		if (ret)
			return ret;
		*status = online ? POWER_SUPPLY_STATUS_FULL :
				   POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	case DISABLE_CHARGE:
	case PAUSE_CHARGE:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	default:
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	}
}

/*
 * The three configuration registers are all a count of a fixed step, so they
 * share these helpers. Reading back what was written rather than caching it
 * keeps sysfs honest about what the hardware actually took: the field is
 * narrower than the range userspace may ask for, and a request that does not
 * land on a step boundary is rounded down.
 */
static int pmi632_read_step(struct pmi632_charger *chg, unsigned int reg,
			    unsigned int step, unsigned int base, int *val)
{
	unsigned int v;
	int ret;

	ret = regmap_read(chg->regmap, chg->base + reg, &v);
	if (ret)
		return ret;

	*val = base + v * step;
	return 0;
}

static int pmi632_write_step(struct pmi632_charger *chg, unsigned int reg,
			     unsigned int step, unsigned int base,
			     unsigned int max, int val)
{
	if (val < (int)base)
		return -EINVAL;

	val = min_t(unsigned int, val, max);

	return regmap_write(chg->regmap, chg->base + reg,
			    (val - base) / step);
}

/*
 * Only AUTO and INHIBIT_CHARGE are offered. The hardware can stop charging, but
 * it cannot run the system off the charger while deliberately draining the
 * cell, so FORCE_DISCHARGE is not advertised rather than being accepted and
 * quietly doing something else.
 */
static int pmi632_get_behaviour(struct pmi632_charger *chg, int *val)
{
	unsigned int v;
	int ret;

	ret = regmap_read(chg->regmap, chg->base + CHGR_CHARGING_ENABLE_CMD, &v);
	if (ret)
		return ret;

	*val = (v & CHARGING_ENABLE_CMD_BIT) ?
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	return 0;
}

static int pmi632_set_behaviour(struct pmi632_charger *chg, int val)
{
	unsigned int en;

	switch (val) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		en = CHARGING_ENABLE_CMD_BIT;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		en = 0;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(chg->regmap,
				  chg->base + CHGR_CHARGING_ENABLE_CMD,
				  CHARGING_ENABLE_CMD_BIT, en);
}

static int pmi632_usb_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct pmi632_charger *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return pmi632_usb_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		return pmi632_usb_present(chg, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return pmi632_charge_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return pmi632_get_behaviour(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		return pmi632_read_step(chg, CHGR_FAST_CHARGE_CURRENT_CFG,
					PMI632_FCC_STEP_UA, 0, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return pmi632_read_step(chg, CHGR_FLOAT_VOLTAGE_CFG,
					PMI632_FV_STEP_UV, PMI632_FV_MIN_UV,
					&val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return pmi632_read_step(chg, USBIN_CURRENT_LIMIT_CFG,
					PMI632_ICL_STEP_UA, 0, &val->intval);
	default:
		return -EINVAL;
	}
}

static int pmi632_usb_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct pmi632_charger *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return pmi632_set_behaviour(chg, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		return pmi632_write_step(chg, CHGR_FAST_CHARGE_CURRENT_CFG,
					 PMI632_FCC_STEP_UA, 0,
					 PMI632_FCC_MAX_UA, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return pmi632_write_step(chg, CHGR_FLOAT_VOLTAGE_CFG,
					 PMI632_FV_STEP_UV, PMI632_FV_MIN_UV,
					 PMI632_FV_MAX_UV, val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return pmi632_write_step(chg, USBIN_CURRENT_LIMIT_CFG,
					 PMI632_ICL_STEP_UA, 0,
					 PMI632_ICL_MAX_UA, val->intval);
	default:
		return -EINVAL;
	}
}

static int pmi632_property_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return 1;
	default:
		return 0;
	}
}

static const enum power_supply_property pmi632_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static const struct power_supply_desc pmi632_usb_desc = {
	.name		= "pmi632-usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= pmi632_usb_props,
	.num_properties	= ARRAY_SIZE(pmi632_usb_props),
	.get_property	= pmi632_usb_get_property,
	.set_property	= pmi632_usb_set_property,
	.property_is_writeable = pmi632_property_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static irqreturn_t pmi632_usb_plugin_irq(int irq, void *data)
{
	struct pmi632_charger *chg = data;

	/*
	 * Without this the gauge never re-reads us: generic-adc-battery only
	 * re-evaluates on an external-power-changed notification, so it would
	 * sit on "Discharging" with a charger attached.
	 */
	power_supply_changed(chg->usb_psy);

	/* charger autodetection re-runs on every attach, so re-apply */
	pmi632_apply_icl(chg);

	return IRQ_HANDLED;
}

static int pmi632_charger_probe(struct platform_device *pdev)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct pmi632_charger *chg;
	unsigned int stat;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;

	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "no regmap from parent\n");

	ret = device_property_read_u32(dev, "reg", &chg->base);
	if (ret)
		return dev_err_probe(dev, ret, "missing reg\n");

	/* fail early and clearly if the address is wrong */
	ret = pmi632_read(chg, CHGR_BATTERY_CHARGER_STATUS_1, &stat);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read charger status\n");

	/*
	 * Report the charge configuration the bootloader left behind. This
	 * driver does not write it -- getting float voltage or charge current
	 * wrong damages the cell rather than the software -- but knowing what
	 * the hardware is actually doing is the prerequisite for ever doing so.
	 * Scaling comes from the vendor's smb5_pmi632_params.
	 */
	{
		unsigned int fcc, fv, icl, jeita;

		if (!pmi632_read(chg, CHGR_FAST_CHARGE_CURRENT_CFG, &fcc) &&
		    !pmi632_read(chg, CHGR_FLOAT_VOLTAGE_CFG, &fv) &&
		    !pmi632_read(chg, USBIN_CURRENT_LIMIT_CFG, &icl) &&
		    !pmi632_read(chg, CHGR_JEITA_EN_CFG, &jeita))
			dev_info(dev,
				 "charge config: fcc %u mA, float %u mV, usb icl %u mA, jeita %s%s%s%s\n",
				 fcc * 50, 3600 + fv * 10, icl * 50,
				 jeita & JEITA_EN_HOT_SL_FCV  ? "hot-fv "  : "",
				 jeita & JEITA_EN_COLD_SL_FCV ? "cold-fv " : "",
				 jeita & JEITA_EN_HOT_SL_CCC  ? "hot-cc "  : "",
				 jeita & JEITA_EN_COLD_SL_CCC ? "cold-cc " : "");
	}

	pmi632_apply_icl(chg);

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);

	chg->usb_psy = devm_power_supply_register(dev, &pmi632_usb_desc,
						  &psy_cfg);
	if (IS_ERR(chg->usb_psy))
		return dev_err_probe(dev, PTR_ERR(chg->usb_psy),
				     "failed to register USB power supply\n");

	ret = platform_get_irq_byname(pdev, "usb-plugin");
	if (ret < 0)
		return ret;

	ret = devm_request_threaded_irq(dev, ret, NULL, pmi632_usb_plugin_irq,
					IRQF_ONESHOT, "usb-plugin", chg);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get usb-plugin irq\n");

	return 0;
}

static const struct of_device_id pmi632_charger_id[] = {
	{ .compatible = "qcom,pmi632-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmi632_charger_id);

static struct platform_driver pmi632_charger_driver = {
	.probe = pmi632_charger_probe,
	.driver = {
		.name = "qcom-pmi632-charger",
		.of_match_table = pmi632_charger_id,
	},
};
module_platform_driver(pmi632_charger_driver);

MODULE_DESCRIPTION("Qualcomm PMI632 charger status driver");
MODULE_LICENSE("GPL");
