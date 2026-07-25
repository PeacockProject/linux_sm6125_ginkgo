// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal SMP2P sleepstate notifier (ported from downstream msm-4.14) for the
 * ginkgo (SM6125) modem bring-up. On probe it sets the PROC_AWAKE bit on the
 * "sleepstate" smp2p out-entry so the remote (modem) knows the AP is awake, and
 * toggles it across suspend/resume. Some modem firmware polls/waits on this
 * during its first power-collapse; without an AP-side handler that can hang it.
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/interrupt.h>
#include <linux/suspend.h>
#include <linux/soc/qcom/smem_state.h>
#include <linux/pm_wakeup.h>

#define PROC_AWAKE_ID	12	/* 12th bit */
#define AWAKE_BIT	BIT(PROC_AWAKE_ID)

static struct qcom_smem_state *sleepstate;
static struct wakeup_source *sleepstate_ws;

static int sleepstate_pm_notifier(struct notifier_block *nb,
				  unsigned long event, void *unused)
{
	switch (event) {
	case PM_SUSPEND_PREPARE:
		qcom_smem_state_update_bits(sleepstate, AWAKE_BIT, 0);
		break;
	case PM_POST_SUSPEND:
		qcom_smem_state_update_bits(sleepstate, AWAKE_BIT, AWAKE_BIT);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block sleepstate_pm_nb = {
	.notifier_call = sleepstate_pm_notifier,
};

static irqreturn_t smp2p_sleepstate_handler(int irq, void *ctxt)
{
	if (sleepstate_ws)
		__pm_wakeup_event(sleepstate_ws, 200);
	return IRQ_HANDLED;
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret, irq;

	sleepstate = qcom_smem_state_get(dev, 0, &ret);
	if (IS_ERR(sleepstate))
		return dev_err_probe(dev, PTR_ERR(sleepstate),
				     "failed to get sleepstate smem state\n");

	/* Tell the modem the AP is awake. */
	qcom_smem_state_update_bits(sleepstate, AWAKE_BIT, AWAKE_BIT);

	ret = register_pm_notifier(&sleepstate_pm_nb);
	if (ret)
		return ret;

	sleepstate_ws = wakeup_source_register(dev, "smp2p-sleepstate");

	irq = of_irq_get_byname(dev->of_node, "smp2p-sleepstate-in");
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						smp2p_sleepstate_handler,
						IRQF_ONESHOT,
						"smp2p-sleepstate", NULL);
		if (ret)
			dev_warn(dev, "failed to request sleepstate irq: %d\n", ret);
	}

	dev_info(dev, "ginkgo: AP-awake bit set on modem sleepstate smp2p edge\n");
	return 0;
}

static const struct of_device_id smp2p_sleepstate_match[] = {
	{ .compatible = "qcom,smp2p-sleepstate" },
	{}
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.driver = {
		.name = "smp2p_sleepstate",
		.of_match_table = smp2p_sleepstate_match,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P sleepstate notifier (ginkgo)");
MODULE_LICENSE("GPL");
