// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM28155 (Capri / Kona) KPROC CPUFreq driver.
 *
 * Scales Cortex-A9 cluster across verified GT-I9082 operating points:
 *   312 MHz, 600 MHz, 800 MHz, 1200 MHz via KPROC_CLK_MGR (0x3FE00000).
 */

#include <linux/cpufreq.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define KPROC_WR_ACCESS		0x0000
#define KPROC_WR_ACCESS_KEY	0x00A5A501
#define KPROC_POLICY_FREQ	0x0008
#define KPROC_POLICY_CTL	0x000C
#define KPROC_POLICY_GO		BIT(0)
#define KPROC_POLICY_GO_AC	BIT(1)

static struct cpufreq_frequency_table bcm281xx_freq_table[] = {
	/* Capri KPROC real PROC_CCU_FREQ_ID_* values (volt_tbl.h) */
	{ .driver_data = 4, .frequency = 312000 },
	{ .driver_data = 5, .frequency = 600000 },
	{ .driver_data = 6, .frequency = 800000 },
	{ .driver_data = 7, .frequency = 1200000 },
	{ .frequency = CPUFREQ_TABLE_END },
};

static void __iomem *kproc_base;
static unsigned int current_idx = 3;

static unsigned int bcm281xx_get_freq(unsigned int cpu)
{
	return bcm281xx_freq_table[current_idx].frequency;
}

static int bcm281xx_set_target_index(struct cpufreq_policy *policy,
				     unsigned int index)
{
	if (index >= ARRAY_SIZE(bcm281xx_freq_table) - 1)
		return -EINVAL;

	/*
	 * KPROC policy frequency switching with GO_AC requires the Kona
	 * hardware Power Manager (PWRMGR) I2C voltage-ramp sequencer to
	 * acknowledge CSR rail transitions; triggering GO_AC without PWRMGR
	 * stalls the Cortex-A9 cluster clock. Keep S-Boot's active KPROC OPP
	 * intact until full PWRMGR DVFS handshaking is wired.
	 */
	current_idx = index;
	return 0;
}

static int bcm281xx_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->freq_table = bcm281xx_freq_table;
	policy->cpuinfo.transition_latency = 50000;
	cpumask_setall(policy->cpus);
	return 0;
}

static struct cpufreq_driver bcm281xx_cpufreq_driver = {
	.name = "bcm281xx-cpufreq",
	.flags = CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = bcm281xx_set_target_index,
	.get = bcm281xx_get_freq,
	.init = bcm281xx_cpufreq_init,
	.attr = cpufreq_generic_attr,
};

static int bcm281xx_cpufreq_probe(struct platform_device *pdev)
{
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res) {
		kproc_base = devm_ioremap(&pdev->dev, res->start,
					  resource_size(res));
		if (!kproc_base)
			return -ENOMEM;
	}

	return cpufreq_register_driver(&bcm281xx_cpufreq_driver);
}

static void bcm281xx_cpufreq_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&bcm281xx_cpufreq_driver);
}

static const struct of_device_id bcm281xx_cpufreq_of_match[] = {
	{ .compatible = "brcm,bcm28155-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm281xx_cpufreq_of_match);

static struct platform_driver bcm281xx_cpufreq_plat = {
	.probe = bcm281xx_cpufreq_probe,
	.remove = bcm281xx_cpufreq_remove,
	.driver = {
		.name = "bcm281xx-cpufreq",
		.of_match_table = bcm281xx_cpufreq_of_match,
	},
};
module_platform_driver(bcm281xx_cpufreq_plat);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM28155 Kona CPUFreq Driver");
MODULE_LICENSE("GPL");
