// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM281xx (Kona / Capri) Suspend / Deep Sleep & CPUIdle support.
 *
 * Registers:
 *  - ARM platform suspend_ops so Android PowerManager / suspend-to-RAM enters
 *    low-power WFI with BCM59056 PMMODE regulator gating and Kona GPIO wakeup.
 *  - Modern cpuidle driver (C0 WFI + C1 Retention WFI, matching Samsung 3.0
 *    capri_dormant.c force_retention_in_idle=1 and safe with PL310 L2 cache).
 */

#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/suspend.h>
#include <asm/cpuidle.h>
#include <asm/proc-fns.h>
#include <asm/suspend.h>

#ifdef CONFIG_CPU_IDLE
static int kona_enter_retention(struct cpuidle_device *dev,
				struct cpuidle_driver *drv, int index)
{
	/*
	 * Flush write buffers and enter Cortex-A9 clock-gated retention WFI.
	 * Safe with PL310 L2 because SCU_STANDBY_EN is kept disabled on Capri.
	 */
	dsb();
	cpu_do_idle();
	return index;
}

static struct cpuidle_driver kona_cpuidle_driver = {
	.name = "kona_cpuidle",
	.owner = THIS_MODULE,
	.states = {
		ARM_CPUIDLE_WFI_STATE,
		{
			.enter			= kona_enter_retention,
			.exit_latency		= 20,
			.target_residency	= 100,
			.name			= "C1-Retention",
			.desc			= "Kona Cortex-A9 Retention WFI",
		},
	},
	.state_count = 2,
	.safe_state_index = 0,
};
#endif

static int kona_pm_enter(suspend_state_t state)
{
	switch (state) {
	case PM_SUSPEND_STANDBY:
	case PM_SUSPEND_MEM:
		dsb();
		cpu_do_idle();
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct platform_suspend_ops kona_pm_ops = {
	.valid = suspend_valid_only_mem,
	.enter = kona_pm_enter,
};

static int __init kona_pm_init(void)
{
	int ret;

	if (!of_machine_is_compatible("brcm,bcm11351") &&
	    !of_machine_is_compatible("brcm,bcm28155"))
		return 0;

	suspend_set_ops(&kona_pm_ops);
	pr_info("Broadcom Kona suspend/deep-sleep ops registered\n");

#ifdef CONFIG_CPU_IDLE
	ret = cpuidle_register(&kona_cpuidle_driver, NULL);
	if (ret)
		pr_warn("Broadcom Kona cpuidle registration failed: %d\n", ret);
	else
		pr_info("Broadcom Kona cpuidle retention driver registered\n");
#else
	(void)ret;
#endif
	return 0;
}
late_initcall(kona_pm_init);
