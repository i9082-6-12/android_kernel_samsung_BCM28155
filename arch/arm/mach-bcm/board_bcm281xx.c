// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2012-2014 Broadcom Corporation

#include <linux/clocksource.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include <asm/cacheflush.h>
#include <asm/mach/arch.h>
#include <asm/outercache.h>

#include "kona_l2_cache.h"

#define SECWD2_BASE_PHYS		0x35002f40
#define GICDIST_BASE_PHYS		0x3ff01000
#define SECWDOG_OFFSET			0x00000000
#define SECWDOG_RESERVED_MASK		0xe2000000
#define SECWDOG_WD_LOAD_FLAG_MASK	0x10000000
#define SECWDOG_EN_MASK			0x08000000
#define SECWDOG_SRSTEN_MASK		0x04000000
#define SECWDOG_CLKS_SHIFT		20
#define SECWDOG_COUNT_SHIFT		0

/* Samsung Capri (BCM28155) S-Boot reboot-mode SRAM mailbox (0x34053FE0..FF0) */
#define CAPRI_SEC_SRAM_PAGE		0x34053000
#define CAPRI_SEC_DEBUG_MAGIC_OFF	0xfe0
#define CAPRI_BROADCOM_INFORM2_OFF	0xfec
#define CAPRI_BROADCOM_INFORM3_OFF	0xff0
#define SEC_REBOOT_NO_LPM_MAGIC		0x12345678U
#define SEC_REBOOT_MODE_PREFIX		0x12345670U
#define SEC_REBOOT_MODE_NONE		0U
#define SEC_REBOOT_MODE_DOWNLOAD	1U
#define SEC_REBOOT_MODE_UPLOAD		2U
#define SEC_REBOOT_MODE_CHARGING	3U
#define SEC_REBOOT_MODE_RECOVERY	4U
#define SEC_REBOOT_MODE_FOTA		5U

static void __iomem *bcm281xx_sec_sram;
static void __iomem *bcm281xx_secwd2;
static void __iomem *bcm281xx_gicd;

static void bcm281xx_write_reboot_reason(const char *cmd)
{
	u32 mode = SEC_REBOOT_MODE_NONE;

	if (!bcm281xx_sec_sram)
		return;

	if (cmd) {
		if (strstr(cmd, "recovery"))
			mode = SEC_REBOOT_MODE_RECOVERY;
		else if (strstr(cmd, "download") ||
			 strstr(cmd, "bootloader") ||
			 strstr(cmd, "fastboot"))
			mode = SEC_REBOOT_MODE_DOWNLOAD;
		else if (strstr(cmd, "fota"))
			mode = SEC_REBOOT_MODE_FOTA;
		else if (strstr(cmd, "upload"))
			mode = SEC_REBOOT_MODE_UPLOAD;
	}

	writel_relaxed(0, bcm281xx_sec_sram + CAPRI_SEC_DEBUG_MAGIC_OFF);
	writel_relaxed(SEC_REBOOT_NO_LPM_MAGIC,
		       bcm281xx_sec_sram + CAPRI_BROADCOM_INFORM2_OFF);
	writel_relaxed(SEC_REBOOT_MODE_PREFIX | mode,
		       bcm281xx_sec_sram + CAPRI_BROADCOM_INFORM3_OFF);
	wmb();
	pr_emerg("bcm281xx: reboot cmd='%s' inform2=0x%08x inform3=0x%08x\n",
		 cmd ? cmd : "",
		 readl_relaxed(bcm281xx_sec_sram + CAPRI_BROADCOM_INFORM2_OFF),
		 readl_relaxed(bcm281xx_sec_sram + CAPRI_BROADCOM_INFORM3_OFF));
}

static void bcm281xx_restart(enum reboot_mode mode, const char *cmd)
{
	uint32_t val;
	int i;

	local_irq_disable();
	local_fiq_disable();

	bcm281xx_write_reboot_reason(cmd);

	flush_cache_all();
	outer_flush_all();

	if (bcm281xx_gicd)
		writel_relaxed(0, bcm281xx_gicd);

	if (!bcm281xx_secwd2) {
		pr_emerg("bcm281xx: SECWD2 not mapped\n");
		while (1)
			cpu_relax();
	}

	/*
	 * Trigger Capri SECWD2 reset matching kernel 3.0 plat-kona/system.h:
	 * CLKS is a 4-bit field (0x8 = ~62ms timeout); using 0x15 overflows
	 * into reserved bits and hangs the reboot path.
	 */
	for (i = 0; i < 1000; i++) {
		val = readl(bcm281xx_secwd2 + SECWDOG_OFFSET);
		if (!(val & SECWDOG_WD_LOAD_FLAG_MASK))
			break;
		udelay(10);
	}
	val &= SECWDOG_RESERVED_MASK | SECWDOG_WD_LOAD_FLAG_MASK;
	val |= SECWDOG_EN_MASK | SECWDOG_SRSTEN_MASK |
		(0x8 << SECWDOG_CLKS_SHIFT) |
		(0x8 << SECWDOG_COUNT_SHIFT);
	writel(val, bcm281xx_secwd2 + SECWDOG_OFFSET);
	wmb();

	/* Wait for reset */
	while (1)
		cpu_relax();
}

#define SCU_BASE_PHYS			0x3ff00000
#define SCU_CONTROL_OFFSET		0x00000000
#define SCU_CONTROL_STANDBY_EN		BIT(5)

static void __init bcm281xx_init(void)
{
	void __iomem *scu;

	/* Pre-map restart MMIO regions at boot so atomic restart never calls ioremap */
	bcm281xx_sec_sram = ioremap(CAPRI_SEC_SRAM_PAGE, SZ_4K);
	bcm281xx_secwd2 = ioremap(SECWD2_BASE_PHYS, SZ_4K);
	bcm281xx_gicd = ioremap(GICDIST_BASE_PHYS, SZ_4K);

	/*
	 * Clear SCU_STANDBY_EN before enabling PL310 L2 cache. On BCM28155,
	 * leaving SCU standby enabled causes the L2 cache to hang when both
	 * Cortex-A9 cores enter WFI simultaneously.
	 */
	scu = ioremap(SCU_BASE_PHYS, SZ_4K);
	if (scu) {
		u32 val = readl(scu + SCU_CONTROL_OFFSET);

		val &= ~SCU_CONTROL_STANDBY_EN;
		writel(val, scu + SCU_CONTROL_OFFSET);
		pr_info("SCU: Disabled Standby Mode (SCU_CONTROL=0x%08x)\n",
			readl(scu + SCU_CONTROL_OFFSET));
		iounmap(scu);
	}

	kona_l2_cache_init();
}

static const char * const bcm281xx_dt_compat[] = {
	"brcm,bcm11351",	/* Have to use the first number upstreamed */
	NULL,
};

DT_MACHINE_START(BCM281XX_DT, "BCM281xx Broadcom Application Processor")
	.init_machine = bcm281xx_init,
	.restart = bcm281xx_restart,
	.dt_compat = bcm281xx_dt_compat,
MACHINE_END
