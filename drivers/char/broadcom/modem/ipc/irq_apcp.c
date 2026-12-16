// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM28155 (Capri) AP->CP BINTC Software Interrupt Doorbell.
 * Writes BINTC_ISWIR0/ISWIR1 at DT-mapped BINTC base (0x3A050000).
 */

#include <linux/io.h>
#include <linux/spinlock.h>
#include <mach/io_map.h>
#include <mach/irqs.h>
#include <mach/rdb/brcm_rdb_bintc.h>

#define NUM_KONAIRQs		224
#define FIRST_BMIRQ		NUM_KONAIRQs
#define IRQ_TO_BMIRQ(irq)	((irq) - FIRST_BMIRQ)

static DEFINE_SPINLOCK(bintc_lock);

void intc_trigger_softirq(unsigned int irq)
{
	void __iomem *base = KONA_BINTC_BASE_ADDR;
	unsigned int birq = IRQ_TO_BMIRQ(irq);
	unsigned long flags;

	if (!base)
		return;

	spin_lock_irqsave(&bintc_lock, flags);
	if (birq >= 32)
		writel(1U << (birq - 32), base + BINTC_ISWIR1_OFFSET);
	else
		writel(1U << birq, base + BINTC_ISWIR0_OFFSET);
	spin_unlock_irqrestore(&bintc_lock, flags);
}
