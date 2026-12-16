/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _BCM_MODEM_IRQS_H_
#define _BCM_MODEM_IRQS_H_

#include <linux/broadcom/bcm_modem_dt.h>

#define IRQ_IPC_A2C		235
#define IRQ_IPC_C2A		(g_bcm_modem_dt.ipc_c2a_irq)
#define IRQ_IPC_C2A_BINTC	279

void intc_trigger_softirq(unsigned int irq);

#endif /* _BCM_MODEM_IRQS_H_ */
