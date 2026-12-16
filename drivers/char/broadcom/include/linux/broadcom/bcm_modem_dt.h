/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _BCM_MODEM_DT_H_
#define _BCM_MODEM_DT_H_

#include <linux/types.h>
#include <linux/device.h>
#include <linux/regulator/consumer.h>

struct bcm_modem_dt_info {
	struct device *dev;
	void __iomem *bintc_base;
	void __iomem *bmodem_syscfg_base;
	void __iomem *modem_itcm_base;
	void __iomem *modem_dtcm_base;
	void __iomem *ipc_shm_base;
	phys_addr_t ipc_shm_phys;
	size_t ipc_shm_size;
	int ipc_c2a_irq;
	struct regulator *sim1_reg;
	struct regulator *sim2_reg;
	bool ap_only_boot;
	bool cp_started;
};

extern struct bcm_modem_dt_info g_bcm_modem_dt;

/* Subsystem init/exit entry points called in strict order by modem_main.c */
int bcm_modem_comms_start(int is_reset);
int bcm_modem_ipc_init(void);
void bcm_modem_ipc_exit(void);
int bcm_modem_sysparm_init(void);
int bcm_modem_rpc_init(void);
void bcm_modem_rpc_exit(void);
int bcm_modem_sysrpc_init(void);
void bcm_modem_sysrpc_exit(void);
int bcm_modem_net_init(void);
void bcm_modem_net_exit(void);
int bcm_modem_security_init(void);
void bcm_modem_security_exit(void);
int bcm_modem_vsp_init(void);
void bcm_modem_vsp_exit(void);
int bcm_modem_pmu_rpc_init(void);
void bcm_modem_pmu_rpc_exit(void);
void bcm_modem_rpc_suspend(bool enter_sleep);

#endif /* _BCM_MODEM_DT_H_ */
