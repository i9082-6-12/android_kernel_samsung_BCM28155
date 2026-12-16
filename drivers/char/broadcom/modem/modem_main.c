// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modern Linux 6.12 Device-Tree Platform Driver for Broadcom BCM28155 (Capri)
 * Cellular Modem / FUSE IPC / XDR-RPC / SysRPC / Dual-SIM / RMNET / Security / VSP.
 *
 * Maps DT MMIO resources (BINTC, BMODEM_SYSCFG, ITCM, DTCM, AP-CP IPC SHM),
 * acquires GIC_SPI 167 (IRQ_IPC_C2A) and BCM59056 SIM1/SIM2 regulators, releases
 * the SBL-loaded Cortex-R4 cellular processor, and initializes all FUSE modem
 * services in strict dependency order inside a single loadable module (brcm_modem.ko).
 */

#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/broadcom/bcm_modem_dt.h>

struct bcm_modem_dt_info g_bcm_modem_dt;

static bool ap_only_boot;
module_param(ap_only_boot, bool, 0444);
MODULE_PARM_DESC(ap_only_boot, "Skip waiting for CP IPC handshake (AP-only mode)");

static int bcm_modem_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	int ret;

	memset(&g_bcm_modem_dt, 0, sizeof(g_bcm_modem_dt));
	g_bcm_modem_dt.dev = dev;
	g_bcm_modem_dt.ap_only_boot = ap_only_boot;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "bintc");
	if (!res)
		return -EINVAL;
	g_bcm_modem_dt.bintc_base = devm_ioremap(dev, res->start,
						 resource_size(res));
	if (!g_bcm_modem_dt.bintc_base)
		return -ENOMEM;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "bmodem_syscfg");
	if (res)
		g_bcm_modem_dt.bmodem_syscfg_base = devm_ioremap(dev, res->start,
								 resource_size(res));

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "modem_itcm");
	if (res)
		g_bcm_modem_dt.modem_itcm_base = devm_ioremap(dev, res->start,
							      resource_size(res));

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "modem_dtcm");
	if (res)
		g_bcm_modem_dt.modem_dtcm_base = devm_ioremap(dev, res->start,
							      resource_size(res));

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ipc_shm");
	if (!res)
		return -EINVAL;
	g_bcm_modem_dt.ipc_shm_phys = res->start;
	g_bcm_modem_dt.ipc_shm_size = resource_size(res);
	g_bcm_modem_dt.ipc_shm_base = devm_ioremap(dev, res->start,
						   resource_size(res));
	if (!g_bcm_modem_dt.ipc_shm_base)
		return -ENOMEM;

	g_bcm_modem_dt.ipc_c2a_irq = platform_get_irq(pdev, 0);
	if (g_bcm_modem_dt.ipc_c2a_irq < 0)
		return g_bcm_modem_dt.ipc_c2a_irq;

	g_bcm_modem_dt.sim1_reg = devm_regulator_get_optional(dev, "sim1");
	if (IS_ERR(g_bcm_modem_dt.sim1_reg)) {
		dev_warn(dev, "sim1 regulator unavailable (%ld)\n",
			 PTR_ERR(g_bcm_modem_dt.sim1_reg));
		g_bcm_modem_dt.sim1_reg = NULL;
	}

	g_bcm_modem_dt.sim2_reg = devm_regulator_get_optional(dev, "sim2");
	if (IS_ERR(g_bcm_modem_dt.sim2_reg)) {
		dev_warn(dev, "sim2 regulator unavailable (%ld)\n",
			 PTR_ERR(g_bcm_modem_dt.sim2_reg));
		g_bcm_modem_dt.sim2_reg = NULL;
	}

	dev_info(dev,
		 "Broadcom BCM28155 Modem probing (IPC SHM 0x%pa+%zu KiB, IRQ %d, sim1=%s sim2=%s)\n",
		 &g_bcm_modem_dt.ipc_shm_phys,
		 g_bcm_modem_dt.ipc_shm_size >> 10,
		 g_bcm_modem_dt.ipc_c2a_irq,
		 g_bcm_modem_dt.sim1_reg ? "ok" : "none",
		 g_bcm_modem_dt.sim2_reg ? "ok" : "none");

	/* 1. Release SBL-loaded Cortex-R4 cellular processor unless AP-only */
	if (!g_bcm_modem_dt.ap_only_boot) {
		ret = bcm_modem_comms_start(0);
		if (ret)
			dev_warn(dev, "Comms_Start returned %d (continuing)\n", ret);
		else
			g_bcm_modem_dt.cp_started = true;
	}

	/* 2. Core AP-CP Shared Memory IPC + Doorbell + /dev/bcm_fuse_ipc */
	ret = bcm_modem_ipc_init();
	if (ret) {
		dev_err(dev, "FUSE IPC init failed: %d\n", ret);
		return ret;
	}

	/* 3. Modem Sysparm shared calibration RAM */
	ret = bcm_modem_sysparm_init();
	if (ret)
		dev_warn(dev, "Sysparm init returned %d (non-fatal)\n", ret);

	/* 4. XDR/RPC Transport + /dev/bcm_irpc + /dev/bcm_rpc */
	ret = bcm_modem_rpc_init();
	if (ret) {
		dev_err(dev, "FUSE RPC init failed: %d\n", ret);
		goto err_ipc;
	}

	/* 5. SysRPC (Dual-SIM LDO + CP system callbacks) */
	ret = bcm_modem_sysrpc_init();
	if (ret)
		dev_warn(dev, "SysRPC init returned %d\n", ret);

	/* 6. Cellular Data Netdev (rmnet0.. + /proc/bcm_fuse_net_config) */
	ret = bcm_modem_net_init();
	if (ret)
		dev_warn(dev, "FUSE Net (rmnet) init returned %d\n", ret);

	/* 7. Modem Security / SIM lock / SMC (/dev/bcm_security) */
	ret = bcm_modem_security_init();
	if (ret)
		dev_warn(dev, "Security init returned %d\n", ret);

	/* 8. Virtual Serial Port (/dev/bcm_vsp) */
	ret = bcm_modem_vsp_init();
	if (ret)
		dev_warn(dev, "VSP init returned %d\n", ret);

	/* 9. PMU ADC -> CP RPC periodic telemetry bridge */
	bcm_modem_pmu_rpc_init();

	dev_info(dev, "Broadcom BCM28155 Capri Modem/IPC/RPC/RMNET/SIM stack ready\n");
	return 0;

err_ipc:
	bcm_modem_ipc_exit();
	return ret;
}

static void bcm_modem_remove(struct platform_device *pdev)
{
	bcm_modem_pmu_rpc_exit();
	bcm_modem_vsp_exit();
	bcm_modem_security_exit();
	bcm_modem_net_exit();
	bcm_modem_sysrpc_exit();
	bcm_modem_rpc_exit();
	bcm_modem_ipc_exit();
}

static int bcm_modem_suspend(struct device *dev)
{
	bcm_modem_rpc_suspend(true);
	return 0;
}

static int bcm_modem_resume(struct device *dev)
{
	bcm_modem_rpc_suspend(false);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bcm_modem_pm_ops,
				bcm_modem_suspend, bcm_modem_resume);

static const struct of_device_id bcm_modem_of_match[] = {
	{ .compatible = "brcm,bcm28155-modem" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm_modem_of_match);

static struct platform_driver bcm_modem_driver = {
	.probe = bcm_modem_probe,
	.remove = bcm_modem_remove,
	.driver = {
		.name = "bcm28155-modem",
		.of_match_table = bcm_modem_of_match,
		.pm = pm_sleep_ptr(&bcm_modem_pm_ops),
	},
};
module_platform_driver(bcm_modem_driver);

MODULE_AUTHOR("Broadcom / Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM28155 Capri Cellular Modem / FUSE IPC / RIL Stack");
MODULE_LICENSE("GPL");
