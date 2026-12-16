// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM281xx (Kona / Capri) SoC Thermal Monitor (TMON) Driver.
 *
 * Ported from Samsung GT-I9082 3.0 kona-tmon.c to the modern Linux thermal
 * framework (thermal_of) with CCF clock gating and hardware critical reset.
 *
 * Hardware block: 0x34008000 (TMON_BASE_ADDR), GIC_SPI 183
 * Silicon formula: T(mC) = 416000 - (552 * raw_10bit)
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#define TMON_CFG_ENABLE			0x00
#define TMON_CFG_CTRL			0x04
#define TMON_CFG_INT_THRESH		0x08
#define TMON_CFG_RST_THRESH		0x0c
#define TMON_CFG_INTERVAL_VAL		0x10
#define TMON_CFG_CLR_INT		0x14
#define TMON_CFG_CLR_INT_MASK		BIT(0)
#define TMON_CFG_RST_EN			0x18
#define TMON_CFG_RST_EN_MASK		BIT(0)
#define TMON_TEMP_VAL			0x1c
#define TMON_TEMP_VAL_MASK		0x3ff
#define TMON_CFG_SUPP_MODE		0x20
#define TMON_CFG_ANA_VTMON_CTRL		0x24

#define TMON_DEFAULT_INT_TEMP_MC	85000
#define TMON_DEFAULT_CRIT_TEMP_MC	105000
#define TMON_DEFAULT_INTERVAL_MS	500

struct bcm281xx_thermal {
	struct device *dev;
	void __iomem *regs;
	struct clk *apb_clk;
	struct clk *tmon_clk;
	struct thermal_zone_device *tz;
	int irq;
	int int_temp_mc;
	int crit_temp_mc;
};

static inline int bcm281xx_raw_to_mc(u32 raw)
{
	return 416000 - (552 * (int)(raw & TMON_TEMP_VAL_MASK));
}

static inline u32 bcm281xx_mc_to_raw(int temp_mc)
{
	int raw = (416000 - temp_mc) / 552;

	if (raw < 0)
		return 0;
	if (raw > TMON_TEMP_VAL_MASK)
		return TMON_TEMP_VAL_MASK;
	return (u32)raw;
}

static void bcm281xx_tmon_hw_init(struct bcm281xx_thermal *priv)
{
	/* Leave hardware sampling interval at chip default (10-bit field); program thresholds. */
	writel_relaxed(bcm281xx_mc_to_raw(priv->int_temp_mc),
		       priv->regs + TMON_CFG_INT_THRESH);
	writel_relaxed(bcm281xx_mc_to_raw(priv->crit_temp_mc),
		       priv->regs + TMON_CFG_RST_THRESH);
	writel_relaxed(TMON_CFG_CLR_INT_MASK, priv->regs + TMON_CFG_CLR_INT);
	writel_relaxed(TMON_CFG_RST_EN_MASK, priv->regs + TMON_CFG_RST_EN);
}

static int bcm281xx_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct bcm281xx_thermal *priv = thermal_zone_device_priv(tz);
	u32 raw = readl_relaxed(priv->regs + TMON_TEMP_VAL) & TMON_TEMP_VAL_MASK;

	*temp = bcm281xx_raw_to_mc(raw);
	return 0;
}

static int bcm281xx_thermal_set_trips(struct thermal_zone_device *tz,
				      int low, int high)
{
	struct bcm281xx_thermal *priv = thermal_zone_device_priv(tz);

	if (high < INT_MAX)
		priv->int_temp_mc = clamp(high, 40000, priv->crit_temp_mc - 2000);
	else
		priv->int_temp_mc = priv->crit_temp_mc;

	writel_relaxed(bcm281xx_mc_to_raw(priv->int_temp_mc),
		       priv->regs + TMON_CFG_INT_THRESH);
	writel_relaxed(TMON_CFG_CLR_INT_MASK,
		       priv->regs + TMON_CFG_CLR_INT);
	return 0;
}

static const struct thermal_zone_device_ops bcm281xx_thermal_ops = {
	.get_temp = bcm281xx_thermal_get_temp,
	.set_trips = bcm281xx_thermal_set_trips,
};

static irqreturn_t bcm281xx_thermal_irq(int irq, void *data)
{
	struct bcm281xx_thermal *priv = data;

	writel_relaxed(TMON_CFG_CLR_INT_MASK, priv->regs + TMON_CFG_CLR_INT);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t bcm281xx_thermal_irq_thread(int irq, void *data)
{
	struct bcm281xx_thermal *priv = data;

	if (priv->tz)
		thermal_zone_device_update(priv->tz, THERMAL_EVENT_UNSPECIFIED);
	return IRQ_HANDLED;
}

static void bcm281xx_clk_disable_action(void *data)
{
	clk_disable_unprepare(data);
}

static int bcm281xx_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcm281xx_thermal *priv;
	int temp_mc = 0;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->int_temp_mc = TMON_DEFAULT_INT_TEMP_MC;
	priv->crit_temp_mc = TMON_DEFAULT_CRIT_TEMP_MC;

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return PTR_ERR(priv->regs);

	priv->apb_clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(priv->apb_clk))
		return dev_err_probe(dev, PTR_ERR(priv->apb_clk),
				     "failed to get apb clock\n");

	priv->tmon_clk = devm_clk_get(dev, "tmon");
	if (IS_ERR(priv->tmon_clk))
		return dev_err_probe(dev, PTR_ERR(priv->tmon_clk),
				     "failed to get tmon clock\n");

	clk_set_rate(priv->tmon_clk, 1000000);
	ret = clk_prepare_enable(priv->tmon_clk);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, bcm281xx_clk_disable_action,
				       priv->tmon_clk);
	if (ret)
		return ret;

	bcm281xx_tmon_hw_init(priv);

	priv->tz = devm_thermal_of_zone_register(dev, 0, priv,
						 &bcm281xx_thermal_ops);
	if (IS_ERR(priv->tz))
		return dev_err_probe(dev, PTR_ERR(priv->tz),
				     "failed to register thermal zone\n");

	priv->irq = platform_get_irq_optional(pdev, 0);
	if (priv->irq > 0) {
		ret = devm_request_threaded_irq(dev, priv->irq,
						bcm281xx_thermal_irq,
						bcm281xx_thermal_irq_thread,
						IRQF_ONESHOT,
						dev_name(dev), priv);
		if (ret)
			dev_warn(dev, "IRQ %d request failed (%d), polling only\n",
				 priv->irq, ret);
	}

	platform_set_drvdata(pdev, priv);
	bcm281xx_thermal_get_temp(priv->tz, &temp_mc);
	dev_info(dev, "Broadcom BCM281xx TMON ready (SoC temp=%d.%03d C)\n",
		 temp_mc / 1000, abs(temp_mc % 1000));
	return 0;
}

static int bcm281xx_thermal_suspend(struct device *dev)
{
	struct bcm281xx_thermal *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->tmon_clk);
	clk_disable_unprepare(priv->apb_clk);
	return 0;
}

static int bcm281xx_thermal_resume(struct device *dev)
{
	struct bcm281xx_thermal *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->apb_clk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(priv->tmon_clk);
	if (ret) {
		clk_disable_unprepare(priv->apb_clk);
		return ret;
	}
	bcm281xx_tmon_hw_init(priv);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bcm281xx_thermal_pm_ops,
				bcm281xx_thermal_suspend,
				bcm281xx_thermal_resume);

static const struct of_device_id bcm281xx_thermal_of_match[] = {
	{ .compatible = "brcm,bcm28155-thermal" },
	{ .compatible = "brcm,bcm11351-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm281xx_thermal_of_match);

static struct platform_driver bcm281xx_thermal_driver = {
	.probe = bcm281xx_thermal_probe,
	.driver = {
		.name = "bcm281xx-thermal",
		.of_match_table = bcm281xx_thermal_of_match,
		.pm = pm_sleep_ptr(&bcm281xx_thermal_pm_ops),
	},
};
module_platform_driver(bcm281xx_thermal_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM281xx Kona SoC Thermal Monitor Driver");
MODULE_LICENSE("GPL");
