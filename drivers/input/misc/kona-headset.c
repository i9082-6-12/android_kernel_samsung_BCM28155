// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom Kona (BCM28155) 3.5mm Headset Jack & ACI/AUXMIC Multi-Button Driver.
 *
 * Ported from Samsung GT-I9082 3.0 kona_headset_multi_button.c + chal_aci.c
 * to modern Linux 6.12 (gpiod, extcon, input_dev, regulator, CCF clocks).
 *
 * Hardware on GT-I9082 (Baffin):
 *   - AUXMIC / ACI MMIO : 0x3500E000 (clock: aon_ccu aci_apb)
 *   - Jack detect GPIO  : GPIO 12 (active low on Baffin: hs_default_state = 1)
 *   - Button press IRQ  : GIC_SPI 131 (AUXMIC COMP1)
 *   - Mic bias LDO      : BCM59056 audldo (2.9V)
 *   - ADC scaling       : 1150 mV (low range) / 2300 mV (full range) / 0x3FC
 *   - Type thresholds   : < 750 mV = 3-pole Headphone, >= 750 mV = 4-pole Headset
 *   - Button thresholds : 0..99 mV = KEY_MEDIA, 100..240 mV = KEY_VOLUMEUP,
 *                         241..550 mV = KEY_VOLUMEDOWN
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/extcon-provider.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

/* AUXMIC register offsets (0x3500E000) */
#define AUXMIC_PRB_CYC			0x000
#define AUXMIC_MSR_DLY			0x004
#define AUXMIC_MSR_INTVL		0x008
#define AUXMIC_CMC			0x00c
#define AUXMIC_MIC			0x010
#define AUXMIC_AUXEN			0x014
#define AUXMIC_AUXEN_MICAUX_EN		BIT(0)
#define AUXMIC_F_PWRDWN			0x028
#define AUXMIC_F_PWRDWN_FORCE		BIT(0)

/* ACI register offsets (0x3500E000) */
#define ACI_ADCIN_SEL			0x048
#define ACI_ADC_PWD			0x04c
#define ACI_ADC_PWD_ADC1_PWD		BIT(0)
#define ACI_COMP1TH			0x050
#define ACI_COMP2TH			0x054
#define ACI_COMP1RESET			0x060
#define ACI_COMP1RESET_BY_FW		BIT(1)
#define ACI_N1				0x074
#define ACI_COMP_DOUT			0x09c
#define ACI_COMP_DOUT_COMP1		BIT(0)
#define ACI_ADC1_DOUT			0x0a0
#define ACI_ADC1_DOUT_MASK		0x3ff
#define ACI_COMP_PWD			0x0b0
#define ACI_COMP_PWD_COMP2_PWD		BIT(1)
#define ACI_COMP_PWD_COMP1_PWD		BIT(0)
#define ACI_COMPTH_SET			0x0b4
#define ACI_COMPTH_SET_COMPTH1		BIT(0)
#define ACI_MIC_BIAS			0x0c4
#define ACI_INT				0x0cc
#define ACI_INT_INV_COMP2_EN		BIT(6)
#define ACI_INT_COMP2_EN		BIT(5)
#define ACI_INT_COMP1_EN		BIT(4)
#define ACI_INT_INV_COMP2_STS		BIT(2)
#define ACI_INT_COMP2_STS		BIT(1)
#define ACI_INT_COMP1_STS		BIT(0)
#define ACI_INT_ALL_STS			(ACI_INT_INV_COMP2_STS | \
					 ACI_INT_COMP2_STS | \
					 ACI_INT_COMP1_STS)
#define ACI_ACI_CTRL			0x0d0
#define ACI_ACI_CTRL_SW_MIC_DATAB	BIT(5)
#define ACI_ACI_CTRL_SW_ACI		BIT(4)
#define ACI_ACI_CTRL_BIAS_PWRDN		BIT(0)
#define ACI_ADC_CTRL			0x0d4
#define ACI_ADC_CTRL_VREF_PWRUP		BIT(7)
#define ACI_ADC_CTRL_BIAS_PWRUP		BIT(6)
#define ACI_ADC_CTRL_FS_FULL		BIT(5)
#define ACI_ADC_CTRL_ADAPTIVE_EN	BIT(0)
#define ACI_IMR				0x410
#define ACI_IIDR			0x414

/* COMP1 button press threshold: 730 mV -> (730 * 255) / 2500 = 74 */
#define KONA_HS_COMP1_THRESH_MV		730
#define KONA_HS_COMP1_THRESH_RAW	((KONA_HS_COMP1_THRESH_MV * 255) / 2500)

#define KONA_HS_HP_MAX_MV		750
#define KONA_HS_BTN_MEDIA_MAX_MV	99
#define KONA_HS_BTN_VOLUP_MAX_MV	240
#define KONA_HS_BTN_VOLDN_MAX_MV	550

#define KONA_HS_DEBOUNCE_MS		200
#define KONA_HS_BTN_POLL_MS		40

enum kona_hs_state {
	KONA_HS_NONE = 0,
	KONA_HS_HEADPHONE,
	KONA_HS_HEADSET,
};

static const unsigned int kona_headset_cables[] = {
	EXTCON_JACK_HEADPHONE,
	EXTCON_JACK_MICROPHONE,
	EXTCON_NONE,
};

struct kona_headset {
	struct device *dev;
	void __iomem *regs;
	struct clk *aci_clk;
	struct regulator *micbias;
	struct gpio_desc *det_gpio;
	struct input_dev *input;
	struct extcon_dev *edev;
	struct mutex lock;

	int det_irq;
	int comp1_irq;
	enum kona_hs_state state;
	unsigned int active_key;
	bool micbias_on;

	struct delayed_work detect_work;
	struct delayed_work button_work;
};

static void kona_hs_comp1_enable(struct kona_headset *hs, bool enable)
{
	if (enable) {
		/* Power up COMP1 (keep COMP2 powered down), load threshold & reset filter */
		writel_relaxed(ACI_COMP_PWD_COMP2_PWD, hs->regs + ACI_COMP_PWD);
		writel_relaxed(KONA_HS_COMP1_THRESH_RAW, hs->regs + ACI_COMP1TH);
		writel_relaxed(ACI_COMPTH_SET_COMPTH1, hs->regs + ACI_COMPTH_SET);
		writel_relaxed(0, hs->regs + ACI_COMPTH_SET);
		writel_relaxed(ACI_COMP1RESET_BY_FW, hs->regs + ACI_COMP1RESET);
		writel_relaxed(0, hs->regs + ACI_COMP1RESET);

		/* Acknowledge any stale status bit before unmasking COMP1 IRQ */
		writel_relaxed(ACI_INT_COMP1_STS, hs->regs + ACI_INT);
		writel_relaxed(ACI_INT_COMP1_EN, hs->regs + ACI_INT);
	} else {
		writel_relaxed(0, hs->regs + ACI_INT);
		writel_relaxed(ACI_INT_ALL_STS, hs->regs + ACI_INT);
		writel_relaxed(ACI_COMP_PWD_COMP1_PWD | ACI_COMP_PWD_COMP2_PWD,
			       hs->regs + ACI_COMP_PWD);
	}
}

static void kona_hs_micbias_set(struct kona_headset *hs, bool on)
{
	u32 val;

	if (hs->micbias_on == on)
		return;

	if (on) {
		if (hs->micbias) {
			int ret = regulator_enable(hs->micbias);

			if (ret)
				dev_warn(hs->dev, "micbias enable failed: %d\n", ret);
		}

		/* Power up AUXMIC continuous mode + ACI VREF/BIAS + full-range ADC1 */
		writel_relaxed(0, hs->regs + AUXMIC_F_PWRDWN);
		writel_relaxed(0x01, hs->regs + AUXMIC_CMC);
		writel_relaxed(0, hs->regs + ACI_MIC_BIAS);
		writel_relaxed(AUXMIC_AUXEN_MICAUX_EN, hs->regs + AUXMIC_AUXEN);

		val = ACI_ADC_CTRL_VREF_PWRUP | ACI_ADC_CTRL_BIAS_PWRUP |
		      ACI_ADC_CTRL_FS_FULL | ACI_ADC_CTRL_ADAPTIVE_EN;
		writel_relaxed(val, hs->regs + ACI_ADC_CTRL);

		val = readl_relaxed(hs->regs + ACI_ACI_CTRL);
		val &= ~(ACI_ACI_CTRL_BIAS_PWRDN | ACI_ACI_CTRL_SW_ACI);
		val |= ACI_ACI_CTRL_SW_MIC_DATAB;
		writel_relaxed(val, hs->regs + ACI_ACI_CTRL);

		/* Enable ADC1 with Kona filter N=11 */
		writel_relaxed(0x0b, hs->regs + ACI_N1);
		writel_relaxed(0x01, hs->regs + ACI_ADCIN_SEL);
		writel_relaxed(0, hs->regs + ACI_ADC_PWD);
		msleep(30);
	} else {
		/* Mask all ACI interrupts and power down comparators, ADC, and AUXMIC */
		kona_hs_comp1_enable(hs, false);
		writel_relaxed(ACI_ADC_PWD_ADC1_PWD, hs->regs + ACI_ADC_PWD);
		writel_relaxed(0, hs->regs + AUXMIC_AUXEN);
		writel_relaxed(AUXMIC_F_PWRDWN_FORCE, hs->regs + AUXMIC_F_PWRDWN);

		val = readl_relaxed(hs->regs + ACI_ACI_CTRL);
		val |= ACI_ACI_CTRL_BIAS_PWRDN;
		writel_relaxed(val, hs->regs + ACI_ACI_CTRL);
		writel_relaxed(0, hs->regs + ACI_ADC_CTRL);

		if (hs->micbias)
			regulator_disable(hs->micbias);
	}

	hs->micbias_on = on;
}

static int kona_hs_read_adc_mv(struct kona_headset *hs)
{
	u32 samples[5];
	u32 min_v = U32_MAX, max_v = 0, sum = 0;
	u32 ctrl, raw;
	int i, valid = 0;

	ctrl = readl_relaxed(hs->regs + ACI_ADC_CTRL);
	for (i = 0; i < ARRAY_SIZE(samples); i++) {
		raw = readl_relaxed(hs->regs + ACI_ADC1_DOUT) & ACI_ADC1_DOUT_MASK;
		if (raw >= (ACI_ADC1_DOUT_MASK & ~0x3U)) {
			usleep_range(1000, 2000);
			continue;
		}
		samples[valid++] = raw;
		if (raw < min_v)
			min_v = raw;
		if (raw > max_v)
			max_v = raw;
		sum += raw;
		usleep_range(1000, 2000);
	}

	if (!valid)
		return -EIO;

	if (valid >= 3)
		raw = (sum - min_v - max_v) / (valid - 2);
	else
		raw = sum / valid;

	if (ctrl & ACI_ADC_CTRL_FS_FULL)
		return (int)((2300UL * raw) / 0x3fcU);
	return (int)((1150UL * raw) / 0x3fcU);
}

static unsigned int kona_hs_mv_to_key(int mv)
{
	if (mv < 0)
		return 0;
	if (mv <= KONA_HS_BTN_MEDIA_MAX_MV)
		return KEY_MEDIA;
	if (mv <= KONA_HS_BTN_VOLUP_MAX_MV)
		return KEY_VOLUMEUP;
	if (mv <= KONA_HS_BTN_VOLDN_MAX_MV)
		return KEY_VOLUMEDOWN;
	return 0;
}

static void kona_hs_report_state(struct kona_headset *hs,
				 enum kona_hs_state new_state)
{
	bool hp = (new_state == KONA_HS_HEADPHONE || new_state == KONA_HS_HEADSET);
	bool mic = (new_state == KONA_HS_HEADSET);

	if (hs->state == new_state)
		return;

	hs->state = new_state;

	input_report_switch(hs->input, SW_HEADPHONE_INSERT, hp ? 1 : 0);
	input_report_switch(hs->input, SW_MICROPHONE_INSERT, mic ? 1 : 0);
	input_sync(hs->input);

	extcon_set_state_sync(hs->edev, EXTCON_JACK_HEADPHONE, hp);
	extcon_set_state_sync(hs->edev, EXTCON_JACK_MICROPHONE, mic);

	dev_info(hs->dev, "headset state: %s\n",
		 new_state == KONA_HS_HEADSET ? "4-pole headset (mic)" :
		 new_state == KONA_HS_HEADPHONE ? "3-pole headphone" :
		 "disconnected");
}

static void kona_hs_release_button(struct kona_headset *hs)
{
	if (hs->active_key) {
		input_report_key(hs->input, hs->active_key, 0);
		input_sync(hs->input);
		hs->active_key = 0;
	}
}

static void kona_hs_detect_work(struct work_struct *work)
{
	struct kona_headset *hs = container_of(to_delayed_work(work),
					       struct kona_headset,
					       detect_work);
	int inserted;
	int mv;

	mutex_lock(&hs->lock);

	inserted = gpiod_get_value_cansleep(hs->det_gpio);
	if (inserted <= 0) {
		cancel_delayed_work(&hs->button_work);
		kona_hs_release_button(hs);
		kona_hs_micbias_set(hs, false);
		kona_hs_report_state(hs, KONA_HS_NONE);
		mutex_unlock(&hs->lock);
		return;
	}

	/* Plugged in: enable mic bias & sample ACI ADC to distinguish 3-pole vs 4-pole */
	kona_hs_micbias_set(hs, true);
	msleep(60);
	mv = kona_hs_read_adc_mv(hs);

	if (mv >= KONA_HS_HP_MAX_MV) {
		kona_hs_report_state(hs, KONA_HS_HEADSET);
		kona_hs_comp1_enable(hs, true);
	} else {
		/* 3-pole headphones (mic shorted to GND): turn off mic bias to save power */
		kona_hs_micbias_set(hs, false);
		kona_hs_report_state(hs, KONA_HS_HEADPHONE);
	}

	mutex_unlock(&hs->lock);
}

static void kona_hs_button_work(struct work_struct *work)
{
	struct kona_headset *hs = container_of(to_delayed_work(work),
					       struct kona_headset,
					       button_work);
	int mv;
	unsigned int key;

	mutex_lock(&hs->lock);

	if (hs->state != KONA_HS_HEADSET ||
	    gpiod_get_value_cansleep(hs->det_gpio) <= 0) {
		kona_hs_release_button(hs);
		mutex_unlock(&hs->lock);
		return;
	}

	mv = kona_hs_read_adc_mv(hs);
	key = kona_hs_mv_to_key(mv);

	if (key) {
		if (!hs->active_key) {
			hs->active_key = key;
			input_report_key(hs->input, key, 1);
			input_sync(hs->input);
		}
		/* Poll while held so release is detected cleanly */
		schedule_delayed_work(&hs->button_work,
				      msecs_to_jiffies(KONA_HS_BTN_POLL_MS));
	} else {
		kona_hs_release_button(hs);
		/* Acknowledge stale COMP1 status, then re-enable COMP1 IRQ */
		writel_relaxed(ACI_INT_COMP1_STS, hs->regs + ACI_INT);
		writel_relaxed(ACI_INT_COMP1_EN, hs->regs + ACI_INT);
	}

	mutex_unlock(&hs->lock);
}

static irqreturn_t kona_hs_det_irq(int irq, void *data)
{
	struct kona_headset *hs = data;

	mod_delayed_work(system_wq, &hs->detect_work,
			 msecs_to_jiffies(KONA_HS_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static irqreturn_t kona_hs_comp1_irq(int irq, void *data)
{
	struct kona_headset *hs = data;

	/* Mask COMP1 until button work settles and re-arms */
	writel_relaxed(ACI_INT_COMP1_STS, hs->regs + ACI_INT);
	mod_delayed_work(system_wq, &hs->button_work, msecs_to_jiffies(30));
	return IRQ_HANDLED;
}

static int kona_headset_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct kona_headset *hs;
	struct resource *res;
	int ret;

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;

	hs->dev = dev;
	mutex_init(&hs->lock);
	INIT_DELAYED_WORK(&hs->detect_work, kona_hs_detect_work);
	INIT_DELAYED_WORK(&hs->button_work, kona_hs_button_work);

	/* Shared with bcm-capri-caph (mic bias block): use non-exclusive ioremap */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	hs->regs = devm_ioremap(dev, res->start, resource_size(res));
	if (!hs->regs)
		return -ENOMEM;

	hs->aci_clk = devm_clk_get_enabled(dev, "aci");
	if (IS_ERR(hs->aci_clk))
		return dev_err_probe(dev, PTR_ERR(hs->aci_clk),
				     "failed to get aci apb clock\n");

	hs->micbias = devm_regulator_get_optional(dev, "micbias");
	if (IS_ERR(hs->micbias)) {
		if (PTR_ERR(hs->micbias) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		hs->micbias = NULL;
	}

	hs->det_gpio = devm_gpiod_get(dev, "detect", GPIOD_IN);
	if (IS_ERR(hs->det_gpio))
		return dev_err_probe(dev, PTR_ERR(hs->det_gpio),
				     "failed to get headset detect gpio\n");

	hs->edev = devm_extcon_dev_allocate(dev, kona_headset_cables);
	if (IS_ERR(hs->edev))
		return PTR_ERR(hs->edev);

	ret = devm_extcon_dev_register(dev, hs->edev);
	if (ret)
		return ret;

	hs->input = devm_input_allocate_device(dev);
	if (!hs->input)
		return -ENOMEM;

	hs->input->name = "kona-headset";
	hs->input->id.bustype = BUS_HOST;
	input_set_capability(hs->input, EV_SW, SW_HEADPHONE_INSERT);
	input_set_capability(hs->input, EV_SW, SW_MICROPHONE_INSERT);
	input_set_capability(hs->input, EV_KEY, KEY_MEDIA);
	input_set_capability(hs->input, EV_KEY, KEY_VOLUMEUP);
	input_set_capability(hs->input, EV_KEY, KEY_VOLUMEDOWN);

	ret = input_register_device(hs->input);
	if (ret)
		return ret;

	/* Start with ACI/AUXMIC powered down and all interrupts masked/cleared */
	writel_relaxed(0x1ff, hs->regs + ACI_IMR);
	writel_relaxed(0x1ff, hs->regs + ACI_IIDR);
	writel_relaxed(0, hs->regs + ACI_INT);
	writel_relaxed(ACI_INT_ALL_STS, hs->regs + ACI_INT);
	writel_relaxed(ACI_COMP_PWD_COMP1_PWD | ACI_COMP_PWD_COMP2_PWD,
		       hs->regs + ACI_COMP_PWD);
	writel_relaxed(ACI_ADC_PWD_ADC1_PWD, hs->regs + ACI_ADC_PWD);
	writel_relaxed(AUXMIC_F_PWRDWN_FORCE, hs->regs + AUXMIC_F_PWRDWN);

	hs->det_irq = gpiod_to_irq(hs->det_gpio);
	if (hs->det_irq < 0)
		return hs->det_irq;

	ret = devm_request_irq(dev, hs->det_irq, kona_hs_det_irq,
			       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
			       IRQF_NO_SUSPEND,
			       "kona-headset-det", hs);
	if (ret)
		return ret;
	enable_irq_wake(hs->det_irq);

	hs->comp1_irq = platform_get_irq_byname_optional(pdev, "comp1");
	if (hs->comp1_irq > 0) {
		ret = devm_request_irq(dev, hs->comp1_irq, kona_hs_comp1_irq,
				       0, "kona-headset-btn", hs);
		if (ret)
			dev_warn(dev, "comp1 IRQ %d failed (%d)\n",
				 hs->comp1_irq, ret);
		else
			enable_irq_wake(hs->comp1_irq);
	}

	platform_set_drvdata(pdev, hs);

	/* Probe initial jack state */
	schedule_delayed_work(&hs->detect_work, msecs_to_jiffies(100));
	dev_info(dev, "Broadcom Kona 3.5mm headset & ACI multi-button ready\n");
	return 0;
}

static void kona_headset_remove(struct platform_device *pdev)
{
	struct kona_headset *hs = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&hs->detect_work);
	cancel_delayed_work_sync(&hs->button_work);
	kona_hs_micbias_set(hs, false);
}

static const struct of_device_id kona_headset_of_match[] = {
	{ .compatible = "brcm,bcm28155-headset" },
	{ .compatible = "brcm,kona-headset" },
	{ }
};
MODULE_DEVICE_TABLE(of, kona_headset_of_match);

static struct platform_driver kona_headset_driver = {
	.probe = kona_headset_probe,
	.remove = kona_headset_remove,
	.driver = {
		.name = "kona-headset",
		.of_match_table = kona_headset_of_match,
	},
};
module_platform_driver(kona_headset_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom Kona 3.5mm Headset Jack & ACI Multi-Button Driver");
MODULE_LICENSE("GPL");
