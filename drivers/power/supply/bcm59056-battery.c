// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM59056 PMIC Battery & USB Charger Power Supply Driver
 * for Samsung Galaxy Grand Duos (GT-I9082 / BCM28155).
 *
 * Reads live VBAT, VBUS, and NTC ADC channels from the BCM59056 secondary
 * regmap (0x0c) and charger/VBUS environment status from the primary regmap
 * (0x08), exposing standard Linux/Android "battery" and "usb" power supplies.
 */

#include <linux/delay.h>
#include <linux/extcon.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mfd/bcm590xx.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* Primary I2C regmap (0x08) charger & environment status registers */
#define BCM59056_REG_MBCCTRL3		0x42
#define BCM59056_CHRGR_USB_EN		BIT(0)
#define BCM59056_REG_MBCCTRL10		0x49
#define BCM59056_CHRGR_ICC_FC_MASK	0x0F
#define BCM59056_ICC_FC_500MA		0x02
#define BCM59056_ICC_FC_900MA		0x06
#define BCM59056_REG_ENV1		0xE9
#define BCM59056_REG_ENV2		0xEA
#define BCM59056_ENV2_P_UBPD_CHR	BIT(1)
#define BCM59056_REG_ENV4		0xEC
#define BCM59056_ENV4_OTG_VBUS		BIT(0)

/* Secondary I2C regmap (0x0c) ADC, Fuel Gauge & OTG VBUS boost registers */
#define BCM59056_REG_OTGCTRL1		0x40
#define BCM59056_OTG_VBUS_BOOST		BIT(2)
#define BCM59056_OTG_ENABLE		BIT(6)
#define BCM59056_REG_ADCCTRL1		0x20
#define BCM59056_ADCCTRL1_RTM_START	BIT(2)
#define BCM59056_ADCCTRL1_RTM_MASK	BIT(3)
#define BCM59056_ADCCTRL1_RTM_SEL_SHIFT	4
#define BCM59056_REG_ADC_VMBATT_MSB	0x22
#define BCM59056_REG_ADC_VMBATT_LSB	0x23
#define BCM59056_REG_ADC_VBUS_MSB	0x28
#define BCM59056_REG_ADC_VBUS_LSB	0x29
#define BCM59056_REG_ADC_NTC_MSB	0x34
#define BCM59056_REG_ADC_NTC_LSB	0x35
#define BCM59056_REG_ADC_RTM_MSB	0x3A
#define BCM59056_REG_ADC_RTM_LSB	0x3B
#define BCM59056_REG_FG_HOSTEN		0xA0
#define BCM59056_FG_HOSTEN_EN		BIT(0)
#define BCM59056_REG_FG_CTRL		0xA1
#define BCM59056_FG_CTRL_CAL		BIT(1)
#define BCM59056_FG_CTRL_RESET		BIT(4)
#define BCM59056_FG_CTRL_FRZREAD	BIT(5)
#define BCM59056_REG_FG_ACCM3		0xA6
#define BCM59056_REG_FG_ACCM2		0xA7
#define BCM59056_REG_FG_ACCM1		0xA8
#define BCM59056_REG_FG_ACCM0		0xA9
#define BCM59056_REG_FG_CNT1		0xAA
#define BCM59056_REG_FG_CNT0		0xAB
#define BCM59056_REG_FG_SLEEPCNT1	0xAC
#define BCM59056_REG_FG_SLEEPCNT0	0xAD
#define BCM59056_REG_FG_VMBATT_MSB	0xB6
#define BCM59056_REG_FG_VMBATT_LSB	0xB7
#define BCM59056_REG_FG_CAP		0xB9

/* GT-I9082 (Baffin) BCM59056 Fuel Gauge calibration (3.0 board-bcm59056-baffin.c) */
#define BCM59056_FG_SMPL_RATE_MS	2083
#define BCM59056_FG_SLP_RATE_MS		32000
#define BCM59056_FG_SLP_CURR_UA		1000
#define BCM59056_FG_FACTOR		840
#define BCM59056_BATT_FULL_MAH		2100
#define BCM59056_BATT_FULL_MAS		(BCM59056_BATT_FULL_MAH * 3600)
#define BCM59056_ESR_DEFAULT_MOHM	210

#define BCM59056_RTM_CH_VMBATT		0x00
#define BCM59056_RTM_CH_VBUS		0x03
#define BCM59056_RTM_CH_NTC		0x09

/* On BCM59056, bit 10 (0x0400) = 1 indicates INVALID / stale HK sample */
#define BCM59056_ADC_DATA_MASK		0x03FF
#define BCM59056_ADC_INVALID_MASK	0x0400

#define BCM59056_VBAT_RANGE_MV		4800
#define BCM59056_VBUS_RANGE_MV		14400

#define BCM59056_POLL_INTERVAL_MS	30000

struct bcm59056_battery {
	struct device *dev;
	struct bcm590xx *mfd;
	struct power_supply *batt_psy;
	struct power_supply *usb_psy;
	struct power_supply *ac_psy;
	struct extcon_dev *edev;
	struct notifier_block extcon_nb;
	struct work_struct extcon_work;
	struct delayed_work poll_work;
	struct mutex fg_lock;

	int last_vbat_uv;
	int last_ocv_mv;
	int last_ibat_ua;
	int last_temp_dC;
	int chg_current_ua;
	int soc_x100;		/* 0..10000 (0.01% units) */
	bool soc_initialized;
	bool fg_enabled;
	bool last_usb_online;
	bool last_ac_online;
	bool ac_online;
	bool otg_host_active;
};

struct ocv_point {
	int mv;
	int pct;
};

struct ntc_point {
	int adc;
	int temp_dC;
};

/* GT-I9082 (EB535163LU 2100 mAh 4.2V) OCV curve from 3.0 board-bcm59056-baffin.c */
static const struct ocv_point bcm59056_ocv_table[] = {
	{ 4179, 100 }, { 4130,  95 }, { 4086,  90 }, { 4045,  85 },
	{ 4005,  81 }, { 3973,  76 }, { 3943,  71 }, { 3916,  66 },
	{ 3873,  61 }, { 3837,  56 }, { 3817,  51 }, { 3802,  46 },
	{ 3790,  42 }, { 3782,  37 }, { 3776,  32 }, { 3769,  27 },
	{ 3747,  22 }, { 3714,  17 }, { 3691,  12 }, { 3690,  11 },
	{ 3689,  10 }, { 3688,   9 }, { 3687,   8 }, { 3684,   7 },
	{ 3676,   6 }, { 3654,   4 }, { 3616,   3 }, { 3564,   2 },
	{ 3497,   1 }, { 3394,   0 },
};

/* Samsung BCM59056 NTC thermistor lookup table (tenths of deg C) */
static const struct ntc_point bcm59056_ntc_table[] = {
	{ 932, -400 }, { 900, -350 }, { 860, -300 }, { 816, -250 },
	{ 760, -200 }, { 704, -150 }, { 636, -100 }, { 568,  -50 },
	{ 500,    0 }, { 440,   50 }, { 376,  100 }, { 324,  150 },
	{ 272,  200 }, { 228,  250 }, { 192,  300 }, { 160,  350 },
	{ 132,  400 }, { 112,  450 }, {  92,  500 }, {  76,  550 },
	{  64,  600 }, {  52,  650 }, {  44,  700 }, {  36,  750 },
	{  32,  800 }, {  28,  850 },
};

static int bcm59056_read_adc10(struct bcm59056_battery *bat,
			       u8 msb_reg, u8 lsb_reg,
			       bool check_valid, int *out_raw)
{
	unsigned int msb = 0, lsb = 0;
	u16 val;
	int ret;

	ret = regmap_read(bat->mfd->regmap_sec, msb_reg, &msb);
	if (ret)
		return ret;
	ret = regmap_read(bat->mfd->regmap_sec, lsb_reg, &lsb);
	if (ret)
		return ret;

	val = ((msb & 0xFF) << 8) | (lsb & 0xFF);
	if (check_valid && (val & BCM59056_ADC_INVALID_MASK))
		return -EAGAIN;

	*out_raw = val & BCM59056_ADC_DATA_MASK;
	return 0;
}

static int bcm59056_read_rtm(struct bcm59056_battery *bat, u8 ch, int *out_raw)
{
	int ret;

	/*
	 * BCM59056 ADCCTRL1 (0x20): RTM_MASK (bit 3) = 0 unmasks SW RTM;
	 * select channel in bits [7:4], unmask bit 3, pulse RTM_START (bit 2),
	 * read result, then immediately re-mask bit 3 = 1 per kernel 3.0
	 * bcmpmu-hwmon.c to prevent spurious ADC_SYN RTM interrupts.
	 */
	ret = regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_ADCCTRL1,
				 0xF8,
				 ((ch & 0x0F) << BCM59056_ADCCTRL1_RTM_SEL_SHIFT));
	if (ret)
		return ret;

	ret = regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_ADCCTRL1,
				 BCM59056_ADCCTRL1_RTM_START,
				 BCM59056_ADCCTRL1_RTM_START);
	if (ret)
		goto out_mask;

	usleep_range(3000, 5000);
	ret = bcm59056_read_adc10(bat, BCM59056_REG_ADC_RTM_MSB,
				  BCM59056_REG_ADC_RTM_LSB, false, out_raw);

out_mask:
	regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_ADCCTRL1,
			   BCM59056_ADCCTRL1_RTM_MASK,
			   BCM59056_ADCCTRL1_RTM_MASK);
	return ret;
}

static int bcm59056_get_vbat_uv(struct bcm59056_battery *bat)
{
	int raw = 0;
	int ret;

	/* Prefer continuously updated housekeeping VMBATT ADC (bit10==0 valid) */
	ret = bcm59056_read_adc10(bat, BCM59056_REG_ADC_VMBATT_MSB,
				  BCM59056_REG_ADC_VMBATT_LSB, true, &raw);
	if (ret || raw < 400) {
		/* Trigger software RTM conversion for live VMBATT */
		ret = bcm59056_read_rtm(bat, BCM59056_RTM_CH_VMBATT, &raw);
	}
	if (ret || raw < 400) {
		/* Fallback to Fuel Gauge VMBATT register */
		ret = bcm59056_read_adc10(bat, BCM59056_REG_FG_VMBATT_MSB,
					  BCM59056_REG_FG_VMBATT_LSB,
					  true, &raw);
	}
	if (ret || raw < 400) {
		ret = bcm59056_read_adc10(bat, BCM59056_REG_ADC_VMBATT_MSB,
					  BCM59056_REG_ADC_VMBATT_LSB,
					  false, &raw);
	}

	if (!ret && raw >= 400) {
		int uv = ((raw * BCM59056_VBAT_RANGE_MV) / 1024) * 1000;

		/* Clamp plausible Li-Ion operating window (3.0V..4.45V) */
		if (uv >= 3000000 && uv <= 4450000) {
			bat->last_vbat_uv = uv;
			return uv;
		}
	}

	return bat->last_vbat_uv;
}

static int bcm59056_get_temp_dC(struct bcm59056_battery *bat)
{
	int raw = 0, i;
	int ret;

	ret = bcm59056_read_adc10(bat, BCM59056_REG_ADC_NTC_MSB,
				  BCM59056_REG_ADC_NTC_LSB, true, &raw);
	if (ret || raw < 28 || raw > 950)
		ret = bcm59056_read_rtm(bat, BCM59056_RTM_CH_NTC, &raw);

	if (ret || raw < 28 || raw > 950)
		return bat->last_temp_dC;

	if (raw >= bcm59056_ntc_table[0].adc) {
		bat->last_temp_dC = bcm59056_ntc_table[0].temp_dC;
		return bat->last_temp_dC;
	}

	for (i = 0; i < ARRAY_SIZE(bcm59056_ntc_table) - 1; i++) {
		int hi_adc = bcm59056_ntc_table[i].adc;
		int lo_adc = bcm59056_ntc_table[i + 1].adc;
		int lo_t = bcm59056_ntc_table[i].temp_dC;
		int hi_t = bcm59056_ntc_table[i + 1].temp_dC;

		if (raw >= lo_adc) {
			bat->last_temp_dC = lo_t +
				((hi_adc - raw) * (hi_t - lo_t)) /
				(hi_adc - lo_adc);
			return bat->last_temp_dC;
		}
	}

	return bat->last_temp_dC;
}

static bool bcm59056_is_vbus_present(struct bcm59056_battery *bat)
{
	unsigned int env2 = 0, env4 = 0;
	int raw = 0;

	/* Never report external charger online while sourcing 5V OTG VBUS ourselves */
	if (bat->otg_host_active)
		return false;

	if (!regmap_read(bat->mfd->regmap_pri, BCM59056_REG_ENV2, &env2) &&
	    (env2 & BCM59056_ENV2_P_UBPD_CHR))
		return true;

	if (!regmap_read(bat->mfd->regmap_pri, BCM59056_REG_ENV4, &env4) &&
	    (env4 & BCM59056_ENV4_OTG_VBUS))
		return true;

	if (!bcm59056_read_adc10(bat, BCM59056_REG_ADC_VBUS_MSB,
				 BCM59056_REG_ADC_VBUS_LSB, false, &raw)) {
		int vbus_mv = (raw * BCM59056_VBUS_RANGE_MV) / 1024;

		if (vbus_mv >= 4000)
			return true;
	}

	return false;
}

static bool bcm59056_is_ac_online(struct bcm59056_battery *bat)
{
	return bat->ac_online && bcm59056_is_vbus_present(bat);
}

static bool bcm59056_is_usb_online(struct bcm59056_battery *bat)
{
	return !bat->ac_online && bcm59056_is_vbus_present(bat);
}

static int bcm59056_mv_to_soc_x100(int mv)
{
	int i;

	if (mv >= bcm59056_ocv_table[0].mv)
		return 10000;

	for (i = 0; i < ARRAY_SIZE(bcm59056_ocv_table) - 1; i++) {
		int hi_mv = bcm59056_ocv_table[i].mv;
		int lo_mv = bcm59056_ocv_table[i + 1].mv;
		int hi_pct = bcm59056_ocv_table[i].pct * 100;
		int lo_pct = bcm59056_ocv_table[i + 1].pct * 100;

		if (mv >= lo_mv) {
			return lo_pct + ((mv - lo_mv) * (hi_pct - lo_pct)) /
					(hi_mv - lo_mv);
		}
	}

	return 0;
}

/*
 * Latch and read BCM59056 hardware fuel gauge coulomb accumulator & sample counts
 * (exact 3.0 bcmpmu-hwmon.c bcmpmu_get_fg_acc_mas() register sequence).
 * Returns 0 on valid sample, -EAGAIN if FG accumulator is not ready yet.
 */
static int bcm59056_fg_read_sample(struct bcm59056_battery *bat,
				   int *out_mas, int *out_ibat_ma)
{
	unsigned int acc0 = 0, acc1 = 0, acc2 = 0, acc3 = 0;
	unsigned int cnt0 = 0, cnt1 = 0, slp0 = 0, slp1 = 0;
	unsigned int cnt, slpcnt;
	s32 acc;
	s64 actacc, slpacc, delta_mas, total_ms;
	int ret;

	ret = regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_FG_CTRL,
				 BCM59056_FG_CTRL_FRZREAD,
				 BCM59056_FG_CTRL_FRZREAD);
	if (ret)
		return ret;

	ret = regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_ACCM0, &acc0);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_ACCM1, &acc1);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_ACCM2, &acc2);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_ACCM3, &acc3);
	if (ret)
		return ret;

	if (!(acc3 & 0x80))
		return -EAGAIN;

	acc3 &= 0x03;
	if (acc3 >= 2)
		acc3 |= 0xFC;
	acc = (s32)(acc0 | (acc1 << 8) | (acc2 << 16) | (acc3 << 24));

	ret = regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_CNT0, &cnt0);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_CNT1, &cnt1);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_SLEEPCNT0, &slp0);
	ret |= regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_SLEEPCNT1, &slp1);
	if (ret)
		return ret;

	cnt = cnt0 | (cnt1 << 8);
	slpcnt = slp0 | (slp1 << 8);
	if (!cnt && !slpcnt)
		return -EAGAIN;

	actacc = (s64)acc * BCM59056_FG_SMPL_RATE_MS * BCM59056_FG_FACTOR;
	slpacc = (s64)slpcnt * BCM59056_FG_SLP_RATE_MS * BCM59056_FG_SLP_CURR_UA;
	delta_mas = div_s64(actacc - slpacc, 1000000);
	total_ms = (s64)slpcnt * BCM59056_FG_SLP_RATE_MS +
		   (s64)cnt * BCM59056_FG_SMPL_RATE_MS;

	*out_mas = (int)delta_mas;
	if (total_ms > 0)
		*out_ibat_ma = (int)div64_s64(delta_mas * 1000, total_ms);
	else
		*out_ibat_ma = 0;

	return 0;
}

/*
 * ESR-compensated Open-Circuit Voltage using 3.0 board-bcm59056-baffin.c +20C zone
 * (esr_vl/vm/vh/vf piecewise model for discharge, linear ESR for charging).
 */
static int bcm59056_calc_esr_ocv_mv(int vbat_mv, int ibat_ma)
{
	int esr_mohm;

	if (vbat_mv < 3668)
		esr_mohm = 250;
	else if (vbat_mv < 3687)
		esr_mohm = 230;
	else if (vbat_mv < 3896)
		esr_mohm = 210;
	else
		esr_mohm = 185;

	/* ibat_ma > 0 while charging raises VBAT; ibat_ma < 0 while discharging sags VBAT */
	return clamp(vbat_mv - (ibat_ma * esr_mohm) / 1000, 3200, 4250);
}

static void bcm59056_update_fuel_gauge(struct bcm59056_battery *bat, bool is_init)
{
	int vbat_uv, vbat_mv, ibat_ma, ocv_mv, ocv_soc_x100;
	int delta_mas = 0, fg_ibat_ma = 0;
	bool chg_online;
	int fg_ret = -EAGAIN;

	mutex_lock(&bat->fg_lock);

	vbat_uv = bcm59056_get_vbat_uv(bat);
	vbat_mv = vbat_uv / 1000;
	chg_online = bcm59056_is_vbus_present(bat);

	if (bat->fg_enabled)
		fg_ret = bcm59056_fg_read_sample(bat, &delta_mas, &fg_ibat_ma);

	if (fg_ret == 0 && fg_ibat_ma >= -2500 && fg_ibat_ma <= 2500) {
		ibat_ma = fg_ibat_ma;
		bat->last_ibat_ua = ibat_ma * 1000;
	} else {
		/* Estimate net battery current when FG accumulator has no new samples yet */
		ibat_ma = chg_online ? (bat->chg_current_ua / 1000 - 200) : -280;
		if (is_init)
			bat->last_ibat_ua = ibat_ma * 1000;
	}

	ocv_mv = bcm59056_calc_esr_ocv_mv(vbat_mv, ibat_ma);
	bat->last_ocv_mv = ocv_mv;
	ocv_soc_x100 = bcm59056_mv_to_soc_x100(ocv_mv);

	if (is_init || !bat->soc_initialized) {
		unsigned int saved_cap = 0;

		/* Honor PMIC FG_CAP scratchpad across warm reboots if close to OCV */
		if (regmap_read(bat->mfd->regmap_sec, BCM59056_REG_FG_CAP,
				&saved_cap) == 0 &&
		    saved_cap >= 1 && saved_cap <= 100 &&
		    abs((int)saved_cap * 100 - ocv_soc_x100) <= 1500) {
			bat->soc_x100 = saved_cap * 100;
		} else {
			bat->soc_x100 = ocv_soc_x100;
		}
		bat->soc_initialized = true;
	} else {
		int next_soc = bat->soc_x100;
		int diff;

		/* Step 1: Integrate hardware coulomb counter delta (2100 mAh = 7,560,000 mAs) */
		if (fg_ret == 0 && abs(delta_mas) < 500000) {
			int dsoc = (int)div64_s64((s64)delta_mas * 10000,
						  BCM59056_BATT_FULL_MAS);
			next_soc += dsoc;
		}

		/* Step 2: Gently pull toward ESR-compensated OCV to eliminate drift without jumps */
		diff = ocv_soc_x100 - next_soc;
		if (abs(diff) > 200)
			next_soc += clamp(diff / 6, -100, 100);
		else
			next_soc += diff / 8;

		/* Prevent spurious opposite-direction jumps when plugging/unplugging charger */
		if (chg_online && next_soc < bat->soc_x100 && ocv_mv > 3500)
			next_soc = bat->soc_x100;
		else if (!chg_online && next_soc > bat->soc_x100)
			next_soc = bat->soc_x100;

		/* Hard cutoff protection near empty */
		if (!chg_online && vbat_mv <= 3400)
			next_soc = min(next_soc, 100);
		if (!chg_online && vbat_mv <= 3350)
			next_soc = 0;

		bat->soc_x100 = clamp(next_soc, 0, 10000);
	}

	regmap_write(bat->mfd->regmap_sec, BCM59056_REG_FG_CAP,
		     clamp((bat->soc_x100 + 50) / 100, 0, 100));

	mutex_unlock(&bat->fg_lock);
}

static int bcm59056_batt_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct bcm59056_battery *bat = power_supply_get_drvdata(psy);
	int cap = clamp((bat->soc_x100 + 50) / 100, 0, 100);
	bool chg_online = bcm59056_is_vbus_present(bat);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (chg_online)
			val->intval = (cap >= 100) ?
				      POWER_SUPPLY_STATUS_FULL :
				      POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = cap;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = bcm59056_get_vbat_uv(bat);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = 4200000;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = 3400000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = 2100000;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = bcm59056_get_temp_dC(bat);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = bat->last_ibat_ua;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property bcm59056_batt_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static const struct power_supply_desc bcm59056_batt_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= bcm59056_batt_props,
	.num_properties	= ARRAY_SIZE(bcm59056_batt_props),
	.get_property	= bcm59056_batt_get_property,
};

static int bcm59056_usb_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct bcm59056_battery *bat = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = bcm59056_is_usb_online(bat) ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW: {
		int raw = 0;
		int ret;

		ret = bcm59056_read_adc10(bat, BCM59056_REG_ADC_VBUS_MSB,
					  BCM59056_REG_ADC_VBUS_LSB,
					  true, &raw);
		if (ret || raw < 100)
			ret = bcm59056_read_rtm(bat, BCM59056_RTM_CH_VBUS, &raw);

		if (!ret && raw > 0)
			val->intval = ((raw * BCM59056_VBUS_RANGE_MV) / 1024) * 1000;
		else
			val->intval = bcm59056_is_usb_online(bat) ? 5000000 : 0;
		return 0;
	}
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = 500000;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property bcm59056_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static char *bcm59056_supplied_to[] = {
	"battery",
};

static const struct power_supply_desc bcm59056_usb_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= bcm59056_usb_props,
	.num_properties	= ARRAY_SIZE(bcm59056_usb_props),
	.get_property	= bcm59056_usb_get_property,
};

static int bcm59056_ac_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct bcm59056_battery *bat = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = bcm59056_is_ac_online(bat) ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = 900000;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property bcm59056_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc bcm59056_ac_desc = {
	.name		= "ac",
	.type		= POWER_SUPPLY_TYPE_MAINS,
	.properties	= bcm59056_ac_props,
	.num_properties	= ARRAY_SIZE(bcm59056_ac_props),
	.get_property	= bcm59056_ac_get_property,
};

static void bcm59056_apply_extcon_state(struct bcm59056_battery *bat)
{
	bool host = false, dcp = false, sdp = false;
	u8 icc_val;

	if (!bat->edev)
		return;

	host = extcon_get_state(bat->edev, EXTCON_USB_HOST) > 0;
	dcp = extcon_get_state(bat->edev, EXTCON_CHG_USB_DCP) > 0;
	sdp = extcon_get_state(bat->edev, EXTCON_CHG_USB_SDP) > 0 ||
	      extcon_get_state(bat->edev, EXTCON_USB) > 0;

	if (host) {
		/* Disable charger sink and enable 5V OTG VBUS boost */
		bat->otg_host_active = true;
		bat->ac_online = false;
		bat->chg_current_ua = 0;
		regmap_update_bits(bat->mfd->regmap_pri, BCM59056_REG_MBCCTRL3,
				   BCM59056_CHRGR_USB_EN, 0);
		regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_OTGCTRL1,
				   BCM59056_OTG_ENABLE | BCM59056_OTG_VBUS_BOOST,
				   BCM59056_OTG_ENABLE | BCM59056_OTG_VBUS_BOOST);
		dev_info(bat->dev, "MUIC: USB OTG host attached (5V VBUS boost ON)\n");
	} else {
		/* Turn off 5V OTG VBUS boost before enabling charger sink */
		if (bat->otg_host_active) {
			regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_OTGCTRL1,
					   BCM59056_OTG_ENABLE | BCM59056_OTG_VBUS_BOOST,
					   0);
			bat->otg_host_active = false;
			dev_info(bat->dev, "MUIC: USB OTG host detached (5V VBUS boost OFF)\n");
		}

		if (dcp) {
			bat->ac_online = true;
			bat->chg_current_ua = 900000;
			icc_val = BCM59056_ICC_FC_900MA;
			regmap_update_bits(bat->mfd->regmap_pri, BCM59056_REG_MBCCTRL10,
					   BCM59056_CHRGR_ICC_FC_MASK, icc_val);
			regmap_update_bits(bat->mfd->regmap_pri, BCM59056_REG_MBCCTRL3,
					   BCM59056_CHRGR_USB_EN, BCM59056_CHRGR_USB_EN);
			dev_info(bat->dev, "MUIC: AC DCP charger (900 mA)\n");
		} else if (sdp) {
			bat->ac_online = false;
			bat->chg_current_ua = 500000;
			icc_val = BCM59056_ICC_FC_500MA;
			regmap_update_bits(bat->mfd->regmap_pri, BCM59056_REG_MBCCTRL10,
					   BCM59056_CHRGR_ICC_FC_MASK, icc_val);
			regmap_update_bits(bat->mfd->regmap_pri, BCM59056_REG_MBCCTRL3,
					   BCM59056_CHRGR_USB_EN, BCM59056_CHRGR_USB_EN);
			dev_info(bat->dev, "MUIC: USB SDP charger (500 mA)\n");
		} else {
			bat->ac_online = false;
			bat->chg_current_ua = 450000;
		}
	}
}

static void bcm59056_extcon_work(struct work_struct *work)
{
	struct bcm59056_battery *bat =
		container_of(work, struct bcm59056_battery, extcon_work);

	bcm59056_apply_extcon_state(bat);
	bat->last_usb_online = bcm59056_is_usb_online(bat);
	bat->last_ac_online = bcm59056_is_ac_online(bat);
	if (bat->usb_psy)
		power_supply_changed(bat->usb_psy);
	if (bat->ac_psy)
		power_supply_changed(bat->ac_psy);
	if (bat->batt_psy)
		power_supply_changed(bat->batt_psy);
}

static int bcm59056_extcon_notify(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct bcm59056_battery *bat =
		container_of(nb, struct bcm59056_battery, extcon_nb);

	schedule_work(&bat->extcon_work);
	return NOTIFY_DONE;
}

static void bcm59056_battery_poll(struct work_struct *work)
{
	struct bcm59056_battery *bat =
		container_of(work, struct bcm59056_battery, poll_work.work);
	bool usb_online = bcm59056_is_usb_online(bat);
	bool ac_online = bcm59056_is_ac_online(bat);

	bcm59056_update_fuel_gauge(bat, false);
	if (usb_online != bat->last_usb_online) {
		bat->last_usb_online = usb_online;
		power_supply_changed(bat->usb_psy);
	}
	if (ac_online != bat->last_ac_online) {
		bat->last_ac_online = ac_online;
		power_supply_changed(bat->ac_psy);
	}
	power_supply_changed(bat->batt_psy);

	schedule_delayed_work(&bat->poll_work,
			      msecs_to_jiffies(BCM59056_POLL_INTERVAL_MS));
}

static irqreturn_t bcm59056_usb_irq(int irq, void *data)
{
	struct bcm59056_battery *bat = data;

	mod_delayed_work(system_wq, &bat->poll_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static int bcm59056_battery_probe(struct platform_device *pdev)
{
	struct bcm590xx *bcm590xx = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config psy_cfg = {};
	struct bcm59056_battery *bat;
	int uv, cap;
	bool usb;

	if (!bcm590xx || bcm590xx->pmu_id != BCM590XX_PMUID_BCM59056)
		return -ENODEV;

	bat = devm_kzalloc(&pdev->dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = &pdev->dev;
	bat->mfd = bcm590xx;
	bat->last_vbat_uv = 3900000;
	bat->last_ocv_mv = 3900;
	bat->last_ibat_ua = 0;
	bat->last_temp_dC = 260;
	bat->chg_current_ua = 450000;
	mutex_init(&bat->fg_lock);
	INIT_WORK(&bat->extcon_work, bcm59056_extcon_work);
	INIT_DELAYED_WORK(&bat->poll_work, bcm59056_battery_poll);

	if (pdev->dev.parent && pdev->dev.parent->of_node) {
		struct extcon_dev *edev =
			extcon_get_edev_by_phandle(pdev->dev.parent, 0);

		if (IS_ERR(edev)) {
			if (PTR_ERR(edev) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
		} else {
			bat->edev = edev;
		}
	}

	/* Keep RTM masked at rest (ADCCTRL1 bit 3 = 1); unmask only during SW read */
	regmap_update_bits(bcm590xx->regmap_sec, BCM59056_REG_ADCCTRL1,
			   BCM59056_ADCCTRL1_RTM_MASK,
			   BCM59056_ADCCTRL1_RTM_MASK);

	{
		unsigned int m1 = 0, l1 = 0, fm = 0, fl = 0, ctrl = 0;
		int rtm_raw = -1;

		regmap_read(bcm590xx->regmap_sec, BCM59056_REG_ADCCTRL1, &ctrl);
		regmap_read(bcm590xx->regmap_sec, BCM59056_REG_ADC_VMBATT_MSB, &m1);
		regmap_read(bcm590xx->regmap_sec, BCM59056_REG_ADC_VMBATT_LSB, &l1);
		regmap_read(bcm590xx->regmap_sec, BCM59056_REG_FG_VMBATT_MSB, &fm);
		regmap_read(bcm590xx->regmap_sec, BCM59056_REG_FG_VMBATT_LSB, &fl);
		bcm59056_read_rtm(bat, BCM59056_RTM_CH_VMBATT, &rtm_raw);
		dev_info(&pdev->dev,
			 "BCM59056 raw ADC: ctrl=0x%02x hk_vbat=0x%02x%02x fg_vbat=0x%02x%02x rtm_vbat=%d\n",
			 ctrl, m1, l1, fm, fl, rtm_raw);
	}

	/* Enable BCM59056 hardware fuel gauge coulomb counter */
	if (regmap_update_bits(bcm590xx->regmap_sec, BCM59056_REG_FG_HOSTEN,
			       BCM59056_FG_HOSTEN_EN,
			       BCM59056_FG_HOSTEN_EN) == 0)
		bat->fg_enabled = true;

	if (bat->edev)
		bcm59056_apply_extcon_state(bat);

	bcm59056_update_fuel_gauge(bat, true);
	uv = bat->last_vbat_uv;
	cap = clamp((bat->soc_x100 + 50) / 100, 0, 100);
	bcm59056_get_temp_dC(bat);
	usb = bcm59056_is_usb_online(bat);
	bat->last_usb_online = usb;
	bat->last_ac_online = bcm59056_is_ac_online(bat);

	psy_cfg.drv_data = bat;
	bat->batt_psy = devm_power_supply_register(&pdev->dev,
						   &bcm59056_batt_desc,
						   &psy_cfg);
	if (IS_ERR(bat->batt_psy))
		return PTR_ERR(bat->batt_psy);

	psy_cfg.supplied_to = bcm59056_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(bcm59056_supplied_to);
	bat->usb_psy = devm_power_supply_register(&pdev->dev,
						  &bcm59056_usb_desc,
						  &psy_cfg);
	if (IS_ERR(bat->usb_psy))
		return PTR_ERR(bat->usb_psy);

	bat->ac_psy = devm_power_supply_register(&pdev->dev,
						 &bcm59056_ac_desc,
						 &psy_cfg);
	if (IS_ERR(bat->ac_psy))
		return PTR_ERR(bat->ac_psy);

	if (bat->edev) {
		bat->extcon_nb.notifier_call = bcm59056_extcon_notify;
		devm_extcon_register_notifier_all(&pdev->dev, bat->edev,
						  &bat->extcon_nb);
	}

	bcm590xx_devm_request_irq(&pdev->dev, bcm590xx, BCM59056_IRQ_USBINS,
				  bcm59056_usb_irq, 0, "bcm59056-usbins", bat);
	bcm590xx_devm_request_irq(&pdev->dev, bcm590xx, BCM59056_IRQ_USBRM,
				  bcm59056_usb_irq, 0, "bcm59056-usbrm", bat);

	platform_set_drvdata(pdev, bat);
	schedule_delayed_work(&bat->poll_work,
			      msecs_to_jiffies(BCM59056_POLL_INTERVAL_MS));

	dev_info(&pdev->dev,
		 "BCM59056 battery ready: %d mV (%d%%), temp=%d.%dC, usb=%d, ac=%d, extcon=%s\n",
		 uv / 1000, cap, bat->last_temp_dC / 10,
		 abs(bat->last_temp_dC % 10), usb, bat->last_ac_online,
		 bat->edev ? "fsa9485" : "none");
	return 0;
}

static void bcm59056_battery_remove(struct platform_device *pdev)
{
	struct bcm59056_battery *bat = platform_get_drvdata(pdev);

	cancel_work_sync(&bat->extcon_work);
	cancel_delayed_work_sync(&bat->poll_work);
	if (bat->otg_host_active)
		regmap_update_bits(bat->mfd->regmap_sec, BCM59056_REG_OTGCTRL1,
				   BCM59056_OTG_ENABLE | BCM59056_OTG_VBUS_BOOST,
				   0);
}

static struct platform_driver bcm59056_battery_driver = {
	.driver = {
		.name = "bcm59056-battery",
	},
	.probe = bcm59056_battery_probe,
	.remove = bcm59056_battery_remove,
};
module_platform_driver(bcm59056_battery_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM59056 PMIC Battery and USB Charger Driver");
MODULE_LICENSE("GPL");
