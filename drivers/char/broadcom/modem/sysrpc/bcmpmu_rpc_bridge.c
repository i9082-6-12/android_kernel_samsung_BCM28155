// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modern Linux 6.12 PMU ADC -> Broadcom CP RPC Telemetry Bridge
 * Replaces 3.0 bcmpmu-rpc.c by reading live BCM59056 battery voltage and
 * temperature via Linux power_supply subsystem and publishing packed 10-bit
 * ADC readings to CP via RPC_SetProperty(RPC_PROP_ADC_MEASUREMENT, ...).
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>
#include <linux/broadcom/bcm_modem_dt.h>
#include <linux/broadcom/ipcproperties.h>

#include "mobcom_types.h"
#include "resultcode.h"
#include "taskmsgs.h"
#include "rpc_global.h"
#include "rpc_ipc.h"
#include "xdr_porting_layer.h"
#include "xdr.h"
#include "rpc_api.h"

#define BCMPMU_RPC_POLL_MS	10000

static struct delayed_work pmu_rpc_work;
static bool pmu_rpc_active;

static void bcmpmu_rpc_poll_work(struct work_struct *work)
{
	struct power_supply *psy;
	union power_supply_propval val;
	unsigned int volt_raw = 0x300;	/* ~3.8V safe nominal fallback */
	unsigned int temp_raw = 0x180;	/* ~25C safe nominal fallback */
	unsigned int result;

	if (!pmu_rpc_active)
		return;

	psy = power_supply_get_by_name("battery");
	if (psy) {
		if (power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					      &val) == 0 && val.intval > 0) {
			/* Convert uV to 10-bit BCM59056 VMBATT ADC scale (~4.8V FS) */
			volt_raw = clamp_t(unsigned int,
					   (val.intval / 1000) * 1023 / 4800,
					   0, 0x3FF);
		}
		if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP,
					      &val) == 0) {
			/* Map tenths of degC to 10-bit NTC raw code */
			temp_raw = clamp_t(unsigned int,
					   512 - (val.intval / 2), 0, 0x3FF);
		}
		power_supply_put(psy);
	}

	result = ((volt_raw & 0x3FF) << 20) |
		 ((temp_raw & 0x3FF) << 10) |
		 (temp_raw & 0x3FF);
	RPC_SetProperty(RPC_PROP_ADC_MEASUREMENT, result);

	if (pmu_rpc_active)
		schedule_delayed_work(&pmu_rpc_work,
				      msecs_to_jiffies(BCMPMU_RPC_POLL_MS));
}

int bcm_modem_pmu_rpc_init(void)
{
	INIT_DELAYED_WORK(&pmu_rpc_work, bcmpmu_rpc_poll_work);
	pmu_rpc_active = true;
	schedule_delayed_work(&pmu_rpc_work, msecs_to_jiffies(2000));
	return 0;
}

void bcm_modem_pmu_rpc_exit(void)
{
	pmu_rpc_active = false;
	cancel_delayed_work_sync(&pmu_rpc_work);
}
