/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _PLAT_KONA_RESET_REASON_H_
#define _PLAT_KONA_RESET_REASON_H_

#include <linux/broadcom/bcm_modem_dt.h>

static inline unsigned int is_ap_only_boot(void)
{
	return g_bcm_modem_dt.ap_only_boot ? 1U : 0U;
}

static inline unsigned int is_charging_state(void)
{
	return 0U;
}

#endif /* _PLAT_KONA_RESET_REASON_H_ */
