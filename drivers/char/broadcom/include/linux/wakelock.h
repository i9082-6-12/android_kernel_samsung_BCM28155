/* SPDX-License-Identifier: GPL-2.0-only */
/* Modern Linux 6.12 wakeup_source wrapper for Broadcom FUSE IPC/RPC wake locks */
#ifndef _BCM_COMPAT_WAKELOCK_H_
#define _BCM_COMPAT_WAKELOCK_H_

#include <linux/pm_wakeup.h>
#include <linux/jiffies.h>

enum {
	WAKE_LOCK_SUSPEND = 0,
	WAKE_LOCK_IDLE = 1,
};

struct wake_lock {
	struct wakeup_source *ws;
};

static inline void wake_lock_init(struct wake_lock *lock, int type,
				  const char *name)
{
	(void)type;
	lock->ws = wakeup_source_register(NULL, name ? name : "bcm_modem");
}

static inline void wake_lock_destroy(struct wake_lock *lock)
{
	if (lock->ws) {
		wakeup_source_unregister(lock->ws);
		lock->ws = NULL;
	}
}

static inline void wake_lock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_stay_awake(lock->ws);
}

static inline void wake_lock_timeout(struct wake_lock *lock, long timeout)
{
	if (lock->ws)
		__pm_wakeup_event(lock->ws, jiffies_to_msecs(timeout));
}

static inline void wake_unlock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_relax(lock->ws);
}

static inline int wake_lock_active(struct wake_lock *lock)
{
	return lock->ws ? lock->ws->active : 0;
}

#endif /* _BCM_COMPAT_WAKELOCK_H_ */
