// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modern Linux 6.12 Broadcom FUSE Modem Logging Driver (/dev/bcm_log)
 * Implements the exact bcmlog.h ioctl ABI & kernel BCMLOG_* APIs for
 * Broadcom Capri (BCM28155) RIL and FUSE IPC/RPC without legacy set_fs().
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/broadcom/bcm_major.h>

#include "bcmlog.h"

static struct class *bcmlog_class;
static int bcmlog_major;
static int bcmlog_audio_major;
static atomic_t cp_crash_in_progress = ATOMIC_INIT(0);
static int cp_crash_log_dev = BCMLOG_OUTDEV_NONE;
static int run_log_dev = BCMLOG_OUTDEV_NONE;
static int log_buf_size = 64 * 1024;
static DEFINE_SPINLOCK(bcmlog_id_lock);
static u8 bcmlog_id_bitmap[(BCMLOG_MAX_LOG_ID + 8) / 8];
static BrcmRedirectPrintkCbk redirect_cbk;

int bcmlog_mtt_on;
EXPORT_SYMBOL(bcmlog_mtt_on);

unsigned short bcmlog_log_ulogging_id = BCMLOG_LOG_ULOGGING_ID;
EXPORT_SYMBOL(bcmlog_log_ulogging_id);

void (*BrcmLogString)(const char *inLogString, unsigned short inSender);
EXPORT_SYMBOL(BrcmLogString);

static bool bcmlog_id_enabled(unsigned short id)
{
	unsigned long flags;
	bool en;

	if (id > BCMLOG_MAX_LOG_ID)
		return false;
	spin_lock_irqsave(&bcmlog_id_lock, flags);
	en = !!(bcmlog_id_bitmap[id >> 3] & BIT(id & 7));
	spin_unlock_irqrestore(&bcmlog_id_lock, flags);
	return en;
}

void BCMLOG_EnableLogId(unsigned short id, unsigned char enable)
{
	unsigned long flags;

	if (id > BCMLOG_MAX_LOG_ID)
		return;
	spin_lock_irqsave(&bcmlog_id_lock, flags);
	if (enable)
		bcmlog_id_bitmap[id >> 3] |= BIT(id & 7);
	else
		bcmlog_id_bitmap[id >> 3] &= ~BIT(id & 7);
	spin_unlock_irqrestore(&bcmlog_id_lock, flags);
}
EXPORT_SYMBOL(BCMLOG_EnableLogId);

void BCMLOG_LogString(const char *inLogString, unsigned short inSender)
{
	if (!inLogString || !inLogString[0])
		return;
	if (redirect_cbk)
		redirect_cbk(inLogString);
	if (bcmlog_id_enabled(inSender))
		pr_debug("bcmlog[%u]: %s\n", inSender, inLogString);
}
EXPORT_SYMBOL(BCMLOG_LogString);

void BCMLOG_Printf(unsigned short inSender, char *fmt, ...)
{
	char buf[BCMLOG_MAX_ASCII_STRING_LENGTH];
	va_list args;

	if (!fmt)
		return;
	if (!bcmlog_id_enabled(inSender) && !redirect_cbk)
		return;

	va_start(args, fmt);
	vscnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);

	BCMLOG_LogString(buf, inSender);
}
EXPORT_SYMBOL(BCMLOG_Printf);

void BCMLOG_LogSignal(unsigned int inSigCode, void *inSigBuf,
		      unsigned int inSigBufSize, unsigned short inState,
		      unsigned short inSender)
{
	(void)inSigCode;
	(void)inSigBuf;
	(void)inSigBufSize;
	(void)inState;
	(void)inSender;
}
EXPORT_SYMBOL(BCMLOG_LogSignal);

void BCMLOG_LogLinkList(unsigned int sig_code,
			struct BCMLOG_LogLinkList_t *link_list,
			unsigned int list_size, unsigned short state,
			unsigned short sender)
{
	(void)sig_code;
	(void)link_list;
	(void)list_size;
	(void)state;
	(void)sender;
}
EXPORT_SYMBOL(BCMLOG_LogLinkList);

void BCMLOG_HandleCpLogMsg(unsigned char *buf, int size)
{
	if (buf && size > 0)
		pr_debug_ratelimited("bcmlog: CP log frame (%d bytes)\n", size);
}
EXPORT_SYMBOL(BCMLOG_HandleCpLogMsg);

void BCMLOG_StartCpCrashDump(struct file *inDumpFile, int cpresetStatus)
{
	(void)inDumpFile;
	atomic_set(&cp_crash_in_progress, 1);
	pr_err("bcmlog: CP crash dump started (status=%d)\n", cpresetStatus);
}
EXPORT_SYMBOL(BCMLOG_StartCpCrashDump);

void BCMLOG_EndCpCrashDump(void)
{
	atomic_set(&cp_crash_in_progress, 0);
	pr_err("bcmlog: CP crash dump finished\n");
}
EXPORT_SYMBOL(BCMLOG_EndCpCrashDump);

void BCMLOG_HandleCpCrashDumpData(const char *buf, int size)
{
	if (buf && size > 0)
		pr_err_ratelimited("bcmlog: CP crash data (%d bytes)\n", size);
}
EXPORT_SYMBOL(BCMLOG_HandleCpCrashDumpData);

void BCMLOG_HandleCpCrashMemDumpData(const char *address, int size)
{
	(void)address;
	(void)size;
}
EXPORT_SYMBOL(BCMLOG_HandleCpCrashMemDumpData);

void BCMLOG_LogCPCrashDumpString(const char *inLogString)
{
	if (inLogString && inLogString[0])
		pr_err("CP_CRASH: %s\n", inLogString);
}
EXPORT_SYMBOL(BCMLOG_LogCPCrashDumpString);

int CpCrashDumpInProgress(void)
{
	return atomic_read(&cp_crash_in_progress);
}
EXPORT_SYMBOL(CpCrashDumpInProgress);

int BCMLOG_GetRunlogDevice(void)
{
	return run_log_dev;
}
EXPORT_SYMBOL(BCMLOG_GetRunlogDevice);

void BCMLOG_SetRunlogDevice(int dev)
{
	run_log_dev = dev;
}
EXPORT_SYMBOL(BCMLOG_SetRunlogDevice);

int BCMLOG_GetCpCrashLogDevice(void)
{
	return cp_crash_log_dev;
}
EXPORT_SYMBOL(BCMLOG_GetCpCrashLogDevice);

void BCMLOG_SetCpCrashLogDevice(int dev)
{
	cp_crash_log_dev = dev;
}
EXPORT_SYMBOL(BCMLOG_SetCpCrashLogDevice);

int BCMLOG_GetApCrashLogDevice(void)
{
	return BCMLOG_OUTDEV_NONE;
}
EXPORT_SYMBOL(BCMLOG_GetApCrashLogDevice);

int BCMLOG_GetBufferSize(void)
{
	return log_buf_size;
}
EXPORT_SYMBOL(BCMLOG_GetBufferSize);

void BCMLOG_SetBufferSize(int buffer_size)
{
	if (buffer_size > 0)
		log_buf_size = buffer_size;
}
EXPORT_SYMBOL(BCMLOG_SetBufferSize);

void BCMLOG_RegisterPrintkRedirectCbk(int enable, BrcmRedirectPrintkCbk cb)
{
	redirect_cbk = enable ? cb : NULL;
}
EXPORT_SYMBOL(BCMLOG_RegisterPrintkRedirectCbk);

static int bcmlog_open(struct inode *inode, struct file *filp)
{
	return 0;
}

static int bcmlog_release(struct inode *inode, struct file *filp)
{
	return 0;
}

static long bcmlog_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case BCMLOG_IOC_LOGSTR: {
		struct BCMLOG_IoctlLogStr_t req;
		char kbuf[BCMLOG_MAX_ASCII_STRING_LENGTH];
		size_t copy_len;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		if (!req.str || req.size <= 0)
			return -EINVAL;
		copy_len = min_t(size_t, req.size, sizeof(kbuf) - 1);
		if (copy_from_user(kbuf, (const char __user *)req.str, copy_len))
			return -EFAULT;
		kbuf[copy_len] = '\0';
		BCMLOG_LogString(kbuf, req.sender);
		return 0;
	}
	case BCMLOG_IOC_ENABLE: {
		struct BCMLOG_IoctlEnable_t req;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		if (req.id > BCMLOG_MAX_LOG_ID)
			return -EINVAL;
		if (req.set) {
			BCMLOG_EnableLogId(req.id, req.enable);
		} else {
			req.enable = bcmlog_id_enabled(req.id) ? 1 : 0;
			if (copy_to_user(uarg, &req, sizeof(req)))
				return -EFAULT;
		}
		return 0;
	}
	case BCMLOG_IOC_LOGSIGNAL: {
		struct BCMLOG_IoctlLogSignal_t req;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations bcmlog_fops = {
	.owner = THIS_MODULE,
	.open = bcmlog_open,
	.release = bcmlog_release,
	.unlocked_ioctl = bcmlog_ioctl,
};

static int __init brcm_fuse_log_init(void)
{
	struct device *dev;

	BrcmLogString = BCMLOG_LogString;

	bcmlog_major = register_chrdev(0, BCMLOG_MODULE_NAME, &bcmlog_fops);
	if (bcmlog_major < 0)
		return bcmlog_major;

	bcmlog_audio_major = register_chrdev(0, "bcm_audio_log", &bcmlog_fops);
	if (bcmlog_audio_major < 0) {
		unregister_chrdev(bcmlog_major, BCMLOG_MODULE_NAME);
		return bcmlog_audio_major;
	}

	bcmlog_class = class_create(BCMLOG_MODULE_NAME);
	if (IS_ERR(bcmlog_class)) {
		int err = PTR_ERR(bcmlog_class);

		unregister_chrdev(bcmlog_audio_major, "bcm_audio_log");
		unregister_chrdev(bcmlog_major, BCMLOG_MODULE_NAME);
		return err;
	}

	dev = device_create(bcmlog_class, NULL, MKDEV(bcmlog_major, 0),
			    NULL, BCMLOG_MODULE_NAME);
	if (IS_ERR(dev)) {
		int err = PTR_ERR(dev);

		class_destroy(bcmlog_class);
		unregister_chrdev(bcmlog_audio_major, "bcm_audio_log");
		unregister_chrdev(bcmlog_major, BCMLOG_MODULE_NAME);
		return err;
	}

	device_create(bcmlog_class, NULL, MKDEV(bcmlog_audio_major, 0),
		      NULL, "bcm_audio_log");

	pr_info("brcm_fuse_log: registered /dev/bcm_log and /dev/bcm_audio_log\n");
	return 0;
}

static void __exit brcm_fuse_log_exit(void)
{
	device_destroy(bcmlog_class, MKDEV(bcmlog_audio_major, 0));
	device_destroy(bcmlog_class, MKDEV(bcmlog_major, 0));
	class_destroy(bcmlog_class);
	unregister_chrdev(bcmlog_audio_major, "bcm_audio_log");
	unregister_chrdev(bcmlog_major, BCMLOG_MODULE_NAME);
}

module_init(brcm_fuse_log_init);
module_exit(brcm_fuse_log_exit);

MODULE_AUTHOR("Broadcom / Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom FUSE Modem Logging Driver (/dev/bcm_log)");
MODULE_LICENSE("GPL");
