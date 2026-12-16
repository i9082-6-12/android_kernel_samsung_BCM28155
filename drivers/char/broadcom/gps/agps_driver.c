// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom AGPS CNTIN Driver (/dev/bcm_gps) for Linux 6.12
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/broadcom/bcm_major.h>

#define GPS_KERNEL_MODULE_NAME	"bcm_gps"
#define GPS_CMD_CNTIN_CLK_ON	0
#define GPS_CMD_CNTIN_CLK_OFF	1

static struct class *gps_class;
static int gps_major;
static struct clk *gps_cntin_clk;
static bool gps_cntin_on;

static int bcm_gps_open(struct inode *inode, struct file *filp)
{
	if (!gps_cntin_clk) {
		gps_cntin_clk = clk_get(NULL, "dig_ch0_clk");
		if (IS_ERR(gps_cntin_clk))
			gps_cntin_clk = NULL;
	}
	return 0;
}

static ssize_t bcm_gps_read(struct file *filep, char __user *buf,
			    size_t size, loff_t *off)
{
	return 0;
}

static long bcm_gps_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	switch (cmd) {
	case GPS_CMD_CNTIN_CLK_ON:
		if (gps_cntin_clk && !gps_cntin_on) {
			if (clk_prepare_enable(gps_cntin_clk) == 0)
				gps_cntin_on = true;
		}
		break;
	case GPS_CMD_CNTIN_CLK_OFF:
		if (gps_cntin_clk && gps_cntin_on) {
			clk_disable_unprepare(gps_cntin_clk);
			gps_cntin_on = false;
		}
		break;
	default:
		break;
	}
	return 0;
}

static int bcm_gps_release(struct inode *inode, struct file *filp)
{
	if (gps_cntin_clk) {
		if (gps_cntin_on) {
			clk_disable_unprepare(gps_cntin_clk);
			gps_cntin_on = false;
		}
		clk_put(gps_cntin_clk);
		gps_cntin_clk = NULL;
	}
	return 0;
}

static const struct file_operations bcm_gps_fops = {
	.owner = THIS_MODULE,
	.open = bcm_gps_open,
	.read = bcm_gps_read,
	.unlocked_ioctl = bcm_gps_ioctl,
	.release = bcm_gps_release,
};

static int __init bcm_gps_init(void)
{
	struct device *dev;

	gps_major = register_chrdev(0, GPS_KERNEL_MODULE_NAME, &bcm_gps_fops);
	if (gps_major < 0)
		return gps_major;

	gps_class = class_create(GPS_KERNEL_MODULE_NAME);
	if (IS_ERR(gps_class)) {
		int err = PTR_ERR(gps_class);

		unregister_chrdev(gps_major, GPS_KERNEL_MODULE_NAME);
		return err;
	}

	dev = device_create(gps_class, NULL, MKDEV(gps_major, 0), NULL,
			    GPS_KERNEL_MODULE_NAME);
	if (IS_ERR(dev)) {
		int err = PTR_ERR(dev);

		class_destroy(gps_class);
		unregister_chrdev(gps_major, GPS_KERNEL_MODULE_NAME);
		return err;
	}

	pr_info("brcm_agps: registered /dev/bcm_gps\n");
	return 0;
}

static void __exit bcm_gps_exit(void)
{
	device_destroy(gps_class, MKDEV(gps_major, 0));
	class_destroy(gps_class);
	unregister_chrdev(gps_major, GPS_KERNEL_MODULE_NAME);
}

module_init(bcm_gps_init);
module_exit(bcm_gps_exit);

MODULE_AUTHOR("Broadcom / Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom AGPS CNTIN Driver (/dev/bcm_gps)");
MODULE_LICENSE("GPL");
