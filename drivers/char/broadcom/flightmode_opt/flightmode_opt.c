// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom Flight Mode Optimization Driver (/dev/flightmode-opt) for Linux 6.12
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/broadcom/flightmode_opt.h>

#define DRIVER_NAME "flightmode-opt"

static dev_t flightmode_opt_dev;
static struct cdev flightmode_opt_cdev;
static struct class *flightmode_opt_class;
static bool flightmode_active;

static int flightmode_opt_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int flightmode_opt_release(struct inode *inode, struct file *file)
{
	return 0;
}

static long flightmode_opt_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	switch (cmd) {
	case FLIGHTMODE_OPT_IOCTL_ENABLE_OPT:
		flightmode_active = true;
		pr_info("flightmode-opt: enabled\n");
		return 0;
	case FLIGHTMODE_OPT_IOCTL_DISABLE_OPT:
		flightmode_active = false;
		pr_info("flightmode-opt: disabled\n");
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations flightmode_opt_fops = {
	.owner = THIS_MODULE,
	.open = flightmode_opt_open,
	.release = flightmode_opt_release,
	.unlocked_ioctl = flightmode_opt_ioctl,
};

static int __init flightmode_opt_init(void)
{
	struct device *dev;
	int rc;

	rc = alloc_chrdev_region(&flightmode_opt_dev, 0, 1, DRIVER_NAME);
	if (rc < 0)
		return rc;

	cdev_init(&flightmode_opt_cdev, &flightmode_opt_fops);
	flightmode_opt_cdev.owner = THIS_MODULE;
	rc = cdev_add(&flightmode_opt_cdev, flightmode_opt_dev, 1);
	if (rc)
		goto out_unregister;

	flightmode_opt_class = class_create(DRIVER_NAME);
	if (IS_ERR(flightmode_opt_class)) {
		rc = PTR_ERR(flightmode_opt_class);
		goto out_cdev_del;
	}

	dev = device_create(flightmode_opt_class, NULL, flightmode_opt_dev,
			    NULL, DRIVER_NAME);
	if (IS_ERR(dev)) {
		rc = PTR_ERR(dev);
		goto out_class_del;
	}

	return 0;

out_class_del:
	class_destroy(flightmode_opt_class);
out_cdev_del:
	cdev_del(&flightmode_opt_cdev);
out_unregister:
	unregister_chrdev_region(flightmode_opt_dev, 1);
	return rc;
}

static void __exit flightmode_opt_exit(void)
{
	device_destroy(flightmode_opt_class, flightmode_opt_dev);
	class_destroy(flightmode_opt_class);
	cdev_del(&flightmode_opt_cdev);
	unregister_chrdev_region(flightmode_opt_dev, 1);
}

module_init(flightmode_opt_init);
module_exit(flightmode_opt_exit);

MODULE_AUTHOR("Broadcom / Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom Flight Mode Optimization Driver (/dev/flightmode-opt)");
MODULE_LICENSE("GPL");
