// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM4334 / BCM4330 FM Radio V4L2 Driver (HCI Vendor Command 0xFC15)
 *
 * Exposes standard Linux V4L2 Radio + RDS + HW Seek (/dev/radio0) for the
 * Broadcom BCM4334 combo chip (Bluetooth + Wi-Fi + FM) on Samsung GT-I9082.
 *
 * Control transport: Bluetooth HCI vendor-specific command OGF=0x3F OCF=0x0015
 * (opcode 0xFC15, Broadcom FM I2C-over-HCI) routed through mainline hci_bcm
 * serdev controller (hci0).
 *
 * Audio output: Configures BCM4334 FM core for 48 kHz 16-bit I2S digital audio
 * routed to Capri SSP4 (wired into bcm-capri-caph ALSA driver).
 */

#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci.h>
#include <net/bluetooth/hci_core.h>

#define DRIVER_NAME			"radio-bcm4334"

/* Broadcom HCI vendor-specific FM I2C register access opcode (OGF 0x3F, OCF 0x15) */
#define BCM_HCI_OP_FM_I2C		0xFC15
#define BCM_FM_I2C_WRITE		0x00
#define BCM_FM_I2C_READ			0x01
#define BCM_HCI_TIMEOUT_MS		1000

/* Broadcom BCM4334 / BCM4330 FM Core Register Map */
#define BCM_FM_REG_RDS_SYS		0x00
#define   BCM_FM_SYS_FM_ON		BIT(0)
#define   BCM_FM_SYS_RDS_ON		BIT(1)
#define BCM_FM_REG_FM_CTRL		0x01
#define   BCM_FM_CTRL_BAND_JAPAN	BIT(0)
#define   BCM_FM_CTRL_MANUAL_MONO	BIT(1)
#define   BCM_FM_CTRL_STEREO_BLEND	BIT(2)
#define BCM_FM_REG_RDS_CTL0		0x02
#define   BCM_FM_RDS_CTL0_RBDS		BIT(0)
#define   BCM_FM_RDS_CTL0_FLUSH		BIT(1)
#define BCM_FM_REG_AUD_PAUSE		0x04
#define BCM_FM_REG_AUDIO_CTRL0		0x05
#define   BCM_FM_AUDIO_RF_MUTE		BIT(0)
#define   BCM_FM_AUDIO_MANUAL_MUTE	BIT(1)
#define   BCM_FM_AUDIO_DAC_OUT_L	BIT(2)
#define   BCM_FM_AUDIO_DAC_OUT_R	BIT(3)
#define   BCM_FM_AUDIO_ROUTE_DAC	BIT(4)
#define   BCM_FM_AUDIO_ROUTE_I2S	BIT(5)
#define   BCM_FM_AUDIO_DEEMPH_75US	BIT(6)
#define BCM_FM_REG_AUDIO_CTRL1		0x06
#define BCM_FM_REG_SEARCH_CTRL0		0x07
#define   BCM_FM_SEARCH_UP		BIT(7)
#define   BCM_FM_SEARCH_PRESET		BIT(6)
#define BCM_FM_REG_SEARCH_TUNE_MODE	0x09
#define   BCM_FM_MODE_TERMINATE		0x00
#define   BCM_FM_MODE_PRESET_TUNE	0x01
#define   BCM_FM_MODE_AUTO_SEEK		0x02
#define BCM_FM_REG_FREQ0		0x0A /* 16-bit LE: freq_khz - 64000 */
#define BCM_FM_REG_RSSI			0x0F
#define BCM_FM_REG_RDS_DATA		0x10
#define BCM_FM_REG_FLAG			0x12 /* 16-bit LE status flags */
#define   BCM_FM_FLAG_TUNE_DONE		BIT(0)
#define   BCM_FM_FLAG_SEARCH_FAIL	BIT(1)
#define   BCM_FM_FLAG_RDS_WLINE		BIT(3)
#define   BCM_FM_FLAG_STEREO		BIT(8)
#define BCM_FM_REG_MASK			0x14
#define BCM_FM_REG_PCM_ROUTE		0x2A
#define   BCM_FM_PCM_ROUTE_I2S		0x00
#define BCM_FM_REG_VOLUME		0xF8 /* 16-bit LE: 0x0000..0x0100 */

#define BCM_FM_BASE_FREQ_KHZ		64000U
#define BCM_FM_FREQ_MIN_KHZ		76000U
#define BCM_FM_FREQ_MAX_KHZ		108000U
#define BCM_FM_DEFAULT_FREQ_KHZ		87500U

/* V4L2 frequency unit = 62.5 Hz (16 units per kHz) */
#define KHZ_TO_V4L2(khz)		((khz) * 16U)
#define V4L2_TO_KHZ(v)			((v) / 16U)

#define BCM_FM_RDS_BUF_BLOCKS		64
#define BCM_FM_RDS_POLL_MS		80

struct bcm4334_fm {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_ctrl_handler ctrl_handler;
	struct mutex lock;

	struct hci_dev *hdev;
	bool hdev_opened_by_us;
	bool powered;
	bool rds_enabled;
	bool muted;
	bool stereo_mode;
	u8 band;		/* 0 = 87.5-108 MHz, 1 = 76-90 MHz */
	u8 deemphasis;		/* 0 = 50 us, 1 = 75 us */
	u16 volume;		/* 0..256 */
	u32 freq_khz;
	s8 rssi;

	/* RDS circular buffer (3-byte V4L2 RDS blocks) */
	struct v4l2_rds_data rds_buf[BCM_FM_RDS_BUF_BLOCKS];
	unsigned int rds_head;
	unsigned int rds_tail;
	wait_queue_head_t rds_wait;
	struct delayed_work rds_work;
};

static int hci_index;
module_param(hci_index, int, 0644);
MODULE_PARM_DESC(hci_index, "Bluetooth HCI device index for BCM4334 (default 0)");

static int bcm4334_fm_acquire_hci(struct bcm4334_fm *fm)
{
	struct hci_dev *hdev;
	int ret;

	if (fm->hdev)
		return 0;

	hdev = hci_dev_get(hci_index);
	if (!hdev) {
		dev_warn_ratelimited(fm->dev, "hci%d not registered yet\n", hci_index);
		return -ENODEV;
	}

	if (hci_dev_test_flag(hdev, HCI_USER_CHANNEL)) {
		if (!test_bit(HCI_UP, &hdev->flags)) {
			dev_warn_ratelimited(fm->dev,
					     "hci%d user channel not up yet\n",
					     hci_index);
			hci_dev_put(hdev);
			return -EAGAIN;
		}
		fm->hdev_opened_by_us = false;
		fm->hdev = hdev;
		return 0;
	}

	if (!test_bit(HCI_UP, &hdev->flags)) {
		ret = hci_dev_open(hci_index);
		if (ret && ret != -EALREADY) {
			dev_err(fm->dev, "hci_dev_open(%d) failed: %d\n",
				hci_index, ret);
			hci_dev_put(hdev);
			return ret;
		}
		fm->hdev_opened_by_us = true;
	} else {
		fm->hdev_opened_by_us = false;
	}

	fm->hdev = hdev;
	return 0;
}

static void bcm4334_fm_release_hci(struct bcm4334_fm *fm)
{
	if (!fm->hdev)
		return;

	if (fm->hdev_opened_by_us) {
		hci_dev_close(hci_index);
		fm->hdev_opened_by_us = false;
	}
	hci_dev_put(fm->hdev);
	fm->hdev = NULL;
}

static int bcm4334_fm_reg_write(struct bcm4334_fm *fm, u8 reg,
				const u8 *data, u8 len)
{
	u8 cmd[3 + 16];
	struct sk_buff *skb;
	int ret = 0;

	if (!fm->hdev || len == 0 || len > 16)
		return -EINVAL;

	cmd[0] = reg;
	cmd[1] = BCM_FM_I2C_WRITE;
	cmd[2] = len;
	memcpy(&cmd[3], data, len);

	skb = hci_cmd_sync_vsc_passthrough(fm->hdev, BCM_HCI_OP_FM_I2C,
					   3 + len, cmd,
					   msecs_to_jiffies(BCM_HCI_TIMEOUT_MS));
	if (IS_ERR(skb))
		return PTR_ERR(skb);

	if (skb->len > 0 && skb->data[0] != 0)
		ret = -EIO;

	kfree_skb(skb);
	return ret;
}

static int bcm4334_fm_reg_read(struct bcm4334_fm *fm, u8 reg,
			       u8 *data, u8 len)
{
	u8 cmd[3];
	struct sk_buff *skb;
	int ret = 0;

	if (!fm->hdev || len == 0 || len > 32)
		return -EINVAL;

	cmd[0] = reg;
	cmd[1] = BCM_FM_I2C_READ;
	cmd[2] = len;

	skb = hci_cmd_sync_vsc_passthrough(fm->hdev, BCM_HCI_OP_FM_I2C,
					   sizeof(cmd), cmd,
					   msecs_to_jiffies(BCM_HCI_TIMEOUT_MS));
	if (IS_ERR(skb))
		return PTR_ERR(skb);

	/* Response format: [status(1), reg(1), op(1), data(len)] */
	if (skb->len < 3 + len || skb->data[0] != 0) {
		ret = -EIO;
	} else {
		memcpy(data, skb->data + 3, len);
	}

	kfree_skb(skb);
	return ret;
}

static int bcm4334_fm_write_u8(struct bcm4334_fm *fm, u8 reg, u8 val)
{
	return bcm4334_fm_reg_write(fm, reg, &val, 1);
}

static int bcm4334_fm_write_u16(struct bcm4334_fm *fm, u8 reg, u16 val)
{
	u8 buf[2] = { val & 0xFF, (val >> 8) & 0xFF };

	return bcm4334_fm_reg_write(fm, reg, buf, 2);
}

static int bcm4334_fm_read_u8(struct bcm4334_fm *fm, u8 reg, u8 *val)
{
	return bcm4334_fm_reg_read(fm, reg, val, 1);
}

static int bcm4334_fm_read_u16(struct bcm4334_fm *fm, u8 reg, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = bcm4334_fm_reg_read(fm, reg, buf, 2);
	if (ret)
		return ret;
	*val = (u16)buf[0] | ((u16)buf[1] << 8);
	return 0;
}

static int bcm4334_fm_apply_audio(struct bcm4334_fm *fm)
{
	u8 ctrl0 = BCM_FM_AUDIO_ROUTE_I2S |
		   BCM_FM_AUDIO_DAC_OUT_L | BCM_FM_AUDIO_DAC_OUT_R;
	int ret;

	if (fm->muted)
		ctrl0 |= BCM_FM_AUDIO_MANUAL_MUTE;
	if (fm->deemphasis)
		ctrl0 |= BCM_FM_AUDIO_DEEMPH_75US;

	/* Route FM audio over 48 kHz I2S to Capri SSP4 */
	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_PCM_ROUTE,
				  BCM_FM_PCM_ROUTE_I2S);
	if (ret)
		return ret;

	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_AUDIO_CTRL1, 0x00);
	if (ret)
		return ret;

	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_AUDIO_CTRL0, ctrl0);
	if (ret)
		return ret;

	return bcm4334_fm_write_u16(fm, BCM_FM_REG_VOLUME, fm->volume);
}

static int bcm4334_fm_apply_ctrl(struct bcm4334_fm *fm)
{
	u8 ctrl = BCM_FM_CTRL_STEREO_BLEND;

	if (fm->band)
		ctrl |= BCM_FM_CTRL_BAND_JAPAN;
	if (!fm->stereo_mode)
		ctrl |= BCM_FM_CTRL_MANUAL_MONO;

	return bcm4334_fm_write_u8(fm, BCM_FM_REG_FM_CTRL, ctrl);
}

static int bcm4334_fm_tune(struct bcm4334_fm *fm, u32 freq_khz)
{
	u16 reg_freq, flags = 0;
	int i, ret;

	freq_khz = clamp(freq_khz, BCM_FM_FREQ_MIN_KHZ, BCM_FM_FREQ_MAX_KHZ);
	reg_freq = (u16)(freq_khz - BCM_FM_BASE_FREQ_KHZ);

	/* Flush RDS FIFO on frequency change */
	bcm4334_fm_write_u8(fm, BCM_FM_REG_RDS_CTL0, BCM_FM_RDS_CTL0_FLUSH);
	fm->rds_head = fm->rds_tail = 0;

	ret = bcm4334_fm_write_u16(fm, BCM_FM_REG_FREQ0, reg_freq);
	if (ret)
		return ret;

	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_SEARCH_TUNE_MODE,
				  BCM_FM_MODE_PRESET_TUNE);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		msleep(15);
		if (bcm4334_fm_read_u16(fm, BCM_FM_REG_FLAG, &flags) == 0 &&
		    (flags & BCM_FM_FLAG_TUNE_DONE))
			break;
	}

	fm->freq_khz = freq_khz;
	return 0;
}

static int bcm4334_fm_power_on(struct bcm4334_fm *fm)
{
	int ret;

	if (fm->powered)
		return 0;

	ret = bcm4334_fm_acquire_hci(fm);
	if (ret)
		return ret;

	/* Power up BCM4334 FM + RDS subsystem */
	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_RDS_SYS,
				  BCM_FM_SYS_FM_ON | BCM_FM_SYS_RDS_ON);
	if (ret) {
		bcm4334_fm_release_hci(fm);
		return ret;
	}

	msleep(30);
	fm->powered = true;
	fm->rds_enabled = true;

	bcm4334_fm_apply_ctrl(fm);
	bcm4334_fm_apply_audio(fm);
	bcm4334_fm_tune(fm, fm->freq_khz);

	schedule_delayed_work(&fm->rds_work, msecs_to_jiffies(BCM_FM_RDS_POLL_MS));
	dev_info(fm->dev, "BCM4334 FM tuner powered on (%u.%u MHz, I2S->SSP4)\n",
		 fm->freq_khz / 1000, (fm->freq_khz % 1000) / 100);
	return 0;
}

static void bcm4334_fm_power_off(struct bcm4334_fm *fm)
{
	if (!fm->powered)
		return;

	/* Clear flags and drop fm->lock before cancel_delayed_work_sync() to avoid AB-BA deadlock */
	fm->powered = false;
	fm->rds_enabled = false;
	mutex_unlock(&fm->lock);
	cancel_delayed_work_sync(&fm->rds_work);
	mutex_lock(&fm->lock);

	bcm4334_fm_write_u8(fm, BCM_FM_REG_RDS_SYS, 0x00);
	bcm4334_fm_release_hci(fm);
	dev_info(fm->dev, "BCM4334 FM tuner powered off\n");
}

static void bcm4334_fm_rds_worker(struct work_struct *work)
{
	struct bcm4334_fm *fm = container_of(work, struct bcm4334_fm,
					     rds_work.work);
	u8 raw[24];
	u16 flags = 0;
	int i;

	mutex_lock(&fm->lock);
	if (!fm->powered || !fm->rds_enabled || !fm->hdev) {
		mutex_unlock(&fm->lock);
		return;
	}

	if (bcm4334_fm_read_u16(fm, BCM_FM_REG_FLAG, &flags) == 0 &&
	    (flags & BCM_FM_FLAG_RDS_WLINE)) {
		/* Read up to 8 3-byte RDS tuples (24 bytes) */
		if (bcm4334_fm_reg_read(fm, BCM_FM_REG_RDS_DATA, raw,
					sizeof(raw)) == 0) {
			for (i = 0; i + 2 < (int)sizeof(raw); i += 3) {
				unsigned int next = (fm->rds_head + 1) %
						    BCM_FM_RDS_BUF_BLOCKS;
				struct v4l2_rds_data *blk;

				if (raw[i] == 0xFF && raw[i + 1] == 0xFF &&
				    raw[i + 2] == 0xFF)
					break;
				if (next == fm->rds_tail)
					break;

				blk = &fm->rds_buf[fm->rds_head];
				blk->block = raw[i];
				blk->msb = raw[i + 1];
				blk->lsb = raw[i + 2];
				fm->rds_head = next;
			}
			wake_up_interruptible(&fm->rds_wait);
		}
	}

	if (fm->powered && fm->rds_enabled)
		schedule_delayed_work(&fm->rds_work,
				      msecs_to_jiffies(BCM_FM_RDS_POLL_MS));
	mutex_unlock(&fm->lock);
}

/* ---- V4L2 File Operations ---- */

static int bcm4334_fm_fops_open(struct file *file)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	int ret;

	mutex_lock(&fm->lock);
	ret = v4l2_fh_open(file);
	if (!ret && v4l2_fh_is_singular_file(file)) {
		ret = bcm4334_fm_power_on(fm);
		if (ret) {
			/* Allow device open even if hci0 is not yet up */
			dev_warn(fm->dev, "deferred FM power-on (%d)\n", ret);
			ret = 0;
		}
	}
	mutex_unlock(&fm->lock);
	return ret;
}

static int bcm4334_fm_fops_release(struct file *file)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	bool last;

	mutex_lock(&fm->lock);
	last = v4l2_fh_is_singular_file(file);
	v4l2_fh_release(file);
	if (last)
		bcm4334_fm_power_off(fm);
	mutex_unlock(&fm->lock);
	return 0;
}

static ssize_t bcm4334_fm_fops_read(struct file *file, char __user *buf,
				    size_t count, loff_t *ppos)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	size_t copied = 0;
	int ret;

	if (count < sizeof(struct v4l2_rds_data))
		return -EINVAL;

	while (fm->rds_head == fm->rds_tail) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(fm->rds_wait,
					       fm->rds_head != fm->rds_tail ||
					       !fm->powered);
		if (ret)
			return ret;
		if (!fm->powered)
			return 0;
	}

	mutex_lock(&fm->lock);
	while (copied + sizeof(struct v4l2_rds_data) <= count &&
	       fm->rds_head != fm->rds_tail) {
		if (copy_to_user(buf + copied, &fm->rds_buf[fm->rds_tail],
				 sizeof(struct v4l2_rds_data))) {
			mutex_unlock(&fm->lock);
			return -EFAULT;
		}
		fm->rds_tail = (fm->rds_tail + 1) % BCM_FM_RDS_BUF_BLOCKS;
		copied += sizeof(struct v4l2_rds_data);
	}
	mutex_unlock(&fm->lock);
	return copied;
}

static __poll_t bcm4334_fm_fops_poll(struct file *file,
				     struct poll_table_struct *wait)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	__poll_t mask = v4l2_ctrl_poll(file, wait);

	poll_wait(file, &fm->rds_wait, wait);
	if (fm->rds_head != fm->rds_tail)
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static const struct v4l2_file_operations bcm4334_fm_fops = {
	.owner = THIS_MODULE,
	.open = bcm4334_fm_fops_open,
	.release = bcm4334_fm_fops_release,
	.read = bcm4334_fm_fops_read,
	.poll = bcm4334_fm_fops_poll,
	.unlocked_ioctl = video_ioctl2,
};

/* ---- V4L2 IOCTL Operations ---- */

static int bcm4334_fm_vidioc_querycap(struct file *file, void *priv,
				      struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Broadcom BCM4334 FM Radio", sizeof(cap->card));
	strscpy(cap->bus_info, "HCI:bcm4334", sizeof(cap->bus_info));
	return 0;
}

static int bcm4334_fm_vidioc_g_tuner(struct file *file, void *priv,
				     struct v4l2_tuner *t)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	u8 rssi_raw = 0;
	u16 flags = 0;

	if (t->index != 0)
		return -EINVAL;

	strscpy(t->name, "FM", sizeof(t->name));
	t->type = V4L2_TUNER_RADIO;
	t->capability = V4L2_TUNER_CAP_LOW | V4L2_TUNER_CAP_STEREO |
			V4L2_TUNER_CAP_RDS | V4L2_TUNER_CAP_RDS_BLOCK_IO |
			V4L2_TUNER_CAP_HWSEEK_BOUNDED |
			V4L2_TUNER_CAP_HWSEEK_WRAP;
	t->rangelow = KHZ_TO_V4L2(BCM_FM_FREQ_MIN_KHZ);
	t->rangehigh = KHZ_TO_V4L2(BCM_FM_FREQ_MAX_KHZ);
	t->audmode = fm->stereo_mode ? V4L2_TUNER_MODE_STEREO :
				       V4L2_TUNER_MODE_MONO;
	t->rxsubchans = V4L2_TUNER_SUB_MONO | V4L2_TUNER_SUB_RDS;

	if (fm->powered) {
		if (bcm4334_fm_read_u8(fm, BCM_FM_REG_RSSI, &rssi_raw) == 0) {
			fm->rssi = (s8)rssi_raw;
			/* Map dBm (-110..-40) to V4L2 0..65535 signal scale */
			t->signal = clamp_t(int, ((int)fm->rssi + 110) * 900,
					    0, 65535);
		}
		if (bcm4334_fm_read_u16(fm, BCM_FM_REG_FLAG, &flags) == 0 &&
		    (flags & BCM_FM_FLAG_STEREO))
			t->rxsubchans |= V4L2_TUNER_SUB_STEREO;
	}
	return 0;
}

static int bcm4334_fm_vidioc_s_tuner(struct file *file, void *priv,
				     const struct v4l2_tuner *t)
{
	struct bcm4334_fm *fm = video_drvdata(file);

	if (t->index != 0)
		return -EINVAL;

	fm->stereo_mode = (t->audmode != V4L2_TUNER_MODE_MONO);
	if (fm->powered)
		return bcm4334_fm_apply_ctrl(fm);
	return 0;
}

static int bcm4334_fm_vidioc_g_frequency(struct file *file, void *priv,
					 struct v4l2_frequency *f)
{
	struct bcm4334_fm *fm = video_drvdata(file);

	if (f->tuner != 0)
		return -EINVAL;

	f->type = V4L2_TUNER_RADIO;
	f->frequency = KHZ_TO_V4L2(fm->freq_khz);
	return 0;
}

static int bcm4334_fm_vidioc_s_frequency(struct file *file, void *priv,
					 const struct v4l2_frequency *f)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	u32 freq_khz;
	int ret;

	if (f->tuner != 0 || f->type != V4L2_TUNER_RADIO)
		return -EINVAL;

	freq_khz = clamp(V4L2_TO_KHZ(f->frequency),
			 BCM_FM_FREQ_MIN_KHZ, BCM_FM_FREQ_MAX_KHZ);
	if (!fm->powered) {
		ret = bcm4334_fm_power_on(fm);
		if (ret) {
			fm->freq_khz = freq_khz;
			return ret;
		}
	}
	return bcm4334_fm_tune(fm, freq_khz);
}

static int bcm4334_fm_vidioc_s_hw_freq_seek(struct file *file, void *priv,
					    const struct v4l2_hw_freq_seek *seek)
{
	struct bcm4334_fm *fm = video_drvdata(file);
	u8 sctrl = 0x60; /* moderate RSSI threshold */
	u16 flags = 0, freq_reg = 0;
	int i, ret;

	if (seek->tuner != 0 || seek->type != V4L2_TUNER_RADIO)
		return -EINVAL;

	if (!fm->powered) {
		ret = bcm4334_fm_power_on(fm);
		if (ret)
			return ret;
	}

	if (seek->seek_upward)
		sctrl |= BCM_FM_SEARCH_UP;

	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_SEARCH_CTRL0, sctrl);
	if (ret)
		return ret;

	ret = bcm4334_fm_write_u8(fm, BCM_FM_REG_SEARCH_TUNE_MODE,
				  BCM_FM_MODE_AUTO_SEEK);
	if (ret)
		return ret;

	for (i = 0; i < 60; i++) {
		msleep(50);
		if (bcm4334_fm_read_u16(fm, BCM_FM_REG_FLAG, &flags) == 0 &&
		    (flags & (BCM_FM_FLAG_TUNE_DONE | BCM_FM_FLAG_SEARCH_FAIL)))
			break;
	}

	if (bcm4334_fm_read_u16(fm, BCM_FM_REG_FREQ0, &freq_reg) == 0)
		fm->freq_khz = clamp((u32)freq_reg + BCM_FM_BASE_FREQ_KHZ,
				     BCM_FM_FREQ_MIN_KHZ, BCM_FM_FREQ_MAX_KHZ);

	return (flags & BCM_FM_FLAG_SEARCH_FAIL) ? -ENODATA : 0;
}

static const struct v4l2_ioctl_ops bcm4334_fm_ioctl_ops = {
	.vidioc_querycap = bcm4334_fm_vidioc_querycap,
	.vidioc_g_tuner = bcm4334_fm_vidioc_g_tuner,
	.vidioc_s_tuner = bcm4334_fm_vidioc_s_tuner,
	.vidioc_g_frequency = bcm4334_fm_vidioc_g_frequency,
	.vidioc_s_frequency = bcm4334_fm_vidioc_s_frequency,
	.vidioc_s_hw_freq_seek = bcm4334_fm_vidioc_s_hw_freq_seek,
	.vidioc_log_status = v4l2_ctrl_log_status,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- V4L2 Controls ---- */

static int bcm4334_fm_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bcm4334_fm *fm = container_of(ctrl->handler, struct bcm4334_fm,
					     ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_AUDIO_MUTE:
		fm->muted = !!ctrl->val;
		return fm->powered ? bcm4334_fm_apply_audio(fm) : 0;
	case V4L2_CID_AUDIO_VOLUME:
		fm->volume = clamp_t(u16, ctrl->val, 0, 256);
		return fm->powered ? bcm4334_fm_apply_audio(fm) : 0;
	case V4L2_CID_TUNE_DEEMPHASIS:
		fm->deemphasis = (ctrl->val == V4L2_DEEMPHASIS_75_uS) ? 1 : 0;
		return fm->powered ? bcm4334_fm_apply_audio(fm) : 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops bcm4334_fm_ctrl_ops = {
	.s_ctrl = bcm4334_fm_s_ctrl,
};

static int bcm4334_fm_probe(struct platform_device *pdev)
{
	struct bcm4334_fm *fm;
	int ret;

	fm = devm_kzalloc(&pdev->dev, sizeof(*fm), GFP_KERNEL);
	if (!fm)
		return -ENOMEM;

	fm->dev = &pdev->dev;
	fm->freq_khz = BCM_FM_DEFAULT_FREQ_KHZ;
	fm->volume = 220;
	fm->stereo_mode = true;
	fm->muted = false;
	mutex_init(&fm->lock);
	init_waitqueue_head(&fm->rds_wait);
	INIT_DELAYED_WORK(&fm->rds_work, bcm4334_fm_rds_worker);

	ret = v4l2_device_register(&pdev->dev, &fm->v4l2_dev);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(&fm->ctrl_handler, 3);
	v4l2_ctrl_new_std(&fm->ctrl_handler, &bcm4334_fm_ctrl_ops,
			  V4L2_CID_AUDIO_MUTE, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&fm->ctrl_handler, &bcm4334_fm_ctrl_ops,
			  V4L2_CID_AUDIO_VOLUME, 0, 256, 1, fm->volume);
	v4l2_ctrl_new_std_menu(&fm->ctrl_handler, &bcm4334_fm_ctrl_ops,
			       V4L2_CID_TUNE_DEEMPHASIS,
			       V4L2_DEEMPHASIS_75_uS, 0,
			       V4L2_DEEMPHASIS_50_uS);
	if (fm->ctrl_handler.error) {
		ret = fm->ctrl_handler.error;
		goto err_ctrl;
	}

	fm->v4l2_dev.ctrl_handler = &fm->ctrl_handler;

	strscpy(fm->vdev.name, DRIVER_NAME, sizeof(fm->vdev.name));
	fm->vdev.v4l2_dev = &fm->v4l2_dev;
	fm->vdev.ctrl_handler = &fm->ctrl_handler;
	fm->vdev.fops = &bcm4334_fm_fops;
	fm->vdev.ioctl_ops = &bcm4334_fm_ioctl_ops;
	fm->vdev.release = video_device_release_empty;
	fm->vdev.lock = &fm->lock;
	fm->vdev.device_caps = V4L2_CAP_RADIO | V4L2_CAP_TUNER |
			       V4L2_CAP_RDS_CAPTURE | V4L2_CAP_HW_FREQ_SEEK |
			       V4L2_CAP_READWRITE;
	video_set_drvdata(&fm->vdev, fm);

	ret = video_register_device(&fm->vdev, VFL_TYPE_RADIO, -1);
	if (ret)
		goto err_ctrl;

	platform_set_drvdata(pdev, fm);
	dev_info(&pdev->dev, "Broadcom BCM4334 FM Radio registered as /dev/%s\n",
		 video_device_node_name(&fm->vdev));
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&fm->ctrl_handler);
	v4l2_device_unregister(&fm->v4l2_dev);
	return ret;
}

static void bcm4334_fm_remove(struct platform_device *pdev)
{
	struct bcm4334_fm *fm = platform_get_drvdata(pdev);

	mutex_lock(&fm->lock);
	bcm4334_fm_power_off(fm);
	mutex_unlock(&fm->lock);

	video_unregister_device(&fm->vdev);
	v4l2_ctrl_handler_free(&fm->ctrl_handler);
	v4l2_device_unregister(&fm->v4l2_dev);
}

static const struct of_device_id bcm4334_fm_of_match[] = {
	{ .compatible = "brcm,bcm4334-fm" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm4334_fm_of_match);

static struct platform_driver bcm4334_fm_driver = {
	.probe = bcm4334_fm_probe,
	.remove = bcm4334_fm_remove,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = bcm4334_fm_of_match,
	},
};
module_platform_driver(bcm4334_fm_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM4334 V4L2 FM Radio Driver (HCI 0xFC15 + I2S)");
MODULE_LICENSE("GPL");
