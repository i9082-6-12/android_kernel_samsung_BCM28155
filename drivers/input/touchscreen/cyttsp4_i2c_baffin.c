// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modern I2C Multitouch + Capacitive Button Driver for Cypress TrueTouch Gen4
 * (TMA46x / cyttsp4) on Samsung Galaxy Grand Duos (GT-I9082 / baffin).
 *
 * Implements the complete TMA46x Gen4 hardware startup sequence (dual PMU LDO
 * power-on on GPLDO5 2.8V + GPLDO6 3.3V, Bootloader ldr_exit -> SYSINFO
 * descriptor parsing -> OPERATIONAL mode switch), dynamic touch record field
 * extraction, MT-B slot reporting, HST_TOGGLE handshaking, and capacitive
 * Menu/Back button reporting on a separate cyttsp4_btn input device.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define CY_REG_BASE			0x00

#define CY_HST_TOGGLE			BIT(7)
#define CY_HST_MODE			(0x7 << 4)
#define CY_HST_OPERATE			(0x0 << 4)
#define CY_HST_SYSINFO			(0x1 << 4)
#define CY_HST_MODE_CHANGE		BIT(3)
#define CY_HST_LOWPOW			BIT(2)
#define CY_HST_SLEEP			BIT(1)
#define CY_HST_RESET			BIT(0)

#define CY_IS_BOOTLOADER(reg)		((reg) == 0x01)
#define CY_IS_BAD_PKT(x)		((x) & 0x20)
#define CY_GET_NUM_TOUCHES(x)		((x) & 0x1F)

#define CY_BYTE_OFS_MASK		0x1F
#define CY_BOFS_MASK			0xE0
#define CY_BOFS_SHIFT			5

#define CY_PCFG_RES_MASK		0x7F
#define CY_PCFG_ORIGIN_MASK		0x80

#define CY_EV_LIFTOFF			3

#define CY_MAX_SLOTS			10
#define CY_MAX_MODE_SIZE		64
#define CY_MAX_DATA_SIZE		(CY_MAX_SLOTS * 16)
#define CY_TMA1036_TCH_REC_SIZE		6

#define CY_NUM_TCH_FIELDS		7
#define CY_NUM_EXT_TCH_FIELDS		3
#define CY_NUM_ALL_TCH_FIELDS		(CY_NUM_TCH_FIELDS + CY_NUM_EXT_TCH_FIELDS)

#define CY_NUM_BTN_PER_REG		4
#define CY_BITS_PER_BTN			2
#define CY_MAX_BTNS			2

enum cyttsp4_tch_abs {
	CY_TCH_X = 0,
	CY_TCH_Y,
	CY_TCH_P,
	CY_TCH_T,
	CY_TCH_E,
	CY_TCH_O,
	CY_TCH_W,
	CY_TCH_MAJ,
	CY_TCH_MIN,
	CY_TCH_OR,
};

struct cyttsp4_tch_rec_params {
	u8 loc;
	u8 size;
} __packed;

struct cyttsp4_sysinfo_data {
	u8 hst_mode;
	u8 reserved;
	u8 map_szh;
	u8 map_szl;
	u8 cydata_ofsh;
	u8 cydata_ofsl;
	u8 test_ofsh;
	u8 test_ofsl;
	u8 pcfg_ofsh;
	u8 pcfg_ofsl;
	u8 opcfg_ofsh;
	u8 opcfg_ofsl;
	u8 ddata_ofsh;
	u8 ddata_ofsl;
	u8 mdata_ofsh;
	u8 mdata_ofsl;
} __packed;

struct cyttsp4_pcfg {
	u8 electrodes_x;
	u8 electrodes_y;
	u8 len_xh;
	u8 len_xl;
	u8 len_yh;
	u8 len_yl;
	u8 res_xh;
	u8 res_xl;
	u8 res_yh;
	u8 res_yl;
	u8 max_zh;
	u8 max_zl;
} __packed;

struct cyttsp4_opcfg {
	u8 cmd_ofs;
	u8 rep_ofs;
	u8 rep_szh;
	u8 rep_szl;
	u8 num_btns;
	u8 tt_stat_ofs;
	u8 obj_cfg0;
	u8 max_tchs;
	u8 tch_rec_size;
	struct cyttsp4_tch_rec_params tch_rec_old[CY_NUM_TCH_FIELDS];
	u8 btn_rec_size;
	u8 btn_diff_ofs;
	u8 btn_diff_size;
	struct cyttsp4_tch_rec_params tch_rec_new[CY_NUM_EXT_TCH_FIELDS];
} __packed;

struct cyttsp4_tch_abs_params {
	u8 ofs;
	u8 size;
	u32 max;
	u8 bofs;
};

struct cyttsp4_baffin {
	struct i2c_client *client;
	struct input_dev *input;
	struct input_dev *btn_input;
	struct touchscreen_properties prop;
	struct regulator *vdd;		/* gpldo5 2.8V */
	struct regulator *avdd;		/* gpldo6 3.3V */
	struct mutex lock;
	struct work_struct recovery_work;

	bool powered;
	bool ready;

	/* Parsed SYSINFO parameters */
	u16 max_x;
	u16 max_y;
	u16 max_p;
	u8 x_origin;
	u8 y_origin;
	u8 cmd_ofs;
	u8 rep_ofs;
	u8 tt_stat_ofs;
	u8 mode_size;
	u8 max_tchs;
	u8 tch_rec_size;
	u8 num_btns;
	struct cyttsp4_tch_abs_params tch_abs[CY_NUM_ALL_TCH_FIELDS];

	bool btn_state[CY_MAX_BTNS];

	u8 xy_mode[CY_MAX_MODE_SIZE];
	u8 xy_data[CY_MAX_DATA_SIZE];
};

static const u8 cy_ldr_exit[] = {
	0xFF, 0x01, 0x3B, 0x00, 0x00, 0x4F, 0x6D, 0x17
};

static const u16 cy_btn_keys[CY_MAX_BTNS] = {
	KEY_MENU,	/* 139 */
	KEY_BACK,	/* 158 */
};

static inline u16 cy_merge_bytes(u8 high, u8 low)
{
	return ((u16)high << 8) | low;
}

static u8 cy_bits_to_bytes(u8 nbits, u32 *max)
{
	*max = (nbits < 31) ? (1U << nbits) : 0x7FFFFFFFU;
	return (nbits + 7) / 8;
}

/*
 * Broadcom Kona BSC + Cypress TMA46x requires separate STOP-terminated
 * address-write and data-read I2C transactions (matching kernel 3.0 cyttsp4_i2c).
 */
static int cyttsp4_i2c_read(struct i2c_client *client, u8 addr,
			    void *buf, size_t len)
{
	int retry, rc;

	for (retry = 0; retry < 3; retry++) {
		rc = i2c_master_send(client, &addr, 1);
		if (rc == 1) {
			rc = i2c_master_recv(client, buf, len);
			if (rc == (int)len)
				return 0;
		}
		msleep(5);
	}

	return (rc < 0) ? rc : -EIO;
}

static int cyttsp4_i2c_write(struct i2c_client *client, u8 addr,
			     const void *buf, size_t len)
{
	u8 tmp[32];
	int retry, rc;

	if (len + 1 > sizeof(tmp))
		return -EINVAL;

	tmp[0] = addr;
	memcpy(&tmp[1], buf, len);

	for (retry = 0; retry < 3; retry++) {
		rc = i2c_master_send(client, tmp, len + 1);
		if (rc == (int)(len + 1))
			return 0;
		msleep(5);
	}

	return (rc < 0) ? rc : -EIO;
}

static int cyttsp4_handshake(struct cyttsp4_baffin *ts, u8 hst_mode)
{
	u8 cmd;

	if (hst_mode & CY_HST_MODE_CHANGE)
		return 0;

	cmd = hst_mode ^ CY_HST_TOGGLE;
	return cyttsp4_i2c_write(ts->client, CY_REG_BASE, &cmd, 1);
}

static int cyttsp4_hw_power(struct cyttsp4_baffin *ts, bool on)
{
	int ret = 0;

	if (on == ts->powered)
		return 0;

	if (on) {
		if (ts->vdd) {
			ret = regulator_enable(ts->vdd);
			if (ret) {
				dev_err(&ts->client->dev,
					"Failed to enable vdd (gpldo5): %d\n", ret);
				return ret;
			}
		}
		if (ts->avdd) {
			ret = regulator_enable(ts->avdd);
			if (ret) {
				dev_err(&ts->client->dev,
					"Failed to enable avdd (gpldo6): %d\n", ret);
				if (ts->vdd)
					regulator_disable(ts->vdd);
				return ret;
			}
		}
		ts->powered = true;
	} else {
		if (ts->vdd)
			regulator_disable(ts->vdd);
		if (ts->avdd)
			regulator_disable(ts->avdd);
		ts->powered = false;
	}

	return 0;
}

static int cyttsp4_wait_mode(struct cyttsp4_baffin *ts, u8 target_mode,
			     u8 *out_hst_mode, int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u8 mode = 0;
	int ret;

	do {
		ret = cyttsp4_i2c_read(ts->client, CY_REG_BASE, &mode, 1);
		if (!ret && !CY_IS_BOOTLOADER(mode) &&
		    !(mode & CY_HST_MODE_CHANGE) &&
		    (mode & CY_HST_MODE) == target_mode) {
			if (out_hst_mode)
				*out_hst_mode = mode;
			return 0;
		}
		msleep(10);
	} while (time_before(jiffies, deadline));

	dev_err(&ts->client->dev,
		"Timed out waiting for mode 0x%02x (last hst_mode=0x%02x, ret=%d)\n",
		target_mode, mode, ret);
	return -ETIMEDOUT;
}

static int cyttsp4_set_mode(struct cyttsp4_baffin *ts, u8 target_mode,
			    u8 *out_hst_mode)
{
	u8 cmd = target_mode | CY_HST_MODE_CHANGE;
	int ret;

	ret = cyttsp4_i2c_write(ts->client, CY_REG_BASE, &cmd, 1);
	if (ret)
		return ret;

	ret = cyttsp4_wait_mode(ts, target_mode, out_hst_mode, 1000);
	if (ret)
		return ret;

	return cyttsp4_handshake(ts, *out_hst_mode);
}

static int cyttsp4_read_sysinfo(struct cyttsp4_baffin *ts)
{
	struct device *dev = &ts->client->dev;
	struct cyttsp4_sysinfo_data si_data;
	struct cyttsp4_pcfg pcfg;
	struct cyttsp4_opcfg opcfg;
	u16 pcfg_ofs, opcfg_ofs, ddata_ofs;
	size_t opcfg_sz;
	int i, ret;

	ret = cyttsp4_i2c_read(ts->client, CY_REG_BASE, &si_data, sizeof(si_data));
	if (ret) {
		dev_err(dev, "Failed to read sysinfo header: %d\n", ret);
		return ret;
	}

	pcfg_ofs = cy_merge_bytes(si_data.pcfg_ofsh, si_data.pcfg_ofsl);
	opcfg_ofs = cy_merge_bytes(si_data.opcfg_ofsh, si_data.opcfg_ofsl);
	ddata_ofs = cy_merge_bytes(si_data.ddata_ofsh, si_data.ddata_ofsl);

	if (pcfg_ofs == 0 || opcfg_ofs == 0 || opcfg_ofs <= pcfg_ofs ||
	    ddata_ofs <= opcfg_ofs || pcfg_ofs > 0xF0 || opcfg_ofs > 0xF0) {
		dev_err(dev,
			"Invalid sysinfo offsets: pcfg=%u opcfg=%u ddata=%u (hst=0x%02x)\n",
			pcfg_ofs, opcfg_ofs, ddata_ofs, si_data.hst_mode);
		return -EINVAL;
	}

	ret = cyttsp4_i2c_read(ts->client, pcfg_ofs, &pcfg, sizeof(pcfg));
	if (ret) {
		dev_err(dev, "Failed to read pcfg @ %u: %d\n", pcfg_ofs, ret);
		return ret;
	}

	ts->max_x = cy_merge_bytes(pcfg.res_xh & CY_PCFG_RES_MASK, pcfg.res_xl);
	ts->x_origin = !!(pcfg.res_xh & CY_PCFG_ORIGIN_MASK);
	ts->max_y = cy_merge_bytes(pcfg.res_yh & CY_PCFG_RES_MASK, pcfg.res_yl);
	ts->y_origin = !!(pcfg.res_yh & CY_PCFG_ORIGIN_MASK);
	ts->max_p = cy_merge_bytes(pcfg.max_zh, pcfg.max_zl);

	if (ts->max_x == 0)
		ts->max_x = 480;
	if (ts->max_y == 0)
		ts->max_y = 800;
	if (ts->max_p == 0)
		ts->max_p = 255;

	memset(&opcfg, 0, sizeof(opcfg));
	opcfg_sz = min_t(size_t, ddata_ofs - opcfg_ofs, sizeof(opcfg));
	ret = cyttsp4_i2c_read(ts->client, opcfg_ofs, &opcfg, opcfg_sz);
	if (ret) {
		dev_err(dev, "Failed to read opcfg @ %u (%zu bytes): %d\n",
			opcfg_ofs, opcfg_sz, ret);
		return ret;
	}

	ts->cmd_ofs = opcfg.cmd_ofs;
	ts->rep_ofs = opcfg.rep_ofs;
	ts->num_btns = opcfg.num_btns;
	ts->tt_stat_ofs = opcfg.tt_stat_ofs;
	ts->max_tchs = opcfg.max_tchs & CY_BYTE_OFS_MASK;
	ts->tch_rec_size = opcfg.tch_rec_size & CY_BYTE_OFS_MASK;
	ts->mode_size = ts->tt_stat_ofs + 1;

	if (ts->max_tchs > CY_MAX_SLOTS)
		ts->max_tchs = CY_MAX_SLOTS;
	if (ts->mode_size == 0 || ts->mode_size > CY_MAX_MODE_SIZE ||
	    ts->tch_rec_size == 0 ||
	    (size_t)ts->max_tchs * ts->tch_rec_size > CY_MAX_DATA_SIZE) {
		dev_err(dev,
			"Invalid opcfg sizes: mode_sz=%u max_tchs=%u rec_sz=%u\n",
			ts->mode_size, ts->max_tchs, ts->tch_rec_size);
		return -EINVAL;
	}

	for (i = 0; i < CY_NUM_TCH_FIELDS; i++) {
		ts->tch_abs[i].ofs = opcfg.tch_rec_old[i].loc & CY_BYTE_OFS_MASK;
		ts->tch_abs[i].bofs = (opcfg.tch_rec_old[i].loc & CY_BOFS_MASK) >>
				      CY_BOFS_SHIFT;
		ts->tch_abs[i].size = cy_bits_to_bytes(opcfg.tch_rec_old[i].size,
						       &ts->tch_abs[i].max);
	}

	if (ts->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
		for (i = 0; i < CY_NUM_EXT_TCH_FIELDS; i++) {
			int idx = CY_NUM_TCH_FIELDS + i;

			ts->tch_abs[idx].ofs = opcfg.tch_rec_new[i].loc & CY_BYTE_OFS_MASK;
			ts->tch_abs[idx].bofs = (opcfg.tch_rec_new[i].loc & CY_BOFS_MASK) >>
						CY_BOFS_SHIFT;
			ts->tch_abs[idx].size = cy_bits_to_bytes(opcfg.tch_rec_new[i].size,
								 &ts->tch_abs[idx].max);
		}
	}

	dev_info(dev,
		 "TMA46x sysinfo: %ux%u (max_p=%u) max_tchs=%u rec_sz=%u mode_sz=%u rep_ofs=%u tt_stat_ofs=%u btns=%u\n",
		 ts->max_x, ts->max_y, ts->max_p, ts->max_tchs,
		 ts->tch_rec_size, ts->mode_size, ts->rep_ofs,
		 ts->tt_stat_ofs, ts->num_btns);

	return 0;
}

static int cyttsp4_startup(struct cyttsp4_baffin *ts)
{
	struct device *dev = &ts->client->dev;
	u8 mode[3] = { 0 };
	u8 hst_mode = 0;
	int ret;

	/* Hard power-cycle reset via GPLDO5 (2.8V) + GPLDO6 (3.3V) */
	cyttsp4_hw_power(ts, false);
	msleep(20);
	ret = cyttsp4_hw_power(ts, true);
	if (ret)
		return ret;

	/* Wait for TMA46x bootloader heartbeat (up to 400ms after power-on) */
	msleep(80);
	for (ret = -EIO; ret != 0; ) {
		int attempt;

		for (attempt = 0; attempt < 16; attempt++) {
			ret = cyttsp4_i2c_read(ts->client, CY_REG_BASE,
					       mode, sizeof(mode));
			if (!ret)
				break;
			msleep(20);
		}
		break;
	}
	if (ret) {
		dev_err(dev, "No I2C response from TMA46x @ 0x%02x: %d\n",
			ts->client->addr, ret);
		return ret;
	}

	dev_info(dev, "TMA46x boot mode[0..2]=%02x %02x %02x\n",
		 mode[0], mode[1], mode[2]);

	if (CY_IS_BOOTLOADER(mode[0])) {
		ret = cyttsp4_i2c_write(ts->client, CY_REG_BASE,
					cy_ldr_exit, sizeof(cy_ldr_exit));
		if (ret) {
			dev_err(dev, "Failed to write ldr_exit: %d\n", ret);
			return ret;
		}

		ret = cyttsp4_wait_mode(ts, CY_HST_SYSINFO, &hst_mode, 1500);
		if (ret)
			return ret;

		ret = cyttsp4_handshake(ts, hst_mode);
		if (ret)
			return ret;
	} else if ((mode[0] & CY_HST_MODE) != CY_HST_SYSINFO) {
		ret = cyttsp4_set_mode(ts, CY_HST_SYSINFO, &hst_mode);
		if (ret)
			return ret;
	} else {
		ret = cyttsp4_handshake(ts, mode[0]);
		if (ret)
			return ret;
	}

	ret = cyttsp4_read_sysinfo(ts);
	if (ret)
		return ret;

	ret = cyttsp4_set_mode(ts, CY_HST_OPERATE, &hst_mode);
	if (ret) {
		dev_err(dev, "Failed to enter OPERATIONAL mode: %d\n", ret);
		return ret;
	}

	ts->ready = true;
	return 0;
}

static int cyttsp4_get_axis(const u8 *rec,
			    const struct cyttsp4_tch_abs_params *p)
{
	int val = 0;
	int i;

	if (p->size == 0)
		return 0;

	for (i = 0; i < p->size; i++)
		val = (val << 8) | (rec[p->ofs + i] >> p->bofs);

	if (p->max > 0)
		val &= (int)(p->max - 1);

	return val;
}

static void cyttsp4_report_buttons(struct cyttsp4_baffin *ts)
{
	u8 btn_mask;
	int i;

	if (!ts->btn_input || ts->num_btns == 0)
		return;
	if ((size_t)ts->rep_ofs + 2 >= ts->mode_size)
		return;

	btn_mask = ts->xy_mode[ts->rep_ofs + 2];
	for (i = 0; i < min_t(int, ts->num_btns, CY_MAX_BTNS); i++) {
		bool pressed = ((btn_mask >> (i * CY_BITS_PER_BTN)) & 0x03) == 1;

		if (pressed != ts->btn_state[i]) {
			ts->btn_state[i] = pressed;
			input_report_key(ts->btn_input, cy_btn_keys[i], pressed);
			input_sync(ts->btn_input);
		}
	}
}

static void cyttsp4_recovery_worker(struct work_struct *work)
{
	struct cyttsp4_baffin *ts =
		container_of(work, struct cyttsp4_baffin, recovery_work);

	mutex_lock(&ts->lock);
	if (ts->client->irq > 0)
		disable_irq(ts->client->irq);
	ts->ready = false;
	cyttsp4_startup(ts);
	if (ts->client->irq > 0)
		enable_irq(ts->client->irq);
	mutex_unlock(&ts->lock);
}

static irqreturn_t cyttsp4_irq_handler(int irq, void *dev_id)
{
	struct cyttsp4_baffin *ts = dev_id;
	u8 hst_mode, rep_stat, num_tch;
	int i, ret;

	mutex_lock(&ts->lock);
	if (!ts->ready) {
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}

	ret = cyttsp4_i2c_read(ts->client, CY_REG_BASE,
			       ts->xy_mode, ts->mode_size);
	if (ret) {
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}

	hst_mode = ts->xy_mode[0];

	if (CY_IS_BOOTLOADER(hst_mode)) {
		dev_warn(&ts->client->dev,
			 "Unexpected reset into bootloader, scheduling recovery\n");
		ts->ready = false;
		schedule_work(&ts->recovery_work);
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}

	if (hst_mode & CY_HST_MODE_CHANGE) {
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}

	if ((hst_mode & CY_HST_MODE) != CY_HST_OPERATE) {
		cyttsp4_handshake(ts, hst_mode);
		mutex_unlock(&ts->lock);
		return IRQ_HANDLED;
	}

	rep_stat = (ts->rep_ofs + 1 < ts->mode_size) ?
		   ts->xy_mode[ts->rep_ofs + 1] : 0;

	if (!CY_IS_BAD_PKT(rep_stat)) {
		cyttsp4_report_buttons(ts);

		num_tch = CY_GET_NUM_TOUCHES(ts->xy_mode[ts->tt_stat_ofs]);
		if (num_tch > ts->max_tchs)
			num_tch = ts->max_tchs;

		if (num_tch > 0) {
			ret = cyttsp4_i2c_read(ts->client,
					       ts->tt_stat_ofs + 1,
					       ts->xy_data,
					       num_tch * ts->tch_rec_size);
			if (ret)
				num_tch = 0;
		}

		for (i = 0; i < num_tch; i++) {
			const u8 *rec = &ts->xy_data[i * ts->tch_rec_size];
			int x = cyttsp4_get_axis(rec, &ts->tch_abs[CY_TCH_X]);
			int y = cyttsp4_get_axis(rec, &ts->tch_abs[CY_TCH_Y]);
			int p = cyttsp4_get_axis(rec, &ts->tch_abs[CY_TCH_P]);
			int t = cyttsp4_get_axis(rec, &ts->tch_abs[CY_TCH_T]);
			int e = cyttsp4_get_axis(rec, &ts->tch_abs[CY_TCH_E]);

			if (t < 0 || t >= CY_MAX_SLOTS)
				continue;

			if (ts->x_origin && x <= ts->max_x)
				x = ts->max_x - x;
			if (ts->y_origin && y <= ts->max_y)
				y = ts->max_y - y;

			input_mt_slot(ts->input, t);
			if (e == CY_EV_LIFTOFF) {
				input_mt_report_slot_state(ts->input,
							   MT_TOOL_FINGER,
							   false);
			} else {
				input_mt_report_slot_state(ts->input,
							   MT_TOOL_FINGER,
							   true);
				touchscreen_report_pos(ts->input, &ts->prop,
						       x, y, true);
				input_report_abs(ts->input, ABS_MT_PRESSURE, p);
				if (ts->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
					int maj = cyttsp4_get_axis(rec,
								   &ts->tch_abs[CY_TCH_MAJ]);
					int min = cyttsp4_get_axis(rec,
								   &ts->tch_abs[CY_TCH_MIN]);
					int ori = cyttsp4_get_axis(rec,
								   &ts->tch_abs[CY_TCH_OR]);

					if (p > 0 && maj == 0)
						maj = min = 1;
					if (ori >= 128)
						ori -= 256;
					input_report_abs(ts->input,
							 ABS_MT_TOUCH_MAJOR, maj);
					input_report_abs(ts->input,
							 ABS_MT_TOUCH_MINOR, min);
					input_report_abs(ts->input,
							 ABS_MT_ORIENTATION, ori);
				}
			}
		}

		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}

	cyttsp4_handshake(ts, hst_mode);
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static int cyttsp4_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cyttsp4_baffin *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	mutex_init(&ts->lock);
	INIT_WORK(&ts->recovery_work, cyttsp4_recovery_worker);
	i2c_set_clientdata(client, ts);

	ts->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(ts->vdd)) {
		if (PTR_ERR(ts->vdd) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ts->vdd = NULL;
	}

	ts->avdd = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(ts->avdd)) {
		if (PTR_ERR(ts->avdd) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ts->avdd = NULL;
	}

	ret = cyttsp4_startup(ts);
	if (ret) {
		dev_err(dev, "TMA46x startup failed: %d\n", ret);
		cyttsp4_hw_power(ts, false);
		return ret;
	}

	/* Multitouch input device (cyttsp4_mt) */
	ts->input = devm_input_allocate_device(dev);
	if (!ts->input) {
		cyttsp4_hw_power(ts, false);
		return -ENOMEM;
	}

	ts->input->name = "cyttsp4_mt";
	ts->input->id.bustype = BUS_I2C;
	ts->input->dev.parent = dev;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, ts->max_p, 0, 0);
	if (ts->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
		input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
		input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
		input_set_abs_params(ts->input, ABS_MT_ORIENTATION, -128, 127, 0, 0);
	}
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	/* Keep hardware sysinfo resolution authoritative over fallback DT size */
	input_abs_set_max(ts->input, ABS_MT_POSITION_X, ts->max_x);
	input_abs_set_max(ts->input, ABS_MT_POSITION_Y, ts->max_y);
	ts->prop.max_x = ts->max_x;
	ts->prop.max_y = ts->max_y;

	ret = input_mt_init_slots(ts->input, CY_MAX_SLOTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret) {
		cyttsp4_hw_power(ts, false);
		return ret;
	}

	ret = input_register_device(ts->input);
	if (ret) {
		cyttsp4_hw_power(ts, false);
		return ret;
	}

	/* Capacitive buttons input device (cyttsp4_btn -> cyttsp4_btn.kl) */
	if (ts->num_btns > 0) {
		int i;

		ts->btn_input = devm_input_allocate_device(dev);
		if (ts->btn_input) {
			ts->btn_input->name = "cyttsp4_btn";
			ts->btn_input->id.bustype = BUS_I2C;
			ts->btn_input->dev.parent = dev;
			for (i = 0; i < min_t(int, ts->num_btns, CY_MAX_BTNS); i++)
				input_set_capability(ts->btn_input, EV_KEY,
						     cy_btn_keys[i]);
			if (input_register_device(ts->btn_input))
				ts->btn_input = NULL;
		}
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						cyttsp4_irq_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"cyttsp4_mt", ts);
		if (ret) {
			dev_err(dev, "Failed to request IRQ %d: %d\n",
				client->irq, ret);
			cyttsp4_hw_power(ts, false);
			return ret;
		}
	}

	dev_info(dev, "Cypress TMA46x (cyttsp4) touchscreen ready (irq=%d)\n",
		 client->irq);
	return 0;
}

static void cyttsp4_remove(struct i2c_client *client)
{
	struct cyttsp4_baffin *ts = i2c_get_clientdata(client);

	cancel_work_sync(&ts->recovery_work);
	cyttsp4_hw_power(ts, false);
}

static int cyttsp4_suspend(struct device *dev)
{
	struct cyttsp4_baffin *ts = dev_get_drvdata(dev);
	int i;

	cancel_work_sync(&ts->recovery_work);
	mutex_lock(&ts->lock);
	ts->ready = false;
	if (ts->client->irq > 0)
		disable_irq(ts->client->irq);

	/* Lift all active slots and buttons cleanly */
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	if (ts->btn_input) {
		for (i = 0; i < CY_MAX_BTNS; i++) {
			if (ts->btn_state[i]) {
				ts->btn_state[i] = false;
				input_report_key(ts->btn_input, cy_btn_keys[i], 0);
			}
		}
		input_sync(ts->btn_input);
	}

	cyttsp4_hw_power(ts, false);
	mutex_unlock(&ts->lock);
	return 0;
}

static int cyttsp4_resume(struct device *dev)
{
	struct cyttsp4_baffin *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->lock);
	cyttsp4_startup(ts);
	if (ts->client->irq > 0)
		enable_irq(ts->client->irq);
	mutex_unlock(&ts->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cyttsp4_pm_ops, cyttsp4_suspend, cyttsp4_resume);

static const struct of_device_id cyttsp4_of_match[] = {
	{ .compatible = "cypress,cyttsp4-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, cyttsp4_of_match);

static const struct i2c_device_id cyttsp4_id[] = {
	{ "cyttsp4_i2c_adapter" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cyttsp4_id);

static struct i2c_driver cyttsp4_driver = {
	.driver = {
		.name = "cyttsp4_i2c_baffin",
		.of_match_table = cyttsp4_of_match,
		.pm = pm_sleep_ptr(&cyttsp4_pm_ops),
	},
	.probe = cyttsp4_probe,
	.remove = cyttsp4_remove,
	.id_table = cyttsp4_id,
};
module_i2c_driver(cyttsp4_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Cypress TrueTouch Gen4 (TMA46x) I2C Touchscreen Driver");
MODULE_LICENSE("GPL");
