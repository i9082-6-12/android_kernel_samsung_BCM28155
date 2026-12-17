// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modern ALSA PCM / Mixer driver for Broadcom BCM28155 (Capri) CAPH Audio
 * with real AUDIOH IHF/Headset/Earpiece DAC FIFO playback and BCM59056 PMIC
 * Class-D Speaker & Class-G Headset Amplifier control.
 *
 * Verified against BCM28155 silicon RDB and GT-I9082 kernel 3.0 reference:
 *   KHUB_CLK : 0x34000000 (WR_ACCESS 0x000, POLICY_FREQ 0x008, POLICY_CTL 0x00C,
 *              POLICY0..3_MASK1/2 0x010..0x054, AUDIOH_CLKGATE 0x4A0,
 *              CAPH_CLKGATE 0x4B0, KHUB_RST_MGR 0xF00..0xF08)
 *   AUDIOH   : 0x35020000..0x35025FFF (DAC_CTL 0x000, STEREO_FIFO_CTRL 0x020,
 *              IHF_FIFO_CTRL 0x024, VOUT_FIFO_CTRL 0x028, FIFO_STATUS 0x03C..0x044,
 *              AUDIOTX_ISO 0x100, EP_DAC_CTRL 0x104, EP_PWR 0x108, EP_DRV 0x10C,
 *              HS_DAC_CTRL 0x114, HS_PWR 0x118, IHF_DAC_CTRL 0x11C, IHF_PWR 0x120,
 *              DAC_CTRL 0x124, STEREO_FIFO_DATA 0x4800, IHF_FIFO_DATA 0x5000,
 *              VOUT_FIFO_DATA 0x5800)
 *   BCM59056 : primary I2C regmap @ 0x08 (PLLCTRL 0x1B, PMUREV 0x1F)
 *              secondary I2C regmap @ 0x0c (IHF 0x60..0x7B, HS 0x7A..0x8B;
 *              B0 vs A0 register map auto-detected via PMUREV)
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/bcm590xx.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/control.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

/* KHUB clock & reset manager register offsets (0x34000000..0x34000FFF) */
#define KHUB_WR_ACCESS			0x0000
#define KHUB_WR_ACCESS_KEY		0x00A5A501
#define KHUB_POLICY_FREQ		0x0008
#define KHUB_POLICY_FREQ_208M_ALL	0x06060606
#define KHUB_POLICY_CTL			0x000C
#define KHUB_POLICY_CTL_GO		BIT(0)
#define KHUB_POLICY_CTL_GO_AC		BIT(1)
#define KHUB_POLICY0_MASK1		0x0010
#define KHUB_POLICY0_MASK2		0x0048
#define KHUB_POLICY_MASK1_SSP4		BIT(24)
#define KHUB_POLICY_MASK1_CAPH		BIT(23)
#define KHUB_POLICY_MASK1_HUB		BIT(5)
#define KHUB_POLICY_MASK2_AUDIOH	BIT(23)
#define KHUB_AUDIOH_CLKGATE		0x04A0
#define KHUB_AUDIOH_CLKGATE_ALL_EN	0x000001FF /* APB+156M+26M+2P4M SW+EN + APB_HYST */
#define KHUB_AUDIOH_APB_STPRSTS		BIT(16)
#define KHUB_AUDIOH_ALL_STPRSTS		0x00550000 /* APB|156M|26M|2P4M running */
#define KHUB_SSP4_CLKGATE		0x04AC
#define KHUB_SSP4_CLKGATE_ALL_EN	0x0000003F /* APB+SSP4+SSP4_AUDIO SW+EN */
#define KHUB_SSP4_APB_STPRSTS		BIT(16)
#define KHUB_CAPH_CLKGATE		0x04B0
#define KHUB_SSP4_AUDIO_DIV		0x0A30

#define KHUB_RST_WR_ACCESS		0x0F00
#define KHUB_RST_SOFT_RSTN1		0x0F08
#define KHUB_RST_SSP4_SOFT_RSTN		BIT(18)
#define KHUB_RST_AUDIOH_SOFT_RSTN	BIT(15)
#define KHUB_RST_APB10_SOFT_RSTN	BIT(8)
#define KHUB_RST_APB9_SOFT_RSTN		BIT(7)

/* Capri SSP4 (SSPIL @ 0x35028000) I2S registers for BCM4334 FM Radio */
#define SSPIL_CONTROL			0x0000
#define SSPIL_CONTROL_SOFT_RESET	BIT(31)
#define SSPIL_CONTROL_SLAVE		BIT(1)
#define SSPIL_CONTROL_ENABLE		BIT(0)
#define SSPIL_SCHEDULER_CONTROL		0x0020
#define SSPIL_SCHED_WBS			BIT(28)
#define SSPIL_SCHED_ENABLE		BIT(0)
#define SSPIL_STATE_MACHINE_CONTROL	0x0028
#define SSPIL_FIFO_SHARING		0x0030
#define SSPIL_CLKDIV			0x0034
#define SSPIL_FIFOTX_0_CONTROL		0x0040
#define SSPIL_FIFORX_0_CONTROL		0x0048
#define SSPIL_FIFORX0_LEVEL_SHIFT	20
#define SSPIL_FIFORX0_LEVEL_MASK	0xFFF00000
#define SSPIL_FIFORX0_EMPTY		BIT(19)
#define SSPIL_FIFORX0_PACK_16BIT	(1 << 1)
#define SSPIL_FIFORX0_RESET		BIT(0)
#define SSPIL_TASK0_DESC_MSB		0x0100
#define SSPIL_TASK0_DESC_LSB		0x0104
#define SSPIL_SEQUENCE_0		0x0200
#define SSPIL_SEQUENCE_1		0x0204
#define SSPIL_FRAME0_CS_IDLE_DEF	0x0300
#define SSPIL_FRAME0_SCLK_DEF		0x0304
#define SSPIL_FRAME0_TX_DEF		0x0308
#define SSPIL_FRAME0_RX_DEF		0x030C
#define SSPIL_FIFO_ENTRY0RX		0x0600

/* AUDIOH APB registers (0x35020000, 32-bit APB offsets) */
#define AUDIOH_DAC_CTL			0x0000
#define AUDIOH_DAC_CTL_VOUT_SDM_MUTE	BIT(20)
#define AUDIOH_DAC_CTL_IHF_SDM_MUTE_L	BIT(19)
#define AUDIOH_DAC_CTL_IHF_SDM_MUTE_R	BIT(18)
#define AUDIOH_DAC_CTL_HS_SDM_MUTE_L	BIT(17)
#define AUDIOH_DAC_CTL_HS_SDM_MUTE_R	BIT(16)
#define AUDIOH_DAC_CTL_VOUT_MUTE	BIT(10)
#define AUDIOH_DAC_CTL_IHF_MUTE		BIT(9)
#define AUDIOH_DAC_CTL_HS_MUTE		BIT(8)
#define AUDIOH_DAC_CTL_VOUT_EN		BIT(4)
#define AUDIOH_DAC_CTL_IHF_L_EN		BIT(3)
#define AUDIOH_DAC_CTL_IHF_R_EN		BIT(2)
#define AUDIOH_DAC_CTL_HS_L_EN		BIT(1)
#define AUDIOH_DAC_CTL_HS_R_EN		BIT(0)

#define AUDIOH_ADC_CTL			0x0004
#define AUDIOH_ADC_CTL_AMIC_EN		BIT(4)

#define AUDIOH_STEREO_FIFO_CTRL		0x0020
#define AUDIOH_IHF_FIFO_CTRL		0x0024
#define AUDIOH_VOUT_FIFO_CTRL		0x0028
#define AUDIOH_VIN_FIFO_CTRL		0x0034
#define AUDIOH_FIFO_MONO		BIT(14)
#define AUDIOH_FIFO_24BIT		BIT(13)
#define AUDIOH_FIFO_PACK		BIT(12)
#define AUDIOH_FIFO_CLEAR		BIT(7)

#define AUDIOH_STEREO_FIFO_STATUS	0x003C
#define AUDIOH_IHF_FIFO_STATUS		0x0040
#define AUDIOH_VOUT_FIFO_STATUS		0x0044
#define AUDIOH_VIN_FIFOR_STATUS		0x0050
#define AUDIOH_VIN_FIFOL_STATUS		0x0058
#define AUDIOH_FIFO_NEAR_FULL		BIT(12)
#define AUDIOH_FIFO_NEAR_EMPTY		BIT(11)
#define AUDIOH_FIFO_ENTRY_MASK		0xFF

#define AUDIOH_ADCPATH_GLOBAL_CTRL	0x0060
#define AUDIOH_ADCPATH_FIFO_CLEAR	BIT(8)
#define AUDIOH_ADCPATH_GLOBAL_EN	BIT(0)

#define AUDIOH_AUDIOTX_ISO		0x0100
#define AUDIOH_EP_DAC_CTRL		0x0104
#define AUDIOH_EP_PWR			0x0108
#define AUDIOH_EP_PWR_RESET		BIT(4)
#define AUDIOH_EP_PWR_IHF_REF_PD	BIT(2)
#define AUDIOH_EP_PWR_DAC_PD		BIT(0)

#define AUDIOH_EP_DRV			0x010C
#define AUDIOH_EP_DRV_MUTE		BIT(1)
#define AUDIOH_EP_DRV_PD		BIT(0)

#define AUDIOH_HS_DAC_CTRL		0x0114
#define AUDIOH_HS_PWR			0x0118
#define AUDIOH_HS_PWR_RESET		BIT(4)
#define AUDIOH_HS_PWR_REF_PD		BIT(2)
#define AUDIOH_HS_PWR_DACR_PD		BIT(1)
#define AUDIOH_HS_PWR_DACL_PD		BIT(0)

#define AUDIOH_IHF_DAC_CTRL		0x011C
#define AUDIOH_IHF_PWR			0x0120
#define AUDIOH_IHF_PWR_RESET		BIT(4)
#define AUDIOH_IHF_PWR_DACR_PD		BIT(1)
#define AUDIOH_IHF_PWR_DACL_PD		BIT(0)

#define AUDIOH_DAC_CTRL			0x0124
#define AUDIOH_DAC_CTRL_I_CLK_PD	BIT(29)
#define AUDIOH_DAC_CTRL_SPARE_AMP_EN	BIT(8)

/* AUDIOH Analog Mic RX registers (verified against chal_analogmic.c) */
#define AUDIOH_AUDIORX_VRX1		0x0200
#define AUDIOH_VRX1_LDO_DIG_PWRDN	BIT(27)
#define AUDIOH_VRX1_GAINCTRL_SHIFT	16
#define AUDIOH_VRX1_GAINCTRL_MASK	0x003F0000
#define AUDIOH_VRX1_RCM_SHIFT		8
#define AUDIOH_VRX1_RCM_MASK		0x00001F00
#define AUDIOH_VRX1_SEL_MIC1B_MIC2	BIT(6)
#define AUDIOH_VRX1_APMCLK_PWRDN	BIT(2)
#define AUDIOH_VRX1_CMBUF_PWRDN		BIT(1)
#define AUDIOH_VRX1_VRX_PWRDN		BIT(0)
#define AUDIOH_AUDIORX_VREF		0x0208
#define AUDIOH_VREF_FASTSETTLE		BIT(1)
#define AUDIOH_VREF_PWRUP		BIT(0)
#define AUDIOH_AUDIORX_VMIC		0x020C
#define AUDIOH_VMIC_MIC_PWRDN		BIT(2)
#define AUDIOH_VMIC_MIC_EN		BIT(1)
#define AUDIOH_AUDIORX_BIAS		0x0210
#define AUDIOH_BIAS_PWRUP		BIT(0)
#define AUDIOH_AUDIORX_CTRL		0x0214

#define AUDIOH_STEREO_FIFO_DATA		0x4800
#define AUDIOH_IHF_FIFO_DATA		0x5000
#define AUDIOH_VOUT_FIFO_DATA		0x5800
#define AUDIOH_VIN_FIFOR_DATA0		0x6800
#define AUDIOH_VIN_FIFOL_DATA0		0x6C00

/* Shared ACI mic bias register offsets (0x3500E000, kona_mic_bias.c) */
#define ACI_MIC_BIAS_OFF		0x00C4
#define ACI_ACI_CTRL_OFF		0x00D0
#define ACI_ADC_CTRL_OFF		0x00D4
#define ACI_SLEEP_CTRL_OFF		0x00D8

/* BCM59056 primary I2C page (0x08) PLL & rev registers */
#define BCM59056_REG_PLLCTRL		0x1B
#define BCM59056_PLL_EN			BIT(1)
#define BCM59056_PLL_AUDIO_EN		BIT(5)
#define BCM59056_REG_PMUREV		0x1F

/* BCM59056 secondary I2C page (0x0c) common IHF regs (A0 and B0) */
#define BCM59056_REG_IHFTOP_IDDQ	0x60
#define BCM59056_REG_IHFLDO_PUP		0x62
#define BCM59056_REG_IHFPOP		0x63
#define BCM59056_IHFAUTO_SEQ		BIT(6)
#define BCM59056_IHFPOP_PUP		BIT(3)
#define BCM59056_IHFPOP_BYPASS		BIT(2)
#define BCM59056_IHFPOP_TIME_MASK	0x03

/* BCM59056 revision-dependent secondary I2C audio registers */
struct bcm59056_audio_regs {
	u8 ihf_hi_gain;
	u8 ihf_pga2_gain;
	u8 hs_cp3;
	u8 hs_pga1;
	u8 hs_pga2;
	u8 hs_pga3;
	u8 hs_pup1;
	u8 hs_pup2;
};

static const struct bcm59056_audio_regs bcm59056_b0_regs = {
	.ihf_hi_gain   = 0x6D,
	.ihf_pga2_gain = 0x6E,
	.hs_cp3        = 0x82,
	.hs_pga1       = 0x86,
	.hs_pga2       = 0x87,
	.hs_pga3       = 0x88,
	.hs_pup1       = 0x8A,
	.hs_pup2       = 0x8B,
};

static const struct bcm59056_audio_regs bcm59056_a0_regs = {
	.ihf_hi_gain   = 0x69,
	.ihf_pga2_gain = 0x6A,
	.hs_cp3        = 0x7A,
	.hs_pga1       = 0x7E,
	.hs_pga2       = 0x7F,
	.hs_pga3       = 0x80,
	.hs_pup1       = 0x82,
	.hs_pup2       = 0x83,
};

#define BCM59056_IHF_HI_GAIN_MASK	BIT(3)
#define BCM59056_HS_CP3_CG_SEL		BIT(2)
#define BCM59056_HS_PUP1_IDDQ		BIT(4)
#define BCM59056_HS_PUP2_PWRUP		BIT(6)
/* BCM59056 HSPGA3 bits (verified against 3.0 bcmpmu_audio.h & bcmpmu_audio.c) */
#define BCM59056_HS_PGA3_RAMPDIS	BIT(7)	/* 0x80 */
#define BCM59056_HS_PGA3_ACINADJ	BIT(5)	/* 0x20 */
#define BCM59056_HS_PGA3_ENACCPL	BIT(2)	/* 0x04 */
#define BCM59056_HS_PGA3_PULLDNSJ	BIT(1)	/* 0x02 */
#define BCM59056_HS_PGA3_DIFF_AC_MASK	(BCM59056_HS_PGA3_RAMPDIS | \
					 BCM59056_HS_PGA3_ACINADJ | \
					 BCM59056_HS_PGA3_ENACCPL | \
					 BCM59056_HS_PGA3_PULLDNSJ)
#define BCM59056_HS_PGA3_DIFF_AC_ON	(BCM59056_HS_PGA3_RAMPDIS | \
					 BCM59056_HS_PGA3_ACINADJ | \
					 BCM59056_HS_PGA3_ENACCPL)

enum caph_playback_path {
	CAPH_PATH_SPEAKER = 0,
	CAPH_PATH_HEADPHONE = 1,
	CAPH_PATH_EARPIECE = 2,
	CAPH_PATH_COUNT = 3,
};

static const char * const caph_path_texts[CAPH_PATH_COUNT] = {
	"Speaker",
	"Headphone",
	"Earpiece",
};

enum caph_capture_path {
	CAPH_CAP_MAIN_MIC = 0,
	CAPH_CAP_HEADSET_MIC = 1,
	CAPH_CAP_FM_RADIO = 2,
	CAPH_CAP_COUNT = 3,
};

static const char * const caph_capture_texts[CAPH_CAP_COUNT] = {
	"Main Mic",
	"Headset Mic",
	"FM Radio",
};

enum caph_audio_mode {
	CAPH_MODE_NORMAL = 0,
	CAPH_MODE_RINGTONE = 1,
	CAPH_MODE_IN_CALL = 2,
	CAPH_MODE_IN_COMMUNICATION = 3,
	CAPH_MODE_FM_RADIO = 4,
	CAPH_MODE_COUNT = 5,
};

static const char * const caph_mode_texts[CAPH_MODE_COUNT] = {
	"Normal",
	"Ringtone",
	"In Call",
	"In Communication",
	"FM Radio",
};

/* 125us tick = 6 frames @ 48 kHz (fits cleanly inside 8-entry AUDIOH HW FIFO) */
#define CAPH_TICK_NS			125000ULL
#define CAPH_AUDIOH_FIFO_DEPTH		8

struct bcm_capri_caph {
	struct device *dev;
	struct snd_card *card;
	struct snd_pcm *pcm;

	void __iomem *audioh_base;
	void __iomem *cfifo_base;
	void __iomem *aadmac_base;
	void __iomem *ssasw_base;
	void __iomem *srcmixer_base;
	void __iomem *khub_clk_base;
	void __iomem *aci_base;
	void __iomem *ssp4_base;
	struct clk *aci_clk;
	int irq;

	struct bcm590xx *pmu;
	const struct bcm59056_audio_regs *pmu_regs;
	unsigned int pmurev;
	struct mutex pmu_lock;
	struct work_struct amp_work;
	struct work_struct mic_work;
	bool amp_want_on;
	bool mic_want_on;
	bool mic_powered;
	bool aci_clk_on;
	bool pll_powered;
	bool ihf_powered;
	bool hs_powered;
	bool logged_first_play;

	int playback_path;
	int capture_path;
	int audio_mode;
	bool master_unmute;
	bool speaker_en;
	bool headphone_en;
	bool earpiece_en;
	bool mic_unmute;
	bool voice_mute;
	bool bt_sco_en;
	bool audioh_ready;
	bool ssp4_ready;
	bool ssp4_running;
	bool fm_playback_en;
	int fm_vol;		/* 0..100 */
	int voice_vol;		/* 0..100 */
	u32 last_fm_word;
	u32 last_clkgate;
	int master_vol;		/* 0..100 */
	int speaker_vol;	/* 0..63 */
	int headphone_vol;	/* 0..63 */
	int earpiece_vol;	/* 0..63 */
	int mic_vol;		/* 0..63 */
	s16 last_cap_sample;

	struct snd_pcm_substream *playback_substream;
	struct snd_pcm_substream *capture_substream;
	struct hrtimer pcm_timer;
	snd_pcm_uframes_t play_hw_ptr;
	snd_pcm_uframes_t play_period_acc;
	u64 play_rem_ns;
	u64 play_last_ns;
	snd_pcm_uframes_t cap_hw_ptr;
	snd_pcm_uframes_t cap_period_acc;
	u64 cap_rem_ns;
	u64 cap_last_ns;
	spinlock_t lock;
};

static bool caph_enable_clocks(struct bcm_capri_caph *caph, bool enable)
{
	u32 val, rst1;
	int i;

	if (!caph->khub_clk_base) {
		caph->audioh_ready = false;
		return false;
	}

	if (!enable)
		return caph->audioh_ready;

	/* Unlock KHUB CCU (keep bootloader/platform KHUB_POLICY_FREQ intact!) */
	writel(KHUB_WR_ACCESS_KEY, caph->khub_clk_base + KHUB_WR_ACCESS);

	/* Enable CAPH/HUB + AUDIOH in all 4 KHUB policies */
	for (i = 0; i < 4; i++) {
		u32 off1 = KHUB_POLICY0_MASK1 + i * 4;
		u32 off2 = KHUB_POLICY0_MASK2 + i * 4;

		val = readl(caph->khub_clk_base + off1);
		val |= KHUB_POLICY_MASK1_CAPH | KHUB_POLICY_MASK1_HUB |
		       KHUB_POLICY_MASK1_SSP4;
		writel(val, caph->khub_clk_base + off1);

		val = readl(caph->khub_clk_base + off2);
		val |= KHUB_POLICY_MASK2_AUDIOH | KHUB_POLICY_MASK1_SSP4;
		writel(val, caph->khub_clk_base + off2);
	}

	/* Trigger KHUB policy engine update */
	writel(KHUB_POLICY_CTL_GO | KHUB_POLICY_CTL_GO_AC,
	       caph->khub_clk_base + KHUB_POLICY_CTL);
	for (i = 0; i < 200; i++) {
		if (!(readl(caph->khub_clk_base + KHUB_POLICY_CTL) &
		      KHUB_POLICY_CTL_GO))
			break;
		udelay(10);
	}

	/*
	 * Broadcom Kona CCU convention (verified in kernel 3.0 AUDIOH_hw_setClk):
	 * HW_SW_GATING_SEL = 1 selects software control; CLK_EN = 1 enables gate.
	 * Enable APB, 156M, 26M, 2P4M clocks + APB_HYST_VAL (0x01FF).
	 */
	val = readl(caph->khub_clk_base + KHUB_AUDIOH_CLKGATE);
	val |= KHUB_AUDIOH_CLKGATE_ALL_EN;
	writel(val, caph->khub_clk_base + KHUB_AUDIOH_CLKGATE);

	val = readl(caph->khub_clk_base + KHUB_CAPH_CLKGATE);
	val |= 0x00000030;
	writel(val, caph->khub_clk_base + KHUB_CAPH_CLKGATE);

	if (caph->ssp4_base) {
		/*
		 * Configure SSP4 audio clock for 48 kHz 16-bit stereo I2S:
		 * BCLK = 1.536 MHz, SSP4 master clock = 2 * BCLK = 3.072 MHz
		 * (ref_312m / 102 = 3.059 MHz).
		 */
		writel((101 << 8) | 0x01,
		       caph->khub_clk_base + KHUB_SSP4_AUDIO_DIV);
		val = readl(caph->khub_clk_base + KHUB_SSP4_CLKGATE);
		val |= KHUB_SSP4_CLKGATE_ALL_EN;
		writel(val, caph->khub_clk_base + KHUB_SSP4_CLKGATE);
	}

	/* Deassert AUDIOH / SSP4 / APB9 / APB10 soft resets in KHUB_RST_MGR */
	writel(KHUB_WR_ACCESS_KEY, caph->khub_clk_base + KHUB_RST_WR_ACCESS);
	rst1 = readl(caph->khub_clk_base + KHUB_RST_SOFT_RSTN1);
	rst1 |= KHUB_RST_AUDIOH_SOFT_RSTN |
		KHUB_RST_SSP4_SOFT_RSTN |
		KHUB_RST_APB10_SOFT_RSTN |
		KHUB_RST_APB9_SOFT_RSTN;
	writel(rst1, caph->khub_clk_base + KHUB_RST_SOFT_RSTN1);

	if (caph->ssp4_base) {
		for (i = 0; i < 200; i++) {
			if (readl(caph->khub_clk_base + KHUB_SSP4_CLKGATE) &
			    KHUB_SSP4_APB_STPRSTS) {
				caph->ssp4_ready = true;
				break;
			}
			udelay(10);
		}
	}

	/*
	 * Hardware guard: NEVER touch 0x35020000 (AUDIOH) unless APB clock
	 * status bit (STPRSTS bit 16) confirms the clock/power island is live;
	 * touching an unclocked Kona APB slave causes an AXI bus hang.
	 */
	for (i = 0; i < 500; i++) {
		val = readl(caph->khub_clk_base + KHUB_AUDIOH_CLKGATE);
		if ((val & KHUB_AUDIOH_ALL_STPRSTS) == KHUB_AUDIOH_ALL_STPRSTS) {
			caph->last_clkgate = val;
			caph->audioh_ready = true;
			return true;
		}
		udelay(10);
	}

	caph->last_clkgate = val;
	if (val & KHUB_AUDIOH_APB_STPRSTS) {
		caph->audioh_ready = true;
		return true;
	}

	caph->audioh_ready = false;
	dev_warn_once(caph->dev,
		      "AUDIOH APB clock not running (clkgate=0x%08x rst1=0x%08x); skipping AUDIOH MMIO\n",
		      val, rst1);
	return false;
}

static int caph_effective_gain(struct bcm_capri_caph *caph, int base_vol)
{
	int vol;

	if (!caph->master_unmute || READ_ONCE(caph->voice_mute))
		return 0;
	vol = (base_vol * caph->master_vol) / 100;
	if (READ_ONCE(caph->audio_mode) == CAPH_MODE_IN_CALL)
		vol = (vol * clamp(READ_ONCE(caph->voice_vol), 0, 100)) / 100;
	return clamp(vol, 0, 63);
}

/* Caller must hold caph->pmu_lock */
static void caph_pmu_pll_locked(struct bcm_capri_caph *caph, bool on)
{
	const struct bcm59056_audio_regs *r = caph->pmu_regs;
	struct regmap *pri, *sec;

	if (!caph->pmu || !caph->pmu->regmap_pri || !caph->pmu->regmap_sec)
		return;

	if (on == caph->pll_powered)
		return;

	pri = caph->pmu->regmap_pri;
	sec = caph->pmu->regmap_sec;

	if (on) {
		/* Exact bcmpmu_audio_init() sequence from GT-I9082 kernel 3.0 */
		regmap_update_bits(pri, BCM59056_REG_PLLCTRL,
				   BCM59056_PLL_EN | BCM59056_PLL_AUDIO_EN,
				   BCM59056_PLL_EN | BCM59056_PLL_AUDIO_EN);
		regmap_update_bits(sec, r->hs_pup1, BCM59056_HS_PUP1_IDDQ, 0);
		regmap_update_bits(sec, r->hs_cp3, BCM59056_HS_CP3_CG_SEL,
				   BCM59056_HS_CP3_CG_SEL);
		regmap_update_bits(sec, BCM59056_REG_IHFTOP_IDDQ, 0x01, 0x00);
		regmap_update_bits(sec, BCM59056_REG_IHFPOP,
				   BCM59056_IHFPOP_TIME_MASK, 0x02);
		caph->pll_powered = true;
	} else {
		regmap_update_bits(sec, r->hs_pup1, BCM59056_HS_PUP1_IDDQ,
				   BCM59056_HS_PUP1_IDDQ);
		regmap_update_bits(sec, BCM59056_REG_IHFTOP_IDDQ, 0x01, 0x01);
		regmap_update_bits(pri, BCM59056_REG_PLLCTRL,
				   BCM59056_PLL_EN | BCM59056_PLL_AUDIO_EN, 0);
		caph->pll_powered = false;
	}
}

/* Always called in sleepable process context (never inside atomic trigger) */
static void caph_pmu_ihf_power(struct bcm_capri_caph *caph, bool on)
{
	const struct bcm59056_audio_regs *r = caph->pmu_regs;
	struct regmap *rm;

	if (!caph->pmu || !caph->pmu->regmap_sec)
		return;

	mutex_lock(&caph->pmu_lock);
	if (on == caph->ihf_powered) {
		mutex_unlock(&caph->pmu_lock);
		return;
	}

	rm = caph->pmu->regmap_sec;

	if (on) {
		int gain = caph_effective_gain(caph, caph->speaker_vol);

		/* Exact kernel 3.0 extern_ihf_on() + 65ms settle + gain sequence */
		caph_pmu_pll_locked(caph, true);
		regmap_update_bits(rm, r->ihf_pga2_gain, 0x3F, 0x00);
		regmap_update_bits(rm, BCM59056_REG_IHFPOP,
				   BCM59056_IHFAUTO_SEQ, BCM59056_IHFAUTO_SEQ);
		regmap_update_bits(rm, BCM59056_REG_IHFLDO_PUP, 0x01, 0x01);
		/* Hardware auto-sequence requires 65ms settle before unmuting gain */
		msleep(65);
		regmap_update_bits(rm, r->ihf_hi_gain,
				   BCM59056_IHF_HI_GAIN_MASK,
				   BCM59056_IHF_HI_GAIN_MASK);
		regmap_update_bits(rm, r->ihf_pga2_gain, 0x3F, gain);
		caph->ihf_powered = true;

		if (!caph->logged_first_play) {
			unsigned int pll = 0, top = 0, ldo = 0, pop = 0, g = 0, hg = 0;

			regmap_read(caph->pmu->regmap_pri, BCM59056_REG_PLLCTRL, &pll);
			regmap_read(rm, BCM59056_REG_IHFTOP_IDDQ, &top);
			regmap_read(rm, BCM59056_REG_IHFLDO_PUP, &ldo);
			regmap_read(rm, BCM59056_REG_IHFPOP, &pop);
			regmap_read(rm, r->ihf_hi_gain, &hg);
			regmap_read(rm, r->ihf_pga2_gain, &g);
			dev_info(caph->dev,
				 "CAPH IHF ON: pmurev=0x%02x pll=0x%02x top=0x%02x ldo=0x%02x pop=0x%02x hg=0x%02x gain=0x%02x clk=0x%08x\n",
				 caph->pmurev, pll, top, ldo, pop, hg, g,
				 caph->last_clkgate);
			caph->logged_first_play = true;
		}
	} else {
		regmap_update_bits(rm, r->ihf_pga2_gain, 0x3F, 0x00);
		regmap_update_bits(rm, BCM59056_REG_IHFPOP,
				   BCM59056_IHFPOP_PUP | BCM59056_IHFPOP_BYPASS,
				   BCM59056_IHFPOP_PUP | BCM59056_IHFPOP_BYPASS);
		regmap_update_bits(rm, BCM59056_REG_IHFPOP,
				   BCM59056_IHFPOP_PUP, 0x00);
		regmap_update_bits(rm, BCM59056_REG_IHFLDO_PUP, 0x01, 0x00);
		regmap_update_bits(rm, BCM59056_REG_IHFPOP,
				   BCM59056_IHFAUTO_SEQ, 0x00);
		caph->ihf_powered = false;
		if (!caph->hs_powered)
			caph_pmu_pll_locked(caph, false);
	}
	mutex_unlock(&caph->pmu_lock);
}

static void caph_pmu_hs_power(struct bcm_capri_caph *caph, bool on)
{
	const struct bcm59056_audio_regs *r = caph->pmu_regs;
	struct regmap *rm;

	if (!caph->pmu || !caph->pmu->regmap_sec)
		return;

	mutex_lock(&caph->pmu_lock);
	if (on == caph->hs_powered) {
		mutex_unlock(&caph->pmu_lock);
		return;
	}

	rm = caph->pmu->regmap_sec;

	if (on) {
		int gain = caph_effective_gain(caph, caph->headphone_vol);

		caph_pmu_pll_locked(caph, true);
		/* Exact 3.0 bcmpmu_audio.c HS power-up + differential AC-coupled input */
		regmap_update_bits(rm, r->hs_pga1, 0xFF, 0x00);
		regmap_update_bits(rm, r->hs_pga2, 0x3F, 0x00);
		regmap_update_bits(rm, r->hs_pga3, BCM59056_HS_PGA3_DIFF_AC_MASK,
				   BCM59056_HS_PGA3_DIFF_AC_ON);
		regmap_update_bits(rm, r->hs_pup1, BCM59056_HS_PUP1_IDDQ, 0x00);
		regmap_update_bits(rm, r->hs_pup2, BCM59056_HS_PUP2_PWRUP,
				   BCM59056_HS_PUP2_PWRUP);
		msleep(20);
		regmap_update_bits(rm, r->hs_pga1, 0x3F, gain);
		regmap_update_bits(rm, r->hs_pga2, 0x3F, gain);
		caph->hs_powered = true;
	} else {
		regmap_update_bits(rm, r->hs_pga1, 0x3F, 0x00);
		regmap_update_bits(rm, r->hs_pga2, 0x3F, 0x00);
		regmap_update_bits(rm, r->hs_pga3, BCM59056_HS_PGA3_RAMPDIS, 0x00);
		regmap_update_bits(rm, r->hs_pup2, BCM59056_HS_PUP2_PWRUP, 0x00);
		caph->hs_powered = false;
		if (!caph->ihf_powered)
			caph_pmu_pll_locked(caph, false);
	}
	mutex_unlock(&caph->pmu_lock);
}

static void caph_pmu_apply_gains(struct bcm_capri_caph *caph)
{
	const struct bcm59056_audio_regs *r = caph->pmu_regs;

	if (!caph->pmu || !caph->pmu->regmap_sec)
		return;

	mutex_lock(&caph->pmu_lock);
	if (caph->ihf_powered)
		regmap_update_bits(caph->pmu->regmap_sec, r->ihf_pga2_gain,
				   0x3F, caph_effective_gain(caph, caph->speaker_vol));
	if (caph->hs_powered) {
		int g = caph_effective_gain(caph, caph->headphone_vol);

		regmap_update_bits(caph->pmu->regmap_sec, r->hs_pga1, 0x3F, g);
		regmap_update_bits(caph->pmu->regmap_sec, r->hs_pga2, 0x3F, g);
	}
	mutex_unlock(&caph->pmu_lock);
}

static void caph_amp_worker(struct work_struct *work)
{
	struct bcm_capri_caph *caph =
		container_of(work, struct bcm_capri_caph, amp_work);
	bool want_on = READ_ONCE(caph->amp_want_on);
	int path = READ_ONCE(caph->playback_path);

	if (want_on) {
		bool want_ihf = (path == CAPH_PATH_SPEAKER) && caph->speaker_en;
		bool want_hs = (path == CAPH_PATH_HEADPHONE) && caph->headphone_en;

		if (!want_ihf)
			caph_pmu_ihf_power(caph, false);
		if (!want_hs)
			caph_pmu_hs_power(caph, false);
		if (want_ihf)
			caph_pmu_ihf_power(caph, true);
		if (want_hs)
			caph_pmu_hs_power(caph, true);
	} else {
		caph_pmu_ihf_power(caph, false);
		caph_pmu_hs_power(caph, false);
	}
}

/* Always called in sleepable process context (10ms VREF fast-settle per chal_analogmic.c) */
static void caph_audioh_mic_power(struct bcm_capri_caph *caph, bool on)
{
	u32 val;

	if (!caph->audioh_base || !caph->audioh_ready)
		return;

	mutex_lock(&caph->pmu_lock);
	if (on == caph->mic_powered) {
		mutex_unlock(&caph->pmu_lock);
		return;
	}

	if (on) {
		int path = READ_ONCE(caph->capture_path);
		int gain = clamp(READ_ONCE(caph->mic_vol), 0, 63);

		/* Enable shared ACI mic bias (kona_mic_bias_on) */
		if (caph->aci_clk && !caph->aci_clk_on) {
			if (clk_prepare_enable(caph->aci_clk) == 0)
				caph->aci_clk_on = true;
		}
		if (caph->aci_base && caph->aci_clk_on) {
			val = readl(caph->aci_base + ACI_SLEEP_CTRL_OFF);
			val |= BIT(0);
			writel(val, caph->aci_base + ACI_SLEEP_CTRL_OFF);

			val = readl(caph->aci_base + ACI_MIC_BIAS_OFF);
			val &= ~BIT(0);
			writel(val, caph->aci_base + ACI_MIC_BIAS_OFF);

			val = readl(caph->aci_base + ACI_ACI_CTRL_OFF);
			val &= ~BIT(0);
			writel(val, caph->aci_base + ACI_ACI_CTRL_OFF);

			val = readl(caph->aci_base + ACI_ADC_CTRL_OFF);
			val |= BIT(6) | BIT(7);
			writel(val, caph->aci_base + ACI_ADC_CTRL_OFF);
		}

		/* Clear AUDIORX isolation */
		writel(0x0, caph->audioh_base + AUDIOH_AUDIORX_CTRL);

		/* Power up internal 2.1V MIC bias */
		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VMIC);
		val &= ~AUDIOH_VMIC_MIC_PWRDN;
		val |= AUDIOH_VMIC_MIC_EN;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VMIC);

		/* Power up VREF with fast-settle */
		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VREF);
		val |= AUDIOH_VREF_PWRUP | AUDIOH_VREF_FASTSETTLE;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VREF);

		/* Power up digital LDO, set RCM=0x0F, select Main vs Headset mic & PGA gain */
		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VRX1);
		val &= ~(AUDIOH_VRX1_LDO_DIG_PWRDN | AUDIOH_VRX1_RCM_MASK |
			 AUDIOH_VRX1_GAINCTRL_MASK | AUDIOH_VRX1_SEL_MIC1B_MIC2 |
			 AUDIOH_VRX1_VRX_PWRDN);
		val |= (0x0F << AUDIOH_VRX1_RCM_SHIFT) |
		       ((u32)gain << AUDIOH_VRX1_GAINCTRL_SHIFT);
		if (path == CAPH_CAP_HEADSET_MIC)
			val |= AUDIOH_VRX1_SEL_MIC1B_MIC2;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VRX1);

		/* Power up AUDIORX bias */
		val = readl(caph->audioh_base + AUDIOH_AUDIORX_BIAS);
		val |= AUDIOH_BIAS_PWRUP;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_BIAS);

		/* Mandatory 10ms ASIC bias settle window */
		usleep_range(10000, 10500);

		/* Clear fast-settle and RCM, enable APMCLK + CMBUF */
		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VREF);
		val &= ~AUDIOH_VREF_FASTSETTLE;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VREF);

		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VRX1);
		val &= ~(AUDIOH_VRX1_RCM_MASK | AUDIOH_VRX1_APMCLK_PWRDN |
			 AUDIOH_VRX1_CMBUF_PWRDN | AUDIOH_VRX1_VRX_PWRDN);
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VRX1);

		/* Clear ADC path & VIN FIFO (unpacked 16-bit mono, thres=2) */
		writel(AUDIOH_ADCPATH_FIFO_CLEAR,
		       caph->audioh_base + AUDIOH_ADCPATH_GLOBAL_CTRL);
		udelay(50);
		writel(AUDIOH_ADCPATH_GLOBAL_EN,
		       caph->audioh_base + AUDIOH_ADCPATH_GLOBAL_CTRL);

		writel(AUDIOH_FIFO_MONO | AUDIOH_FIFO_CLEAR | 0x02,
		       caph->audioh_base + AUDIOH_VIN_FIFO_CTRL);
		writel(AUDIOH_FIFO_MONO | 0x02,
		       caph->audioh_base + AUDIOH_VIN_FIFO_CTRL);

		/* Route Analog Mic into VIN_FIFOR */
		val = readl(caph->audioh_base + AUDIOH_ADC_CTL);
		val |= AUDIOH_ADC_CTL_AMIC_EN;
		writel(val, caph->audioh_base + AUDIOH_ADC_CTL);

		caph->mic_powered = true;
	} else {
		val = readl(caph->audioh_base + AUDIOH_ADC_CTL);
		val &= ~AUDIOH_ADC_CTL_AMIC_EN;
		writel(val, caph->audioh_base + AUDIOH_ADC_CTL);

		writel(0, caph->audioh_base + AUDIOH_ADCPATH_GLOBAL_CTRL);

		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VMIC);
		val |= AUDIOH_VMIC_MIC_PWRDN;
		val &= ~AUDIOH_VMIC_MIC_EN;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VMIC);

		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VRX1);
		val |= AUDIOH_VRX1_VRX_PWRDN | AUDIOH_VRX1_CMBUF_PWRDN |
		       AUDIOH_VRX1_APMCLK_PWRDN | AUDIOH_VRX1_LDO_DIG_PWRDN;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VRX1);

		val = readl(caph->audioh_base + AUDIOH_AUDIORX_VREF);
		val &= ~(AUDIOH_VREF_PWRUP | AUDIOH_VREF_FASTSETTLE);
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_VREF);

		val = readl(caph->audioh_base + AUDIOH_AUDIORX_BIAS);
		val &= ~AUDIOH_BIAS_PWRUP;
		writel(val, caph->audioh_base + AUDIOH_AUDIORX_BIAS);

		if (caph->aci_clk && caph->aci_clk_on) {
			clk_disable_unprepare(caph->aci_clk);
			caph->aci_clk_on = false;
		}
		caph->mic_powered = false;
	}
	mutex_unlock(&caph->pmu_lock);
}

static void caph_mic_worker(struct work_struct *work)
{
	struct bcm_capri_caph *caph =
		container_of(work, struct bcm_capri_caph, mic_work);

	caph_audioh_mic_power(caph, READ_ONCE(caph->mic_want_on));
}

static void caph_audioh_configure_output(struct bcm_capri_caph *caph, bool on)
{
	u32 val;
	int path = READ_ONCE(caph->playback_path);

	if (!caph->audioh_base || !caph->audioh_ready)
		return;

	if (on) {
		/* Clear AUDIOTX isolation, power up DAC clock, and set spare amp bit */
		writel(0x0, caph->audioh_base + AUDIOH_AUDIOTX_ISO);
		val = readl(caph->audioh_base + AUDIOH_DAC_CTRL);
		val &= ~AUDIOH_DAC_CTRL_I_CLK_PD;
		val |= AUDIOH_DAC_CTRL_SPARE_AMP_EN;
		writel(val, caph->audioh_base + AUDIOH_DAC_CTRL);

		if (path == CAPH_PATH_HEADPHONE) {
			/* Clear HS DAC settle bit 9 (chal_hs.c:1052) */
			val = readl(caph->audioh_base + AUDIOH_HS_DAC_CTRL);
			val &= ~BIT(9);
			writel(val, caph->audioh_base + AUDIOH_HS_DAC_CTRL);

			/* Power up HS reference + L/R DACs */
			val = readl(caph->audioh_base + AUDIOH_HS_PWR);
			val &= ~(AUDIOH_HS_PWR_REF_PD |
				 AUDIOH_HS_PWR_DACL_PD |
				 AUDIOH_HS_PWR_DACR_PD |
				 AUDIOH_HS_PWR_RESET);
			writel(val, caph->audioh_base + AUDIOH_HS_PWR);

			/* Clear & configure Stereo FIFO (packed 16-bit stereo, thres=4, thres2=1) */
			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | AUDIOH_FIFO_CLEAR | 0x04,
			       caph->audioh_base + AUDIOH_STEREO_FIFO_CTRL);
			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | 0x04,
			       caph->audioh_base + AUDIOH_STEREO_FIFO_CTRL);

			/* Enable HS L/R DACs and unmute */
			val = readl(caph->audioh_base + AUDIOH_DAC_CTL);
			val &= ~(AUDIOH_DAC_CTL_HS_MUTE |
				 AUDIOH_DAC_CTL_HS_SDM_MUTE_L |
				 AUDIOH_DAC_CTL_HS_SDM_MUTE_R |
				 AUDIOH_DAC_CTL_IHF_L_EN |
				 AUDIOH_DAC_CTL_IHF_R_EN |
				 AUDIOH_DAC_CTL_VOUT_EN);
			val |= AUDIOH_DAC_CTL_HS_L_EN | AUDIOH_DAC_CTL_HS_R_EN;
			writel(val, caph->audioh_base + AUDIOH_DAC_CTL);
		} else if (path == CAPH_PATH_EARPIECE) {
			/* ASIC requirement (chal_hs.c:1058): HS_REF_PD & EP_IHF_REF_PD on */
			val = readl(caph->audioh_base + AUDIOH_HS_PWR);
			val &= ~(AUDIOH_HS_PWR_REF_PD |
				 AUDIOH_HS_PWR_DACL_PD |
				 AUDIOH_HS_PWR_DACR_PD);
			writel(val, caph->audioh_base + AUDIOH_HS_PWR);

			val = readl(caph->audioh_base + AUDIOH_EP_PWR);
			val &= ~(AUDIOH_EP_PWR_IHF_REF_PD |
				 AUDIOH_EP_PWR_DAC_PD |
				 AUDIOH_EP_PWR_RESET);
			writel(val, caph->audioh_base + AUDIOH_EP_PWR);

			writel(0x00100A00, caph->audioh_base + AUDIOH_EP_DAC_CTRL);

			val = readl(caph->audioh_base + AUDIOH_EP_DRV);
			val &= ~(AUDIOH_EP_DRV_PD | AUDIOH_EP_DRV_MUTE);
			writel(val, caph->audioh_base + AUDIOH_EP_DRV);

			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | AUDIOH_FIFO_CLEAR | 0x04,
			       caph->audioh_base + AUDIOH_VOUT_FIFO_CTRL);
			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | 0x04,
			       caph->audioh_base + AUDIOH_VOUT_FIFO_CTRL);

			val = readl(caph->audioh_base + AUDIOH_DAC_CTL);
			val &= ~(AUDIOH_DAC_CTL_VOUT_MUTE |
				 AUDIOH_DAC_CTL_VOUT_SDM_MUTE |
				 AUDIOH_DAC_CTL_IHF_L_EN |
				 AUDIOH_DAC_CTL_IHF_R_EN |
				 AUDIOH_DAC_CTL_HS_L_EN |
				 AUDIOH_DAC_CTL_HS_R_EN);
			val |= AUDIOH_DAC_CTL_VOUT_EN;
			writel(val, caph->audioh_base + AUDIOH_DAC_CTL);
		} else {
			/* Speaker (IHF): power up shared AUDIOTX HS_REF + EP_IHF_REF & IHF L/R DACs */
			val = readl(caph->audioh_base + AUDIOH_HS_PWR);
			val &= ~(AUDIOH_HS_PWR_REF_PD | AUDIOH_HS_PWR_RESET);
			writel(val, caph->audioh_base + AUDIOH_HS_PWR);

			val = readl(caph->audioh_base + AUDIOH_EP_PWR);
			val &= ~(AUDIOH_EP_PWR_IHF_REF_PD | AUDIOH_EP_PWR_RESET);
			writel(val, caph->audioh_base + AUDIOH_EP_PWR);

			val = readl(caph->audioh_base + AUDIOH_IHF_PWR);
			val &= ~(AUDIOH_IHF_PWR_DACL_PD | AUDIOH_IHF_PWR_DACR_PD |
				 AUDIOH_IHF_PWR_RESET);
			writel(val, caph->audioh_base + AUDIOH_IHF_PWR);

			/* Factory Capri IHF DAC gain control (chal_ihf.c:266) */
			writel(0x00100A00, caph->audioh_base + AUDIOH_IHF_DAC_CTRL);

			/* Clear & configure IHF FIFO (packed 16-bit stereo, thres=4, thres2=1) */
			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | AUDIOH_FIFO_CLEAR | 0x04,
			       caph->audioh_base + AUDIOH_IHF_FIFO_CTRL);
			writel(AUDIOH_FIFO_PACK | (0x01 << 8) | 0x04,
			       caph->audioh_base + AUDIOH_IHF_FIFO_CTRL);

			/* Enable IHF L/R DAC paths and unmute */
			val = readl(caph->audioh_base + AUDIOH_DAC_CTL);
			val &= ~(AUDIOH_DAC_CTL_IHF_MUTE |
				 AUDIOH_DAC_CTL_IHF_SDM_MUTE_L |
				 AUDIOH_DAC_CTL_IHF_SDM_MUTE_R |
				 AUDIOH_DAC_CTL_HS_L_EN |
				 AUDIOH_DAC_CTL_HS_R_EN |
				 AUDIOH_DAC_CTL_VOUT_EN);
			val |= AUDIOH_DAC_CTL_IHF_L_EN | AUDIOH_DAC_CTL_IHF_R_EN;
			writel(val, caph->audioh_base + AUDIOH_DAC_CTL);
		}
	} else {
		val = readl(caph->audioh_base + AUDIOH_DAC_CTL);
		val &= ~(AUDIOH_DAC_CTL_IHF_L_EN | AUDIOH_DAC_CTL_IHF_R_EN |
			 AUDIOH_DAC_CTL_HS_L_EN | AUDIOH_DAC_CTL_HS_R_EN |
			 AUDIOH_DAC_CTL_VOUT_EN);
		val |= AUDIOH_DAC_CTL_IHF_MUTE |
		       AUDIOH_DAC_CTL_HS_MUTE |
		       AUDIOH_DAC_CTL_VOUT_MUTE;
		writel(val, caph->audioh_base + AUDIOH_DAC_CTL);

		val = readl(caph->audioh_base + AUDIOH_IHF_PWR);
		val |= AUDIOH_IHF_PWR_DACL_PD | AUDIOH_IHF_PWR_DACR_PD;
		writel(val, caph->audioh_base + AUDIOH_IHF_PWR);

		val = readl(caph->audioh_base + AUDIOH_HS_PWR);
		val |= AUDIOH_HS_PWR_DACL_PD | AUDIOH_HS_PWR_DACR_PD |
		       AUDIOH_HS_PWR_REF_PD;
		writel(val, caph->audioh_base + AUDIOH_HS_PWR);

		val = readl(caph->audioh_base + AUDIOH_EP_DRV);
		val |= AUDIOH_EP_DRV_PD | AUDIOH_EP_DRV_MUTE;
		writel(val, caph->audioh_base + AUDIOH_EP_DRV);
	}
}

static const struct snd_pcm_hardware caph_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_8000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 128 * 1024,
	.period_bytes_min = 1024,
	.period_bytes_max = 32 * 1024,
	.periods_min = 2,
	.periods_max = 16,
};

static void caph_pump_output_fifo(struct bcm_capri_caph *caph,
				  struct snd_pcm_runtime *rt,
				  snd_pcm_uframes_t start_frame,
				  snd_pcm_uframes_t count)
{
	const s16 *pcm;
	snd_pcm_uframes_t i;
	int path = READ_ONCE(caph->playback_path);
	u32 status_off, data_off;
	bool mono_mix;

	if (!caph->audioh_base || !caph->audioh_ready || !rt->dma_area)
		return;

	if (path == CAPH_PATH_HEADPHONE) {
		status_off = AUDIOH_STEREO_FIFO_STATUS;
		data_off = AUDIOH_STEREO_FIFO_DATA;
		mono_mix = false;
	} else if (path == CAPH_PATH_EARPIECE) {
		status_off = AUDIOH_VOUT_FIFO_STATUS;
		data_off = AUDIOH_VOUT_FIFO_DATA;
		mono_mix = true;
	} else {
		status_off = AUDIOH_IHF_FIFO_STATUS;
		data_off = AUDIOH_IHF_FIFO_DATA;
		/* GT-I9082 has mono IHF speaker: mix stereo to mono across both L/R */
		mono_mix = true;
	}

	pcm = (const s16 *)rt->dma_area;
	if (path == CAPH_PATH_EARPIECE) {
		int ep_gain = (!READ_ONCE(caph->master_unmute) ||
			       !READ_ONCE(caph->earpiece_en) ||
			       READ_ONCE(caph->voice_mute)) ? 0 :
			      (clamp(READ_ONCE(caph->earpiece_vol), 0, 63) *
			       clamp(READ_ONCE(caph->master_vol), 0, 100)) / 63;

		if (READ_ONCE(caph->audio_mode) == CAPH_MODE_IN_CALL)
			ep_gain = (ep_gain * clamp(READ_ONCE(caph->voice_vol), 0, 100)) / 100;

		/* VOUT packed 16-bit mono: 2 consecutive mono samples per 32-bit word */
		for (i = 0; i + 1 < count; i += 2) {
			snd_pcm_uframes_t idx0 = (start_frame + i) % rt->buffer_size;
			snd_pcm_uframes_t idx1 = (start_frame + i + 1) % rt->buffer_size;
			s16 s0, s1;
			u32 word;

			/* AUDIOH *_FIFO_ENTRY reports free slots (8=empty, 0=full) */
			if ((readl(caph->audioh_base + status_off) & AUDIOH_FIFO_ENTRY_MASK) == 0)
				break;

			if (rt->channels == 2) {
				s0 = (s16)(((s32)pcm[idx0 * 2] + pcm[idx0 * 2 + 1]) >> 1);
				s1 = (s16)(((s32)pcm[idx1 * 2] + pcm[idx1 * 2 + 1]) >> 1);
			} else {
				s0 = pcm[idx0];
				s1 = pcm[idx1];
			}
			s0 = (s16)(((s32)s0 * ep_gain) / 100);
			s1 = (s16)(((s32)s1 * ep_gain) / 100);
			word = ((u32)(u16)s1 << 16) | (u16)s0;
			writel(word, caph->audioh_base + data_off);
		}
		return;
	}

	for (i = 0; i < count; i++) {
		snd_pcm_uframes_t idx = (start_frame + i) % rt->buffer_size;
		u32 word;

		/* AUDIOH *_FIFO_ENTRY reports free slots (8=empty, 0=full) */
		if ((readl(caph->audioh_base + status_off) & AUDIOH_FIFO_ENTRY_MASK) == 0)
			break;

		if (rt->channels == 2) {
			s32 l = pcm[idx * 2];
			s32 r = pcm[idx * 2 + 1];

			if (mono_mix) {
				s16 m = (s16)((l + r) >> 1);

				word = ((u32)(u16)m << 16) | (u16)m;
			} else {
				word = ((u32)(u16)r << 16) | (u16)l;
			}
		} else {
			s16 s = pcm[idx];

			word = ((u32)(u16)s << 16) | (u16)s;
		}

		writel(word, caph->audioh_base + data_off);
	}
}

/*
 * Configure Broadcom Capri SSP4 (SSPIL @ 0x35028000) as 48 kHz 16-bit
 * interleaved stereo I2S Master receiver for BCM4334 FM Radio audio,
 * matching 3.0 kernel csl_caph_i2s_sspi.c + chal_sspi.c (SSPI_PROT_I2S_MODE2).
 */
static void caph_ssp4_i2s_configure(struct bcm_capri_caph *caph, bool on)
{
	u32 val;

	if (!caph->ssp4_base || !caph->ssp4_ready)
		return;

	if (!on) {
		if (!caph->ssp4_running)
			return;
		writel(0, caph->ssp4_base + SSPIL_SCHEDULER_CONTROL);
		writel(SSPIL_FIFORX0_RESET,
		       caph->ssp4_base + SSPIL_FIFORX_0_CONTROL);
		writel(0, caph->ssp4_base + SSPIL_CONTROL);
		caph->ssp4_running = false;
		return;
	}

	if (caph->ssp4_running)
		return;

	/* Soft reset SSPI core and select Master mode (SLAVE=0) */
	writel(SSPIL_CONTROL_SOFT_RESET, caph->ssp4_base + SSPIL_CONTROL);
	udelay(10);
	writel(0, caph->ssp4_base + SSPIL_CONTROL);

	/* Idle lines low (chal_sspi.c SSPI_PROT_I2S_MODE2) */
	writel(0, caph->ssp4_base + SSPIL_STATE_MACHINE_CONTROL);

	/* Select SSP4 audio clock input (CLK_CHOICE=1), divider=0 (1:1) */
	writel((1U << 30), caph->ssp4_base + SSPIL_CLKDIV);

	/* Allocate full RX0/TX0 FIFO space, reset & enable 16-bit packing */
	writel((3U << 8) | 3U, caph->ssp4_base + SSPIL_FIFO_SHARING);
	writel(SSPIL_FIFORX0_RESET, caph->ssp4_base + SSPIL_FIFORX_0_CONTROL);
	writel(SSPIL_FIFORX0_PACK_16BIT,
	       caph->ssp4_base + SSPIL_FIFORX_0_CONTROL);
	writel(BIT(0), caph->ssp4_base + SSPIL_FIFOTX_0_CONTROL);
	writel((1 << 1), caph->ssp4_base + SSPIL_FIFOTX_0_CONTROL);

	/*
	 * Frame 0: 16-bit I2S MODE2 (32 clock cycles per channel @ 2x BCLK):
	 *   CS_SIZE = 32, SCLK_START = 0xF (-1), SCLK_END = 35,
	 *   TX/RX_WORD_LENGTH = 15 (16 bits), RX_START = 1.
	 */
	writel(32U << 16, caph->ssp4_base + SSPIL_FRAME0_CS_IDLE_DEF);
	writel((35U << 16) | (0xFU << 12),
	       caph->ssp4_base + SSPIL_FRAME0_SCLK_DEF);
	writel((15U << 3), caph->ssp4_base + SSPIL_FRAME0_TX_DEF);
	writel((1U << 8) | (15U << 3), caph->ssp4_base + SSPIL_FRAME0_RX_DEF);

	/*
	 * Sequence 0 (Left channel, CS active low) -> next_pc=1
	 * Sequence 1 (Right channel, CS high) -> next_pc=0 (continuous loop)
	 * Opcode=0 (NEXT_PC), receive=1 (bit 3), rx_fifo_sel=0.
	 */
	val = (1U << 24) | BIT(10) | BIT(3);
	writel(val, caph->ssp4_base + SSPIL_SEQUENCE_0);
	val = (0U << 24) | BIT(9) | BIT(3);
	writel(val, caph->ssp4_base + SSPIL_SEQUENCE_1);

	/* Task 0: continuous enabled task starting at seq 0, RX0 FIFO */
	writel(BIT(31) | BIT(28) | BIT(27),
	       caph->ssp4_base + SSPIL_TASK0_DESC_MSB);
	writel(0, caph->ssp4_base + SSPIL_TASK0_DESC_LSB);

	/* Enable SSPI core and start scheduler */
	writel(SSPIL_CONTROL_ENABLE, caph->ssp4_base + SSPIL_CONTROL);
	writel(SSPIL_SCHED_WBS | SSPIL_SCHED_ENABLE,
	       caph->ssp4_base + SSPIL_SCHEDULER_CONTROL);
	caph->ssp4_running = true;
}

static void caph_pump_fm_to_output(struct bcm_capri_caph *caph, unsigned int count)
{
	int path = READ_ONCE(caph->playback_path);
	int vol = clamp(READ_ONCE(caph->fm_vol), 0, 100);
	u32 status_off, data_off;
	bool mono_mix;
	unsigned int i;

	if (!caph->audioh_base || !caph->audioh_ready ||
	    !caph->ssp4_base || !caph->ssp4_running)
		return;

	if (path == CAPH_PATH_HEADPHONE) {
		status_off = AUDIOH_STEREO_FIFO_STATUS;
		data_off = AUDIOH_STEREO_FIFO_DATA;
		mono_mix = false;
	} else if (path == CAPH_PATH_EARPIECE) {
		status_off = AUDIOH_VOUT_FIFO_STATUS;
		data_off = AUDIOH_VOUT_FIFO_DATA;
		mono_mix = true;
	} else {
		status_off = AUDIOH_IHF_FIFO_STATUS;
		data_off = AUDIOH_IHF_FIFO_DATA;
		mono_mix = true;
	}

	for (i = 0; i < count; i++) {
		u32 rx_ctl, word;
		s32 l, r;

		if ((readl(caph->audioh_base + status_off) &
		     AUDIOH_FIFO_ENTRY_MASK) == 0)
			break;

		rx_ctl = readl(caph->ssp4_base + SSPIL_FIFORX_0_CONTROL);
		if (!(rx_ctl & SSPIL_FIFORX0_EMPTY)) {
			word = readl(caph->ssp4_base + SSPIL_FIFO_ENTRY0RX);
			caph->last_fm_word = word;
		} else {
			word = caph->last_fm_word;
		}

		l = ((s32)(s16)(word & 0xFFFF) * vol) / 100;
		r = ((s32)(s16)((word >> 16) & 0xFFFF) * vol) / 100;
		if (mono_mix) {
			s16 m = (s16)((l + r) >> 1);

			word = ((u32)(u16)m << 16) | (u16)m;
		} else {
			word = ((u32)(u16)(s16)r << 16) | (u16)(s16)l;
		}
		writel(word, caph->audioh_base + data_off);
	}
}

static void caph_drain_input_fifo(struct bcm_capri_caph *caph,
				  struct snd_pcm_runtime *rt,
				  snd_pcm_uframes_t start_frame,
				  snd_pcm_uframes_t count)
{
	s16 *pcm;
	snd_pcm_uframes_t i;
	int cap_path = READ_ONCE(caph->capture_path);

	if (!rt->dma_area)
		return;

	pcm = (s16 *)rt->dma_area;
	if (cap_path == CAPH_CAP_FM_RADIO) {
		if (!caph->ssp4_base || !caph->ssp4_running) {
			for (i = 0; i < count; i++) {
				snd_pcm_uframes_t idx = (start_frame + i) % rt->buffer_size;

				if (rt->channels == 2) {
					pcm[idx * 2] = 0;
					pcm[idx * 2 + 1] = 0;
				} else {
					pcm[idx] = 0;
				}
			}
			return;
		}
		for (i = 0; i < count; i++) {
			snd_pcm_uframes_t idx = (start_frame + i) % rt->buffer_size;
			u32 rx_ctl = readl(caph->ssp4_base + SSPIL_FIFORX_0_CONTROL);
			u32 word;
			s16 l, r;

			if (!(rx_ctl & SSPIL_FIFORX0_EMPTY)) {
				word = readl(caph->ssp4_base + SSPIL_FIFO_ENTRY0RX);
				caph->last_fm_word = word;
			} else {
				word = caph->last_fm_word;
			}
			l = (s16)(word & 0xFFFF);
			r = (s16)((word >> 16) & 0xFFFF);
			if (rt->channels == 2) {
				pcm[idx * 2] = l;
				pcm[idx * 2 + 1] = r;
			} else {
				pcm[idx] = (s16)(((s32)l + r) >> 1);
			}
		}
		return;
	}

	if (!caph->audioh_base || !caph->audioh_ready)
		return;

	for (i = 0; i < count; i++) {
		snd_pcm_uframes_t idx = (start_frame + i) % rt->buffer_size;
		u32 st = readl(caph->audioh_base + AUDIOH_VIN_FIFOR_STATUS);
		s16 sample;

		if (st & AUDIOH_FIFO_ENTRY_MASK) {
			u32 word = readl(caph->audioh_base + AUDIOH_VIN_FIFOR_DATA0);

			sample = (s16)(word & 0xFFFF);
			caph->last_cap_sample = sample;
		} else {
			sample = caph->last_cap_sample;
		}

		if (!READ_ONCE(caph->mic_unmute))
			sample = 0;

		if (rt->channels == 2) {
			pcm[idx * 2] = sample;
			pcm[idx * 2 + 1] = sample;
		} else {
			pcm[idx] = sample;
		}
	}
}

static enum hrtimer_restart caph_pcm_timer_cb(struct hrtimer *timer)
{
	struct bcm_capri_caph *caph =
		container_of(timer, struct bcm_capri_caph, pcm_timer);
	struct snd_pcm_substream *play_ss = NULL;
	struct snd_pcm_substream *cap_ss = NULL;
	bool play_elapsed = false;
	bool cap_elapsed = false;
	bool keep_running = false;
	u64 now_ns = ktime_get_ns();
	unsigned long flags;

	spin_lock_irqsave(&caph->lock, flags);

	if (caph->playback_substream && caph->playback_substream->runtime) {
		struct snd_pcm_runtime *rt = caph->playback_substream->runtime;
		u64 dt_ns = (caph->play_last_ns && now_ns > caph->play_last_ns) ?
			    (now_ns - caph->play_last_ns) : CAPH_TICK_NS;
		u64 num;
		snd_pcm_uframes_t frames;

		if (dt_ns > 20000000ULL)
			dt_ns = 20000000ULL;
		caph->play_last_ns = now_ns;

		num = (u64)rt->rate * dt_ns + caph->play_rem_ns;
		frames = div64_u64_rem(num, NSEC_PER_SEC, &caph->play_rem_ns);

		keep_running = true;
		if (frames > 0 && rt->buffer_size > 0 && rt->period_size > 0) {
			caph_pump_output_fifo(caph, rt, caph->play_hw_ptr, frames);
			caph->play_hw_ptr = (caph->play_hw_ptr + frames) %
					    rt->buffer_size;
			caph->play_period_acc += frames;
			if (caph->play_period_acc >= rt->period_size) {
				caph->play_period_acc %= rt->period_size;
				play_ss = caph->playback_substream;
				play_elapsed = true;
			}
		}
	} else if (READ_ONCE(caph->fm_playback_en)) {
		/* Direct FM Radio hardware loopback: SSP4 I2S RX -> AUDIOH DAC */
		caph_pump_fm_to_output(caph, 6);
		keep_running = true;
	}

	if (caph->capture_substream && caph->capture_substream->runtime) {
		struct snd_pcm_runtime *rt = caph->capture_substream->runtime;
		u64 dt_ns = (caph->cap_last_ns && now_ns > caph->cap_last_ns) ?
			    (now_ns - caph->cap_last_ns) : CAPH_TICK_NS;
		u64 num;
		snd_pcm_uframes_t frames;

		if (dt_ns > 20000000ULL)
			dt_ns = 20000000ULL;
		caph->cap_last_ns = now_ns;

		num = (u64)rt->rate * dt_ns + caph->cap_rem_ns;
		frames = div64_u64_rem(num, NSEC_PER_SEC, &caph->cap_rem_ns);

		keep_running = true;
		if (frames > 0 && rt->buffer_size > 0 && rt->period_size > 0) {
			caph_drain_input_fifo(caph, rt, caph->cap_hw_ptr, frames);
			caph->cap_hw_ptr = (caph->cap_hw_ptr + frames) %
					   rt->buffer_size;
			caph->cap_period_acc += frames;
			if (caph->cap_period_acc >= rt->period_size) {
				caph->cap_period_acc %= rt->period_size;
				cap_ss = caph->capture_substream;
				cap_elapsed = true;
			}
		}
	}

	spin_unlock_irqrestore(&caph->lock, flags);

	if (play_elapsed)
		snd_pcm_period_elapsed(play_ss);
	if (cap_elapsed)
		snd_pcm_period_elapsed(cap_ss);

	if (!keep_running)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer, ns_to_ktime(CAPH_TICK_NS));
	return HRTIMER_RESTART;
}

static int caph_pcm_open(struct snd_pcm_substream *substream)
{
	struct bcm_capri_caph *caph = snd_pcm_substream_chip(substream);

	substream->runtime->hw = caph_pcm_hw;
	caph_enable_clocks(caph, true);
	return 0;
}

static int caph_pcm_close(struct snd_pcm_substream *substream)
{
	struct bcm_capri_caph *caph = snd_pcm_substream_chip(substream);
	unsigned long flags;
	bool any_active;

	spin_lock_irqsave(&caph->lock, flags);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		caph->playback_substream = NULL;
	else
		caph->capture_substream = NULL;
	any_active = (caph->playback_substream != NULL ||
		      caph->capture_substream != NULL ||
		      READ_ONCE(caph->fm_playback_en));
	spin_unlock_irqrestore(&caph->lock, flags);

	if (!any_active)
		hrtimer_cancel(&caph->pcm_timer);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		if (!READ_ONCE(caph->fm_playback_en)) {
			caph_audioh_configure_output(caph, false);
			WRITE_ONCE(caph->amp_want_on, false);
			cancel_work_sync(&caph->amp_work);
			caph_pmu_ihf_power(caph, false);
			caph_pmu_hs_power(caph, false);
		}
	} else {
		WRITE_ONCE(caph->mic_want_on, false);
		cancel_work_sync(&caph->mic_work);
		caph_audioh_mic_power(caph, false);
		if (!READ_ONCE(caph->fm_playback_en))
			caph_ssp4_i2s_configure(caph, false);
	}
	return 0;
}

static int caph_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct bcm_capri_caph *caph = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&caph->lock, flags);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		caph->play_hw_ptr = 0;
		caph->play_period_acc = 0;
		caph->play_rem_ns = 0;
	} else {
		caph->cap_hw_ptr = 0;
		caph->cap_period_acc = 0;
		caph->cap_rem_ns = 0;
		caph->last_cap_sample = 0;
	}
	spin_unlock_irqrestore(&caph->lock, flags);

	/* Safe sleepable process context: pre-warm PMIC amp, AUDIOH mic, or SSP4 FM I2S */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		int path = READ_ONCE(caph->playback_path);

		WRITE_ONCE(caph->amp_want_on, true);
		if (path == CAPH_PATH_SPEAKER && caph->speaker_en)
			caph_pmu_ihf_power(caph, true);
		else if (path == CAPH_PATH_HEADPHONE && caph->headphone_en)
			caph_pmu_hs_power(caph, true);
	} else {
		if (READ_ONCE(caph->capture_path) == CAPH_CAP_FM_RADIO) {
			caph_ssp4_i2s_configure(caph, true);
		} else {
			WRITE_ONCE(caph->mic_want_on, true);
			caph_audioh_mic_power(caph, true);
		}
	}

	return 0;
}

static int caph_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct bcm_capri_caph *caph = snd_pcm_substream_chip(substream);
	unsigned long flags;
	bool is_play = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		spin_lock_irqsave(&caph->lock, flags);
		if (is_play) {
			caph->playback_substream = substream;
			caph->play_last_ns = ktime_get_ns();
			caph_audioh_configure_output(caph, true);
		} else {
			caph->capture_substream = substream;
			caph->cap_last_ns = ktime_get_ns();
		}
		spin_unlock_irqrestore(&caph->lock, flags);

		if (is_play) {
			WRITE_ONCE(caph->amp_want_on, true);
			schedule_work(&caph->amp_work);
		} else if (READ_ONCE(caph->capture_path) != CAPH_CAP_FM_RADIO) {
			WRITE_ONCE(caph->mic_want_on, true);
			schedule_work(&caph->mic_work);
		}

		if (!hrtimer_active(&caph->pcm_timer))
			hrtimer_start(&caph->pcm_timer,
				      ns_to_ktime(CAPH_TICK_NS),
				      HRTIMER_MODE_REL);
		return 0;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		spin_lock_irqsave(&caph->lock, flags);
		if (is_play) {
			caph->playback_substream = NULL;
			if (!READ_ONCE(caph->fm_playback_en))
				caph_audioh_configure_output(caph, false);
		} else {
			caph->capture_substream = NULL;
		}
		if (!caph->playback_substream && !caph->capture_substream &&
		    !READ_ONCE(caph->fm_playback_en))
			hrtimer_try_to_cancel(&caph->pcm_timer);
		spin_unlock_irqrestore(&caph->lock, flags);

		if (is_play) {
			if (!READ_ONCE(caph->fm_playback_en)) {
				WRITE_ONCE(caph->amp_want_on, false);
				schedule_work(&caph->amp_work);
			}
		} else {
			WRITE_ONCE(caph->mic_want_on, false);
			schedule_work(&caph->mic_work);
		}
		return 0;

	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t caph_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct bcm_capri_caph *caph = snd_pcm_substream_chip(substream);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return READ_ONCE(caph->play_hw_ptr);
	return READ_ONCE(caph->cap_hw_ptr);
}

static const struct snd_pcm_ops caph_pcm_ops = {
	.open = caph_pcm_open,
	.close = caph_pcm_close,
	.prepare = caph_pcm_prepare,
	.trigger = caph_pcm_trigger,
	.pointer = caph_pcm_pointer,
};

/* ---- ALSA Mixer Controls (used by custom Capri AIDL Audio HAL) ---- */

static int caph_bool_info(struct snd_kcontrol *kctl,
			  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_BOOLEAN;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 1;
	return 0;
}

static int caph_path_info(struct snd_kcontrol *kctl,
			  struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, CAPH_PATH_COUNT, caph_path_texts);
}

static int caph_path_get(struct snd_kcontrol *kctl,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.enumerated.item[0] = READ_ONCE(caph->playback_path);
	return 0;
}

static int caph_path_put(struct snd_kcontrol *kctl,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	unsigned int val = ucontrol->value.enumerated.item[0];
	unsigned long flags;
	bool playing;

	if (val >= CAPH_PATH_COUNT)
		return -EINVAL;
	if (READ_ONCE(caph->playback_path) == (int)val)
		return 0;

	WRITE_ONCE(caph->playback_path, (int)val);
	caph->speaker_en = (val == CAPH_PATH_SPEAKER);
	caph->headphone_en = (val == CAPH_PATH_HEADPHONE);
	caph->earpiece_en = (val == CAPH_PATH_EARPIECE);

	spin_lock_irqsave(&caph->lock, flags);
	playing = (caph->playback_substream != NULL ||
		   READ_ONCE(caph->fm_playback_en));
	if (playing)
		caph_audioh_configure_output(caph, true);
	spin_unlock_irqrestore(&caph->lock, flags);

	if (READ_ONCE(caph->amp_want_on))
		schedule_work(&caph->amp_work);

	return 1;
}

static int caph_master_switch_get(struct snd_kcontrol *kctl,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->master_unmute;
	return 0;
}

static int caph_master_switch_put(struct snd_kcontrol *kctl,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (caph->master_unmute == val)
		return 0;
	caph->master_unmute = val;
	caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_master_vol_info(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 100;
	return 0;
}

static int caph_master_vol_get(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->master_vol;
	return 0;
}

static int caph_master_vol_put(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 100);

	if (caph->master_vol == val)
		return 0;
	caph->master_vol = val;
	caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_spk_switch_get(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->speaker_en;
	return 0;
}

static int caph_spk_switch_put(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (caph->speaker_en == val)
		return 0;
	caph->speaker_en = val;
	if (READ_ONCE(caph->amp_want_on))
		caph_pmu_ihf_power(caph, val);
	return 1;
}

static int caph_amp_vol_info(struct snd_kcontrol *kctl,
			     struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 63;
	return 0;
}

static int caph_spk_vol_get(struct snd_kcontrol *kctl,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->speaker_vol;
	return 0;
}

static int caph_spk_vol_put(struct snd_kcontrol *kctl,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 63);

	if (caph->speaker_vol == val)
		return 0;
	caph->speaker_vol = val;
	caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_hp_switch_get(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->headphone_en;
	return 0;
}

static int caph_hp_switch_put(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (caph->headphone_en == val)
		return 0;
	caph->headphone_en = val;
	if (READ_ONCE(caph->amp_want_on))
		caph_pmu_hs_power(caph, val);
	return 1;
}

static int caph_hp_vol_get(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = caph->headphone_vol;
	return 0;
}

static int caph_hp_vol_put(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 63);

	if (caph->headphone_vol == val)
		return 0;
	caph->headphone_vol = val;
	caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_cap_path_info(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, CAPH_CAP_COUNT, caph_capture_texts);
}

static int caph_cap_path_get(struct snd_kcontrol *kctl,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.enumerated.item[0] = READ_ONCE(caph->capture_path);
	return 0;
}

static int caph_cap_path_put(struct snd_kcontrol *kctl,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= CAPH_CAP_COUNT)
		return -EINVAL;
	if (READ_ONCE(caph->capture_path) == (int)val)
		return 0;

	WRITE_ONCE(caph->capture_path, (int)val);
	if (caph->audioh_base && caph->audioh_ready && caph->mic_powered) {
		u32 reg = readl(caph->audioh_base + AUDIOH_AUDIORX_VRX1);

		if (val == CAPH_CAP_HEADSET_MIC)
			reg |= AUDIOH_VRX1_SEL_MIC1B_MIC2;
		else
			reg &= ~AUDIOH_VRX1_SEL_MIC1B_MIC2;
		writel(reg, caph->audioh_base + AUDIOH_AUDIORX_VRX1);
	}
	return 1;
}

static int caph_mic_vol_get(struct snd_kcontrol *kctl,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->mic_vol);
	return 0;
}

static int caph_mic_vol_put(struct snd_kcontrol *kctl,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 63);

	if (READ_ONCE(caph->mic_vol) == val)
		return 0;
	WRITE_ONCE(caph->mic_vol, val);
	if (caph->audioh_base && caph->audioh_ready && caph->mic_powered) {
		u32 reg = readl(caph->audioh_base + AUDIOH_AUDIORX_VRX1);

		reg &= ~AUDIOH_VRX1_GAINCTRL_MASK;
		reg |= ((u32)val << AUDIOH_VRX1_GAINCTRL_SHIFT);
		writel(reg, caph->audioh_base + AUDIOH_AUDIORX_VRX1);
	}
	return 1;
}

static int caph_fm_switch_get(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->fm_playback_en);
	return 0;
}

static int caph_fm_switch_put(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];
	unsigned long flags;
	bool stop_timer = false;

	if (READ_ONCE(caph->fm_playback_en) == val)
		return 0;

	if (val) {
		caph_enable_clocks(caph, true);
		caph_ssp4_i2s_configure(caph, true);
		WRITE_ONCE(caph->fm_playback_en, true);

		spin_lock_irqsave(&caph->lock, flags);
		caph_audioh_configure_output(caph, true);
		spin_unlock_irqrestore(&caph->lock, flags);

		WRITE_ONCE(caph->amp_want_on, true);
		schedule_work(&caph->amp_work);

		if (!hrtimer_active(&caph->pcm_timer))
			hrtimer_start(&caph->pcm_timer,
				      ns_to_ktime(CAPH_TICK_NS),
				      HRTIMER_MODE_REL);
	} else {
		WRITE_ONCE(caph->fm_playback_en, false);

		spin_lock_irqsave(&caph->lock, flags);
		if (!caph->playback_substream)
			caph_audioh_configure_output(caph, false);
		stop_timer = (!caph->playback_substream && !caph->capture_substream);
		spin_unlock_irqrestore(&caph->lock, flags);

		if (stop_timer)
			hrtimer_cancel(&caph->pcm_timer);

		if (!caph->capture_substream ||
		    READ_ONCE(caph->capture_path) != CAPH_CAP_FM_RADIO)
			caph_ssp4_i2s_configure(caph, false);

		if (!caph->playback_substream) {
			WRITE_ONCE(caph->amp_want_on, false);
			schedule_work(&caph->amp_work);
		}
	}
	return 1;
}

static int caph_fm_vol_get(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->fm_vol);
	return 0;
}

static int caph_fm_vol_put(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 100);

	if (READ_ONCE(caph->fm_vol) == val)
		return 0;
	WRITE_ONCE(caph->fm_vol, val);
	return 1;
}

static int caph_ep_switch_get(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->earpiece_en);
	return 0;
}

static int caph_ep_switch_put(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (READ_ONCE(caph->earpiece_en) == val)
		return 0;
	WRITE_ONCE(caph->earpiece_en, val);
	if (caph->audioh_base && caph->audioh_ready &&
	    READ_ONCE(caph->playback_path) == CAPH_PATH_EARPIECE) {
		u32 reg = readl(caph->audioh_base + AUDIOH_EP_DRV);

		if (val)
			reg &= ~AUDIOH_EP_DRV_MUTE;
		else
			reg |= AUDIOH_EP_DRV_MUTE;
		writel(reg, caph->audioh_base + AUDIOH_EP_DRV);
	}
	return 1;
}

static int caph_ep_vol_get(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->earpiece_vol);
	return 0;
}

static int caph_ep_vol_put(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 63);

	if (READ_ONCE(caph->earpiece_vol) == val)
		return 0;
	WRITE_ONCE(caph->earpiece_vol, val);
	return 1;
}

static int caph_mic_switch_get(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->mic_unmute);
	return 0;
}

static int caph_mic_switch_put(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (READ_ONCE(caph->mic_unmute) == val)
		return 0;
	WRITE_ONCE(caph->mic_unmute, val);
	return 1;
}

static int caph_mode_info(struct snd_kcontrol *kctl,
			  struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, CAPH_MODE_COUNT, caph_mode_texts);
}

static int caph_mode_get(struct snd_kcontrol *kctl,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.enumerated.item[0] = READ_ONCE(caph->audio_mode);
	return 0;
}

static int caph_mode_put(struct snd_kcontrol *kctl,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= CAPH_MODE_COUNT)
		return -EINVAL;
	if (READ_ONCE(caph->audio_mode) == (int)val)
		return 0;
	WRITE_ONCE(caph->audio_mode, (int)val);
	caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_voice_vol_get(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->voice_vol);
	return 0;
}

static int caph_voice_vol_put(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	int val = clamp_t(int, ucontrol->value.integer.value[0], 0, 100);

	if (READ_ONCE(caph->voice_vol) == val)
		return 0;
	WRITE_ONCE(caph->voice_vol, val);
	if (READ_ONCE(caph->audio_mode) == CAPH_MODE_IN_CALL)
		caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_voice_mute_get(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->voice_mute);
	return 0;
}

static int caph_voice_mute_put(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (READ_ONCE(caph->voice_mute) == val)
		return 0;
	WRITE_ONCE(caph->voice_mute, val);
	if (READ_ONCE(caph->audio_mode) == CAPH_MODE_IN_CALL)
		caph_pmu_apply_gains(caph);
	return 1;
}

static int caph_bt_sco_get(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);

	ucontrol->value.integer.value[0] = READ_ONCE(caph->bt_sco_en);
	return 0;
}

static int caph_bt_sco_put(struct snd_kcontrol *kctl,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct bcm_capri_caph *caph = snd_kcontrol_chip(kctl);
	bool val = !!ucontrol->value.integer.value[0];

	if (READ_ONCE(caph->bt_sco_en) == val)
		return 0;
	WRITE_ONCE(caph->bt_sco_en, val);
	return 1;
}

static const struct snd_kcontrol_new caph_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Playback Path",
		.info = caph_path_info,
		.get = caph_path_get,
		.put = caph_path_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Master Playback Switch",
		.info = caph_bool_info,
		.get = caph_master_switch_get,
		.put = caph_master_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Master Playback Volume",
		.info = caph_master_vol_info,
		.get = caph_master_vol_get,
		.put = caph_master_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Playback Switch",
		.info = caph_bool_info,
		.get = caph_spk_switch_get,
		.put = caph_spk_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Playback Volume",
		.info = caph_amp_vol_info,
		.get = caph_spk_vol_get,
		.put = caph_spk_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Headphone Playback Switch",
		.info = caph_bool_info,
		.get = caph_hp_switch_get,
		.put = caph_hp_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Headphone Playback Volume",
		.info = caph_amp_vol_info,
		.get = caph_hp_vol_get,
		.put = caph_hp_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Earpiece Playback Switch",
		.info = caph_bool_info,
		.get = caph_ep_switch_get,
		.put = caph_ep_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Earpiece Playback Volume",
		.info = caph_amp_vol_info,
		.get = caph_ep_vol_get,
		.put = caph_ep_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Capture Path",
		.info = caph_cap_path_info,
		.get = caph_cap_path_get,
		.put = caph_cap_path_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Capture Switch",
		.info = caph_bool_info,
		.get = caph_mic_switch_get,
		.put = caph_mic_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Capture Volume",
		.info = caph_amp_vol_info,
		.get = caph_mic_vol_get,
		.put = caph_mic_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "FM Playback Switch",
		.info = caph_bool_info,
		.get = caph_fm_switch_get,
		.put = caph_fm_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "FM Playback Volume",
		.info = caph_master_vol_info,
		.get = caph_fm_vol_get,
		.put = caph_fm_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Audio Mode",
		.info = caph_mode_info,
		.get = caph_mode_get,
		.put = caph_mode_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Volume",
		.info = caph_master_vol_info,
		.get = caph_voice_vol_get,
		.put = caph_voice_vol_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Mute",
		.info = caph_bool_info,
		.get = caph_voice_mute_get,
		.put = caph_voice_mute_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "BT SCO Switch",
		.info = caph_bool_info,
		.get = caph_bt_sco_get,
		.put = caph_bt_sco_put,
	},
};

static irqreturn_t caph_aadmac_irq(int irq, void *data)
{
	return IRQ_HANDLED;
}

static int bcm_capri_caph_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcm_capri_caph *caph;
	struct device_node *pmu_np;
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct resource *res;
	int i, ret;

	ret = snd_card_new(dev, SNDRV_DEFAULT_IDX1, "CapriCAPH",
			   THIS_MODULE, sizeof(*caph), &card);
	if (ret)
		return ret;

	caph = card->private_data;
	caph->dev = dev;
	caph->card = card;
	caph->pmu_regs = &bcm59056_b0_regs;
	caph->playback_path = CAPH_PATH_SPEAKER;
	caph->capture_path = CAPH_CAP_MAIN_MIC;
	caph->audio_mode = CAPH_MODE_NORMAL;
	caph->master_unmute = true;
	caph->master_vol = 100;
	caph->speaker_en = true;
	caph->speaker_vol = 58; /* +1.5 dB IHF Class-D default */
	caph->headphone_vol = 52;
	caph->earpiece_vol = 56;
	caph->mic_unmute = true;
	caph->mic_vol = 36; /* ~27 dB analog mic PGA default */
	caph->fm_vol = 80;
	caph->voice_vol = 80;
	spin_lock_init(&caph->lock);
	mutex_init(&caph->pmu_lock);
	INIT_WORK(&caph->amp_work, caph_amp_worker);
	INIT_WORK(&caph->mic_work, caph_mic_worker);
	hrtimer_init(&caph->pcm_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	caph->pcm_timer.function = caph_pcm_timer_cb;

	strscpy(card->driver, "bcm-capri-caph", sizeof(card->driver));
	strscpy(card->shortname, "Broadcom Capri CAPH", sizeof(card->shortname));
	strscpy(card->longname, "Broadcom BCM28155 Capri CAPH Audio",
		sizeof(card->longname));

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "audioh");
	if (res) {
		caph->audioh_base = devm_ioremap_resource(dev, res);
		if (IS_ERR(caph->audioh_base)) {
			ret = PTR_ERR(caph->audioh_base);
			goto err_card;
		}
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfifo");
	if (res)
		caph->cfifo_base = devm_ioremap_resource(dev, res);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aadmac");
	if (res)
		caph->aadmac_base = devm_ioremap_resource(dev, res);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ssasw");
	if (res)
		caph->ssasw_base = devm_ioremap_resource(dev, res);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "srcmixer");
	if (res)
		caph->srcmixer_base = devm_ioremap_resource(dev, res);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "khub_clk");
	if (res)
		caph->khub_clk_base = devm_ioremap(dev, res->start,
						   resource_size(res));
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "aci");
	if (res)
		caph->aci_base = devm_ioremap(dev, res->start,
					      resource_size(res));
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ssp4");
	if (res)
		caph->ssp4_base = devm_ioremap_resource(dev, res);
	if (IS_ERR(caph->ssp4_base))
		caph->ssp4_base = NULL;
	caph->aci_clk = devm_clk_get_optional(dev, "aci");
	if (IS_ERR(caph->aci_clk))
		caph->aci_clk = NULL;

	pmu_np = of_parse_phandle(dev->of_node, "brcm,pmu", 0);
	if (pmu_np) {
		struct i2c_client *pmu_client = of_find_i2c_device_by_node(pmu_np);

		of_node_put(pmu_np);
		if (pmu_client)
			caph->pmu = i2c_get_clientdata(pmu_client);
	}

	if (caph->pmu && caph->pmu->regmap_pri) {
		unsigned int rev = 0;

		if (regmap_read(caph->pmu->regmap_pri, BCM59056_REG_PMUREV, &rev) == 0) {
			caph->pmurev = rev;
			/* BCM59056 A0 has rev upper nibble 0; B0+ is >= 0x10 */
			if ((rev & 0xF0) == 0)
				caph->pmu_regs = &bcm59056_a0_regs;
			else
				caph->pmu_regs = &bcm59056_b0_regs;
		}
	}

	caph->irq = platform_get_irq_optional(pdev, 0);
	if (caph->irq > 0) {
		ret = devm_request_irq(dev, caph->irq, caph_aadmac_irq,
				       IRQF_SHARED, "bcm-capri-caph", caph);
		if (ret)
			dev_warn(dev, "CAPH IRQ %d unavailable (%d)\n",
				 caph->irq, ret);
	}

	ret = snd_pcm_new(card, "CAPH PCM", 0, 1, 1, &pcm);
	if (ret)
		goto err_card;

	pcm->private_data = caph;
	strscpy(pcm->name, "Broadcom Capri CAPH PCM", sizeof(pcm->name));
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &caph_pcm_ops);
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &caph_pcm_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC, NULL,
				       64 * 1024, 128 * 1024);
	caph->pcm = pcm;

	for (i = 0; i < ARRAY_SIZE(caph_controls); i++) {
		ret = snd_ctl_add(card, snd_ctl_new1(&caph_controls[i], caph));
		if (ret)
			goto err_card;
	}

	ret = snd_card_register(card);
	if (ret)
		goto err_card;

	caph_enable_clocks(caph, true);

	platform_set_drvdata(pdev, caph);
	dev_info(dev,
		 "Broadcom BCM28155 Capri CAPH ALSA ready (pmu=%s rev=0x%02x map=%s audioh_ready=%d clk=0x%08x pfreq=0x%08x)\n",
		 caph->pmu ? "bcm59056" : "none", caph->pmurev,
		 caph->pmu_regs == &bcm59056_a0_regs ? "A0" : "B0",
		 caph->audioh_ready, caph->last_clkgate,
		 caph->khub_clk_base ? readl(caph->khub_clk_base + KHUB_POLICY_FREQ) : 0);
	return 0;

err_card:
	snd_card_free(card);
	return ret;
}

static void bcm_capri_caph_remove(struct platform_device *pdev)
{
	struct bcm_capri_caph *caph = platform_get_drvdata(pdev);

	WRITE_ONCE(caph->fm_playback_en, false);
	hrtimer_cancel(&caph->pcm_timer);
	cancel_work_sync(&caph->amp_work);
	cancel_work_sync(&caph->mic_work);
	caph_ssp4_i2s_configure(caph, false);
	caph_audioh_configure_output(caph, false);
	caph_audioh_mic_power(caph, false);
	caph_pmu_ihf_power(caph, false);
	caph_pmu_hs_power(caph, false);
	snd_card_free(caph->card);
}

static int bcm_capri_caph_suspend(struct device *dev)
{
	struct bcm_capri_caph *caph = dev_get_drvdata(dev);

	snd_power_change_state(caph->card, SNDRV_CTL_POWER_D3hot);
	WRITE_ONCE(caph->fm_playback_en, false);
	hrtimer_cancel(&caph->pcm_timer);
	cancel_work_sync(&caph->amp_work);
	cancel_work_sync(&caph->mic_work);
	caph_ssp4_i2s_configure(caph, false);
	caph_audioh_configure_output(caph, false);
	caph_audioh_mic_power(caph, false);
	caph_pmu_ihf_power(caph, false);
	caph_pmu_hs_power(caph, false);
	return 0;
}

static int bcm_capri_caph_resume(struct device *dev)
{
	struct bcm_capri_caph *caph = dev_get_drvdata(dev);

	snd_power_change_state(caph->card, SNDRV_CTL_POWER_D0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bcm_capri_caph_pm_ops,
				bcm_capri_caph_suspend, bcm_capri_caph_resume);

static const struct of_device_id bcm_capri_caph_of_match[] = {
	{ .compatible = "brcm,bcm28155-caph-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm_capri_caph_of_match);

static struct platform_driver bcm_capri_caph_driver = {
	.probe = bcm_capri_caph_probe,
	.remove = bcm_capri_caph_remove,
	.driver = {
		.name = "bcm-capri-caph",
		.of_match_table = bcm_capri_caph_of_match,
		.pm = pm_sleep_ptr(&bcm_capri_caph_pm_ops),
	},
};
module_platform_driver(bcm_capri_caph_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM28155 Capri CAPH Audio Driver");
MODULE_LICENSE("GPL");
