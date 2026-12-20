// SPDX-License-Identifier: GPL-2.0
//
// mt6351-accdet.c  --  MT6351 accessory/jack detection driver
//
// The MT6351 ACCDET block uses the PMIC DCC (digital comparator) mode
// selected by the stock Meizu M5 Note device tree.  One PMIC interrupt
// reports headset/button state changes (ACCDET IRQ, hwirq 12) and the
// second one reports the PMIC EINT comparator edges used for plug-in /
// plug-out (hwirq 13).  The register sequences below follow the vendor
// MT6755 ACCDET driver (DCC mode, accdet-mic-mode = 2).

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/registers.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#define ACCDET_REG(x)		((x) - 1)

#define ACCDET_STATE_AB_SHIFT	6

#define ACCDET_SWCTRL_EN		0x07
#define ACCDET_EINT_PWM_EN		BIT(3)
#define ACCDET_SWCTRL_IDLE_EN		0x70

#define ACCDET_CTRL_EN			BIT(0)
#define ACCDET_CTRL_EINT_EN		BIT(2)

#define ACCDET_RSV_INIT			0x0010
#define ACCDET_DE4			0x42
#define ACCDET_DEBOUNCE3_PLUG_OUT	(0x20 * 30)

#define ACCDET_EINT_DE_IN		0x60
#define ACCDET_EINT_DE_OUT		0x00
#define ACCDET_EINT_PWM_THRESH		BIT(10)
#define ACCDET_EINT_DE_MASK		(0x7 << 4)

#define ACCDET_PWM_IDLE_BITS		(0x7 << 4)

#define ACCDET_AUXADC_CH5		BIT(5)
#define ACCDET_AUXADC_RDY		BIT(15)
#define ACCDET_AUXADC_MASK		0x0fff

#define ACCDET_EINT_PLUG_OUT		0
#define ACCDET_EINT_PLUG_IN		1

enum accdet_status {
	ACCDET_PLUG_OUT = 0,
	ACCDET_MIC_BIAS,
	ACCDET_HOOK_SWITCH,
	ACCDET_STAND_BY = 4,
};

enum accdet_cable_type {
	ACCDET_NO_DEVICE = 0,
	ACCDET_HEADSET_MIC,
	ACCDET_HEADSET_NO_MIC,
};

enum accdet_key {
	ACCDET_NO_KEY = 0,
	ACCDET_UP_KEY = BIT(0),
	ACCDET_MD_KEY = BIT(1),
	ACCDET_DW_KEY = BIT(2),
};

#define MT6351_ACCDET_JACK_MASK	(SND_JACK_HEADPHONE | SND_JACK_MICROPHONE | \
				 SND_JACK_BTN_0 | SND_JACK_BTN_1 | \
				 SND_JACK_BTN_2)

struct mt6351_accdet_settings {
	unsigned int mic_vol;
	unsigned int mic_mode;
	unsigned int plugout_debounce;
	unsigned int pwm_width;
	unsigned int pwm_thresh;
	unsigned int fall_delay;
	unsigned int rise_delay;
	unsigned int debounce0;
	unsigned int debounce1;
	unsigned int debounce3;
	unsigned int key_thr_up;
	unsigned int key_thr_down;
	unsigned int key_thr_high;
};

struct mt6351_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct snd_soc_component *component;
	struct snd_soc_jack *jack;
	struct mutex lock;		/* protects state and register sequences */
	struct workqueue_struct *wq;
	struct work_struct accdet_work;
	struct work_struct eint_work;
	struct mt6351_accdet_settings settings;
	struct dentry *debug_dir;
	int irq_accdet;
	int irq_eint;
	int status;
	int cable_type;
	int pre_status;
	int cur_key;
	int button_status;
	int last_mv;
	int cur_eint_state;
	bool eint_sync;
};

static int mt6351_accdet_key_value(struct mt6351_accdet *priv)
{
	int mv, key;

	mv = 0;
	regmap_write(priv->regmap, MT6351_AUXADC_RQST0_SET,
		     ACCDET_AUXADC_CH5);
	mdelay(3);
	if (regmap_read_poll_timeout(priv->regmap, MT6351_AUXADC_ADC5, mv,
				     mv & ACCDET_AUXADC_RDY, 100, 20000)) {
		dev_warn_ratelimited(priv->dev,
				     "ACCDET AUXADC channel 5 timeout\n");
		return -ETIMEDOUT;
	}

	mv = (mv & ACCDET_AUXADC_MASK) * 1800 / 4096;
	priv->last_mv = mv;

	if (mv >= priv->settings.key_thr_down &&
	    mv < priv->settings.key_thr_high)
		key = ACCDET_DW_KEY;
	else if (mv >= priv->settings.key_thr_up &&
		 mv < priv->settings.key_thr_down)
		key = ACCDET_UP_KEY;
	else if (mv >= 0 && mv < priv->settings.key_thr_up)
		key = ACCDET_MD_KEY;
	else
		key = ACCDET_NO_KEY;

	dev_dbg(priv->dev, "ACCDET key voltage %d mV -> key 0x%x\n", mv, key);
	return key;
}

static void mt6351_accdet_report(struct mt6351_accdet *priv)
{
	int report = 0;

	if (priv->cable_type == ACCDET_HEADSET_MIC)
		report |= SND_JACK_HEADSET;
	else if (priv->cable_type == ACCDET_HEADSET_NO_MIC)
		report |= SND_JACK_HEADPHONE;

	switch (priv->cur_key) {
	case ACCDET_MD_KEY:
		report |= SND_JACK_BTN_0;
		break;
	case ACCDET_DW_KEY:
		report |= SND_JACK_BTN_1;
		break;
	case ACCDET_UP_KEY:
		report |= SND_JACK_BTN_2;
		break;
	default:
		break;
	}

	if (priv->jack)
		snd_soc_jack_report(priv->jack, report,
				    MT6351_ACCDET_JACK_MASK);
}

static int mt6351_accdet_clear_irq(struct mt6351_accdet *priv,
				   unsigned int clr_bit,
				   unsigned int status_bit)
{
	unsigned int val;
	int ret;

	regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
	regmap_write(priv->regmap, MT6351_ACCDET_CON12,
		     (val & MT6351_ACCDET_EINT_POL_HIGH) | clr_bit);
	usleep_range(150, 250);
	ret = regmap_read_poll_timeout(priv->regmap, MT6351_ACCDET_CON12,
				       val, !(val & status_bit), 10, 5000);
	if (ret)
		dev_warn_ratelimited(priv->dev,
				     "ACCDET IRQ status clear timeout\n");

	regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
	regmap_write(priv->regmap, MT6351_ACCDET_CON12, val & ~clr_bit);
	return ret;
}

static void mt6351_accdet_disable(struct mt6351_accdet *priv)
{
	unsigned int val;

	regmap_write(priv->regmap, MT6351_INT_CON0_CLR,
		     MT6351_ACCDET_IRQ_CON);
	mt6351_accdet_clear_irq(priv, MT6351_ACCDET_IRQ_CLR,
				BIT(MT6351_ACCDET_IRQ_BIT));
	udelay(200);

	regmap_read_poll_timeout(priv->regmap, MT6351_ACCDET_CON12, val,
				 !(val & BIT(MT6351_ACCDET_IRQ_BIT)),
				 1000, 50000);
	regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
	regmap_write(priv->regmap, MT6351_ACCDET_CON12,
		     val & ~MT6351_ACCDET_IRQ_CLR);

	regmap_write(priv->regmap, MT6351_ACCDET_CON2,
		     ACCDET_EINT_PWM_EN);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON1,
			   ACCDET_CTRL_EN, 0);
}

static void mt6351_accdet_enable(struct mt6351_accdet *priv,
				 unsigned int state_swctrl)
{
	regmap_write(priv->regmap, MT6351_TOP_CKPDN_CON2_CLR,
		     MT6351_ACCDET_CLK_PDN);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON2,
			   state_swctrl, state_swctrl);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON1,
			   ACCDET_CTRL_EN, ACCDET_CTRL_EN);
}

static int mt6351_accdet_init_hw(struct mt6351_accdet *priv)
{
	struct mt6351_accdet_settings *s = &priv->settings;
	unsigned int val;
	int ret;

	/* Enable ACCDET clock and reset the block. */
	regmap_write(priv->regmap, MT6351_TOP_CKPDN_CON2_CLR,
		     MT6351_ACCDET_CLK_PDN);
	regmap_write(priv->regmap, MT6351_TOP_RST_CON0_SET,
		     MT6351_ACCDET_SW_RST);
	regmap_write(priv->regmap, MT6351_TOP_RST_CON0_CLR,
		     MT6351_ACCDET_SW_RST);

	regmap_write(priv->regmap, MT6351_ACCDET_CON3,
		     ACCDET_REG(s->pwm_width));
	regmap_write(priv->regmap, MT6351_ACCDET_CON4,
		     ACCDET_REG(s->pwm_thresh));
	regmap_write(priv->regmap, MT6351_ACCDET_CON2, ACCDET_SWCTRL_EN);
	regmap_write(priv->regmap, MT6351_ACCDET_CON5,
		     (s->fall_delay << 15) | s->rise_delay);
	regmap_write(priv->regmap, MT6351_ACCDET_CON6, s->debounce0);
	regmap_write(priv->regmap, MT6351_ACCDET_CON7, s->debounce1);
	regmap_write(priv->regmap, MT6351_ACCDET_CON9, s->debounce3);
	regmap_write(priv->regmap, MT6351_ACCDET_CON10, ACCDET_DE4);

	regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
	regmap_write(priv->regmap, MT6351_ACCDET_CON12,
		     val & ~MT6351_ACCDET_EINT_IRQ_CLR);

	regmap_write(priv->regmap, MT6351_INT_CON0_SET,
		     MT6351_ACCDET_IRQ_CON | MT6351_ACCDET_EINT_IRQ_CON);

	/* Analog front-end for ACCDET: mode from the stock DTS (DCC/low-cost
	 * mode 2) and MICBIAS1 vref = accdet-mic-vol (7 -> 2.7 V). */
	regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON11,
			   0x000f, 0x000f);
	regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON10,
			   (0x7 << 4) | BIT(7),
			   (s->mic_vol << 4) | BIT(7));
	regmap_write(priv->regmap, MT6351_ACCDET_CON0, ACCDET_RSV_INIT);

	if (s->mic_mode == 2) {
		/* Low-cost DCC mode without internal bias. */
		regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON11,
				   0x08c0, 0x08c0);
	} else if (s->mic_mode == 6) {
		/* Low-cost DCC mode with internal bias. */
		regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON11,
				   0x08c0, 0x08c0);
		regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON10,
				   0x0104, 0x0104);
	}
	/* Internal connection between ACCDET and PMIC EINT comparator. */
	regmap_update_bits(priv->regmap, MT6351_AUDENC_ANA_CON11,
			   BIT(11), BIT(11));

	/* Start in PMIC EINT (plug detect) mode: normal state machine is
	 * disabled until the first plug-in edge is seen. */
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON1,
			   ACCDET_CTRL_EN, 0);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON2,
			   0x07, 0);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON2,
			   ACCDET_EINT_PWM_EN, ACCDET_EINT_PWM_EN);
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON1,
			   ACCDET_CTRL_EINT_EN, ACCDET_CTRL_EINT_EN);

	if (priv->cur_eint_state == ACCDET_EINT_PLUG_OUT) {
		regmap_update_bits(priv->regmap, MT6351_ACCDET_CON15,
				   ACCDET_EINT_DE_MASK,
				   ACCDET_EINT_DE_IN);
	} else {
		regmap_update_bits(priv->regmap, MT6351_ACCDET_CON15,
				   ACCDET_EINT_DE_MASK,
				   ACCDET_EINT_DE_OUT);
	}
	regmap_update_bits(priv->regmap, MT6351_ACCDET_CON15,
			   ACCDET_EINT_PWM_THRESH, ACCDET_EINT_PWM_THRESH);
	regmap_update_bits(priv->regmap, MT6351_AUXADC_ACCDET,
			   BIT(0), BIT(0));

	ret = regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
	return ret;
}

static void mt6351_accdet_multi_key(struct mt6351_accdet *priv,
				    int current_status)
{
	int key;

	if (current_status == 0) {
		key = mt6351_accdet_key_value(priv);
		priv->cur_key = key < 0 ? ACCDET_NO_KEY : key;
	}
	mdelay(30);

	if (current_status == 0) {
		priv->button_status = 1;
	} else {
		priv->cur_key = ACCDET_NO_KEY;
		priv->button_status = 0;
	}
}

static void mt6351_accdet_check_cable(struct mt6351_accdet *priv)
{
	unsigned int val;
	int current_status;
	bool irq_cleared = false;

	if (regmap_read(priv->regmap, MT6351_ACCDET_CON14, &val))
		current_status = 3;
	else
		current_status = (val & GENMASK(7, 6)) >>
				 ACCDET_STATE_AB_SHIFT;
	dev_dbg(priv->dev, "ACCDET status %d, AB=%d, sync=%d\n",
		priv->status, current_status, priv->eint_sync);

	priv->pre_status = priv->status;
	priv->button_status = 0;

	if (!priv->eint_sync) {
		priv->status = ACCDET_PLUG_OUT;
		priv->cable_type = ACCDET_NO_DEVICE;
		priv->cur_key = ACCDET_NO_KEY;
		return;
	}

	switch (priv->status) {
	case ACCDET_PLUG_OUT:
		if (current_status == 0) {
			priv->status = ACCDET_HOOK_SWITCH;
			priv->cable_type = ACCDET_HEADSET_NO_MIC;
		} else if (current_status == 1) {
			priv->status = ACCDET_MIC_BIAS;
			priv->cable_type = ACCDET_HEADSET_MIC;
			regmap_write(priv->regmap, MT6351_ACCDET_CON9,
				     ACCDET_DEBOUNCE3_PLUG_OUT);
			regmap_write(priv->regmap, MT6351_ACCDET_CON6,
				     0x400);
		}
		break;

	case ACCDET_MIC_BIAS:
		regmap_write(priv->regmap, MT6351_ACCDET_CON6,
			     priv->settings.debounce0);
		if (current_status == 0) {
			regmap_read_poll_timeout(priv->regmap,
						 MT6351_ACCDET_CON12, val,
						 !(val & BIT(MT6351_ACCDET_IRQ_BIT)),
						 20000, 60000);
			regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
			regmap_write(priv->regmap, MT6351_ACCDET_CON12,
				     val & ~MT6351_ACCDET_IRQ_CLR);
			irq_cleared = true;
			priv->status = ACCDET_HOOK_SWITCH;
			mt6351_accdet_multi_key(priv, current_status);
			regmap_write(priv->regmap, MT6351_ACCDET_CON3,
				     ACCDET_REG(priv->settings.pwm_width));
			regmap_write(priv->regmap, MT6351_ACCDET_CON4,
				     ACCDET_REG(priv->settings.pwm_thresh));
		} else if (current_status == 1) {
			priv->status = ACCDET_MIC_BIAS;
			priv->cable_type = ACCDET_HEADSET_MIC;
		} else if (current_status == 3) {
			priv->status = ACCDET_PLUG_OUT;
		}
		break;

	case ACCDET_HOOK_SWITCH:
		if (current_status == 1) {
			mt6351_accdet_multi_key(priv, current_status);
			priv->status = ACCDET_MIC_BIAS;
			priv->cable_type = ACCDET_HEADSET_MIC;
			regmap_write(priv->regmap, MT6351_ACCDET_CON6,
				     0x400);
		} else if (current_status == 3) {
			priv->status = ACCDET_PLUG_OUT;
		}
		break;

	default:
		if (current_status == 3)
			priv->status = ACCDET_PLUG_OUT;
		break;
	}

	if (!irq_cleared) {
		if (priv->eint_sync)
			regmap_read_poll_timeout(priv->regmap,
						 MT6351_ACCDET_CON12, val,
						 !(val & BIT(MT6351_ACCDET_IRQ_BIT)),
						 20000, 60000);
		regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
		regmap_write(priv->regmap, MT6351_ACCDET_CON12,
			     val & ~MT6351_ACCDET_IRQ_CLR);
	}
}

static void mt6351_accdet_work_fn(struct work_struct *work)
{
	struct mt6351_accdet *priv =
		container_of(work, struct mt6351_accdet, accdet_work);

	mutex_lock(&priv->lock);
	mt6351_accdet_check_cable(priv);
	mt6351_accdet_report(priv);
	mutex_unlock(&priv->lock);
}

static void mt6351_accdet_eint_work_fn(struct work_struct *work)
{
	struct mt6351_accdet *priv =
		container_of(work, struct mt6351_accdet, eint_work);
	unsigned int val;

	mutex_lock(&priv->lock);
	if (priv->cur_eint_state == ACCDET_EINT_PLUG_IN) {
		dev_dbg(priv->dev, "ACCDET plug-in\n");
		priv->eint_sync = true;
		mt6351_accdet_init_hw(priv);
		regmap_update_bits(priv->regmap, MT6351_ACCDET_CON2,
				   ACCDET_PWM_IDLE_BITS,
				   ACCDET_PWM_IDLE_BITS);
		mt6351_accdet_enable(priv, ACCDET_SWCTRL_EN);
		queue_work(priv->wq, &priv->accdet_work);
	} else {
		dev_dbg(priv->dev, "ACCDET plug-out\n");
		priv->eint_sync = false;
		mt6351_accdet_disable(priv);
		priv->status = ACCDET_PLUG_OUT;
		priv->cable_type = ACCDET_NO_DEVICE;
		priv->cur_key = ACCDET_NO_KEY;
		priv->button_status = 0;
		regmap_read(priv->regmap, MT6351_ACCDET_CON12, &val);
		regmap_write(priv->regmap, MT6351_ACCDET_CON12,
			     val & ~MT6351_ACCDET_EINT_IRQ_CLR);
		mt6351_accdet_report(priv);
	}
	mutex_unlock(&priv->lock);
}

static irqreturn_t mt6351_accdet_irq(int irq, void *data)
{
	struct mt6351_accdet *priv = data;
	unsigned int irq_val;

	mutex_lock(&priv->lock);
	if (regmap_read(priv->regmap, MT6351_ACCDET_CON12, &irq_val)) {
		mutex_unlock(&priv->lock);
		return IRQ_HANDLED;
	}
	dev_dbg(priv->dev, "ACCDET irq %d, CON12=0x%04x\n", irq, irq_val);

	if ((irq_val & BIT(MT6351_ACCDET_IRQ_BIT)) &&
	    !(irq_val & BIT(MT6351_ACCDET_EINT_IRQ_BIT))) {
		mt6351_accdet_clear_irq(priv, MT6351_ACCDET_IRQ_CLR,
				       BIT(MT6351_ACCDET_IRQ_BIT));
		if (priv->status == ACCDET_MIC_BIAS) {
			regmap_write(priv->regmap, MT6351_ACCDET_CON3,
				     ACCDET_REG(priv->settings.pwm_width));
			regmap_write(priv->regmap, MT6351_ACCDET_CON4,
				     ACCDET_REG(priv->settings.pwm_thresh));
		}
		queue_work(priv->wq, &priv->accdet_work);
	} else if (irq_val & BIT(MT6351_ACCDET_EINT_IRQ_BIT)) {
		/* Toggle comparator polarity for the next plug/unplug edge. */
		if (priv->cur_eint_state == ACCDET_EINT_PLUG_IN)
			regmap_update_bits(priv->regmap,
					   MT6351_ACCDET_CON12,
					   MT6351_ACCDET_EINT_POL_HIGH, 0);
		else
			regmap_update_bits(priv->regmap,
					   MT6351_ACCDET_CON12,
					   MT6351_ACCDET_EINT_POL_HIGH,
					   MT6351_ACCDET_EINT_POL_HIGH);
		mt6351_accdet_clear_irq(priv, MT6351_ACCDET_EINT_IRQ_CLR,
				       BIT(MT6351_ACCDET_EINT_IRQ_BIT));

		if (priv->cur_eint_state == ACCDET_EINT_PLUG_IN) {
			regmap_update_bits(priv->regmap, MT6351_ACCDET_CON15,
					   ACCDET_EINT_DE_MASK,
					   ACCDET_EINT_DE_IN);
			regmap_write(priv->regmap, MT6351_ACCDET_CON9,
				     priv->settings.debounce3);
			priv->cur_eint_state = ACCDET_EINT_PLUG_OUT;
		} else {
			regmap_update_bits(priv->regmap, MT6351_ACCDET_CON15,
					   ACCDET_EINT_DE_MASK,
					   ACCDET_EINT_DE_OUT);
			priv->cur_eint_state = ACCDET_EINT_PLUG_IN;
		}
		queue_work(priv->wq, &priv->eint_work);
	}
	mutex_unlock(&priv->lock);

	return IRQ_HANDLED;
}

static int mt6351_accdet_set_jack(struct snd_soc_component *component,
				  struct snd_soc_jack *jack, void *data)
{
	struct mt6351_accdet *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	priv->jack = jack;
	mt6351_accdet_report(priv);
	mutex_unlock(&priv->lock);
	return 0;
}

static const struct snd_soc_component_driver mt6351_accdet_component = {
	.name = "mt6351-accdet",
	.set_jack = mt6351_accdet_set_jack,
};

static void mt6351_accdet_parse_dt(struct mt6351_accdet *priv)
{
	struct device_node *np = priv->dev->of_node;
	struct mt6351_accdet_settings *s = &priv->settings;
	u32 vals[7];
	u32 thr[4];

	s->mic_vol = 7;
	s->mic_mode = 2;
	s->plugout_debounce = 20;
	s->pwm_width = 0x500;
	s->pwm_thresh = 0x500;
	s->fall_delay = 1;
	s->rise_delay = 0x3f0;
	s->debounce0 = 0x800;
	s->debounce1 = 0x800;
	s->debounce3 = 0x200;
	s->key_thr_up = 80;
	s->key_thr_down = 190;
	s->key_thr_high = 500;

	of_property_read_u32(np, "accdet-mic-vol", &s->mic_vol);
	of_property_read_u32(np, "accdet-mic-mode", &s->mic_mode);
	of_property_read_u32(np, "accdet-plugout-debounce",
			     &s->plugout_debounce);
	if (!of_property_read_u32_array(np, "headset-mode-setting", vals,
					ARRAY_SIZE(vals))) {
		s->pwm_width = vals[0];
		s->pwm_thresh = vals[1];
		s->fall_delay = vals[2];
		s->rise_delay = vals[3];
		s->debounce0 = vals[4];
		s->debounce1 = vals[5];
		s->debounce3 = vals[6];
	}
	if (!of_property_read_u32_array(np, "headset-three-key-threshold",
					thr, ARRAY_SIZE(thr))) {
		s->key_thr_up = thr[1];
		s->key_thr_down = thr[2];
		s->key_thr_high = thr[3];
	}
}

static int mt6351_accdet_state_show(struct seq_file *m, void *unused)
{
	struct mt6351_accdet *priv = m->private;
	unsigned int con12 = 0, con14 = 0, con19 = 0, con2 = 0, con1 = 0;
	unsigned int ana10 = 0, ana11 = 0;

	mutex_lock(&priv->lock);
	regmap_read(priv->regmap, MT6351_ACCDET_CON12, &con12);
	regmap_read(priv->regmap, MT6351_ACCDET_CON14, &con14);
	regmap_read(priv->regmap, MT6351_ACCDET_CON19, &con19);
	regmap_read(priv->regmap, MT6351_ACCDET_CON2, &con2);
	regmap_read(priv->regmap, MT6351_ACCDET_CON1, &con1);
	regmap_read(priv->regmap, MT6351_AUDENC_ANA_CON10, &ana10);
	regmap_read(priv->regmap, MT6351_AUDENC_ANA_CON11, &ana11);
	mutex_unlock(&priv->lock);

	seq_printf(m, "status      = %d\n", priv->status);
	seq_printf(m, "cable_type  = %d (0=none 1=headset_mic 2=headphones)\n",
		   priv->cable_type);
	seq_printf(m, "eint_state  = %d (0=plug_out 1=plug_in expected)\n",
		   priv->cur_eint_state);
	seq_printf(m, "eint_sync   = %d\n", priv->eint_sync);
	seq_printf(m, "cur_key     = 0x%x\n", priv->cur_key);
	seq_printf(m, "button      = %d\n", priv->button_status);
	seq_printf(m, "last_mv     = %d\n", priv->last_mv);
	seq_printf(m, "CON1/2      = 0x%04x / 0x%04x\n", con1, con2);
	seq_printf(m, "CON12/14/19 = 0x%04x / 0x%04x / 0x%04x\n",
		   con12, con14, con19);
	seq_printf(m, "ANA_CON10/11= 0x%04x / 0x%04x\n", ana10, ana11);
	return 0;
}

static int mt6351_accdet_state_open(struct inode *inode, struct file *file)
{
	return single_open(file, mt6351_accdet_state_show, inode->i_private);
}

static const struct file_operations mt6351_accdet_state_fops = {
	.owner = THIS_MODULE,
	.open = mt6351_accdet_state_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static void mt6351_accdet_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void mt6351_accdet_wq_destroy(void *data)
{
	destroy_workqueue(data);
}

static int mt6351_accdet_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6351_accdet *priv;
	struct mt6397_chip *pmic;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	pmic = dev_get_drvdata(dev->parent);
	if (pmic && pmic->regmap)
		priv->regmap = pmic->regmap;
	else if (dev->parent && dev->parent->parent)
		priv->regmap = dev_get_regmap(dev->parent->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "no PMIC regmap\n");

	mt6351_accdet_parse_dt(priv);
	mutex_init(&priv->lock);

	priv->irq_accdet = platform_get_irq_byname(pdev, "accdet");
	if (priv->irq_accdet < 0)
		return priv->irq_accdet;
	priv->irq_eint = platform_get_irq_byname(pdev, "accdet_eint");
	if (priv->irq_eint < 0)
		return priv->irq_eint;

	priv->wq = alloc_ordered_workqueue("mt6351-accdet", WQ_MEM_RECLAIM);
	if (!priv->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, mt6351_accdet_wq_destroy, priv->wq);
	if (ret)
		return ret;
	INIT_WORK(&priv->accdet_work, mt6351_accdet_work_fn);
	INIT_WORK(&priv->eint_work, mt6351_accdet_eint_work_fn);

	platform_set_drvdata(pdev, priv);

	/* Ensure the AUXADC clock needed for headset button measurements is
	 * running (same setup as the MT6351 battery/auxadc user). */
	regmap_update_bits(priv->regmap, MT6351_AUXADC_CON0,
			   BIT(15), BIT(15));
	regmap_update_bits(priv->regmap, MT6351_TOP_CKPDN_CON1,
			   BIT(10), 0);
	regmap_update_bits(priv->regmap, MT6351_TOP_CKPDN_CON0,
			   BIT(9), 0);
	regmap_write(priv->regmap, MT6351_TOP_CKHWEN_CON0_CLR, 0x818);

	priv->status = ACCDET_PLUG_OUT;
	priv->cable_type = ACCDET_NO_DEVICE;
	priv->cur_key = ACCDET_NO_KEY;
	priv->cur_eint_state = ACCDET_EINT_PLUG_OUT;
	priv->eint_sync = true;

	ret = devm_snd_soc_register_component(dev, &mt6351_accdet_component,
					      NULL, 0);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, priv->irq_accdet, NULL,
					mt6351_accdet_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
					"mt6351-accdet", priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request ACCDET IRQ\n");
	ret = devm_request_threaded_irq(dev, priv->irq_eint, NULL,
					mt6351_accdet_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
					"mt6351-accdet-eint", priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request ACCDET EINT IRQ\n");

	mt6351_accdet_init_hw(priv);

	priv->debug_dir = debugfs_create_dir("mt6351-accdet", NULL);
	if (!IS_ERR_OR_NULL(priv->debug_dir)) {
		devm_add_action_or_reset(dev, mt6351_accdet_debugfs_remove,
					 priv->debug_dir);
		debugfs_create_file("state", 0444, priv->debug_dir, priv,
				    &mt6351_accdet_state_fops);
	}

	/* Inspect the initial state (headset already inserted at boot or not). */
	queue_work(priv->wq, &priv->accdet_work);

	dev_info(dev, "MT6351 ACCDET ready (mic-vol=%u mode=%u)\n",
		 priv->settings.mic_vol, priv->settings.mic_mode);
	return 0;
}

static void mt6351_accdet_remove(struct platform_device *pdev)
{
	struct mt6351_accdet *priv = platform_get_drvdata(pdev);

	cancel_work_sync(&priv->accdet_work);
	cancel_work_sync(&priv->eint_work);
}

static const struct of_device_id mt6351_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6351-accdet" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6351_accdet_of_match);

static struct platform_driver mt6351_accdet_driver = {
	.driver = {
		.name = "mt6351-accdet",
		.of_match_table = mt6351_accdet_of_match,
	},
	.probe = mt6351_accdet_probe,
	.remove_new = mt6351_accdet_remove,
};
module_platform_driver(mt6351_accdet_driver);

MODULE_DESCRIPTION("MediaTek MT6351 ACCDET jack detection driver");
MODULE_LICENSE("GPL v2");
