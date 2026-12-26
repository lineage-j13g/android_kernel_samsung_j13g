// SPDX-License-Identifier: GPL-2.0
/*
 * FM receiver in Broadcom Bluetooth chips, reached over HCI
 *
 * Broadcom's combined Wi-Fi, Bluetooth and FM chips have the FM receiver of
 * the BCM2048 inside.  Its registers are read and written with a vendor
 * command.  The sound comes out of the chip's analog outputs.
 *
 * Bluetooth has to be up ("hciconfig hci0 up").  The receiver has power while
 * the radio device is open.
 *
 * Registers from drivers/staging/media/bcm2048.  The volume register is not
 * in the BCM2048.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#define BROADCOM		15
#define HCI_OP_BCM_FM		0xfc15		/* register, 1 to read, data */

#define FM_SYSTEM		0x00
#define   FM_ON			BIT(0)
#define FM_CTRL			0x01
#define   FM_BAND_JAPAN		BIT(0)
#define   FM_STEREO_AUTO	BIT(1)
#define FM_AUDIO_CTRL0		0x05
#define   FM_MUTE		(BIT(0) | BIT(1))	/* RF, manual */
#define   FM_DAC_LEFT		BIT(2)
#define   FM_DAC_RIGHT		BIT(3)
#define   FM_TO_DAC		BIT(4)
#define   FM_DEEMPHASIS_75	BIT(6)
#define FM_SEARCH_CTRL0		0x07
#define   FM_SEARCH_UP		BIT(7)
#define FM_SEARCH_MODE		0x09
#define   FM_SEARCH_STOP	0
#define   FM_SEARCH_PRESET	1
#define   FM_SEARCH_AUTO	2
#define FM_FREQ0		0x0a			/* kHz over 64000 */
#define FM_RSSI			0x0f			/* dBm */
#define FM_FLAG0		0x12			/* cleared by reading */
#define   FM_FINISHED		BIT(0)
#define   FM_FAILED		BIT(1)
#define   FM_STEREO		BIT(6)
#define FM_REVISION		0x28
#define FM_VOLUME		0xf8			/* 16 bits, 0 to 256 */

#define FM_FREQ_BASE		64000
#define FM_BOTTOM		76000U
#define FM_TOP			108000U
#define FM_EUROPE		87500
#define KHZ(f)			((f) * 2 / 125)		/* 62.5 Hz with CAP_LOW */
#define V4L2_FREQ(khz)		((khz) * 125 / 2)

struct bcm_radio {
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_ctrl_handler ctrls;
	struct mutex lock;		/* all file operations */
	struct hci_dev *hdev;		/* while open */
	unsigned int users;
	unsigned int khz;
	bool muted, stereo, deemphasis_75;
	u16 volume;
};

static struct bcm_radio *radio;

/* ---- registers ---- */

static struct sk_buff *bcm_fm_cmd(struct bcm_radio *r, const u8 *cmd, int len)
{
	struct sk_buff *skb;

	if (!r->hdev)
		return ERR_PTR(-ENODEV);
	mutex_lock(&r->hdev->req_lock);
	if (test_bit(HCI_UP, &r->hdev->flags))
		skb = __hci_cmd_sync(r->hdev, HCI_OP_BCM_FM, len, cmd,
				     HCI_CMD_TIMEOUT);
	else
		skb = ERR_PTR(-ENETDOWN);
	mutex_unlock(&r->hdev->req_lock);
	return skb;
}

static int bcm_fm_write(struct bcm_radio *r, u8 reg, u8 val)
{
	const u8 cmd[] = { reg, 0, val };
	struct sk_buff *skb = bcm_fm_cmd(r, cmd, sizeof(cmd));
	int ret = 0;

	if (IS_ERR(skb))
		return PTR_ERR(skb);
	if (skb->len < 1 || skb->data[0])
		ret = -EIO;
	kfree_skb(skb);
	return ret;
}

/* the answer: status, register, 1, data */
static int bcm_fm_read(struct bcm_radio *r, u8 reg, u8 *buf, u8 len)
{
	const u8 cmd[] = { reg, 1, len };
	struct sk_buff *skb = bcm_fm_cmd(r, cmd, sizeof(cmd));
	int ret = 0;

	if (IS_ERR(skb))
		return PTR_ERR(skb);
	if (skb->len < 3 + len || skb->data[0] || skb->data[1] != reg)
		ret = -EIO;
	else
		memcpy(buf, skb->data + 3, len);
	kfree_skb(skb);
	return ret;
}

/* ---- the receiver ---- */

static int bcm_fm_audio(struct bcm_radio *r)
{
	u8 val = FM_DAC_LEFT | FM_DAC_RIGHT | FM_TO_DAC;

	if (r->muted)
		val |= FM_MUTE;
	if (r->deemphasis_75)
		val |= FM_DEEMPHASIS_75;
	return bcm_fm_write(r, FM_AUDIO_CTRL0, val);
}

static int bcm_fm_volume(struct bcm_radio *r)
{
	const u8 cmd[] = { FM_VOLUME, 0, r->volume & 0xff, r->volume >> 8 };
	struct sk_buff *skb = bcm_fm_cmd(r, cmd, sizeof(cmd));

	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);
	return 0;
}

static int bcm_fm_wait(struct bcm_radio *r, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	u8 flags;
	int ret;

	do {
		msleep(20);
		ret = bcm_fm_read(r, FM_FLAG0, &flags, 1);
		if (ret)
			return ret;
		r->stereo = flags & FM_STEREO;
		if (flags & FM_FAILED)
			return -ENODATA;
		if (flags & FM_FINISHED)
			return 0;
	} while (time_before(jiffies, end));
	return -ETIMEDOUT;
}

static int bcm_fm_set_freq(struct bcm_radio *r, unsigned int khz)
{
	unsigned int val = khz - FM_FREQ_BASE;
	int ret = bcm_fm_write(r, FM_FREQ0, val & 0xff);

	return ret ? ret : bcm_fm_write(r, FM_FREQ0 + 1, val >> 8);
}

static int bcm_fm_tune(struct bcm_radio *r, unsigned int khz)
{
	u8 flags;
	int ret;

	ret = bcm_fm_write(r, FM_CTRL, FM_STEREO_AUTO |
			   (khz < FM_EUROPE ? FM_BAND_JAPAN : 0));
	if (!ret)
		ret = bcm_fm_set_freq(r, khz);
	if (!ret)
		ret = bcm_fm_read(r, FM_FLAG0, &flags, 1);
	if (!ret)
		ret = bcm_fm_write(r, FM_SEARCH_MODE, FM_SEARCH_PRESET);
	if (!ret)
		ret = bcm_fm_wait(r, 1500);
	/* an empty frequency is no error */
	if (!ret || ret == -ENODATA) {
		r->khz = khz;
		ret = 0;
	}
	return ret;
}

static int bcm_fm_power_on(struct bcm_radio *r)
{
	bdaddr_t any = *BDADDR_ANY;
	u8 rev;
	int ret;

	r->hdev = hci_get_route(&any, &any, BDADDR_BREDR);
	if (!r->hdev)
		return -ENODEV;
	ret = -ENODEV;
	if (r->hdev->manufacturer != BROADCOM)
		goto err;
	ret = bcm_fm_write(r, FM_SYSTEM, FM_ON);
	if (ret)
		goto err;
	msleep(20);
	ret = bcm_fm_read(r, FM_REVISION, &rev, 1);
	if (ret)
		goto err_off;
	v4l2_info(&r->v4l2, "FM receiver in %s, revision %#x\n", r->hdev->name,
		  rev);
	ret = bcm_fm_audio(r);
	if (!ret)
		ret = bcm_fm_volume(r);
	if (!ret)
		ret = bcm_fm_tune(r, r->khz);
	if (!ret)
		return 0;
err_off:
	bcm_fm_write(r, FM_SYSTEM, 0);
err:
	v4l2_err(&r->v4l2, "no FM receiver in %s: %d\n", r->hdev->name, ret);
	hci_dev_put(r->hdev);
	r->hdev = NULL;
	return ret;
}

static void bcm_fm_power_off(struct bcm_radio *r)
{
	bcm_fm_write(r, FM_SYSTEM, 0);
	hci_dev_put(r->hdev);
	r->hdev = NULL;
}

/* ---- V4L2 ---- */

static int bcm_radio_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bcm_radio *r = container_of(ctrl->handler, struct bcm_radio,
					   ctrls);

	switch (ctrl->id) {
	case V4L2_CID_AUDIO_MUTE:
		r->muted = ctrl->val;
		return r->hdev ? bcm_fm_audio(r) : 0;
	case V4L2_CID_AUDIO_VOLUME:
		r->volume = ctrl->val;
		return r->hdev ? bcm_fm_volume(r) : 0;
	case V4L2_CID_TUNE_DEEMPHASIS:
		r->deemphasis_75 = ctrl->val == V4L2_DEEMPHASIS_75_uS;
		return r->hdev ? bcm_fm_audio(r) : 0;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops bcm_radio_ctrl_ops = {
	.s_ctrl	= bcm_radio_s_ctrl,
};

static int bcm_radio_querycap(struct file *file, void *priv,
			      struct v4l2_capability *cap)
{
	strlcpy(cap->driver, "radio-bcm-hci", sizeof(cap->driver));
	strlcpy(cap->card, "Broadcom Bluetooth FM", sizeof(cap->card));
	strlcpy(cap->bus_info, "platform:radio-bcm-hci", sizeof(cap->bus_info));
	cap->device_caps = V4L2_CAP_TUNER | V4L2_CAP_RADIO |
			   V4L2_CAP_HW_FREQ_SEEK;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static int bcm_radio_g_tuner(struct file *file, void *priv,
			     struct v4l2_tuner *t)
{
	struct bcm_radio *r = video_drvdata(file);
	u8 rssi, flags;
	int ret;

	if (t->index)
		return -EINVAL;
	ret = bcm_fm_read(r, FM_RSSI, &rssi, 1);
	if (!ret)
		ret = bcm_fm_read(r, FM_FLAG0, &flags, 1);
	if (ret)
		return ret;
	strlcpy(t->name, "FM", sizeof(t->name));
	t->type = V4L2_TUNER_RADIO;
	t->capability = V4L2_TUNER_CAP_LOW | V4L2_TUNER_CAP_STEREO |
			V4L2_TUNER_CAP_HWSEEK_BOUNDED;
	t->rangelow = V4L2_FREQ(FM_BOTTOM);
	t->rangehigh = V4L2_FREQ(FM_TOP);
	t->rxsubchans = flags & FM_STEREO ? V4L2_TUNER_SUB_STEREO :
					    V4L2_TUNER_SUB_MONO;
	t->audmode = V4L2_TUNER_MODE_STEREO;
	/* -110 dBm is nothing, -20 dBm is next to the transmitter */
	t->signal = clamp((s8)rssi + 110, 0, 90) * 65535 / 90;
	return 0;
}

static int bcm_radio_s_tuner(struct file *file, void *priv,
			     const struct v4l2_tuner *t)
{
	return t->index ? -EINVAL : 0;
}

static int bcm_radio_g_frequency(struct file *file, void *priv,
				 struct v4l2_frequency *f)
{
	struct bcm_radio *r = video_drvdata(file);

	if (f->tuner)
		return -EINVAL;
	f->type = V4L2_TUNER_RADIO;
	f->frequency = V4L2_FREQ(r->khz);
	return 0;
}

static int bcm_radio_s_frequency(struct file *file, void *priv,
				 const struct v4l2_frequency *f)
{
	struct bcm_radio *r = video_drvdata(file);

	if (f->tuner || f->type != V4L2_TUNER_RADIO)
		return -EINVAL;
	return bcm_fm_tune(r, clamp_t(unsigned int, KHZ(f->frequency),
				      FM_BOTTOM, FM_TOP));
}

static int bcm_radio_s_hw_freq_seek(struct file *file, void *priv,
				    const struct v4l2_hw_freq_seek *seek)
{
	struct bcm_radio *r = video_drvdata(file);
	unsigned int khz;
	u8 val[2];
	int ret;

	if (seek->tuner || seek->type != V4L2_TUNER_RADIO ||
	    seek->wrap_around)
		return -EINVAL;
	if (file->f_flags & O_NONBLOCK)
		return -EWOULDBLOCK;

	/* from the next step on, or it finds the same station again */
	khz = clamp_t(int, r->khz + (seek->seek_upward ? 100 : -100), FM_BOTTOM,
		    FM_TOP);
	ret = bcm_fm_set_freq(r, khz);
	if (!ret)
		ret = bcm_fm_write(r, FM_SEARCH_CTRL0, 85 |
				   (seek->seek_upward ? FM_SEARCH_UP : 0));
	if (!ret)
		ret = bcm_fm_read(r, FM_FLAG0, val, 1);
	if (!ret)
		ret = bcm_fm_write(r, FM_SEARCH_MODE, FM_SEARCH_AUTO);
	if (!ret)
		ret = bcm_fm_wait(r, 10000);
	if (ret == -ETIMEDOUT)
		bcm_fm_write(r, FM_SEARCH_MODE, FM_SEARCH_STOP);
	if (!ret)
		ret = bcm_fm_read(r, FM_FREQ0, val, 2);
	if (ret) {
		/* nothing found: back to where we were */
		bcm_fm_tune(r, r->khz);
		return ret;
	}
	r->khz = FM_FREQ_BASE + (val[0] | val[1] << 8);
	return 0;
}

static const struct v4l2_ioctl_ops bcm_radio_ioctl_ops = {
	.vidioc_querycap		= bcm_radio_querycap,
	.vidioc_g_tuner			= bcm_radio_g_tuner,
	.vidioc_s_tuner			= bcm_radio_s_tuner,
	.vidioc_g_frequency		= bcm_radio_g_frequency,
	.vidioc_s_frequency		= bcm_radio_s_frequency,
	.vidioc_s_hw_freq_seek		= bcm_radio_s_hw_freq_seek,
	.vidioc_log_status		= v4l2_ctrl_log_status,
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

static int bcm_radio_open(struct file *file)
{
	struct bcm_radio *r = video_drvdata(file);
	int ret;

	if (mutex_lock_interruptible(&r->lock))
		return -ERESTARTSYS;
	ret = v4l2_fh_open(file);
	if (!ret && !r->users++) {
		ret = bcm_fm_power_on(r);
		if (ret) {
			r->users--;
			v4l2_fh_release(file);
		}
	}
	mutex_unlock(&r->lock);
	return ret;
}

static int bcm_radio_release(struct file *file)
{
	struct bcm_radio *r = video_drvdata(file);

	mutex_lock(&r->lock);
	if (!--r->users)
		bcm_fm_power_off(r);
	mutex_unlock(&r->lock);
	return v4l2_fh_release(file);
}

static const struct v4l2_file_operations bcm_radio_fops = {
	.owner		= THIS_MODULE,
	.open		= bcm_radio_open,
	.release	= bcm_radio_release,
	.unlocked_ioctl	= video_ioctl2,
	.poll		= v4l2_ctrl_poll,
};

static int __init bcm_radio_init(void)
{
	struct bcm_radio *r;
	int ret;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	mutex_init(&r->lock);
	r->khz = 100000;

	strlcpy(r->v4l2.name, "radio-bcm-hci", sizeof(r->v4l2.name));
	ret = v4l2_device_register(NULL, &r->v4l2);
	if (ret)
		goto err_free;

	v4l2_ctrl_handler_init(&r->ctrls, 3);
	v4l2_ctrl_new_std(&r->ctrls, &bcm_radio_ctrl_ops, V4L2_CID_AUDIO_MUTE,
			  0, 1, 1, 0);
	v4l2_ctrl_new_std(&r->ctrls, &bcm_radio_ctrl_ops,
			  V4L2_CID_AUDIO_VOLUME, 0, 256, 1, 256);
	v4l2_ctrl_new_std_menu(&r->ctrls, &bcm_radio_ctrl_ops,
			       V4L2_CID_TUNE_DEEMPHASIS,
			       V4L2_DEEMPHASIS_75_uS,
			       BIT(V4L2_DEEMPHASIS_DISABLED),
			       V4L2_DEEMPHASIS_50_uS);
	ret = r->ctrls.error;
	if (!ret)
		ret = v4l2_ctrl_handler_setup(&r->ctrls);
	if (ret)
		goto err_ctrls;

	strlcpy(r->vdev.name, "Broadcom Bluetooth FM", sizeof(r->vdev.name));
	r->vdev.v4l2_dev = &r->v4l2;
	r->vdev.ctrl_handler = &r->ctrls;
	r->vdev.fops = &bcm_radio_fops;
	r->vdev.ioctl_ops = &bcm_radio_ioctl_ops;
	r->vdev.lock = &r->lock;
	r->vdev.release = video_device_release_empty;
	video_set_drvdata(&r->vdev, r);
	ret = video_register_device(&r->vdev, VFL_TYPE_RADIO, -1);
	if (ret)
		goto err_ctrls;
	radio = r;
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&r->ctrls);
	v4l2_device_unregister(&r->v4l2);
err_free:
	kfree(r);
	return ret;
}

static void __exit bcm_radio_exit(void)
{
	video_unregister_device(&radio->vdev);
	v4l2_ctrl_handler_free(&radio->ctrls);
	v4l2_device_unregister(&radio->v4l2);
	kfree(radio);
}

module_init(bcm_radio_init);
module_exit(bcm_radio_exit);

MODULE_DESCRIPTION("FM receiver in Broadcom Bluetooth chips");
MODULE_LICENSE("GPL v2");
