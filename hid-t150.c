// SPDX-License-Identifier: GPL-2.0
/*
 * Thrustmaster T150 / TMX force feedback wheel driver
 *
 * Rewrite of https://github.com/scarburato/t150_driver
 * Copyright (C) Dario Pagani and contributors
 *
 * The wheel's input reports are ordinary HID, so hid-input handles them.
 * This driver adds force feedback, settings and the open/close handshake.
 *
 * Force feedback callbacks run in atomic context. They only record the latest
 * state under ff_lock; a worker sends it. A game updating faster than the bus
 * therefore coalesces updates instead of growing a queue.
 */
#include <linux/bitops.h>
#include <linux/fixp-arith.h>
#include <linux/hid.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include "t150-proto.h"

#define T150_VENDOR_ID		0x044f
#define T150_PRODUCT_ID		0xb677
#define TMX_PRODUCT_ID		0xb67f
#define T150_MIN_RANGE		270

static uint invert_axes;
module_param(invert_axes, uint, 0644);
MODULE_PARM_DESC(invert_axes,
		 "T150 pedals to invert, sum of: 1 = ABS_Y, 2 = ABS_RZ, 4 = ABS_THROTTLE (default: 0)");

enum {
	SLOT_FIRST,
	SLOT_UPDATE,
	SLOT_COMMIT,
	SLOT_STOP,	/* goes out before an upload */
	SLOT_PLAY,	/* goes out after it */
};

struct t150_slot {
	unsigned long dirty;
	bool uploaded;
	int times;
	u8 first[T150_FIRST_LEN];
	u8 update[T150_UPDATE_LEN];
	u8 commit[T150_COMMIT_LEN];
};

struct t150 {
	struct hid_device *hdev;
	struct input_dev *input;
	u16 max_range;
	u8 firmware_version;

	/* serialises packets and protects the settings below */
	struct mutex io_lock;
	u16 gain;
	u16 range;
	u16 autocenter;
	bool autocenter_enabled;

	/* protects everything below */
	spinlock_t ff_lock;
	struct t150_slot slot[T150_MAX_EFFECTS];
	u16 pending_gain;
	u16 pending_autocenter;
	bool gain_dirty;
	bool autocenter_dirty;
	bool stopping;
	struct work_struct work;
};

/* ---- transport ---------------------------------------------------------- */

static int t150_send(struct t150 *t150, const u8 *data, size_t len)
{
	int tries, ret;
	u8 *buf;

	lockdep_assert_held(&t150->io_lock);

	buf = kmemdup(data, len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	/* a lost stop would leave the motor running, so try a few times */
	for (tries = 0; tries < 3; tries++) {
		ret = hid_hw_output_report(t150->hdev, buf, len);
		if (ret == len || ret == -ENODEV || ret == -ESHUTDOWN)
			break;
	}
	kfree(buf);

	if (ret == len)
		return 0;
	if (ret >= 0)
		ret = -EIO;
	if (ret != -ENODEV && ret != -ESHUTDOWN)
		dev_err_ratelimited(&t150->hdev->dev, "sending 0x%02x failed: %d\n",
				    data[0], ret);
	return ret;
}

static int t150_send_mode(struct t150 *t150, u8 mode)
{
	u8 p[T150_MODE_LEN];

	t150_encode_mode(p, mode);
	return t150_send(t150, p, sizeof(p));
}

/* ---- settings (all called with io_lock held) ---------------------------- */

static int t150_write_setting(struct t150 *t150, u8 setting, u16 value)
{
	u8 p[T150_SETTING_LEN];

	t150_encode_setting(p, setting, value);
	return t150_send(t150, p, sizeof(p));
}

static int t150_set_gain(struct t150 *t150, u16 gain)
{
	u8 p[T150_GAIN_LEN];
	int ret;

	t150_encode_gain(p, gain);
	ret = t150_send(t150, p, sizeof(p));
	if (!ret)
		t150->gain = gain;
	return ret;
}

static int t150_set_autocenter(struct t150 *t150, u16 force)
{
	int ret;

	ret = t150_write_setting(t150, T150_SET_AUTOCENTER,
				 DIV_ROUND_CLOSEST((u32)force * 100, 0xffff));
	if (!ret)
		t150->autocenter = force;
	return ret;
}

static int t150_set_autocenter_enabled(struct t150 *t150, bool enable)
{
	int ret;

	ret = t150_write_setting(t150, T150_SET_USE_AUTOCENTER, enable);
	if (!ret)
		t150->autocenter_enabled = enable;
	return ret;
}

static int t150_set_range(struct t150 *t150, unsigned int degrees)
{
	int ret;

	degrees = clamp_t(unsigned int, degrees, T150_MIN_RANGE,
			  t150->max_range);
	ret = t150_write_setting(t150, T150_SET_RANGE,
				 DIV_ROUND_CLOSEST(degrees * 0xffff,
						   t150->max_range));
	if (!ret)
		t150->range = degrees;
	return ret;
}

static void t150_apply_settings(struct t150 *t150)
{
	mutex_lock(&t150->io_lock);
	t150_set_gain(t150, t150->gain);
	t150_set_autocenter_enabled(t150, t150->autocenter_enabled);
	t150_set_autocenter(t150, t150->autocenter);
	t150_set_range(t150, t150->range);
	mutex_unlock(&t150->io_lock);
}

/* ---- force feedback ----------------------------------------------------- */

static void t150_schedule(struct t150 *t150)
{
	lockdep_assert_held(&t150->ff_lock);

	if (!t150->stopping)
		queue_work(system_highpri_wq, &t150->work);
}

static int t150_send_play(struct t150 *t150, int id, int times)
{
	u8 p[T150_PLAY_LEN];

	t150_encode_play(p, id, times);
	return t150_send(t150, p, sizeof(p));
}

static void t150_send_slot(struct t150 *t150, int id)
{
	struct t150_slot *slot = &t150->slot[id];
	struct t150_slot copy;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&t150->ff_lock, flags);
	copy = *slot;
	slot->dirty = 0;
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	if (!copy.dirty)
		return;

	mutex_lock(&t150->io_lock);
	if (test_bit(SLOT_STOP, &copy.dirty))
		ret = t150_send_play(t150, id, 0);
	if (!ret && test_bit(SLOT_FIRST, &copy.dirty))
		ret = t150_send(t150, copy.first, sizeof(copy.first));
	if (!ret && test_bit(SLOT_UPDATE, &copy.dirty))
		ret = t150_send(t150, copy.update, sizeof(copy.update));
	if (!ret && test_bit(SLOT_COMMIT, &copy.dirty))
		ret = t150_send(t150, copy.commit, sizeof(copy.commit));
	if (!ret && test_bit(SLOT_PLAY, &copy.dirty))
		ret = t150_send_play(t150, id, copy.times);
	mutex_unlock(&t150->io_lock);

	if (!ret)
		return;

	/*
	 * Keep what was not delivered; it goes out with the next event. Never
	 * revive an upload that was erased or a play that was since stopped.
	 */
	spin_lock_irqsave(&t150->ff_lock, flags);
	if (!slot->uploaded)
		copy.dirty &= BIT(SLOT_STOP);
	if (!slot->times)
		__clear_bit(SLOT_PLAY, &copy.dirty);
	slot->dirty |= copy.dirty;
	spin_unlock_irqrestore(&t150->ff_lock, flags);
}

static void t150_work(struct work_struct *work)
{
	struct t150 *t150 = container_of(work, struct t150, work);
	u16 gain, autocenter;
	bool set_gain, set_autocenter;
	unsigned long flags;
	int id;

	spin_lock_irqsave(&t150->ff_lock, flags);
	gain = t150->pending_gain;
	set_gain = t150->gain_dirty;
	autocenter = t150->pending_autocenter;
	set_autocenter = t150->autocenter_dirty;
	t150->gain_dirty = false;
	t150->autocenter_dirty = false;
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	mutex_lock(&t150->io_lock);
	if (set_gain)
		t150_set_gain(t150, gain);
	if (set_autocenter) {
		t150_set_autocenter(t150, autocenter);
		t150_set_autocenter_enabled(t150, autocenter != 0);
	}
	mutex_unlock(&t150->io_lock);

	for (id = 0; id < T150_MAX_EFFECTS; id++)
		t150_send_slot(t150, id);
}

static struct t150 *t150_from_input(struct input_dev *dev)
{
	/* hid-input owns the input drvdata and stores the hid_device there */
	return hid_get_drvdata(input_get_drvdata(dev));
}

static int t150_ff_upload(struct input_dev *dev, struct ff_effect *effect,
			  struct ff_effect *old)
{
	struct t150 *t150 = t150_from_input(dev);
	struct t150_slot *slot = &t150->slot[effect->id];
	u8 first[T150_FIRST_LEN];
	u8 update[T150_UPDATE_LEN];
	u8 commit[T150_COMMIT_LEN];
	unsigned long flags;
	bool all;

	t150_encode_first(first, effect);
	t150_encode_update(update, effect);
	t150_encode_commit(commit, effect);

	spin_lock_irqsave(&t150->ff_lock, flags);
	all = !slot->uploaded;
	if (all || memcmp(slot->first, first, sizeof(first))) {
		memcpy(slot->first, first, sizeof(first));
		__set_bit(SLOT_FIRST, &slot->dirty);
	}
	if (all || memcmp(slot->update, update, sizeof(update))) {
		memcpy(slot->update, update, sizeof(update));
		__set_bit(SLOT_UPDATE, &slot->dirty);
	}
	if (all || memcmp(slot->commit, commit, sizeof(commit))) {
		memcpy(slot->commit, commit, sizeof(commit));
		__set_bit(SLOT_COMMIT, &slot->dirty);
	}
	slot->uploaded = true;
	t150_schedule(t150);
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	return 0;
}

static int t150_ff_erase(struct input_dev *dev, int effect_id)
{
	struct t150 *t150 = t150_from_input(dev);
	struct t150_slot *slot = &t150->slot[effect_id];
	unsigned long flags;

	/*
	 * The wheel has no erase packet. The input core has already asked for
	 * a stop; keep that pending and drop any upload not yet sent.
	 */
	spin_lock_irqsave(&t150->ff_lock, flags);
	slot->dirty &= BIT(SLOT_STOP);
	slot->uploaded = false;
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	return 0;
}

static int t150_ff_play(struct input_dev *dev, int effect_id, int times)
{
	struct t150 *t150 = t150_from_input(dev);
	struct t150_slot *slot = &t150->slot[effect_id];
	unsigned long flags;

	spin_lock_irqsave(&t150->ff_lock, flags);
	slot->times = max(times, 0);
	if (slot->times) {
		__set_bit(SLOT_PLAY, &slot->dirty);
	} else {
		__clear_bit(SLOT_PLAY, &slot->dirty);
		__set_bit(SLOT_STOP, &slot->dirty);
	}
	t150_schedule(t150);
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	return 0;
}

static void t150_ff_set_gain(struct input_dev *dev, u16 gain)
{
	struct t150 *t150 = t150_from_input(dev);
	unsigned long flags;

	spin_lock_irqsave(&t150->ff_lock, flags);
	t150->pending_gain = gain;
	t150->gain_dirty = true;
	t150_schedule(t150);
	spin_unlock_irqrestore(&t150->ff_lock, flags);
}

static void t150_ff_set_autocenter(struct input_dev *dev, u16 magnitude)
{
	struct t150 *t150 = t150_from_input(dev);
	unsigned long flags;

	spin_lock_irqsave(&t150->ff_lock, flags);
	t150->pending_autocenter = magnitude;
	t150->autocenter_dirty = true;
	t150_schedule(t150);
	spin_unlock_irqrestore(&t150->ff_lock, flags);
}

/* ---- input device ------------------------------------------------------- */

static int t150_input_open(struct input_dev *dev)
{
	struct t150 *t150 = t150_from_input(dev);
	int ret;

	mutex_lock(&t150->io_lock);
	ret = t150_send_mode(t150, T150_MODE_OPEN);
	mutex_unlock(&t150->io_lock);
	if (ret)
		return ret;

	return hid_hw_open(t150->hdev);
}

static void t150_input_close(struct input_dev *dev)
{
	struct t150 *t150 = t150_from_input(dev);

	hid_hw_close(t150->hdev);

	mutex_lock(&t150->io_lock);
	t150_send_mode(t150, T150_MODE_PURGE);
	t150_send_mode(t150, T150_MODE_PURGE);
	t150_send_mode(t150, T150_MODE_CLOSE);
	mutex_unlock(&t150->io_lock);
}

/* Runs before the input device is registered, so nothing races with us */
static int t150_input_configured(struct hid_device *hdev,
				 struct hid_input *hidinput)
{
	static const u16 effects[] = {
		FF_CONSTANT, FF_PERIODIC, FF_SINE, FF_SAW_UP, FF_SAW_DOWN,
		FF_SPRING, FF_DAMPER, FF_GAIN, FF_AUTOCENTER,
	};
	struct t150 *t150 = hid_get_drvdata(hdev);
	struct input_dev *input = hidinput->input;
	struct ff_device *ff;
	int i, ret;

	if (t150->input)
		return 0;

	for (i = 0; i < ARRAY_SIZE(effects); i++)
		input_set_capability(input, EV_FF, effects[i]);

	ret = input_ff_create(input, T150_MAX_EFFECTS);
	if (ret)
		return ret;

	ff = input->ff;
	ff->upload = t150_ff_upload;
	ff->erase = t150_ff_erase;
	ff->playback = t150_ff_play;
	ff->set_gain = t150_ff_set_gain;
	ff->set_autocenter = t150_ff_set_autocenter;

	input->open = t150_input_open;
	input->close = t150_input_close;
	t150->input = input;

	return 0;
}

/* Runs before both hid-input and hidraw see the report */
static int t150_raw_event(struct hid_device *hdev, struct hid_report *report,
			  u8 *data, int size)
{
	if (hdev->product == T150_PRODUCT_ID)
		t150_invert_pedals(data, size, READ_ONCE(invert_axes));
	return 0;
}

/* ---- sysfs (same names and units as the original driver) ---------------- */

static struct t150 *t150_from_dev(struct device *dev)
{
	return hid_get_drvdata(to_hid_device(dev));
}

#define T150_SHOW(name, fmt, expr)						\
static ssize_t name##_show(struct device *dev,				\
			   struct device_attribute *attr, char *buf)	\
{									\
	struct t150 *t150 = t150_from_dev(dev);				\
	ssize_t len;							\
									\
	mutex_lock(&t150->io_lock);					\
	len = sysfs_emit(buf, fmt, expr);				\
	mutex_unlock(&t150->io_lock);					\
	return len;							\
}

#define T150_STORE(name, type, parse, apply)				\
static ssize_t name##_store(struct device *dev,				\
			    struct device_attribute *attr,		\
			    const char *buf, size_t count)		\
{									\
	struct t150 *t150 = t150_from_dev(dev);				\
	type value;							\
	int ret;							\
									\
	ret = parse;							\
	if (ret)							\
		return ret;						\
									\
	mutex_lock(&t150->io_lock);					\
	ret = apply(t150, value);					\
	mutex_unlock(&t150->io_lock);					\
	return ret ? ret : count;					\
}

T150_SHOW(gain, "%u\n", t150->gain)
T150_STORE(gain, u16, kstrtou16(buf, 10, &value), t150_set_gain)
static DEVICE_ATTR_RW(gain);

T150_SHOW(range, "%u\n", t150->range)
T150_STORE(range, u16, kstrtou16(buf, 10, &value), t150_set_range)
static DEVICE_ATTR_RW(range);

T150_SHOW(autocenter, "%u\n", t150->autocenter)
T150_STORE(autocenter, u16, kstrtou16(buf, 10, &value), t150_set_autocenter)
static DEVICE_ATTR_RW(autocenter);

T150_SHOW(enable_autocenter, "%c\n", t150->autocenter_enabled ? 'y' : 'n')
T150_STORE(enable_autocenter, bool, kstrtobool(buf, &value),
	   t150_set_autocenter_enabled)
static DEVICE_ATTR_RW(enable_autocenter);

T150_SHOW(firmware_version, "%u\n", t150->firmware_version)
static DEVICE_ATTR_RO(firmware_version);

static struct attribute *t150_attrs[] = {
	&dev_attr_gain.attr,
	&dev_attr_range.attr,
	&dev_attr_autocenter.attr,
	&dev_attr_enable_autocenter.attr,
	&dev_attr_firmware_version.attr,
	NULL
};

/* group writable, as before, so udev rules can hand them to a group */
static umode_t t150_attr_mode(struct kobject *kobj, struct attribute *attr,
			      int n)
{
	return attr == &dev_attr_firmware_version.attr ? 0444 : 0664;
}

static const struct attribute_group t150_group = {
	.attrs = t150_attrs,
	.is_visible = t150_attr_mode,
};
__ATTRIBUTE_GROUPS(t150);

/* ---- probe / remove ----------------------------------------------------- */

static void t150_read_firmware_version(struct t150 *t150)
{
	struct usb_interface *intf = to_usb_interface(t150->hdev->dev.parent);
	struct usb_device *udev = interface_to_usbdev(intf);
	u8 *buf;
	int ret;

	buf = kzalloc(8, GFP_KERNEL);
	if (!buf)
		return;

	ret = usb_control_msg(udev, usb_rcvctrlpipe(udev, 0), 86,
			      USB_DIR_IN | USB_TYPE_VENDOR |
			      USB_RECIP_INTERFACE,
			      0, 0, buf, 8, USB_CTRL_GET_TIMEOUT);
	if (ret >= 2)
		t150->firmware_version = buf[1];
	else
		hid_warn(t150->hdev, "cannot read firmware version: %d\n", ret);

	kfree(buf);
}

/* Stop the worker for good. Callbacks may still arrive and are ignored. */
static void t150_quiesce(struct t150 *t150)
{
	unsigned long flags;

	spin_lock_irqsave(&t150->ff_lock, flags);
	t150->stopping = true;
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	cancel_work_sync(&t150->work);
}

static int t150_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	struct t150 *t150;
	int ret;

	/* ids added through new_id carry no wheel range */
	if (!hid_is_usb(hdev) || !id->driver_data)
		return -ENODEV;

	t150 = devm_kzalloc(&hdev->dev, sizeof(*t150), GFP_KERNEL);
	if (!t150)
		return -ENOMEM;

	t150->hdev = hdev;
	t150->max_range = id->driver_data;
	t150->range = t150->max_range;
	t150->gain = 0xbffe;		/* 75%, 0x60 on the wire */
	t150->autocenter = 0x7fff;
	t150->autocenter_enabled = false;
	mutex_init(&t150->io_lock);
	spin_lock_init(&t150->ff_lock);
	INIT_WORK(&t150->work, t150_work);
	hid_set_drvdata(hdev, t150);

	ret = hid_parse(hdev);
	if (ret)
		return ret;

	ret = hid_hw_start(hdev, HID_CONNECT_DEFAULT & ~HID_CONNECT_FF);
	if (ret)
		return ret;

	/* registration can fail while hidraw still lets hid_hw_start pass */
	if (!(hdev->claimed & HID_CLAIMED_INPUT) || !t150->input) {
		hid_err(hdev, "no input device with force feedback\n");
		t150_quiesce(t150);
		hid_hw_stop(hdev);
		return -ENODEV;
	}

	t150_read_firmware_version(t150);
	t150_apply_settings(t150);
	hid_info(hdev, "wheel ready, firmware %u\n", t150->firmware_version);

	return 0;
}

static void t150_remove(struct hid_device *hdev)
{
	struct t150 *t150 = hid_get_drvdata(hdev);
	int id;

	t150_quiesce(t150);

	/* don't leave the motor running after rmmod */
	mutex_lock(&t150->io_lock);
	for (id = 0; id < T150_MAX_EFFECTS; id++) {
		if (!t150->slot[id].times &&
		    !test_bit(SLOT_STOP, &t150->slot[id].dirty))
			continue;
		if (t150_send_play(t150, id, 0))
			break;
	}
	mutex_unlock(&t150->io_lock);

	hid_hw_stop(hdev);
}

#ifdef CONFIG_PM
/* The wheel lost its state: restore settings, open mode and effects */
static int t150_reset_resume(struct hid_device *hdev)
{
	struct t150 *t150 = hid_get_drvdata(hdev);
	unsigned long flags;
	int id;

	t150_apply_settings(t150);

	mutex_lock(&t150->input->mutex);
	if (input_device_enabled(t150->input)) {
		mutex_lock(&t150->io_lock);
		t150_send_mode(t150, T150_MODE_OPEN);
		mutex_unlock(&t150->io_lock);
	}
	mutex_unlock(&t150->input->mutex);

	spin_lock_irqsave(&t150->ff_lock, flags);
	for (id = 0; id < T150_MAX_EFFECTS; id++) {
		struct t150_slot *slot = &t150->slot[id];

		if (!slot->uploaded)
			continue;
		__set_bit(SLOT_FIRST, &slot->dirty);
		__set_bit(SLOT_UPDATE, &slot->dirty);
		__set_bit(SLOT_COMMIT, &slot->dirty);
		/*
		 * Restart endless effects. Timed ones may have finished, and
		 * replaying those would be a jolt nobody asked for.
		 */
		if (slot->times && slot->commit[4] == 0xff &&
		    slot->commit[5] == 0xff)
			__set_bit(SLOT_PLAY, &slot->dirty);
	}
	t150_schedule(t150);
	spin_unlock_irqrestore(&t150->ff_lock, flags);

	return 0;
}
#endif

static const struct hid_device_id t150_devices[] = {
	{ HID_USB_DEVICE(T150_VENDOR_ID, T150_PRODUCT_ID), .driver_data = 1080 },
	{ HID_USB_DEVICE(T150_VENDOR_ID, TMX_PRODUCT_ID), .driver_data = 900 },
	{ }
};
MODULE_DEVICE_TABLE(hid, t150_devices);

static struct hid_driver t150_driver = {
	.name = "hid-t150",
	.id_table = t150_devices,
	.probe = t150_probe,
	.remove = t150_remove,
	.input_configured = t150_input_configured,
	.raw_event = t150_raw_event,
#ifdef CONFIG_PM
	.reset_resume = t150_reset_resume,
#endif
	.driver = {
		.dev_groups = t150_groups,
	},
};
module_hid_driver(t150_driver);

MODULE_AUTHOR("Dario Pagani");
MODULE_DESCRIPTION("Thrustmaster T150 and TMX force feedback wheel driver");
MODULE_LICENSE("GPL");
