// SPDX-License-Identifier: GPL-2.0
/*
 * HID driver for the Lenovo Tab P11 (TB-J606) keyboard cover
 *
 * The cover connects through pogo pins to two MCUs in the tablet, which
 * are exposed as HID over I2C devices: the keyboard (17EF:6103) and an
 * ELAN touchpad (04F3:3164). Both devices exist whether or not the cover
 * is attached; the keyboard MCU reports the cover state in a vendor
 * report.
 *
 * This driver binds to the keyboard and:
 *  - creates or removes the keyboard input devices, and binds or unbinds
 *    the touchpad, as the cover is attached or detached;
 *  - reports SW_TABLET_MODE while the keyboard is detached, or folded
 *    against the screen or the back of the tablet;
 *  - reports KEY_F23 and KEY_F22 (touchpad off and on) when the MCU
 *    suspends or resumes the touchpad: it does so by itself on Ctrl+Shift+T,
 *    and the T key never reaches the host;
 *  - resets the keyboard MCU when the cover is idle, before it falls asleep
 *    and the touchpad with it;
 *  - maps the Lenovo specific consumer usages to standard key codes.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/hid.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

#include "hid-ids.h"

#define HID_UP_LENOVO_POGO		0xffa00000

#define POGO_STATUS_REPORT_ID		0x06
#define POGO_STATUS_REPORT_SIZE		7	/* report ID + 6 bytes */

/* Status byte (data[1]) of the status report */
#define POGO_STATUS_KB_CONNECT		BIT(0)
#define POGO_STATUS_CRADLE		GENMASK(3, 1)
#define POGO_STATUS_KB_STATE		GENMASK(5, 4)
#define POGO_STATUS_TP_SUSPEND		BIT(6)
#define POGO_STATUS_KB_HALL		BIT(7)	/* keyboard folded */

struct lenovo_pogo {
	struct hid_device *hdev;
	struct input_dev *switch_input;
	struct delayed_work status_work;
	u8 status;
	bool status_valid;
	bool kbd_present;
	bool kbd_known;			/* kbd_present is valid */
	bool tp_suspended;
	struct mutex tp_lock;		/* protects the fields below */
	struct device *touchpad;	/* I2C device, while unbound */
	struct delayed_work tp_work;
	unsigned int tp_tries;
	int tp_irq;			/* watched while the state is unknown */
	struct input_handler tp_handler;
	struct delayed_work idle_work;
	unsigned long last_input;	/* jiffies */
	bool removing;
};

#define POGO_STATUS_TIMEOUT	msecs_to_jiffies(1000)

#define POGO_TP_TRIES		30
#define POGO_TP_RETRY_DELAY	msecs_to_jiffies(1000)

/* The MCU falls asleep after about 10 minutes */
#define POGO_IDLE_TIMEOUT	secs_to_jiffies(9 * 60)

/*
 * Input from a cover the MCU never reported, while the state is unknown
 * after boot: the cover was attached at boot
 */
static void lenovo_pogo_attached_at_boot(struct lenovo_pogo *pogo,
					 const char *what)
{
	if (pogo->status_valid ||
	    (READ_ONCE(pogo->status) & POGO_STATUS_KB_CONNECT))
		return;

	hid_info(pogo->hdev, "%s input: cover attached at boot\n", what);
	WRITE_ONCE(pogo->status, POGO_STATUS_KB_CONNECT);
	if (!READ_ONCE(pogo->removing))
		schedule_delayed_work(&pogo->status_work, 0);
}

/* Touchpad handling */

static int lenovo_pogo_match_touchpad(struct device *dev, const void *data)
{
	struct hid_device *hdev = to_hid_device(dev);

	return hdev->bus == BUS_I2C &&
	       hdev->vendor == USB_VENDOR_ID_ELAN &&
	       hdev->product == I2C_DEVICE_ID_LENOVO_TB_J606_TOUCHPAD;
}

static struct device *lenovo_pogo_find_touchpad(void)
{
	return bus_find_device(&hid_bus_type, NULL, NULL,
			       lenovo_pogo_match_touchpad);
}

/*
 * The touchpad loses power when the cover is detached: unbind the I2C
 * device rather than the HID one, so that i2c-hid powers it on, resets
 * it and reads its descriptor again when the cover is attached.
 */
/* Whether the HID device of the touchpad is there and has its driver */
static bool lenovo_pogo_touchpad_works(void)
{
	struct device *dev = lenovo_pogo_find_touchpad();
	bool ret;

	if (!dev)
		return false;

	ret = device_is_bound(dev);
	put_device(dev);
	return ret;
}

/*
 * Bind the touchpad, with tp_lock held.
 *
 * The bridge MCU of the touchpad answers the requests for its HID and report
 * descriptors with the bytes of an input report over part of them, as long
 * as the touchpad is touched: with a hand on it, as when the cover is being
 * attached, i2c-hid fails to probe ("unexpected HID descriptor bcdVersion")
 * or the report descriptor does not parse and the HID device gets no
 * driver. Keep the device and try again, or the touchpad would stay dead,
 * and so through the next detach and attach, until a reboot.
 */
static void lenovo_pogo_bind_touchpad(struct lenovo_pogo *pogo)
{
	bool works;

	if (!pogo->touchpad)
		return;

	works = device_attach(pogo->touchpad) == 1 &&
		lenovo_pogo_touchpad_works();
	if (works || !pogo->tp_tries) {
		if (!works)
			hid_warn(pogo->hdev, "failed to bind the touchpad\n");
		put_device(pogo->touchpad);
		pogo->touchpad = NULL;
		return;
	}

	device_release_driver(pogo->touchpad);
	pogo->tp_tries--;
	if (!READ_ONCE(pogo->removing))
		schedule_delayed_work(&pogo->tp_work, POGO_TP_RETRY_DELAY);
}

static void lenovo_pogo_tp_work(struct work_struct *work)
{
	struct lenovo_pogo *pogo = container_of(to_delayed_work(work),
						struct lenovo_pogo, tp_work);

	mutex_lock(&pogo->tp_lock);
	lenovo_pogo_bind_touchpad(pogo);
	mutex_unlock(&pogo->tp_lock);
}

/*
 * A touch raises the interrupt of the touchpad bridge even while the
 * touchpad is unbound, but only with the cover attached. Nobody reads the
 * report, so the level interrupt stays asserted: keep it disabled until
 * the status work frees it, before the touchpad is bound again.
 */
static irqreturn_t lenovo_pogo_tp_irq(int irq, void *data)
{
	struct lenovo_pogo *pogo = data;

	disable_irq_nosync(irq);
	lenovo_pogo_attached_at_boot(pogo, "touchpad");

	return IRQ_HANDLED;
}

/* With tp_lock held and the touchpad unbound */
static void lenovo_pogo_watch_touchpad(struct lenovo_pogo *pogo)
{
	int irq, ret;

	if (pogo->tp_irq)
		return;

	/* The I2C core clears client->irq when the driver goes away */
	irq = fwnode_irq_get(dev_fwnode(pogo->touchpad), 0);
	if (irq <= 0) {
		hid_warn(pogo->hdev, "no touchpad interrupt: %d\n", irq);
		return;
	}

	ret = request_threaded_irq(irq, NULL, lenovo_pogo_tp_irq,
				   IRQF_ONESHOT, "lenovo-pogo-touchpad", pogo);
	if (ret) {
		hid_warn(pogo->hdev, "cannot watch the touchpad: %d\n", ret);
		return;
	}
	pogo->tp_irq = irq;
}

/* Not from the interrupt thread, which free_irq() waits for */
static void lenovo_pogo_unwatch_touchpad(struct lenovo_pogo *pogo)
{
	mutex_lock(&pogo->tp_lock);
	if (pogo->tp_irq) {
		free_irq(pogo->tp_irq, pogo);
		pogo->tp_irq = 0;
	}
	mutex_unlock(&pogo->tp_lock);
}

static void lenovo_pogo_set_touchpad(struct lenovo_pogo *pogo, bool present)
{
	struct device *dev;

	if (!present)
		cancel_delayed_work_sync(&pogo->tp_work);

	mutex_lock(&pogo->tp_lock);
	if (present) {
		pogo->tp_tries = POGO_TP_TRIES;
		lenovo_pogo_bind_touchpad(pogo);
	} else if (!pogo->touchpad) {
		/* Still ours when it never got bound since the last detach */
		dev = lenovo_pogo_find_touchpad();
		if (dev) {
			pogo->touchpad = get_device(dev->parent);
			put_device(dev);
			device_release_driver(pogo->touchpad);
		}
	}
	if (!present && !pogo->status_valid && pogo->touchpad)
		lenovo_pogo_watch_touchpad(pogo);
	mutex_unlock(&pogo->tp_lock);
}

/* Idle handling */

/* HID over I2C RESET command, to the command register of the MCU */
static int lenovo_pogo_reset(struct lenovo_pogo *pogo)
{
	static const u8 cmd[] = { 0x05, 0x00, 0x00, 0x01 };
	struct i2c_client *client = i2c_verify_client(pogo->hdev->dev.parent);
	int ret;

	if (!client)
		return -ENODEV;

	/*
	 * i2c-hid reads the acknowledgement, which carries the status, and
	 * delivers it as a status report
	 */
	ret = i2c_master_send(client, cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	return ret == sizeof(cmd) ? 0 : -EIO;
}

/*
 * With no input from the keyboard or the touchpad for about 10 minutes, the
 * MCU falls asleep: from then on only a key or a click wakes it up, while
 * touches raise no interrupt. Neither SET_POWER nor a reset of the touchpad
 * help, only a reset of the keyboard MCU does: reset it before that happens.
 *
 * The workqueue is freezable: during a system suspend the MCU may sleep, as
 * i2c-hid resets it on resume.
 */
static void lenovo_pogo_idle_work(struct work_struct *work)
{
	struct lenovo_pogo *pogo = container_of(to_delayed_work(work),
						struct lenovo_pogo, idle_work);
	unsigned long now = jiffies, next;
	int ret;

	/* The status work schedules it again when the cover is attached */
	if (READ_ONCE(pogo->removing) || !READ_ONCE(pogo->kbd_present))
		return;

	next = READ_ONCE(pogo->last_input) + POGO_IDLE_TIMEOUT;
	if (time_before(now, next)) {
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &pogo->idle_work, next - now);
		return;
	}

	/* The reset could enable a touchpad that the user disabled */
	if (!(READ_ONCE(pogo->status) & POGO_STATUS_TP_SUSPEND)) {
		ret = lenovo_pogo_reset(pogo);
		hid_dbg(pogo->hdev, "idle, reset the MCU: %d\n", ret);
	}

	queue_delayed_work(system_freezable_power_efficient_wq,
			   &pogo->idle_work, POGO_IDLE_TIMEOUT);
}

/* An input handler on the touchpad, that only notes that it is being used */
static void lenovo_pogo_tp_event(struct input_handle *handle,
				 unsigned int type, unsigned int code,
				 int value)
{
	struct lenovo_pogo *pogo = handle->handler->private;

	WRITE_ONCE(pogo->last_input, jiffies);
}

static int lenovo_pogo_tp_connect(struct input_handler *handler,
				  struct input_dev *dev,
				  const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc_obj(*handle);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "lenovo-pogo";

	ret = input_register_handle(handle);
	if (ret)
		goto err_free;

	ret = input_open_device(handle);
	if (ret)
		goto err_unregister;

	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void lenovo_pogo_tp_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id lenovo_pogo_tp_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_BUS |
			 INPUT_DEVICE_ID_MATCH_VENDOR |
			 INPUT_DEVICE_ID_MATCH_PRODUCT,
		.bustype = BUS_I2C,
		.vendor = USB_VENDOR_ID_ELAN,
		.product = I2C_DEVICE_ID_LENOVO_TB_J606_TOUCHPAD,
	},
	{ }
};

static int lenovo_pogo_tp_handler_init(struct lenovo_pogo *pogo)
{
	struct input_handler *handler = &pogo->tp_handler;

	handler->private = pogo;
	handler->event = lenovo_pogo_tp_event;
	handler->connect = lenovo_pogo_tp_connect;
	handler->disconnect = lenovo_pogo_tp_disconnect;
	handler->name = "lenovo-pogo";
	handler->id_table = lenovo_pogo_tp_ids;

	return input_register_handler(handler);
}

/* Keyboard handling */

static void lenovo_pogo_set_keyboard(struct lenovo_pogo *pogo, bool present)
{
	struct hid_device *hdev = pogo->hdev;

	if (present) {
		if (!hidinput_connect(hdev, 0))
			hdev->claimed |= HID_CLAIMED_INPUT;
	} else if (hdev->claimed & HID_CLAIMED_INPUT) {
		/*
		 * Clear the flag first: the fields still point to the
		 * hid_inputs that hidinput_disconnect() frees.
		 */
		hdev->claimed &= ~HID_CLAIMED_INPUT;
		hidinput_disconnect(hdev);
	}
}

/*
 * The MCU suspends the touchpad by itself on Ctrl+Shift+T, and resumes it
 * on the next one: the touchpad then stops raising interrupts, and looks
 * broken. Tell user space with a key press, as a laptop touchpad toggle
 * key would, so that it can show the state.
 *
 * The state is only meaningful while the cover is attached; it is kept
 * while detached, and reported again on attach if it changed meanwhile.
 * The MCU does not report the state at probe: assume the touchpad works.
 */
static void lenovo_pogo_report_tp_suspend(struct lenovo_pogo *pogo, u8 status)
{
	bool suspended = status & POGO_STATUS_TP_SUSPEND;
	unsigned int code;

	if (!(status & POGO_STATUS_KB_CONNECT) ||
	    suspended == pogo->tp_suspended)
		return;

	hid_info(pogo->hdev, "touchpad %s by the keyboard cover\n",
		 suspended ? "disabled" : "enabled");

	/*
	 * Not KEY_TOUCHPAD_OFF and KEY_TOUCHPAD_ON: above 255, XKB never
	 * sees them. The keyboard database maps F23 and F22 to
	 * XF86TouchpadOff and XF86TouchpadOn, as for laptop hotkeys.
	 */
	code = suspended ? KEY_F23 : KEY_F22;
	input_report_key(pogo->switch_input, code, 1);
	input_sync(pogo->switch_input);
	input_report_key(pogo->switch_input, code, 0);
	input_sync(pogo->switch_input);

	pogo->tp_suspended = suspended;
}

static void lenovo_pogo_status_work(struct work_struct *work)
{
	struct lenovo_pogo *pogo = container_of(to_delayed_work(work),
						struct lenovo_pogo,
						status_work);
	struct hid_device *hdev = pogo->hdev;
	bool present;
	u8 status;

	if (READ_ONCE(pogo->removing))
		return;

	status = READ_ONCE(pogo->status);
	present = status & POGO_STATUS_KB_CONNECT;

	input_report_switch(pogo->switch_input, SW_TABLET_MODE,
			    !present || (status & POGO_STATUS_KB_HALL));
	input_sync(pogo->switch_input);

	lenovo_pogo_report_tp_suspend(pogo, status);

	/* The state is known: no need to watch the touchpad any more */
	if (present || pogo->status_valid)
		lenovo_pogo_unwatch_touchpad(pogo);

	if (pogo->kbd_known && present == pogo->kbd_present)
		return;

	/*
	 * Keep input reports out while the input devices change. The HID
	 * core holds this lock while removing the driver, which waits for
	 * this work: do not block on it.
	 */
	if (down_trylock(&hdev->driver_input_lock)) {
		schedule_delayed_work(&pogo->status_work,
				      msecs_to_jiffies(10));
		return;
	}

	hid_info(hdev, "keyboard cover %s\n", present ? "attached" : "detached");
	lenovo_pogo_set_keyboard(pogo, present);
	up(&hdev->driver_input_lock);

	lenovo_pogo_set_touchpad(pogo, present);
	WRITE_ONCE(pogo->kbd_present, present);
	pogo->kbd_known = true;

	if (present && !READ_ONCE(pogo->removing)) {
		WRITE_ONCE(pogo->last_input, jiffies);
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &pogo->idle_work, POGO_IDLE_TIMEOUT);
	}
}

static void lenovo_pogo_parse_status(struct lenovo_pogo *pogo, const u8 *data)
{
	u8 status = data[1];

	if (!pogo->status_valid)
		hid_info(pogo->hdev, "MCU fw %02x, keyboard fw %02x, touchpad fw %02x\n",
			 data[2], data[3], data[4]);

	if (!pogo->status_valid || status != pogo->status)
		hid_dbg(pogo->hdev,
			"status %02x: connect %d cradle %lu state %lu tp_suspend %d hall %d\n",
			status, !!(status & POGO_STATUS_KB_CONNECT),
			FIELD_GET(POGO_STATUS_CRADLE, status),
			FIELD_GET(POGO_STATUS_KB_STATE, status),
			!!(status & POGO_STATUS_TP_SUSPEND),
			!!(status & POGO_STATUS_KB_HALL));

	WRITE_ONCE(pogo->status, status);
	pogo->status_valid = true;

	if (!READ_ONCE(pogo->removing))
		mod_delayed_work(system_percpu_wq, &pogo->status_work, 0);
}

static int lenovo_pogo_raw_event(struct hid_device *hdev,
				 struct hid_report *report, u8 *data, int size)
{
	struct lenovo_pogo *pogo = hid_get_drvdata(hdev);

	WRITE_ONCE(pogo->last_input, jiffies);

	if (report->id == POGO_STATUS_REPORT_ID) {
		if (size >= POGO_STATUS_REPORT_SIZE)
			lenovo_pogo_parse_status(pogo, data);
	} else {
		/*
		 * The report itself is lost, as there is no input device
		 * yet
		 */
		lenovo_pogo_attached_at_boot(pogo, "keyboard");
	}

	return 0;
}

static int lenovo_pogo_input_mapping(struct hid_device *hdev,
				     struct hid_input *hi,
				     struct hid_field *field,
				     struct hid_usage *usage,
				     unsigned long **bit, int *max)
{
	unsigned int code;

	/* The status report is not an input */
	if ((usage->hid & HID_USAGE_PAGE) == HID_UP_LENOVO_POGO)
		return -1;

	if ((usage->hid & HID_USAGE_PAGE) != HID_UP_CONSUMER)
		return 0;

	switch (usage->hid & HID_USAGE) {
	case 0x38d:
		code = KEY_FULL_SCREEN;
		break;
	case 0x38e:
		code = KEY_SCREENLOCK;
		break;
	case 0x38f:
		/* Alarm key: there is no standard key code for it */
		code = KEY_PROG1;
		break;
	case 0x390:
		code = KEY_LANGUAGE;
		break;
	default:
		return 0;
	}

	hid_map_usage_clear(hi, usage, bit, max, EV_KEY, code);
	return 1;
}

/* Probe and removal */

static int lenovo_pogo_switch_init(struct lenovo_pogo *pogo)
{
	struct hid_device *hdev = pogo->hdev;
	struct input_dev *input;

	/* Kept while the keyboard input devices come and go */
	input = devm_input_allocate_device(&hdev->dev);
	if (!input)
		return -ENOMEM;

	input->name = "Lenovo TB-J606 keyboard cover switch";
	input->phys = devm_kasprintf(&hdev->dev, GFP_KERNEL, "%s/switch",
				     hdev->phys);
	input->id.bustype = hdev->bus;
	input->id.vendor = hdev->vendor;
	input->id.product = hdev->product;
	input->id.version = hdev->version;
	input_set_capability(input, EV_SW, SW_TABLET_MODE);
	input_set_capability(input, EV_KEY, KEY_F22);
	input_set_capability(input, EV_KEY, KEY_F23);

	pogo->switch_input = input;

	return input_register_device(input);
}

static int lenovo_pogo_probe(struct hid_device *hdev,
			     const struct hid_device_id *id)
{
	struct lenovo_pogo *pogo;
	int ret;

	pogo = devm_kzalloc(&hdev->dev, sizeof(*pogo), GFP_KERNEL);
	if (!pogo)
		return -ENOMEM;

	pogo->hdev = hdev;
	INIT_DELAYED_WORK(&pogo->status_work, lenovo_pogo_status_work);
	INIT_DELAYED_WORK(&pogo->tp_work, lenovo_pogo_tp_work);
	INIT_DELAYED_WORK(&pogo->idle_work, lenovo_pogo_idle_work);
	pogo->last_input = jiffies;
	mutex_init(&pogo->tp_lock);
	hid_set_drvdata(hdev, pogo);

	ret = lenovo_pogo_switch_init(pogo);
	if (ret)
		return ret;

	ret = hid_parse(hdev);
	if (ret)
		return ret;

	ret = hid_hw_start(hdev, HID_CONNECT_DEFAULT & ~HID_CONNECT_HIDINPUT);
	if (ret)
		return ret;

	/* Keep the device open to receive the status reports */
	ret = hid_hw_open(hdev);
	if (ret)
		goto err_stop;

	ret = lenovo_pogo_tp_handler_init(pogo);
	if (ret)
		goto err_close;

	/*
	 * The MCU only reports the cover state when it changes, and does not
	 * implement GET_REPORT, but a reset makes it tell. The touchpad is of
	 * no help: its MCU answers whether or not the cover is there. Without
	 * an answer, start as detached: the first report of the keyboard or a
	 * touch on the touchpad tells otherwise.
	 */
	hid_device_io_start(hdev);
	ret = lenovo_pogo_reset(pogo);
	if (ret)
		hid_warn(hdev, "failed to reset the MCU: %d\n", ret);
	if (!pogo->status_valid)
		schedule_delayed_work(&pogo->status_work,
				      POGO_STATUS_TIMEOUT);

	return 0;

err_close:
	/* A report may have scheduled it */
	WRITE_ONCE(pogo->removing, true);
	cancel_delayed_work_sync(&pogo->status_work);
	hid_hw_close(hdev);
err_stop:
	hid_hw_stop(hdev);
	return ret;
}

static void lenovo_pogo_remove(struct hid_device *hdev)
{
	struct lenovo_pogo *pogo = hid_get_drvdata(hdev);

	WRITE_ONCE(pogo->removing, true);
	cancel_delayed_work_sync(&pogo->status_work);
	cancel_delayed_work_sync(&pogo->idle_work);
	cancel_delayed_work_sync(&pogo->tp_work);
	lenovo_pogo_unwatch_touchpad(pogo);
	input_unregister_handler(&pogo->tp_handler);

	/* Give the touchpad back to its driver, in one last try */
	mutex_lock(&pogo->tp_lock);
	pogo->tp_tries = 0;
	lenovo_pogo_bind_touchpad(pogo);
	mutex_unlock(&pogo->tp_lock);

	hid_hw_close(hdev);
	hid_hw_stop(hdev);
}

static const struct hid_device_id lenovo_pogo_devices[] = {
	{ HID_I2C_DEVICE(USB_VENDOR_ID_LENOVO,
			 I2C_DEVICE_ID_LENOVO_TB_J606_KEYBOARD) },
	{ }
};
MODULE_DEVICE_TABLE(hid, lenovo_pogo_devices);

static struct hid_driver lenovo_pogo_driver = {
	.name = "lenovo-pogo",
	.id_table = lenovo_pogo_devices,
	.probe = lenovo_pogo_probe,
	.remove = lenovo_pogo_remove,
	.raw_event = lenovo_pogo_raw_event,
	.input_mapping = lenovo_pogo_input_mapping,
};
module_hid_driver(lenovo_pogo_driver);

MODULE_DESCRIPTION("Lenovo Tab P11 keyboard cover driver");
MODULE_LICENSE("GPL");
