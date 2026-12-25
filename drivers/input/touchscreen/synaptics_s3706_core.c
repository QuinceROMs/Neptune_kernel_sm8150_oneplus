// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics S3706 touchscreen of the OnePlus 7 and 7T
 *
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 */

#include <drm/oplus_display.h>
#include <drm/panel-samsung-oneplus.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include "synaptics_s3706.h"

#define S3706_FINGERS			10
#define S3706_POINT_SIZE		8
#define S3706_TOUCH_LATENCY_US		400

/* Offsets from the data bases */
#define S3706_F12_DATA_GESTURE		2
#define S3706_F12_DATA_ATTENTION	3
#define S3706_F51_DATA_FACE		0x05

#define S3706_IRQ_F12			BIT(2)
#define S3706_IRQ_F51			BIT(5)

#define S3706_HOLD_DOWN			0x0f
#define S3706_HOLD_UP			0x1f

/* Bits of the gesture mask and offsets of the key codes in Android */
enum s3706_gesture {
	S3706_DOUBLE_TAP = 1,
	S3706_V_UP,
	S3706_V_DOWN,
	S3706_V_LEFT,
	S3706_V_RIGHT,
	S3706_CIRCLE,
	S3706_DOUBLE_SWIPE,
	S3706_SWIPE_RIGHT,
	S3706_SWIPE_LEFT,
	S3706_SWIPE_DOWN,
	S3706_SWIPE_UP,
	S3706_M,
	S3706_W,
	S3706_SINGLE_TAP = 16,
	S3706_S = 18,
};

#define S3706_GESTURE_KEY		246

enum s3706_control {
	S3706_CONTROL_GESTURES,
	S3706_CONTROL_DOUBLE_TAP,
	S3706_CONTROL_HOLD,
	S3706_CONTROL_FACE,
	S3706_CONTROL_NOISE,
	S3706_CONTROL_DIRECTION,
	S3706_CONTROL_CHARGING,
	S3706_CONTROL_LIMIT,
	S3706_CONTROL_LIMIT_WHITELIST,
	S3706_CONTROL_COUNT
};

/*
 * Android writes the controls by a fixed path, and init asks for a firmware
 * update, possibly before the screen has probed. The lock also serializes
 * the page-selected register accesses.
 */
static DEFINE_MUTEX(s3706_lock);
static struct s3706 *s3706_active;
static struct proc_dir_entry *s3706_proc;
static bool s3706_update_pending;
static u32 s3706_settings[S3706_CONTROL_COUNT] = {
	[S3706_CONTROL_LIMIT] = 1,
};

static void s3706_report_face(struct s3706 *ts, unsigned int value)
{
	input_event(ts->proximity, EV_MSC, MSC_RAW, value);
	input_sync(ts->proximity);
}

static void s3706_apply_face(struct s3706 *ts)
{
	u32 mode = s3706_settings[S3706_CONTROL_FACE];

	if (mode)
		s3706_report_face(ts, 0);
	s3706_set_face(ts, mode == 1);
}

static void s3706_apply_settings(struct s3706 *ts)
{
	bool hold = s3706_settings[S3706_CONTROL_HOLD];

	if (ts->blanked) {
		s3706_set_gestures(ts, true);
		s3706_set_normal(ts);
		s3706_set_hold(ts, hold);
		return;
	}

	s3706_apply_face(ts);
	s3706_set_hold(ts, hold);
	s3706_set_gestures(ts, false);
	s3706_set_corners(ts, s3706_settings[S3706_CONTROL_DIRECTION]);
	s3706_set_noise(ts, s3706_settings[S3706_CONTROL_NOISE]);
	s3706_set_charging(ts, s3706_settings[S3706_CONTROL_CHARGING]);
	s3706_set_normal(ts);
}

static void s3706_release(struct s3706 *ts)
{
	int i;

	for (i = 0; i < S3706_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_report_key(ts->input, BTN_TOUCH, 0);
	input_sync(ts->input);
	ts->touches = 0;
	ts->face_touches = 0;
	ts->reports = 0;
}

static void s3706_report_hold(struct s3706 *ts, bool down)
{
	if (ts->held == down)
		return;

	ts->held = down;
	gf9508_report_touch(ts->fingerprint, down);
	oplus_display_notify_fp_state(ts->hold_x, ts->hold_y, down);
}

static void s3706_recover(struct s3706 *ts)
{
	s3706_reset(ts);
	s3706_release(ts);
	s3706_report_hold(ts, false);
	ts->tap_ns = 0;
	s3706_apply_settings(ts);
}

static void s3706_report_point(struct s3706 *ts, const u8 *point)
{
	struct input_dev *input = ts->input;
	int max_x = input_abs_get_max(input, ABS_MT_POSITION_X);
	int max_y = input_abs_get_max(input, ABS_MT_POSITION_Y);
	int x = get_unaligned_le16(point + 1) & GENMASK(11, 0);
	int y = get_unaligned_le16(point + 3) & GENMASK(11, 0);
	u8 major = max(point[6], point[7]);
	u8 width = ((point[6] & 0xf) + (point[7] & 0xf)) / 2;

	input_report_key(input, BTN_TOUCH, 1);

	/* A finger that rests still has to move now and then for long presses. */
	ts->reports++;
	if (ts->reports == 1 || ts->reports == 30 || !(ts->reports & 0x7f)) {
		if (ts->reports > 1 && ts->width == width)
			width++;
		ts->width = width;
		input_report_abs(input, ABS_MT_WIDTH_MAJOR, width);
	}

	/* The outermost rows measure only a part of the finger. */
	if (x > 0 && x < max_x && y > 54 && y < max_y - 54)
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, major > 10 ? major : 5);
	input_report_abs(input, ABS_MT_POSITION_X, x);
	input_report_abs(input, ABS_MT_POSITION_Y, y);

	ts->touches++;
	if (s3706_settings[S3706_CONTROL_FACE] && x > 30 && x <= max_x - 30 && y <= max_y / 2)
		ts->face_touches++;
}

static void s3706_report_touches(struct s3706 *ts)
{
	u8 points[S3706_FINGERS * S3706_POINT_SIZE];
	u8 attention[2];
	u16 fingers;
	int i;

	if (s3706_read(ts, ts->f12_data + S3706_F12_DATA_ATTENTION, attention, sizeof(attention)))
		return;
	fingers = get_unaligned_le16(attention) & GENMASK(S3706_FINGERS - 1, 0);
	if (s3706_read(ts, ts->f12_data, points, S3706_POINT_SIZE * max(fls(fingers), 1)))
		return;

	if (!fingers) {
		s3706_release(ts);
		return;
	}

	ts->touches = 0;
	ts->face_touches = 0;
	for (i = 0; i < S3706_FINGERS; i++) {
		const u8 *point = points + i * S3706_POINT_SIZE;
		bool down = fingers & BIT(i);

		/* The position of a finger without a type is not valid. */
		if (down && !point[0])
			continue;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
		if (down)
			s3706_report_point(ts, point);
	}
	input_sync(ts->input);
}

static void s3706_handle_hold(struct s3706 *ts)
{
	u8 gesture[5], point[8];

	s3706_select_page(ts, 0);
	if (s3706_read(ts, ts->f12_data + S3706_F12_DATA_GESTURE, gesture, sizeof(gesture)))
		return;
	s3706_select_page(ts, 4);
	if (!s3706_read(ts, ts->f51_data, point, sizeof(point)) && gesture[0] == S3706_HOLD_DOWN) {
		ts->hold_x = get_unaligned_le16(point);
		ts->hold_y = get_unaligned_le16(point + 2);
	}
	s3706_select_page(ts, 0);

	if (gesture[0] == S3706_HOLD_DOWN || gesture[0] == S3706_HOLD_UP)
		s3706_report_hold(ts, gesture[0] == S3706_HOLD_DOWN);
}

static void s3706_handle_face(struct s3706 *ts)
{
	u8 state;
	int ret;

	s3706_select_page(ts, 4);
	ret = s3706_read(ts, ts->f51_data + S3706_F51_DATA_FACE, &state, 1);
	s3706_select_page(ts, 0);
	if (ret)
		return;

	switch (state) {
	case 0x80:
	case 0x81:
		s3706_report_face(ts, state & 1);
		break;
	case 0x83:
	case 0x85:
		s3706_report_face(ts, 0x11);
		break;
	}
}

static unsigned int s3706_gesture_id(const u8 *event, u8 swipe)
{
	switch (event[0]) {
	case 0x03:
		return S3706_DOUBLE_TAP;
	case 0x07:
		switch (swipe) {
		case 0x41:
			return S3706_SWIPE_RIGHT;
		case 0x42:
			return S3706_SWIPE_LEFT;
		case 0x44:
			return S3706_SWIPE_DOWN;
		case 0x48:
			return S3706_SWIPE_UP;
		case 0x80:
			return S3706_DOUBLE_SWIPE;
		}
		break;
	case 0x08:
		return S3706_CIRCLE;
	case 0x0a:
		switch (event[2]) {
		case 1:
			return S3706_V_DOWN;
		case 2:
			return S3706_V_UP;
		case 4:
			return S3706_V_RIGHT;
		case 8:
			return S3706_V_LEFT;
		}
		break;
	case 0x0b:
		switch (get_unaligned_le16(event + 2)) {
		case 'm':
			return S3706_M;
		case 's':
			return S3706_S;
		case 'w':
			return S3706_W;
		}
		break;
	case 0x10:
		return S3706_SINGLE_TAP;
	}

	return 0;
}

/* The firmware can miss the second tap, so pair single taps as well. */
static bool s3706_pair_taps(struct s3706 *ts, u16 x, u16 y, bool unplaced)
{
	u64 now = ktime_get_boottime_ns();
	u64 elapsed = now - ts->tap_ns;
	bool match;

	if (abs(ts->tap_x - x) < 150 && abs(ts->tap_y - y) < 200)
		match = elapsed < 500 * NSEC_PER_MSEC;
	else
		match = ts->tap_unplaced && elapsed >= 40 * NSEC_PER_MSEC &&
			elapsed <= 300 * NSEC_PER_MSEC &&
			x <= input_abs_get_max(ts->input, ABS_MT_POSITION_X) &&
			y <= input_abs_get_max(ts->input, ABS_MT_POSITION_Y);

	if (ts->tap_ns && match) {
		ts->tap_ns = 0;
		return true;
	}

	ts->tap_ns = now;
	ts->tap_x = x;
	ts->tap_y = y;
	ts->tap_unplaced = unplaced;
	return false;
}

static void s3706_report_gesture(struct s3706 *ts, unsigned int id, const u8 *track)
{
	unsigned int key = id == S3706_DOUBLE_TAP ? KEY_WAKEUP : S3706_GESTURE_KEY + id;

	ts->gesture = id;
	memcpy(ts->track, track, sizeof(ts->track));

	input_report_key(ts->input, key, 1);
	input_sync(ts->input);
	input_report_key(ts->input, key, 0);
	input_sync(ts->input);
}

static void s3706_handle_gesture(struct s3706 *ts)
{
	u32 enabled = s3706_settings[S3706_CONTROL_GESTURES];
	/* The first scan after a resume can report a tap without its position. */
	bool resumed = ktime_get_boottime_ns() - ts->resume_ns <= 30 * NSEC_PER_MSEC;
	u8 event[5], track[S3706_TRACK_SIZE];
	unsigned int id;
	int ret;

	ts->resume_ns = 0;
	s3706_select_page(ts, 0);
	ret = s3706_read(ts, ts->f12_data + S3706_F12_DATA_GESTURE, event, sizeof(event));
	if (ret) {
		ts->tap_ns = 0;
		return;
	}
	s3706_select_page(ts, 4);
	ret = s3706_read(ts, ts->f51_data, track, sizeof(track));
	s3706_select_page(ts, 0);

	if (event[0] == S3706_HOLD_DOWN || event[0] == S3706_HOLD_UP) {
		ts->tap_ns = 0;
		s3706_report_hold(ts, event[0] == S3706_HOLD_DOWN);
		return;
	}
	if (ret) {
		ts->tap_ns = 0;
		return;
	}

	id = s3706_gesture_id(event, track[24]);
	if (id == S3706_SINGLE_TAP && (enabled & BIT(S3706_DOUBLE_TAP))) {
		if (s3706_pair_taps(ts, get_unaligned_le16(track), get_unaligned_le16(track + 2),
				    resumed && !memchr_inv(track, 0, 24)))
			id = S3706_DOUBLE_TAP;
	} else if (id) {
		ts->tap_ns = 0;
	}

	if (id && (enabled & BIT(id)))
		s3706_report_gesture(ts, id, track);
}

static void s3706_handle_irq(struct s3706 *ts)
{
	u8 status[2];

	if (s3706_select_page(ts, 0) ||
	    s3706_read(ts, ts->f01_data, status, sizeof(status)) || status[0]) {
		s3706_recover(ts);
		return;
	}

	if (ts->blanked) {
		if (status[1] & S3706_IRQ_F12)
			s3706_handle_gesture(ts);
		return;
	}

	if (status[1] & S3706_IRQ_F12)
		s3706_report_touches(ts);
	if ((status[1] & S3706_IRQ_F51) && s3706_settings[S3706_CONTROL_FACE])
		s3706_handle_face(ts);
	if ((status[1] & S3706_IRQ_F12) && s3706_settings[S3706_CONTROL_HOLD])
		s3706_handle_hold(ts);
}

static irqreturn_t s3706_irq(int irq, void *data)
{
	struct s3706 *ts = data;

	pm_stay_awake(&ts->client->dev);
	scoped_guard(mutex, &s3706_lock) {
		bool first = !ts->blanked && !ts->touches;

		if (first)
			cpu_latency_qos_update_request(&ts->latency, S3706_TOUCH_LATENCY_US);
		s3706_handle_irq(ts);
		if (first)
			cpu_latency_qos_update_request(&ts->latency, PM_QOS_DEFAULT_VALUE);
	}
	pm_relax(&ts->client->dev);
	return IRQ_HANDLED;
}

static void s3706_blank(struct s3706 *ts)
{
	s3706_release(ts);
	ts->tap_ns = 0;
	s3706_set_noise(ts, 0);
	if (s3706_settings[S3706_CONTROL_FACE])
		s3706_set_face(ts, false);
	s3706_apply_settings(ts);
	s3706_report_hold(ts, false);
}

static void s3706_unblank(struct s3706 *ts)
{
	disable_irq_nosync(ts->client->irq);
	s3706_release(ts);
	/* A reset would lose the finger that is unlocking the phone. */
	if (!ts->held)
		s3706_reset(ts);
	s3706_apply_settings(ts);
	enable_irq(ts->client->irq);
}

static void s3706_panel_work(struct work_struct *work)
{
	struct s3706 *ts = container_of(work, struct s3706, panel_work);
	bool blanked = samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON;

	guard(mutex)(&s3706_lock);
	if (ts->blanked == blanked)
		return;

	ts->blanked = blanked;
	if (blanked)
		s3706_blank(ts);
	else
		s3706_unblank(ts);
}

static int s3706_panel_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct s3706 *ts = container_of(nb, struct s3706, panel_notifier);

	queue_work(system_dfl_wq, &ts->panel_work);
	return NOTIFY_OK;
}

static int s3706_update_firmware(struct s3706 *ts, bool force)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct device *dev = &ts->client->dev;
	const char *name;
	int ret;

	ret = device_property_read_string(dev, "firmware-name", &name) ?:
	      request_firmware(&fw, name, dev);
	if (ret)
		return ret;

	disable_irq_nosync(ts->client->irq);
	ret = s3706_flash(ts, fw, force || ts->firmware_broken);
	if (ret) {
		if (ret > 0)
			dev_info(dev, "installed firmware %s\n", name);
		ret = s3706_read_layout(ts) ?: min(ret, 0);
		s3706_check_firmware(ts);
	}
	s3706_release(ts);
	s3706_apply_settings(ts);
	enable_irq(ts->client->irq);
	return ret;
}

static ssize_t s3706_update_write(struct file *file, const char __user *buf,
				  size_t len, loff_t *pos)
{
	unsigned int force;
	int ret;

	ret = kstrtouint_from_user(buf, len, 10, &force);
	if (ret)
		return ret;
	if (force > 1)
		return -EINVAL;

	guard(mutex)(&s3706_lock);
	if (!s3706_active) {
		s3706_update_pending = true;
		return len;
	}
	return s3706_update_firmware(s3706_active, force) ?: len;
}

static const struct proc_ops s3706_update_ops = {
	.proc_write = s3706_update_write,
};

static const struct s3706_node {
	const char *name;
	const char *format;
	u32 max;
	u8 base;
	u8 control;
} s3706_nodes[] = {
	{ "charge_detect", "%u\n", 1, 10, S3706_CONTROL_CHARGING },
	{ "double_tap_enable", "%u", U32_MAX, 10, S3706_CONTROL_DOUBLE_TAP },
	{ "double_tap_enable_indep", "%x\n", U32_MAX, 10, S3706_CONTROL_GESTURES },
	{ "fd_enable", "%u\n", 2, 10, S3706_CONTROL_FACE },
	{ "fp_enable", "%u\n", 2, 10, S3706_CONTROL_HOLD },
	{ "game_switch_enable", "%u, smooth_level:0, sensitive_level:0, high_frame_support:0, high_frame_value:0\n",
	  U8_MAX, 16, S3706_CONTROL_NOISE },
	{ "oplus_tp_direction", "%u\n", 2, 10, S3706_CONTROL_DIRECTION },
	{ "oplus_tp_limit_enable", "%u\n", 0x1f, 16, S3706_CONTROL_LIMIT },
	{ "oplus_tp_limit_whitelist", "%u\n", U8_MAX, 10, S3706_CONTROL_LIMIT_WHITELIST },
};

static ssize_t s3706_control_read(struct file *file, char __user *buf, size_t len, loff_t *pos)
{
	const struct s3706_node *node = pde_data(file_inode(file));
	char text[96];
	u32 value;
	int n;

	scoped_guard(mutex, &s3706_lock) {
		if (node->control == S3706_CONTROL_DOUBLE_TAP)
			value = !!(s3706_settings[S3706_CONTROL_GESTURES] & BIT(S3706_DOUBLE_TAP));
		else
			value = s3706_settings[node->control];
	}

	n = scnprintf(text, sizeof(text), node->format, value);
	return simple_read_from_buffer(buf, len, pos, text, n);
}

static void s3706_apply_control(struct s3706 *ts, enum s3706_control control)
{
	if (control == S3706_CONTROL_HOLD) {
		if (!s3706_settings[S3706_CONTROL_HOLD])
			s3706_report_hold(ts, false);
		s3706_set_hold(ts, s3706_settings[S3706_CONTROL_HOLD]);
		return;
	}
	if (ts->blanked)
		return;

	switch (control) {
	case S3706_CONTROL_FACE:
		s3706_apply_face(ts);
		break;
	case S3706_CONTROL_NOISE:
		s3706_set_noise(ts, s3706_settings[S3706_CONTROL_NOISE]);
		break;
	case S3706_CONTROL_DIRECTION:
		s3706_set_corners(ts, s3706_settings[S3706_CONTROL_DIRECTION]);
		break;
	case S3706_CONTROL_CHARGING:
		s3706_set_charging(ts, s3706_settings[S3706_CONTROL_CHARGING]);
		break;
	default:
		/* The firmware always limits the edges, whatever Android asks for. */
		break;
	}
}

static ssize_t s3706_control_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *pos)
{
	const struct s3706_node *node = pde_data(file_inode(file));
	u32 value;
	int ret;

	ret = kstrtou32_from_user(buf, len, node->base, &value);
	if (ret)
		return ret;
	if (value > node->max)
		return -EINVAL;

	guard(mutex)(&s3706_lock);
	if (node->control == S3706_CONTROL_DOUBLE_TAP) {
		if (value)
			s3706_settings[S3706_CONTROL_GESTURES] |= BIT(S3706_DOUBLE_TAP);
		else
			s3706_settings[S3706_CONTROL_GESTURES] &= ~BIT(S3706_DOUBLE_TAP);
		return len;
	}

	if (s3706_settings[node->control] != value) {
		s3706_settings[node->control] = value;
		if (s3706_active)
			s3706_apply_control(s3706_active, node->control);
	}
	return len;
}

static const struct proc_ops s3706_control_ops = {
	.proc_read = s3706_control_read,
	.proc_write = s3706_control_write,
	.proc_lseek = default_llseek,
};

/* The last gesture: its id, the start, the end, four points and the turn */
static int s3706_coordinate_show(struct seq_file *m, void *data)
{
	const u8 *track;
	int i;

	guard(mutex)(&s3706_lock);
	if (!s3706_active)
		return -EAGAIN;

	track = s3706_active->track;
	seq_printf(m, "%u,", s3706_active->gesture);
	for (i = 0; i < 24; i += 4)
		seq_printf(m, "%u:%u,", get_unaligned_le16(track + i),
			   get_unaligned_le16(track + i + 2));
	seq_printf(m, "%u", track[24] & BIT(4) ? 1 : track[24] & BIT(5) ? 0 : 2);
	return 0;
}

static int s3706_face_touches_show(struct seq_file *m, void *data)
{
	guard(mutex)(&s3706_lock);
	seq_printf(m, "%u\n", s3706_active ? s3706_active->face_touches : 0);
	return 0;
}

/* The proximity sensor in the DSP hub listens to this event device. */
static int s3706_event_show(struct seq_file *m, void *data)
{
	struct input_handle *handle;
	struct input_dev *input;

	guard(mutex)(&s3706_lock);
	if (!s3706_active)
		return -EAGAIN;

	input = s3706_active->proximity;
	guard(mutex)(&input->mutex);
	list_for_each_entry(handle, &input->h_list, d_node) {
		if (strstarts(handle->name, "event")) {
			seq_puts(m, handle->name);
			break;
		}
	}
	return 0;
}

static void s3706_create_nodes(void)
{
	int i;

	s3706_proc = proc_mkdir("touchpanel", NULL);
	if (!s3706_proc)
		return;

	/* The touch, fingerprint and sensor services run in the system group. */
	proc_set_user(s3706_proc, GLOBAL_ROOT_UID, KGIDT_INIT(1000));
	for (i = 0; i < ARRAY_SIZE(s3706_nodes); i++)
		proc_create_data(s3706_nodes[i].name, 0664, s3706_proc, &s3706_control_ops,
				 (void *)&s3706_nodes[i]);
	proc_create_single("coordinate", 0444, s3706_proc, s3706_coordinate_show);
	proc_create_single("event_num", 0444, s3706_proc, s3706_event_show);
	proc_create_single("fd_touch_count", 0444, s3706_proc, s3706_face_touches_show);
	proc_create("tp_fw_update", 0200, s3706_proc, &s3706_update_ops);
}

static void s3706_power_off(void *data)
{
	struct s3706 *ts = data;

	regulator_disable(ts->supplies[1].consumer);
	regulator_disable(ts->supplies[0].consumer);
	gpiod_set_value_cansleep(ts->reset, 1);
}

static int s3706_power_on(struct s3706 *ts)
{
	int ret;

	ret = regulator_enable(ts->supplies[0].consumer);
	if (ret)
		return ret;
	ret = regulator_enable(ts->supplies[1].consumer);
	if (ret) {
		regulator_disable(ts->supplies[0].consumer);
		return ret;
	}

	msleep(10);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(80);
	return devm_add_action_or_reset(&ts->client->dev, s3706_power_off, ts);
}

static int s3706_register_inputs(struct s3706 *ts)
{
	struct device *dev = &ts->client->dev;
	struct input_dev *input;
	int ret, i;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "touchpanel";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_ABS, ABS_MT_WIDTH_MAJOR);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, U8_MAX, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 0, 0, 0);
	input_set_capability(input, EV_KEY, BTN_TOUCH);
	input_set_capability(input, EV_KEY, KEY_WAKEUP);
	for (i = S3706_V_UP; i <= S3706_S; i++)
		input_set_capability(input, EV_KEY, S3706_GESTURE_KEY + i);
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	touchscreen_parse_properties(input, true, NULL);
	ret = input_mt_init_slots(input, S3706_FINGERS, 0) ?: input_register_device(input);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->proximity = input;
	input->name = "touchpanel_ps";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_MSC, MSC_RAW);
	return input_register_device(input);
}

static void s3706_remove_latency(void *data)
{
	cpu_latency_qos_remove_request(data);
}

static void s3706_deactivate(void *data)
{
	guard(mutex)(&s3706_lock);
	s3706_active = NULL;
}

static void s3706_unregister_panel(void *data)
{
	samsung_oneplus_panel_unregister_notifier(data);
}

static int s3706_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s3706 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->fingerprint = devm_gf9508_get(dev);
	if (IS_ERR(ts->fingerprint))
		return dev_err_probe(dev, PTR_ERR(ts->fingerprint), "no fingerprint sensor\n");
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "no reset line\n");
	ts->supplies[0].supply = "vdd";
	ts->supplies[0].init_load_uA = 200000;
	ts->supplies[1].supply = "vio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	ret = s3706_power_on(ts) ?: s3706_read_layout(ts);
	if (ret)
		return dev_err_probe(dev, ret, "controller does not respond\n");
	s3706_check_firmware(ts);

	ret = s3706_register_inputs(ts);
	if (ret)
		return ret;

	cpu_latency_qos_add_request(&ts->latency, PM_QOS_DEFAULT_VALUE);
	ret = devm_add_action_or_reset(dev, s3706_remove_latency, &ts->latency);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &ts->panel_work, s3706_panel_work);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, client->irq, NULL, s3706_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "s3706", ts);
	if (ret)
		return dev_err_probe(dev, ret, "no interrupt\n");

	scoped_guard(mutex, &s3706_lock) {
		s3706_apply_settings(ts);
		enable_irq(client->irq);
		if (s3706_update_pending && s3706_update_firmware(ts, false))
			dev_warn(dev, "firmware check failed\n");
		s3706_update_pending = false;
		s3706_active = ts;
	}
	ret = devm_add_action_or_reset(dev, s3706_deactivate, NULL);
	if (ret)
		return ret;

	ts->panel_notifier.notifier_call = s3706_panel_notify;
	ret = samsung_oneplus_panel_register_notifier(&ts->panel_notifier);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, s3706_unregister_panel, &ts->panel_notifier);
	if (ret)
		return ret;

	/* The screen can have gone off before the notifier was in place. */
	queue_work(system_dfl_wq, &ts->panel_work);
	return 0;
}

static int s3706_suspend(struct device *dev)
{
	struct s3706 *ts = dev_get_drvdata(dev);

	flush_work(&ts->panel_work);
	disable_irq(ts->client->irq);
	return 0;
}

static int s3706_resume(struct device *dev)
{
	struct s3706 *ts = dev_get_drvdata(dev);

	ts->resume_ns = ktime_get_boottime_ns();
	enable_irq(ts->client->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s3706_pm_ops, s3706_suspend, s3706_resume);

static const struct of_device_id s3706_of_match[] = {
	{ .compatible = "syna,s3706" },
	{ }
};
MODULE_DEVICE_TABLE(of, s3706_of_match);

static struct i2c_driver s3706_driver = {
	.driver = {
		.name = "synaptics_s3706",
		.of_match_table = s3706_of_match,
		.pm = pm_sleep_ptr(&s3706_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = s3706_probe,
};

static int __init s3706_init(void)
{
	int ret;

	if (!oneplus_sm8150_has_s3706())
		return 0;

	s3706_create_nodes();
	ret = i2c_add_driver(&s3706_driver);
	if (ret)
		proc_remove(s3706_proc);
	return ret;
}
module_init(s3706_init);

static void __exit s3706_exit(void)
{
	if (!oneplus_sm8150_has_s3706())
		return;

	i2c_del_driver(&s3706_driver);
	proc_remove(s3706_proc);
}
module_exit(s3706_exit);

MODULE_DESCRIPTION("Synaptics S3706 touchscreen driver");
MODULE_LICENSE("GPL");
