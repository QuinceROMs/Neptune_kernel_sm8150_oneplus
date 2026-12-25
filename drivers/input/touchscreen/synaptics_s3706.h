/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 */

#ifndef _SYNAPTICS_S3706_H
#define _SYNAPTICS_S3706_H

#include <linux/notifier.h>
#include <linux/pm_qos.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct firmware;
struct gf9508;
struct gpio_desc;
struct i2c_client;
struct input_dev;

/* Six points and the direction of a gesture */
#define S3706_TRACK_SIZE		25

struct s3706 {
	struct i2c_client *client;
	struct input_dev *input;
	struct input_dev *proximity;
	struct gf9508 *fingerprint;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[2];
	struct pm_qos_request latency;
	struct notifier_block panel_notifier;
	struct work_struct panel_work;

	/* Register bases on page 0, except F54 on page 1 and F51 on page 4 */
	u8 f01_control;
	u8 f01_data;
	u8 f12_control;
	u8 f12_data;
	u8 f34_control;
	u8 f51_control;
	u8 f51_data;
	u8 f54_command;

	u8 default_noise;
	bool firmware_broken;
	bool blanked;

	unsigned int touches;
	unsigned int face_touches;
	unsigned int reports;
	u8 width;

	bool held;
	u16 hold_x;
	u16 hold_y;

	u8 gesture;
	u8 track[S3706_TRACK_SIZE];
	u64 resume_ns;
	u64 tap_ns;
	u16 tap_x;
	u16 tap_y;
	bool tap_unplaced;
};

int s3706_select_page(struct s3706 *ts, u8 page);
int s3706_read(struct s3706 *ts, u8 reg, void *data, size_t len);
int s3706_write(struct s3706 *ts, u8 reg, const void *data, size_t len);
int s3706_write_byte(struct s3706 *ts, u8 reg, u8 value);
void s3706_reset(struct s3706 *ts);
int s3706_read_layout(struct s3706 *ts);
void s3706_check_firmware(struct s3706 *ts);

void s3706_set_normal(struct s3706 *ts);
void s3706_set_gestures(struct s3706 *ts, bool enable);
void s3706_set_hold(struct s3706 *ts, bool enable);
void s3706_set_corners(struct s3706 *ts, unsigned int direction);
void s3706_set_face(struct s3706 *ts, bool enable);
void s3706_set_charging(struct s3706 *ts, bool enable);
void s3706_set_noise(struct s3706 *ts, u8 level);

/* Returns 1 after writing the flash, 0 if it already holds the image. */
int s3706_flash(struct s3706 *ts, const struct firmware *fw, bool force);

#endif
