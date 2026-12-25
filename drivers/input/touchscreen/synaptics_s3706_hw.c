// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 *
 * Replacement screens carry chips that implement just the registers which the
 * vendor driver uses, and that leave the function numbers of the RMI4 page
 * description table empty. Keep to the same accesses, order and delays.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "synaptics_s3706.h"

#define S3706_PAGE_SELECT		0xff

/* Query, command, control and data base of each function */
#define S3706_F12_BASES			0xdd
#define S3706_F01_BASES			0xe3
#define S3706_F34_BASES			0xe9
#define S3706_F51_BASES			0xe9	/* page 4 */
#define S3706_F54_BASES			0xe9	/* page 1 */

/* Offsets from the bases above */
#define S3706_F01_CTRL_IRQ_ENABLE	1
#define S3706_F01_CTRL_DOZE		2
#define S3706_F01_DATA_IRQ_STATUS	1
#define S3706_F12_CTRL_FILTER		3
#define S3706_F12_CTRL_REPORT		6
#define S3706_F12_CTRL_WAKE_GESTURES	9
#define S3706_F51_CTRL_DEBUG		0x03
#define S3706_F51_CTRL_PALM		0x17
#define S3706_F51_DATA_FACE_ENABLE	0x29

/* Fixed registers on page 4 */
#define S3706_GRIP_MODE			0x0c
#define S3706_CORNER_SIZE		0x0f
#define S3706_EDGE_SIZE			0x10
#define S3706_CORNERS			0x12
#define S3706_HOLD_ENABLE		0x29

#define S3706_SLEEP_MODE		GENMASK(2, 0)
#define S3706_NO_DOZE			BIT(2)
#define S3706_CHARGING			BIT(5)
#define S3706_CONFIGURED		BIT(7)
#define S3706_IRQ_ALL			0x7f
#define S3706_STATUS_BOOTLOADER		BIT(6)
#define S3706_FORCE_UPDATE		BIT(2)

static int s3706_transfer(struct s3706 *ts, struct i2c_msg *msgs, int count)
{
	struct i2c_client *client = ts->client;
	int ret, tries;

	for (tries = 0; tries < 2; tries++) {
		if (tries)
			msleep(20);
		ret = i2c_transfer(client->adapter, msgs, count);
		if (ret == count)
			return 0;
	}

	if (ret >= 0)
		ret = -EIO;
	dev_err_ratelimited(&client->dev, "register 0x%02x failed: %d\n", msgs->buf[0], ret);
	return ret;
}

int s3706_read(struct s3706 *ts, u8 reg, void *data, size_t len)
{
	struct i2c_msg msgs[] = {
		{ .addr = ts->client->addr, .len = 1, .buf = &reg },
		{ .addr = ts->client->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};

	return s3706_transfer(ts, msgs, ARRAY_SIZE(msgs));
}

int s3706_write(struct s3706 *ts, u8 reg, const void *data, size_t len)
{
	struct i2c_msg msg = { .addr = ts->client->addr, .len = len + 1 };
	u8 *buf __free(kfree) = kmalloc(len + 1, GFP_KERNEL);

	if (!buf)
		return -ENOMEM;

	buf[0] = reg;
	memcpy(buf + 1, data, len);
	msg.buf = buf;
	return s3706_transfer(ts, &msg, 1);
}

int s3706_write_byte(struct s3706 *ts, u8 reg, u8 value)
{
	return s3706_write(ts, reg, &value, 1);
}

int s3706_select_page(struct s3706 *ts, u8 page)
{
	return s3706_write_byte(ts, S3706_PAGE_SELECT, page);
}

static void s3706_update_bits(struct s3706 *ts, u8 reg, u8 clear, u8 set)
{
	u8 value;

	if (!s3706_read(ts, reg, &value, 1))
		s3706_write_byte(ts, reg, (value & ~clear) | set);
}

/* The chip loses all settings. */
void s3706_reset(struct s3706 *ts)
{
	gpiod_set_value_cansleep(ts->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(80);
}

static void s3706_force_update(struct s3706 *ts)
{
	u8 command;
	int i;

	s3706_select_page(ts, 1);
	s3706_write_byte(ts, ts->f54_command, S3706_FORCE_UPDATE);
	for (i = 0; i < 90; i++) {
		msleep(10);
		if (!s3706_read(ts, ts->f54_command, &command, 1) &&
		    !(command & GENMASK(2, 0)))
			return;
	}
	dev_warn_ratelimited(&ts->client->dev, "settings update did not finish\n");
}

int s3706_read_layout(struct s3706 *ts)
{
	u8 f01[4], f12[4], f34[4], f51[4], f54[4];
	int ret;

	ret = s3706_select_page(ts, 0) ?:
	      s3706_read(ts, S3706_F12_BASES, f12, sizeof(f12)) ?:
	      s3706_read(ts, S3706_F01_BASES, f01, sizeof(f01)) ?:
	      s3706_read(ts, S3706_F34_BASES, f34, sizeof(f34)) ?:
	      s3706_select_page(ts, 4) ?:
	      s3706_read(ts, S3706_F51_BASES, f51, sizeof(f51)) ?:
	      s3706_select_page(ts, 1) ?:
	      s3706_read(ts, S3706_F54_BASES, f54, sizeof(f54)) ?:
	      s3706_select_page(ts, 0);
	if (ret)
		return ret;

	ts->f12_control = f12[2];
	ts->f12_data = f12[3];
	ts->f01_control = f01[2];
	ts->f01_data = f01[3];
	ts->f34_control = f34[2];
	ts->f51_control = f51[2];
	ts->f51_data = f51[3];
	ts->f54_command = f54[1];
	return 0;
}

void s3706_check_firmware(struct s3706 *ts)
{
	u8 limits[4], version[4], filter[13], status;

	ts->default_noise = 0x28;
	ts->firmware_broken = s3706_read(ts, ts->f12_control, limits, sizeof(limits)) ||
			      s3706_read(ts, ts->f01_data, &status, 1) ||
			      !get_unaligned_le16(limits) || !get_unaligned_le16(limits + 2) ||
			      (status & S3706_STATUS_BOOTLOADER);
	if (ts->firmware_broken) {
		dev_err(&ts->client->dev, "controller has no working firmware\n");
		return;
	}

	if (!s3706_read(ts, ts->f34_control, version, sizeof(version)))
		dev_info(&ts->client->dev, "firmware %08x\n", get_unaligned_be32(version));
	if (!s3706_read(ts, ts->f12_control + S3706_F12_CTRL_FILTER, filter, sizeof(filter)))
		ts->default_noise = filter[12];
}

void s3706_set_normal(struct s3706 *ts)
{
	u8 report[3], debug, enabled, pending;

	s3706_select_page(ts, 0);
	s3706_update_bits(ts, ts->f01_control, S3706_SLEEP_MODE, S3706_CONFIGURED);
	if (!s3706_read(ts, ts->f12_control + S3706_F12_CTRL_REPORT, report, sizeof(report)) &&
	    (report[2] & BIT(1))) {
		s3706_select_page(ts, 4);
		s3706_update_bits(ts, ts->f51_control + S3706_F51_CTRL_PALM, BIT(0), 0);
		if (!s3706_read(ts, ts->f51_control + S3706_F51_CTRL_DEBUG, &debug, 1) && debug) {
			s3706_write_byte(ts, ts->f51_control + S3706_F51_CTRL_DEBUG, 0);
			s3706_force_update(ts);
		}
	}

	s3706_select_page(ts, 0);
	if (!s3706_read(ts, ts->f01_control + S3706_F01_CTRL_IRQ_ENABLE, &enabled, 1) &&
	    enabled == S3706_IRQ_ALL)
		return;
	/* Reading the status drops the interrupts of earlier touches. */
	s3706_read(ts, ts->f01_data + S3706_F01_DATA_IRQ_STATUS, &pending, 1);
	s3706_write_byte(ts, ts->f01_control + S3706_F01_CTRL_IRQ_ENABLE, S3706_IRQ_ALL);
}

void s3706_set_gestures(struct s3706 *ts, bool enable)
{
	u8 reg = ts->f12_control + S3706_F12_CTRL_REPORT;
	u8 report[3];
	int ret;

	s3706_select_page(ts, 0);
	ret = s3706_read(ts, reg, report, sizeof(report));
	/* Scan every 30 ms for gestures and every 10 ms for touches. */
	s3706_write_byte(ts, ts->f01_control + S3706_F01_CTRL_DOZE, enable ? 3 : 1);
	if (!ret) {
		if (enable)
			report[2] |= BIT(1);
		else
			report[2] &= ~BIT(1);
		s3706_write(ts, reg, report, sizeof(report));
	}
	/* Everything except the triangle */
	s3706_write_byte(ts, ts->f12_control + S3706_F12_CTRL_WAKE_GESTURES, 0xef);
}

void s3706_set_hold(struct s3706 *ts, bool enable)
{
	u8 value;

	s3706_select_page(ts, 4);
	if (s3706_read(ts, S3706_HOLD_ENABLE, &value, 1) || value != enable)
		s3706_write_byte(ts, S3706_HOLD_ENABLE, enable);
	if (enable && !ts->blanked && !ts->held)
		s3706_force_update(ts);
	s3706_select_page(ts, 0);
}

void s3706_set_corners(struct s3706 *ts, unsigned int direction)
{
	static const u8 masks[] = { 0x03, 0x05, 0x0a };
	u8 value;

	s3706_select_page(ts, 4);
	s3706_write_byte(ts, S3706_CORNERS, 0);
	s3706_update_bits(ts, S3706_CORNERS, 0, masks[direction]);
	s3706_write_byte(ts, S3706_GRIP_MODE, direction ? 0x6f : 0x67);
	if (s3706_read(ts, S3706_CORNER_SIZE, &value, 1) || value != 0x28) {
		s3706_write_byte(ts, S3706_CORNER_SIZE, 0x28);
		s3706_write_byte(ts, S3706_EDGE_SIZE, 0x0f);
		s3706_select_page(ts, 1);
		s3706_write_byte(ts, ts->f54_command, S3706_FORCE_UPDATE);
		msleep(20);
	}
	s3706_select_page(ts, 0);
}

void s3706_set_face(struct s3706 *ts, bool enable)
{
	s3706_select_page(ts, 0);
	s3706_update_bits(ts, ts->f01_control, S3706_NO_DOZE, enable ? S3706_NO_DOZE : 0);
	usleep_range(5000, 6000);
	s3706_select_page(ts, 4);
	s3706_write_byte(ts, ts->f51_data + S3706_F51_DATA_FACE_ENABLE, enable);
	s3706_select_page(ts, 0);
}

void s3706_set_charging(struct s3706 *ts, bool enable)
{
	s3706_select_page(ts, 0);
	s3706_update_bits(ts, ts->f01_control, S3706_CHARGING, enable ? S3706_CHARGING : 0);
}

/* Zero restores the noise filter the firmware started with. */
void s3706_set_noise(struct s3706 *ts, u8 level)
{
	u8 reg = ts->f12_control + S3706_F12_CTRL_FILTER;
	u8 filter[13];

	level = level ?: ts->default_noise;
	s3706_select_page(ts, 0);
	if (s3706_read(ts, reg, filter, sizeof(filter)) || filter[12] == level)
		return;

	filter[12] = level;
	s3706_write(ts, reg, filter, sizeof(filter));
	s3706_force_update(ts);
	s3706_select_page(ts, 0);
}
