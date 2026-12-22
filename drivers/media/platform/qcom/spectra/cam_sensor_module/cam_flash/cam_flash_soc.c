/* Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/led-class-flash.h>
#include <linux/leds-qcom-flash.h>
#include <linux/units.h>
#include "cam_flash_soc.h"

static struct {
	struct mutex lock;
	struct qcom_flash_pair pair;
	unsigned int users;
} cam_flash_leds = {
	.lock = __MUTEX_INITIALIZER(cam_flash_leds.lock),
};

static_assert(ARRAY_SIZE(cam_flash_leds.pair.leds) <=
	CAM_FLASH_MAX_LED_TRIGGERS);

int cam_flash_leds_get(void)
{
	int rc;

	guard(mutex)(&cam_flash_leds.lock);
	if (!cam_flash_leds.users) {
		rc = qcom_flash_pair_acquire(&cam_flash_leds.pair);
		if (rc)
			return rc;
	}
	cam_flash_leds.users++;
	return 0;
}

int cam_flash_leds_put(void)
{
	static const u32 off[ARRAY_SIZE(cam_flash_leds.pair.leds)];

	guard(mutex)(&cam_flash_leds.lock);
	if (--cam_flash_leds.users)
		return qcom_flash_pair_set(&cam_flash_leds.pair, false, off);

	return qcom_flash_pair_release(&cam_flash_leds.pair);
}

int cam_flash_leds_set(bool flash, const uint32_t *current_ma)
{
	return qcom_flash_pair_set(&cam_flash_leds.pair, flash, current_ma);
}

int cam_flash_leds_available(uint32_t *current_ma)
{
	u32 current_ua;
	int rc;

	rc = qcom_flash_pair_available(&cam_flash_leds.pair, &current_ua);
	if (!rc)
		*current_ma = current_ua / MILLI;

	return rc;
}

static int cam_flash_leds_init(struct cam_flash_ctrl *fctrl)
{
	struct device *dev = &fctrl->pdev->dev;
	struct cam_flash_query_cap_info *caps = &fctrl->caps;
	struct qcom_flash_pair pair;
	struct led_classdev *led;
	unsigned int i;
	int rc;

	for (i = 0; i < ARRAY_SIZE(pair.leds); i++) {
		led = devm_of_led_get(dev, i);
		if (IS_ERR(led))
			return PTR_ERR(led);
		if (!(led->flags & LED_DEV_CAP_FLASH))
			return -EINVAL;
		if (!device_is_bound(led->dev->parent))
			return -EPROBE_DEFER;

		pair.leds[i] = lcdev_to_flcdev(led);
		caps->max_current_flash[i] = pair.leds[i]->brightness.max /
			MILLI;
		caps->max_duration_flash[i] = pair.leds[i]->timeout.max / MILLI;
	}

	rc = qcom_flash_pair_get_limits(&pair, caps->max_current_torch);
	if (rc)
		return rc;

	guard(mutex)(&cam_flash_leds.lock);
	if (cam_flash_leds.pair.leds[0] &&
		memcmp(&cam_flash_leds.pair, &pair, sizeof(pair)))
		return -EINVAL;

	cam_flash_leds.pair = pair;
	return 0;
}

int cam_flash_get_dt_data(struct cam_flash_ctrl *fctrl)
{
	int rc;

	rc = cam_soc_util_get_dt_properties(&fctrl->soc_info);
	if (rc) {
		CAM_ERR(CAM_FLASH, "Get_dt_properties failed rc %d", rc);
		return rc;
	}

	fctrl->caps.slot_info = fctrl->soc_info.index;
	return cam_flash_leds_init(fctrl);
}
