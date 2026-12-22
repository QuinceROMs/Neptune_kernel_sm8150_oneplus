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

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include "cam_debug_util.h"
#include "cam_res_mgr_api.h"

/* The MCLK pins that a sensor shares with the eeprom next to it. */
static struct {
	struct mutex lock;
	struct pinctrl *pinctrl;
	struct pinctrl_state *active;
	struct pinctrl_state *suspend;
	unsigned int users;
} cam_res = {
	.lock = __MUTEX_INITIALIZER(cam_res.lock),
};

int cam_res_mgr_shared_mclk_get(void)
{
	int rc;

	guard(mutex)(&cam_res.lock);
	if (!cam_res.pinctrl)
		return -ENODEV;

	if (!cam_res.users) {
		rc = pinctrl_select_state(cam_res.pinctrl, cam_res.active);
		if (rc)
			return rc;
	}
	cam_res.users++;
	return 0;
}

void cam_res_mgr_shared_mclk_put(void)
{
	guard(mutex)(&cam_res.lock);
	if (--cam_res.users)
		return;

	if (pinctrl_select_state(cam_res.pinctrl, cam_res.suspend))
		CAM_ERR(CAM_RES, "Cannot suspend the shared mclk pins");
}

static int cam_res_mgr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pinctrl *pinctrl;

	pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pinctrl))
		return dev_err_probe(dev, PTR_ERR(pinctrl), "No pinctrl\n");

	guard(mutex)(&cam_res.lock);
	cam_res.active = pinctrl_lookup_state(pinctrl, "cam_res_mgr_default");
	if (IS_ERR(cam_res.active))
		return PTR_ERR(cam_res.active);

	cam_res.suspend = pinctrl_lookup_state(pinctrl, "cam_res_mgr_suspend");
	if (IS_ERR(cam_res.suspend))
		return PTR_ERR(cam_res.suspend);

	cam_res.pinctrl = pinctrl;
	return 0;
}

static const struct of_device_id cam_res_mgr_dt_match[] = {
	{.compatible = "qcom,cam-res-mgr"},
	{}
};
MODULE_DEVICE_TABLE(of, cam_res_mgr_dt_match);

static struct platform_driver cam_res_mgr_driver = {
	.probe = cam_res_mgr_probe,
	.driver = {
		.name = "cam_res_mgr",
		.of_match_table = cam_res_mgr_dt_match,
		.suppress_bind_attrs = true,
	},
};

static int __init cam_res_mgr_init(void)
{
	return platform_driver_register(&cam_res_mgr_driver);
}

late_initcall(cam_res_mgr_init);
MODULE_DESCRIPTION("Camera resource manager driver");
MODULE_LICENSE("GPL v2");
