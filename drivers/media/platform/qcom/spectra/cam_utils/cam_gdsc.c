// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regulator view of the camera GDSCs, which camcc exposes as PM domains.
 */

#include <linux/err.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

struct cam_gdsc {
	struct regulator_desc desc;
	bool enabled;
	unsigned int mode;
};

static int cam_gdsc_enable(struct regulator_dev *rdev)
{
	struct cam_gdsc *gdsc = rdev_get_drvdata(rdev);
	int rc;

	rc = pm_runtime_resume_and_get(rdev->dev.parent);
	if (rc)
		return rc;

	gdsc->enabled = true;
	return 0;
}

static int cam_gdsc_disable(struct regulator_dev *rdev)
{
	struct cam_gdsc *gdsc = rdev_get_drvdata(rdev);

	pm_runtime_put_sync(rdev->dev.parent);
	gdsc->enabled = false;
	return 0;
}

static int cam_gdsc_is_enabled(struct regulator_dev *rdev)
{
	struct cam_gdsc *gdsc = rdev_get_drvdata(rdev);

	return gdsc->enabled;
}

/* REGULATOR_MODE_FAST hands the collapse of the domain over to the ICP. */
static int cam_gdsc_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	struct cam_gdsc *gdsc = rdev_get_drvdata(rdev);
	int rc;

	rc = dev_pm_genpd_set_hwmode(rdev->dev.parent,
				     mode == REGULATOR_MODE_FAST);
	if (rc)
		return rc;

	gdsc->mode = mode;
	return 0;
}

static unsigned int cam_gdsc_get_mode(struct regulator_dev *rdev)
{
	struct cam_gdsc *gdsc = rdev_get_drvdata(rdev);

	return gdsc->mode;
}

static const struct regulator_ops cam_gdsc_ops = {
	.enable = cam_gdsc_enable,
	.disable = cam_gdsc_disable,
	.is_enabled = cam_gdsc_is_enabled,
	.set_mode = cam_gdsc_set_mode,
	.get_mode = cam_gdsc_get_mode,
};

static int cam_gdsc_probe(struct platform_device *pdev)
{
	struct regulator_config config = { };
	struct regulator_init_data *init_data;
	struct device *dev = &pdev->dev;
	struct regulator_dev *rdev;
	struct cam_gdsc *gdsc;
	int rc;

	if (!dev->pm_domain)
		return -ENODEV;

	gdsc = devm_kzalloc(dev, sizeof(*gdsc), GFP_KERNEL);
	if (!gdsc)
		return -ENOMEM;

	gdsc->mode = REGULATOR_MODE_NORMAL;
	gdsc->desc.name = dev_name(dev);
	gdsc->desc.type = REGULATOR_VOLTAGE;
	gdsc->desc.owner = THIS_MODULE;
	gdsc->desc.ops = &cam_gdsc_ops;

	config.dev = dev;
	config.of_node = dev->of_node;
	config.driver_data = gdsc;

	init_data = of_get_regulator_init_data(dev, dev->of_node, &gdsc->desc);
	if (!init_data)
		return -ENOMEM;
	init_data->constraints.valid_ops_mask |=
		REGULATOR_CHANGE_STATUS | REGULATOR_CHANGE_MODE;
	init_data->constraints.valid_modes_mask =
		REGULATOR_MODE_NORMAL | REGULATOR_MODE_FAST;
	config.init_data = init_data;

	rc = devm_pm_runtime_enable(dev);
	if (rc)
		return rc;

	rdev = devm_regulator_register(dev, &gdsc->desc, &config);
	return PTR_ERR_OR_ZERO(rdev);
}

/* The core would cut a running camera off, its state does not survive that. */
static int cam_gdsc_suspend(struct device *dev)
{
	if (!pm_runtime_status_suspended(dev))
		device_set_awake_path(dev);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cam_gdsc_pm_ops, cam_gdsc_suspend, NULL);

static const struct of_device_id cam_gdsc_match[] = {
	{ .compatible = "qcom,spectra-gdsc" },
	{ }
};

static struct platform_driver cam_gdsc_driver = {
	.probe = cam_gdsc_probe,
	.driver = {
		.name = "cam_gdsc",
		.of_match_table = cam_gdsc_match,
		.pm = pm_sleep_ptr(&cam_gdsc_pm_ops),
		.suppress_bind_attrs = true,
	},
};

static int __init cam_gdsc_init(void)
{
	return platform_driver_register(&cam_gdsc_driver);
}
subsys_initcall(cam_gdsc_init);
