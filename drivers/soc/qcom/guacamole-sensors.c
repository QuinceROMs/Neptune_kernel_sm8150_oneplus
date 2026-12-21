// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 series sensor configuration for the Qualcomm SLPI.
 * Firmware layout from Oplus oplus_sensor_devinfo.h (SM8150, Linux 4.14).
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 */

#include <linux/err.h>
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/oneplus/guacamole.h>
#include <linux/soc/qcom/smem.h>

#define SMEM_ONEPLUS_SENSORS	130

struct oneplus_sensor_hw {
	u8 name;
	u8 bus;
	u8 direction;
	u8 irq;
	__le32 reg[10];
	__le32 parameter[25];
	__le32 feature[10];
};

struct oneplus_sensor_info {
	__le32 magic;
	struct {
		__le32 id;
		struct oneplus_sensor_hw hw[2];
	} physical[11];
	struct {
		__le32 id;
		__le32 parameter[15];
		__le32 feature[5];
	} algorithm[7];
};

static_assert(sizeof(struct oneplus_sensor_info) == 4684);

/* Firmware uses 0xff to look up unspecified wiring in the sensor registry. */
static void guacamole_sensor_config(struct oneplus_sensor_info *info,
				    u8 accel_dir, u8 mag_dir, bool series_t)
{
	static const s32 magnetic[] = {
		9964, 0, 37, 0, 845, 1, 169, 1, 10676, 0, 312, 1, 145, 1, 249, 0, 11758, 0,
	};
	static const s32 proximity[] = {
		300, 400, 400, 600, 100, 150, 1020, 500, 0, 600, 5, 400, 100, 1500,
		80, 1024, 20800, 250, -255, 255, 2000, 20, 80,
	};
	static const u32 light[] = { 2, 1, 1, 110, 0, 10, 549 };
	struct oneplus_sensor_hw *accel = &info->physical[0].hw[0];
	struct oneplus_sensor_hw *mag = &info->physical[2].hw[0];
	struct oneplus_sensor_hw *als = &info->physical[3].hw[0];
	struct oneplus_sensor_hw *prox = &info->physical[4].hw[0];
	int i;

	memset(info, 0, sizeof(*info));
	accel->name = 1;
	accel->bus = U8_MAX;
	accel->direction = accel_dir;
	accel->irq = U8_MAX;
	info->physical[2].id = cpu_to_le32(2);
	mag->name = 2;
	mag->bus = U8_MAX;
	mag->direction = mag_dir;
	mag->irq = U8_MAX;
	for (i = 0; i < ARRAY_SIZE(magnetic); i++)
		mag->parameter[i] = cpu_to_le32(magnetic[i]);

	/* Pickup, AOD, touch gesture, optical fingerprint, free fall and camera. */
	for (i = 0; i < 6; i++)
		info->algorithm[i].id = cpu_to_le32(i);
	info->algorithm[1].parameter[0] = cpu_to_le32(12);
	info->algorithm[1].parameter[1] = cpu_to_le32(50);
	info->algorithm[1].parameter[2] = cpu_to_le32(1);

	if (!series_t)
		return;

	info->algorithm[0].feature[0] = cpu_to_le32(1);
	for (i = 3; i <= 4; i++) {
		struct oneplus_sensor_hw *hw = &info->physical[i].hw[0];

		info->physical[i].id = cpu_to_le32(i);
		hw->name = 2;
		hw->bus = 3;
		hw->direction = U8_MAX;
		hw->irq = 117;
	}
	for (i = 0; i < ARRAY_SIZE(light); i++)
		als->feature[i] = cpu_to_le32(light[i]);
	prox->feature[0] = cpu_to_le32(1);
	for (i = 0; i < ARRAY_SIZE(proximity); i++)
		prox->parameter[i] = cpu_to_le32(proximity[i]);
}

int guacamole_prepare_slpi(void)
{
	static const struct {
		u32 project;
		const char *compatible;
		u8 accel_dir;
		u8 mag_dir;
		bool series_t;
	} boards[] = {
		{ 18821, "oneplus,guacamole", 0, 2, false },
		{ 18831, "oneplus,guacamole", 0, 2, false },
		{ 18857, "oneplus,guacamoleb", 3, 4, false },
		{ 18865, "oneplus,hotdogb", 0, 2, true },
		{ 19801, "oneplus,hotdog", 4, 2, true },
		{ 19861, "oneplus,hotdogg", 7, 2, true },
		{ 19863, "oneplus,hotdogb", 0, 2, true },
	};
	struct oneplus_sensor_info *info;
	u32 project;
	size_t size;
	int i;

	if (of_property_read_u32(of_root, "oplus,dtsi_no", &project))
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(boards); i++)
		if (project == boards[i].project && of_machine_is_compatible(boards[i].compatible))
			break;
	if (i == ARRAY_SIZE(boards))
		return -ENODEV;

	info = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_ONEPLUS_SENSORS, &size);
	if (IS_ERR(info))
		return PTR_ERR(info);
	if (size < sizeof(*info))
		return -EMSGSIZE;

	guacamole_sensor_config(info, boards[i].accel_dir, boards[i].mag_dir, boards[i].series_t);
	/* Publish the entire record before the remote processor can start. */
	wmb();
	return 0;
}
EXPORT_SYMBOL_GPL(guacamole_prepare_slpi);
