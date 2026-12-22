/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_GUACAMOLE_H
#define _LINUX_ONEPLUS_GUACAMOLE_H

#include <linux/of.h>
#include <linux/sizes.h>

#define ONEPLUS_SM8150_IPA_COUNTER	0x0c220000
#define ONEPLUS_SM8150_IPA_COUNTER_SIZE	SZ_8K

static inline bool oneplus_sm8150_has_s3706(void)
{
	return of_machine_is_compatible("oneplus,guacamoleb") ||
	       of_machine_is_compatible("oneplus,hotdogb");
}

static inline bool oneplus_sm8150_has_camera_lift(void)
{
	return of_machine_is_compatible("oneplus,guacamole") ||
	       of_machine_is_compatible("oneplus,hotdog") ||
	       of_machine_is_compatible("oneplus,hotdogg");
}

static inline bool oneplus_sm8150_machine(void)
{
	/* Older Guacamole DTBs predate the family compatible. */
	return of_machine_is_compatible("oneplus,sm8150") ||
	       of_machine_is_compatible("oneplus,guacamole");
}

static inline bool oneplus_sm8150_ipa_has_counter(const struct device_node *np)
{
	return IS_ENABLED(CONFIG_ARM64_4K_PAGES) &&
	       of_device_is_compatible(np, "qcom,sm8150-ipa") &&
	       oneplus_sm8150_machine();
}

/* ICE assigns these codes only on the Tavil Headset Jack input. */
enum guacamole_headset_switch {
	GUACAMOLE_SW_HPHL_OVERCURRENT = 0x10,
	GUACAMOLE_SW_HPHR_OVERCURRENT = 0x11,
};

#define GUAC_VENDOR_SUNNY	1
#define GUAC_VENDOR_SEMCO	3
#define GUAC_VENDOR_OFILM	6

#if IS_ENABLED(CONFIG_ONEPLUS_PROJECT_INFO)
void oneplus_camera_module_info(const u8 *data, size_t len);
/* The strings must stay valid, slots follow the camera sensor cell-index. */
void oneplus_camera_sensor_info(unsigned int slot, const char *model, const char *vendor);
#else
static inline void oneplus_camera_module_info(const u8 *data, size_t len) {}
static inline void oneplus_camera_sensor_info(unsigned int slot, const char *model,
					      const char *vendor) {}
#endif

struct input_dev;

#if IS_REACHABLE(CONFIG_POWER_RESET_QCOM_PON)
struct input_dev *guacamole_pon_input(struct device *parent);
#else
static inline struct input_dev *guacamole_pon_input(struct device *parent)
{
	return NULL;
}
#endif

struct devfreq_dev_profile;

int guacamole_prepare_slpi(void);
int guacamole_sm8150_revision(void);
int guacamole_bw_table(struct device *dev, bool ddr, struct devfreq_dev_profile *profile);
int guacamole_select_iommus(struct device_node *parent);
int guacamole_select_tbus(struct device_node *parent);

struct clk;
int guacamole_ipa_set_qos(struct device *dev, struct clk *core);

#if IS_ENABLED(CONFIG_ARCH_QCOM)
extern bool guacamole_boost_active;
void guacamole_touch_frame_kick(void);
void guacamole_wake_transition_boost(unsigned int duration_ms);

static inline bool guacamole_interaction_active(void)
{
	return unlikely(READ_ONCE(guacamole_boost_active));
}
#else
static inline void guacamole_touch_frame_kick(void) {}
static inline void guacamole_wake_transition_boost(unsigned int duration_ms) {}

static inline bool guacamole_interaction_active(void)
{
	return false;
}
#endif

#endif
