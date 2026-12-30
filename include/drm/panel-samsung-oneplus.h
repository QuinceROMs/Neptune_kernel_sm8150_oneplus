/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DRM_PANEL_SAMSUNG_ONEPLUS_H
#define _DRM_PANEL_SAMSUNG_ONEPLUS_H

#include <drm/msm_dpu.h>
#include <linux/notifier.h>
#include <linux/suspend.h>

/* The panel shows the always-on display from its own memory while the system sleeps. */
static inline bool samsung_oneplus_panel_sleeps_lit(enum msm_dpu_panel_power_state state)
{
	return pm_suspend_in_progress() &&
	       (state == MSM_DPU_PANEL_DOZE_LP1 || state == MSM_DPU_PANEL_DOZE_LP2);
}

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
int samsung_oneplus_register_fod(struct drm_connector *connector,
				 const struct msm_dpu_fingerprint_panel_ops *ops, void *data);
void samsung_oneplus_unregister_fod(struct drm_connector *connector);
bool samsung_oneplus_fod_dim_requested(void);
void samsung_oneplus_fod_refresh(void);
void samsung_oneplus_wait_te(struct drm_connector *connector, unsigned int delay_us);
unsigned int oneplus_panel_get_refresh_rate(void);
enum msm_dpu_panel_power_state samsung_oneplus_panel_get_power_state(void);
bool samsung_oneplus_panel_notify_vrefresh(unsigned int vrefresh);
void samsung_oneplus_panel_notify_power(enum msm_dpu_panel_power_state state);
int samsung_oneplus_panel_register_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_unregister_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_register_vrefresh_notifier(struct notifier_block *nb);
int samsung_oneplus_panel_unregister_vrefresh_notifier(struct notifier_block *nb);
#else
static inline unsigned int oneplus_panel_get_refresh_rate(void)
{
	return 60;
}

static inline enum msm_dpu_panel_power_state
samsung_oneplus_panel_get_power_state(void)
{
	return MSM_DPU_PANEL_ON;
}

static inline int
samsung_oneplus_panel_register_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_unregister_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_register_vrefresh_notifier(struct notifier_block *nb)
{
	return 0;
}

static inline int
samsung_oneplus_panel_unregister_vrefresh_notifier(struct notifier_block *nb)
{
	return 0;
}
#endif

#endif /* _DRM_PANEL_SAMSUNG_ONEPLUS_H */
