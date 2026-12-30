// SPDX-License-Identifier: GPL-2.0-only
/* Samsung SOFEF03F command-mode panel on the OnePlus 7T. */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/panel-samsung-oneplus.h>

enum sofef03f_fod_state {
	SOFEF03F_FOD_OFF,
	SOFEF03F_FOD_ON,
	SOFEF03F_FOD_RESTORE,
};

struct sofef03f {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vddio;
	struct regulator *avdd;
	struct gpio_desc *reset;
	struct gpio_desc *vddd;
	struct mutex io_lock; /* Serialize brightness writes with doze transitions. */
	struct mutex connector_lock; /* Serialize connector replacement with teardown. */
	enum msm_dpu_panel_power_state power;
	enum sofef03f_fod_state fod;
	u16 brightness;
	bool waking;
	bool tmo;
	bool high_refresh;
	bool registered;
	bool fod_registered;
	bool stopping;
};

struct sofef03f_cmd {
	u8 type;
	u8 delay_ms;
	u8 len;
	const u8 *data;
};

/* The DDIC expects long packets even for two-byte register writes. */
#define DCS_LONG(delay, ...) { MIPI_DSI_DCS_LONG_WRITE, delay,		\
			       sizeof((const u8[]){ __VA_ARGS__ }),	\
			       (const u8[]){ __VA_ARGS__ } }
#define DCS_SHORT(delay, cmd) { MIPI_DSI_DCS_SHORT_WRITE, delay, 1, (const u8[]){ cmd } }

/* OnePlus 18865 and 19863, both refresh rates. The DDIC takes its PPS via DCS 0x9e. */
static const struct sofef03f_cmd sofef03f_on[] = {
	DCS_LONG(0, 0x9d, 0x01),
	DCS_LONG(0, 0x9e,
		 0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
		 0x04, 0x38, 0x00, 0x1e, 0x02, 0x1c, 0x02, 0x1c,
		 0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x02, 0xe3,
		 0x00, 0x07, 0x00, 0x0c, 0x03, 0x50, 0x03, 0x64,
		 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
		 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
		 0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
		 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
		 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
		 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
		 0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
		 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00),
	DCS_SHORT(10, MIPI_DCS_EXIT_SLEEP_MODE),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0x35, 0x00),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0x2a, 0x00, 0x00, 0x04, 0x37),
	DCS_LONG(0, 0x2b, 0x00, 0x00, 0x09, 0x5f),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x05),
	DCS_LONG(0, 0xb7, 0x13),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x01),
	DCS_LONG(0, 0xb7, 0x53),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x06),
	DCS_LONG(0, 0xb7, 0x01),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xdf, 0x83),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x0a),
	DCS_LONG(0, 0xd5, 0x05),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x02),
	DCS_LONG(0, 0xec, 0x00, 0xc2, 0xc2, 0x42),
	DCS_LONG(0, 0xb0, 0x0d),
	DCS_LONG(0, 0xec, 0x19),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xfc, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x01),
	DCS_LONG(0, 0xe4, 0xa6, 0xc3, 0x42),
	DCS_LONG(0, 0xe9,
		 0x11, 0x75, 0xa6, 0xc3, 0x42, 0x96, 0x2f, 0x58,
		 0x96, 0x2f, 0x58, 0x00, 0x32, 0x32),
	DCS_LONG(0, 0xfc, 0xa5, 0xa5),
	DCS_LONG(0, 0x53, 0x20),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0x60, 0x00),
	DCS_LONG(60, 0xf0, 0xa5, 0xa5),
	DCS_SHORT(0, MIPI_DCS_SET_DISPLAY_ON),
};

/* The 19863 panel uses a different AOD level and a full screen-on exit. */
static const struct sofef03f_cmd sofef03f_lp1[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE_PARAM, 33, 1, (const u8[]){ MIPI_DCS_SET_DISPLAY_OFF } },
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x0a),
	DCS_LONG(0, 0xd5, 0x06),
	DCS_LONG(0, 0xee, 0x00),
	DCS_LONG(0, 0x60, 0x00),
	DCS_LONG(0, 0x53, 0x23),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_SHORT(0, MIPI_DCS_SET_DISPLAY_ON),
};

static const struct sofef03f_cmd sofef03f_nolp[] = {
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0x53, 0x20),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
};

static const struct sofef03f_cmd sofef03f_tmo_nolp[] = {
	{ MIPI_DSI_DCS_SHORT_WRITE_PARAM, 33, 1, (const u8[]){ MIPI_DCS_SET_DISPLAY_OFF } },
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x0a),
	DCS_LONG(0, 0xd5, 0x05),
	DCS_LONG(0, 0x60, 0x00),
	DCS_LONG(0, 0x53, 0x20),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_SHORT(0, MIPI_DCS_SET_DISPLAY_ON),
};

static int sofef03f_send(struct sofef03f *ctx, const struct sofef03f_cmd *cmds,
			 size_t count, u16 flags)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	static const u8 tmo_aod[] = { 0x53, 0x22 };
	static const u8 rate_90hz[] = { 0x60, 0x10 };
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.flags = flags,
	};
	unsigned int i;
	ssize_t ret;

	if (!dsi->host->ops->transfer)
		return -EOPNOTSUPP;

	for (i = 0; i < count; i++) {
		const struct sofef03f_cmd *cmd = &cmds[i];

		msg.type = cmd->type;
		msg.tx_buf = cmd->data;
		if (ctx->high_refresh && cmd->len == sizeof(rate_90hz) &&
		    cmd->data[0] == rate_90hz[0])
			msg.tx_buf = rate_90hz;
		if (ctx->tmo && cmds == sofef03f_lp1 && cmd->len == sizeof(tmo_aod) &&
		    cmd->data[0] == tmo_aod[0])
			msg.tx_buf = tmo_aod;
		msg.tx_len = cmd->len;
		ret = dsi->host->ops->transfer(dsi->host, &msg);
		if (ret < 0)
			return ret;
		if (ret < cmd->len)
			return -EIO;
		if (cmd->delay_ms)
			msleep(cmd->delay_ms);
	}

	return 0;
}

static const struct sofef03f_cmd sofef03f_fod_on[] = {
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x05),
	DCS_LONG(0, 0xb7, 0x13),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x01),
	DCS_LONG(0, 0xb7, 0x5b),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DCS_LONG(0, 0x53, 0xe0),
	DCS_LONG(0, 0x51, 0x01, 0x84),
	DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DCS_LONG(0, 0xb0, 0x01),
	DCS_LONG(0, 0xb7, 0x53),
	DCS_LONG(0, 0xf0, 0xa5, 0xa5),
};

struct sofef03f_alpha {
	u16 level;
	u8 alpha;
};

static const struct sofef03f_alpha sofef03f_curve[] = {
	{ 0, 255 }, { 1, 241 }, { 2, 236 }, { 3, 234 }, { 4, 232 },
	{ 6, 230 }, { 10, 225 }, { 20, 215 }, { 30, 208 }, { 45, 197 },
	{ 70, 184 }, { 100, 175 }, { 150, 160 }, { 227, 142 }, { 300, 128 },
	{ 400, 115 }, { 500, 100 }, { 600, 82 }, { 800, 66 }, { 1023, 30 },
};

/* 19863 uses a longer calibration curve even though DBV stops at 1023. */
static const struct sofef03f_alpha sofef03f_tmo_curve[] = {
	{ 0, 255 }, { 2, 239 }, { 4, 234 }, { 6, 233 }, { 8, 229 },
	{ 10, 227 }, { 20, 224 }, { 40, 216 }, { 60, 208 }, { 90, 205 },
	{ 140, 197 }, { 200, 185 }, { 300, 174 }, { 450, 159 }, { 600, 147 },
	{ 800, 122 }, { 1000, 103 }, { 1200, 82 }, { 1400, 73 }, { 1600, 60 },
	{ 1800, 47 }, { 2047, 30 },
};

/* The dim layer has to cover the first frame, which precedes the backlight. */
static bool sofef03f_lit(const struct sofef03f *ctx)
{
	return ctx->brightness || ctx->waking;
}

static int sofef03f_dim_alpha(void *data, enum msm_dpu_fingerprint_scene scene)
{
	struct sofef03f *ctx = data;
	const struct sofef03f_alpha *curve = ctx->tmo ? sofef03f_tmo_curve : sofef03f_curve;
	unsigned int count = ctx->tmo ? ARRAY_SIZE(sofef03f_tmo_curve) : ARRAY_SIZE(sofef03f_curve);
	unsigned int i;

	guard(mutex)(&ctx->io_lock);
	if (scene == MSM_DPU_FINGERPRINT_DOZE && ctx->power == MSM_DPU_PANEL_OFF)
		return -EPIPE;

	for (i = 1; i < count; i++) {
		int x = ctx->brightness - curve[i - 1].level;
		int width = curve[i].level - curve[i - 1].level;
		int drop = curve[i - 1].alpha - curve[i].alpha;

		if (x > width)
			continue;

		/* Both panel calibrations include the OnePlus quadratic correction. */
		return curve[i - 1].alpha - DIV_ROUND_CLOSEST(x * drop, width) -
		       2 * x * (width - x) / (drop * width);
	}

	return curve[count - 1].alpha;
}

static int sofef03f_fod_off(struct sofef03f *ctx)
{
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	if (ctx->fod == SOFEF03F_FOD_OFF)
		return 0;

	/* The normal and doze fingerprint exits both use the three NOLP packets. */
	ctx->fod = SOFEF03F_FOD_RESTORE;
	ret = sofef03f_send(ctx, sofef03f_nolp, ARRAY_SIZE(sofef03f_nolp), 0);
	if (!ret && ctx->power == MSM_DPU_PANEL_ON)
		ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, ctx->brightness);
	if (ret < 0) {
		mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, 0);
		return ret;
	}

	ctx->fod = SOFEF03F_FOD_OFF;
	return 0;
}

static int sofef03f_fod_hbm(void *data, enum msm_dpu_fingerprint_scene scene, bool enable)
{
	struct sofef03f *ctx = data;
	bool doze = scene == MSM_DPU_FINGERPRINT_DOZE;
	int ret;

	guard(mutex)(&ctx->panel.follower_lock);
	if (enable && !gf9508_panel_sensor_available_locked(&ctx->panel))
		return -ENODEV;

	guard(mutex)(&ctx->io_lock);
	if (!enable) {
		if (!doze && ctx->brightness)
			samsung_oneplus_wait_te(ctx->connector, 0);
		return sofef03f_fod_off(ctx);
	}

	if (ctx->power == MSM_DPU_PANEL_OFF ||
	    (doze && ctx->power == MSM_DPU_PANEL_ON) ||
	    (!doze && (ctx->power != MSM_DPU_PANEL_ON || !sofef03f_lit(ctx))))
		return -EPIPE;
	if (ctx->fod == SOFEF03F_FOD_ON)
		return 0;

	if (ctx->fod == SOFEF03F_FOD_RESTORE) {
		ret = sofef03f_fod_off(ctx);
		if (ret)
			return ret;
	}

	if (!doze && ctx->brightness)
		samsung_oneplus_wait_te(ctx->connector, 5500);

	ctx->fod = SOFEF03F_FOD_ON;
	ret = sofef03f_send(ctx, sofef03f_fod_on, ARRAY_SIZE(sofef03f_fod_on), 0);
	if (ret)
		sofef03f_fod_off(ctx);
	return ret;
}

static void sofef03f_fod_ready(void *data, bool ready)
{
	struct sofef03f *ctx = data;

	guard(mutex)(&ctx->panel.follower_lock);
	guard(mutex)(&ctx->io_lock);
	ready = ready && ctx->fod == SOFEF03F_FOD_ON && ctx->power != MSM_DPU_PANEL_OFF &&
		(ctx->power != MSM_DPU_PANEL_ON || ctx->brightness);
	gf9508_report_display_ready_locked(&ctx->panel, ready);
}

static bool sofef03f_dim_requested(void *data)
{
	return samsung_oneplus_fod_dim_requested();
}

static const struct msm_dpu_fingerprint_panel_ops sofef03f_fod_ops = {
	.dim_requested = sofef03f_dim_requested,
	.read_dim_alpha = sofef03f_dim_alpha,
	.set_hbm = sofef03f_fod_hbm,
	.report_ready = sofef03f_fod_ready,
};

static void sofef03f_power_off(struct sofef03f *ctx)
{
	gpiod_set_value_cansleep(ctx->vddd, 0);
	gpiod_set_value_cansleep(ctx->reset, 1);
	regulator_disable(ctx->avdd);
	regulator_disable(ctx->vddio);
}

static const struct drm_display_mode sofef03f_modes[] = {
	{
		.clock = (1080 + 52 + 24 + 24) * (2400 + 1208 + 4 + 8) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 52,
		.hsync_end = 1080 + 52 + 24,
		.htotal = 1080 + 52 + 24 + 24,
		.vdisplay = 2400,
		.vsync_start = 2400 + 1208,
		.vsync_end = 2400 + 1208 + 4,
		.vtotal = 2400 + 1208 + 4 + 8,
		.width_mm = 68,
		.height_mm = 145,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		.clock = (1080 + 52 + 24 + 24) * (2400 + 4 + 4 + 8) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 52,
		.hsync_end = 1080 + 52 + 24,
		.htotal = 1080 + 52 + 24 + 24,
		.vdisplay = 2400,
		.vsync_start = 2400 + 4,
		.vsync_end = 2400 + 4 + 4,
		.vtotal = 2400 + 4 + 4 + 8,
		.width_mm = 68,
		.height_mm = 145,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static bool sofef03f_high_refresh(struct drm_connector *connector)
{
	return connector && connector->state && connector->state->crtc &&
	       drm_mode_match(&connector->state->crtc->state->mode, &sofef03f_modes[1],
			      DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK);
}

static int sofef03f_switch_lp(struct sofef03f *ctx, bool entering)
{
	int ret;

	/* LP2 retains the LP1 programming, including any active FOD. */
	if (entering && ctx->power != MSM_DPU_PANEL_ON)
		return 0;

	ret = sofef03f_fod_off(ctx);
	if (ret)
		return ret;

	if (entering)
		return sofef03f_send(ctx, sofef03f_lp1, ARRAY_SIZE(sofef03f_lp1), 0);
	if (ctx->tmo)
		return sofef03f_send(ctx, sofef03f_tmo_nolp, ARRAY_SIZE(sofef03f_tmo_nolp), 0);
	return sofef03f_send(ctx, sofef03f_nolp, ARRAY_SIZE(sofef03f_nolp), 0);
}

static void sofef03f_lp_changed(void *data, enum msm_dpu_panel_power_state state)
{
	struct sofef03f *ctx = data;
	bool entering = state != MSM_DPU_PANEL_ON;
	int ret;

	if (state == MSM_DPU_PANEL_OFF)
		return;

	scoped_guard(mutex, &ctx->io_lock) {
		if (ctx->power == MSM_DPU_PANEL_OFF || ctx->power == state)
			return;

		ret = sofef03f_switch_lp(ctx, entering);
		if (ret) {
			dev_err_ratelimited(&ctx->dsi->dev, "Doze transition failed: %d\n", ret);
			ctx->power = MSM_DPU_PANEL_OFF;
			ctx->fod = SOFEF03F_FOD_OFF;
			msm_dpu_report_panel_dead(ctx->connector);
			return;
		}

		ctx->power = state;
	}

	samsung_oneplus_panel_notify_power(state);
	if (!entering)
		backlight_update_status(ctx->panel.backlight);
}

static const struct msm_dpu_panel_ops sofef03f_panel_ops = {
	.lp_mode_changed = sofef03f_lp_changed,
};

static int sofef03f_prepare(struct drm_panel *panel)
{
	struct sofef03f *ctx = container_of(panel, struct sofef03f, panel);
	int ret;

	if (samsung_oneplus_panel_sleeps_lit(ctx->power))
		return 0;

	ret = regulator_enable(ctx->vddio);
	if (ret)
		return ret;
	msleep(20);

	ret = regulator_enable(ctx->avdd);
	if (ret) {
		regulator_disable(ctx->vddio);
		return ret;
	}

	gpiod_set_value_cansleep(ctx->vddd, 1);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);

	scoped_guard(mutex, &ctx->io_lock)
		ctx->high_refresh = sofef03f_high_refresh(ctx->connector);
	ret = sofef03f_send(ctx, sofef03f_on, ARRAY_SIZE(sofef03f_on), MIPI_DSI_MSG_USE_LPM);
	if (ret) {
		sofef03f_power_off(ctx);
		return ret;
	}

	scoped_guard(mutex, &ctx->io_lock)
		ctx->power = MSM_DPU_PANEL_ON;

	samsung_oneplus_panel_notify_vrefresh(ctx->high_refresh ? 90 : 60);
	samsung_oneplus_panel_notify_power(MSM_DPU_PANEL_ON);
	return 0;
}

static int sofef03f_unprepare(struct drm_panel *panel)
{
	struct sofef03f *ctx = container_of(panel, struct sofef03f, panel);
	struct mipi_dsi_device *dsi = ctx->dsi;

	if (samsung_oneplus_panel_sleeps_lit(ctx->power))
		return 0;

	scoped_guard(mutex, &ctx->io_lock) {
		ctx->power = MSM_DPU_PANEL_OFF;
		ctx->fod = SOFEF03F_FOD_OFF;
		ctx->waking = true;
	}
	gf9508_report_display_ready_locked(panel, false);
	samsung_oneplus_panel_notify_power(MSM_DPU_PANEL_OFF);
	if (mipi_dsi_dcs_set_display_off(dsi) < 0)
		dev_warn(&dsi->dev, "Failed to blank panel\n");
	msleep(20);
	if (mipi_dsi_dcs_enter_sleep_mode(dsi) < 0)
		dev_warn(&dsi->dev, "Failed to enter sleep mode\n");
	msleep(100);
	sofef03f_power_off(ctx);

	return 0;
}

static void sofef03f_disconnect(struct sofef03f *ctx)
{
	struct drm_connector *connector = ctx->connector;
	struct drm_device *dev;

	lockdep_assert_held(&ctx->connector_lock);
	if (!connector)
		return;

	dev = connector->dev;
	if (ctx->fod_registered)
		samsung_oneplus_unregister_fod(connector);
	if (ctx->registered)
		msm_dpu_unregister_panel_ops(connector);
	ctx->registered = false;
	ctx->fod_registered = false;
	scoped_guard(mutex, &ctx->io_lock)
		ctx->connector = NULL;
	drm_connector_put(connector);
	drm_dev_put(dev);
}

static void sofef03f_stop(void *data)
{
	struct sofef03f *ctx = data;

	guard(mutex)(&ctx->connector_lock);
	ctx->stopping = true;
	sofef03f_disconnect(ctx);
}

/* DPU callbacks take follower_lock. Never register from prepare/unprepare. */
static void sofef03f_connect(struct sofef03f *ctx, struct drm_connector *connector)
{
	int ret;

	guard(mutex)(&ctx->connector_lock);
	if (ctx->stopping)
		return;
	if (ctx->connector != connector) {
		sofef03f_disconnect(ctx);
		drm_dev_get(connector->dev);
		drm_connector_get(connector);
		scoped_guard(mutex, &ctx->io_lock)
			ctx->connector = connector;
	}

	if (!ctx->registered) {
		ret = msm_dpu_register_panel_ops(connector, &sofef03f_panel_ops, ctx);
		if (ret) {
			dev_warn_ratelimited(&ctx->dsi->dev, "Doze unavailable: %d\n", ret);
			return;
		}
		ctx->registered = true;
	}
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD) && !ctx->fod_registered) {
		ret = samsung_oneplus_register_fod(connector, &sofef03f_fod_ops, ctx);
		if (ret)
			dev_warn_ratelimited(&ctx->dsi->dev, "Fingerprint unavailable: %d\n", ret);
		else
			ctx->fod_registered = true;
	}
}

static int sofef03f_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct sofef03f *ctx = container_of(panel, struct sofef03f, panel);
	struct drm_display_mode *mode;
	unsigned int i;

	sofef03f_connect(ctx, connector);
	for (i = 0; i < ARRAY_SIZE(sofef03f_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &sofef03f_modes[i]);
		if (!mode)
			break;
		mode->flags |= connector->dev->mode_config.extra_mode_flags &
			       DRM_MODE_FLAG_CMD_MODE_PANEL;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = sofef03f_modes[0].width_mm;
	connector->display_info.height_mm = sofef03f_modes[0].height_mm;
	return i;
}

static const struct drm_panel_funcs sofef03f_funcs = {
	.prepare = sofef03f_prepare,
	.unprepare = sofef03f_unprepare,
	.get_modes = sofef03f_get_modes,
};

static int sofef03f_set_brightness(struct backlight_device *bl)
{
	struct sofef03f *ctx = bl_get_data(bl);
	bool dark;

	guard(mutex)(&ctx->io_lock);
	if (backlight_is_blank(bl))
		return 0;

	dark = !ctx->brightness;
	ctx->brightness = backlight_get_brightness(bl);
	if (ctx->power != MSM_DPU_PANEL_ON)
		return 0;
	if (ctx->brightness && (ctx->waking || dark)) {
		ctx->waking = false;
		if (ctx->fod == SOFEF03F_FOD_ON || samsung_oneplus_fod_dim_requested())
			samsung_oneplus_fod_refresh();
	}
	if (ctx->fod == SOFEF03F_FOD_RESTORE ||
	    (!sofef03f_lit(ctx) && ctx->fod == SOFEF03F_FOD_ON))
		return sofef03f_fod_off(ctx);
	if (ctx->fod == SOFEF03F_FOD_ON)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, ctx->brightness);
}

static const struct backlight_ops sofef03f_bl_ops = {
	.update_status = sofef03f_set_brightness,
};

static int sofef03f_probe(struct mipi_dsi_device *dsi)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = 1023,
		.brightness = 320,
		.power = BACKLIGHT_POWER_OFF,
	};
	struct device *dev = &dsi->dev;
	u32 project;
	struct sofef03f *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct sofef03f, panel, &sofef03f_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "Missing VDDIO\n");

	ret = regulator_set_load(ctx->vddio, 62000);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set VDDIO load\n");

	ctx->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ctx->avdd))
		return dev_err_probe(dev, PTR_ERR(ctx->avdd), "Missing AVDD\n");

	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "Missing reset GPIO\n");

	ctx->vddd = devm_gpiod_get(dev, "vddd", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->vddd))
		return dev_err_probe(dev, PTR_ERR(ctx->vddd), "Missing VDDD GPIO\n");

	mutex_init(&ctx->io_lock);
	mutex_init(&ctx->connector_lock);
	ctx->brightness = props.brightness;
	ctx->tmo = !of_property_read_u32(of_root, "oplus,dtsi_no", &project) &&
		   project == 19863;
	ctx->dsi = dsi;
	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight =
		devm_backlight_device_register(dev, "panel0-backlight", dev, ctx,
					       &sofef03f_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 30;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, sofef03f_stop, ctx);
}

static const struct of_device_id sofef03f_of_match[] = {
	{ .compatible = "samsung,sofef03f-oneplus-7t" },
	{ }
};
MODULE_DEVICE_TABLE(of, sofef03f_of_match);

static struct mipi_dsi_driver sofef03f_driver = {
	.probe = sofef03f_probe,
	.driver = {
		.name = "panel-samsung-sofef03f",
		.of_match_table = sofef03f_of_match,
	},
};
module_mipi_dsi_driver(sofef03f_driver);

MODULE_DESCRIPTION("Samsung SOFEF03F AMOLED panel for the OnePlus 7T");
MODULE_LICENSE("GPL");
