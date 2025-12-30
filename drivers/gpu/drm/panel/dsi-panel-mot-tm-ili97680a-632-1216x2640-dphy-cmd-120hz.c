// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/backlight.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_modes.h>
#include <linux/delay.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>

#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>
#include <video/of_videomode.h>
#include <video/videomode.h>

#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>


#if 0
#define AOD_AREA_IZE 1080
#define AOD_Y_START_MIN 336
#define AOD_Y_START_MAX 744
#define AOD_Y_START_STEP_MIN 4
#endif

#define CONFIG_MTK_PANEL_EXT
#if defined(CONFIG_MTK_PANEL_EXT)
#include "../mediatek/mediatek_v2/mtk_panel_ext.h"
#include "../mediatek/mediatek_v2/mtk_drm_graphics_base.h"
#endif
#include "../mediatek/mediatek_v2/mtk_dsi.h"

#include "include/dsi-panel-mot-csot-nt37706-667-1220x2712-dphy-vdo-120hz-lhbm-alpha.h"
#include "include/dsi-panel-mot-csot-nt37706-667-1220x2712-dphy-vdo-120hz-lhbm-alpha_v4.h"
//#include "../../../misc/mediatek/gate_ic/gate_i2c.h"

/* enable this to check panel self -bist pattern */
/* #define PANEL_BIST_PATTERN */
/****************TPS65132***********/
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
//#include "lcm_i2c.h"

enum panel_version{
	PANEL_V1 = 1,
	PANEL_V2,
	PANEL_V3,
};

struct lcm {
	struct device *dev;
	struct drm_panel panel;
	struct backlight_device *backlight;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bias_pos;
	struct gpio_desc *bias_neg;
	bool prepared;
	bool enabled;

	int error;

	bool lhbm_en;
	atomic_t hbm_mode;
	atomic_t dc_mode;
	atomic_t apl_mode;
	atomic_t current_bl;
	atomic_t current_fps;
	atomic_t pcd_mode;
	atomic_t pcd_status;
	atomic_t doze_enable;
	enum panel_version version;
	u64 pcd_check_last_timestamp;
	int panel_prepare_count;
};

static struct lcm *g_ctx = NULL;

#define lcm_dcs_write_seq(ctx, seq...)                                         \
	({                                                                     \
		const u8 d[] = { seq };                                        \
		BUILD_BUG_ON_MSG(ARRAY_SIZE(d) > 64,                           \
				 "DCS sequence too big for stack");            \
		lcm_dcs_write(ctx, d, ARRAY_SIZE(d));                          \
	})

#define lcm_dcs_write_seq_static(ctx, seq...)  \
({\
	static const u8 d[] = { seq };\
	lcm_dcs_write(ctx, d, ARRAY_SIZE(d));\
})

#define APL_THRESHOLD 15413 /* Brightness threshold to trigger APL */

static inline struct lcm *panel_to_lcm(struct drm_panel *panel)
{
	return container_of(panel, struct lcm, panel);
}

#ifdef PANEL_SUPPORT_READBACK
static int lcm_dcs_read(struct lcm *ctx, u8 cmd, void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;

	if (ctx->error < 0)
		return 0;

	ret = mipi_dsi_dcs_read(dsi, cmd, data, len);
	if (ret < 0) {
		dev_info(ctx->dev, "error %d reading dcs seq:(%#x)\n", ret,
			 cmd);
		ctx->error = ret;
	}

	return ret;
}

static void lcm_panel_get_data(struct lcm *ctx)
{
	u8 buffer[3] = { 0 };
	static int ret;

	pr_info("%s+\n", __func__);

	if (ret == 0) {
		ret = lcm_dcs_read(ctx, 0x0A, buffer, 1);
		pr_info("%s  0x%08x\n", __func__, buffer[0] | (buffer[1] << 8));
		dev_info(ctx->dev, "return %d data(0x%08x) to dsi engine\n",
			ret, buffer[0] | (buffer[1] << 8));
	}
}
#endif

static void lcm_dcs_write(struct lcm *ctx, const void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;
	char *addr;

	if (ctx->error < 0)
		return;

	addr = (char *)data;
	if ((int)*addr < 0xB0)
		ret = mipi_dsi_dcs_write_buffer(dsi, data, len);
	else
		ret = mipi_dsi_generic_write(dsi, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %zd writing seq: %ph\n", ret, data);
		ctx->error = ret;
	}
}

static void lcm_panel_init(struct lcm *ctx)
{
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x08);
	lcm_dcs_write_seq_static(ctx, 0xC8, 0x62);

	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x21);
	lcm_dcs_write_seq_static(ctx, 0xA4, 0x38);

	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x23);
	lcm_dcs_write_seq_static(ctx, 0x85, 0x15);

	/* 1bit esd check */
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x06);
	lcm_dcs_write_seq_static(ctx, 0xC6, 0x01);
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x08);
	lcm_dcs_write_seq_static(ctx, 0xD2, 0x01);
	lcm_dcs_write_seq_static(ctx, 0xD3, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xED, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);
	lcm_dcs_write_seq_static(ctx, 0xEE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF);

	/* pcd start */
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x4B);
	lcm_dcs_write_seq_static(ctx, 0xEE, 0x10);
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x1C);
	lcm_dcs_write_seq_static(ctx, 0xD3, 0x41);
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x03);
	lcm_dcs_write_seq_static(ctx, 0xBD, 0xD1);
	lcm_dcs_write_seq_static(ctx, 0xBB, 0x52);

	/* normal setting */
	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x5E, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x60, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x61, 0x02);
	lcm_dcs_write_seq_static(ctx, 0x6D, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x35, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x53, 0x20);
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00, 0x00, 0x00, 00);
	lcm_dcs_write_seq_static(ctx, 0x11);
	usleep_range(120 * 1000, 121 * 1000);
	lcm_dcs_write_seq_static(ctx, 0x29);
	usleep_range(20 * 1000, 21 * 1000);

	atomic_set(&ctx->hbm_mode, 0);
	atomic_set(&ctx->dc_mode, 0);
	atomic_set(&ctx->apl_mode, 0);
	atomic_set(&ctx->current_bl, 0);

	pr_info("%s-\n", __func__);
}

static int lcm_disable(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	if (!ctx->enabled)
		return 0;

	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_POWERDOWN;
		backlight_update_status(ctx->backlight);
	}

	ctx->enabled = false;

	return 0;
}

static int gate_ic_Power_on(struct drm_panel *panel, int enabled)
{
	struct lcm *ctx = panel_to_lcm(panel);
	bool gpio_status;
	struct gpio_desc *pm_en_pin;
	int i;
	pr_info("%s+ enable %d\n", __func__, enabled);
	gpio_status = enabled ? 1:0;
	if (gpio_status) {
		for (i=0; i < 3; i++) {
			pm_en_pin = NULL;
			pm_en_pin = devm_gpiod_get_index(ctx->dev, "pm-enable", i, GPIOD_OUT_HIGH);
			if (IS_ERR(pm_en_pin)) {
				pr_err("cannot get bias-gpios %d %ld\n", i, PTR_ERR(pm_en_pin));
				return PTR_ERR(pm_en_pin);
			}
			gpiod_set_value(pm_en_pin, gpio_status);
			devm_gpiod_put(ctx->dev, pm_en_pin);
			usleep_range(1000, 1001);
		}
	} else {
		for (i=2; i >=0; i--) {
			pm_en_pin = NULL;
			pm_en_pin = devm_gpiod_get_index(ctx->dev, "pm-enable", i, GPIOD_OUT_LOW);
			if (IS_ERR(pm_en_pin)) {
				pr_err("cannot get bias-gpios %d %ld\n", i, PTR_ERR(pm_en_pin));
				return PTR_ERR(pm_en_pin);
			}
			gpiod_set_value(pm_en_pin, gpio_status);
			devm_gpiod_put(ctx->dev, pm_en_pin);
			usleep_range(1000, 1001);
		}
	}
	return 0;
}

static int lcm_unprepare(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);


	pr_info("%s+\n", __func__);
	if (!ctx->prepared)
		return 0;

	lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x28);
	usleep_range(20 * 1000, 21 * 1000);
	lcm_dcs_write_seq_static(ctx, 0x10);
	usleep_range(190 * 1000, 191 * 1000);

	ctx->error = 0;
	ctx->prepared = false;

	return 0;
}

static int lcm_prepare(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);
	int ret;

	pr_info("%s+\n", __func__);
	if (ctx->prepared)
		return 0;

	// lcd reset L->H -> L -> L
	ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_LOW);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(21000, 21001);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(1000, 1001);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(1000, 1001);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(21000, 21001);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);
	// end

	lcm_panel_init(ctx);

	ret = ctx->error;
	if (ret < 0) goto error;

	ctx->prepared = true;
#ifdef PANEL_SUPPORT_READBACK
	lcm_panel_get_data(ctx);
#endif

	atomic_set(&ctx->hbm_mode, 0);
	atomic_set(&ctx->dc_mode, 0);
	atomic_set(&ctx->apl_mode, 0);
	atomic_set(&ctx->current_bl, 0);
	atomic_set(&ctx->pcd_mode, 0);
	ctx->panel_prepare_count++;

	pr_info("%s-\n", __func__);
	return ret;
error:
	lcm_unprepare(panel);
	return ret;
}

static int lcm_enable(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	if (ctx->enabled)
		return 0;

	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_UNBLANK;
		backlight_update_status(ctx->backlight);
	}

	ctx->enabled = true;

	return 0;
}

#define HFP (26)
#define HSA (3)
#define HBP (25)
#define HACT (1216)
#define VFP (88)
#define VSA (2)
#define VBP (22)
#define VACT (2640)
#define PLL_CLOCK (220)


static const struct drm_display_mode mode_120hz = {
	.clock		= 419405,
	.hdisplay	= HACT,
	.hsync_start	= HACT + HFP,
	.hsync_end	= HACT + HFP + HSA,
	.htotal		= HACT + HFP + HSA + HBP,
	.vdisplay	= VACT,
	.vsync_start	= VACT + VFP,
	.vsync_end	= VACT + VFP + VSA,
	.vtotal		= VACT + VFP + VSA + VBP,
};

static const struct drm_display_mode mode_90hz = {
	.clock		= 314554,
	.hdisplay	= HACT,
	.hsync_start	= HACT + HFP,
	.hsync_end	= HACT + HFP + HSA,
	.htotal		= HACT + HFP + HSA + HBP,
	.vdisplay	= VACT,
	.vsync_start	= VACT + VFP,
	.vsync_end	= VACT + VFP + VSA,
	.vtotal		= VACT + VFP + VSA + VBP,
};

static const struct drm_display_mode mode_60hz = {
	.clock		= 209703,
	.hdisplay	= HACT,
	.hsync_start	= HACT + HFP,
	.hsync_end	= HACT + HFP + HSA,
	.htotal		= HACT + HFP + HSA + HBP,
	.vdisplay	= VACT,
	.vsync_start	= VACT + VFP,
	.vsync_end	= VACT + VFP + VSA,
	.vtotal		= VACT + VFP + VSA + VBP,
};

#if defined(CONFIG_MTK_PANEL_EXT)
static struct mtk_panel_params ext_params_120hz = {
	.dyn_fps = {
		.switch_en = 1,
		.vact_timing_fps = 120,
		.data_rate = 1012,
	},
	.data_rate = 1012,
	.cust_esd_check = 1,
	.esd_check_enable = 1,
	.esd_check_period = 8000,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A,
		.count = 1,
		.para_list[0] = 0x9C,
	},
	.lcm_color_mode = MTK_DRM_COLOR_MODE_DISPLAY_P3,
	.physical_width_um = 67120,
	.physical_height_um = 145730,
	.lp_perline_en = 1,
	.vdo_per_frame_lp_enable = 1,
	.output_mode = MTK_PANEL_DSC_SINGLE_PORT,
	.dsc_param_load_mode = 0, //0: default flow; 1: key param only; 2: full control
	.dsc_params = {
		.enable = 1,
		.ver = 18,
		.slice_mode = 1,
		.rgb_swap = 0,
		.dsc_cfg = 40,
		.rct_on = 1,
		.bit_per_channel = 10,
		.dsc_line_buf_depth = 11,
		.bp_enable = 1,
		.bit_per_pixel = 128,
		.pic_height = 2640,
		.pic_width = 1216,
		.slice_height = 20,
		.slice_width = 608,
		.chunk_size = 608,
		.xmit_delay = 512,
		.dec_delay = 586,
		.scale_value = 32,
		.increment_interval = 495,
		.decrement_interval = 8,
		.line_bpg_offset = 13,
		.nfl_bpg_offset = 1402,
		.slice_bpg_offset = 1147,
		.initial_offset = 6144,
		.final_offset = 4320,
		.flatness_minqp = 7,
		.flatness_maxqp = 16,
		.rc_model_size = 8192,
		.rc_edge_factor = 6,
		.rc_quant_incr_limit0 = 15,
		.rc_quant_incr_limit1 = 15,
		.rc_tgt_offset_hi = 3,
		.rc_tgt_offset_lo = 3,
	},
	.lfr_enable = 0,
	.lfr_minimum_fps = 60,

	.panel_cellid_reg = 0x80,
	.panel_cellid_len = 23,
	.panel_cellid_esd_dis =1,
	.panel_cellid_read_max =1,
	.page_pre_table = {
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x55},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x1D},
	},
	.page_read_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x03, 0xFD, 0x00, 0x81},
	},
	.page_post_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x00},
	},

	.pcd_params = {
		.check_en = 1,
		.reg_rlen = 1,
		.reg = 0xC5,
		.reg_read_delay_ms = 0,
	},

	.panel_ver = 1,
	.panel_name = "tm_ili97680a_632_1216_2640",
	.panel_supplier = "tm-ili97680a",

	.check_panel_feature = 1,
};

static struct mtk_panel_params ext_params_90hz = {
	.dyn_fps = {
		.switch_en = 1,
		.vact_timing_fps = 90,
		.data_rate = 762,
	},
	.data_rate = 762,
	.cust_esd_check = 1,
	.esd_check_enable = 1,
	.esd_check_period = 8000,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A,
		.count = 1,
		.para_list[0] = 0x9C,
	},
	.lcm_color_mode = MTK_DRM_COLOR_MODE_DISPLAY_P3,
	.physical_width_um = 67120,
	.physical_height_um = 145730,
	.lp_perline_en = 1,
	.vdo_per_frame_lp_enable = 1,
	.output_mode = MTK_PANEL_DSC_SINGLE_PORT,
	.dsc_param_load_mode = 0, //0: default flow; 1: key param only; 2: full control
	.dsc_params = {
		.enable = 1,
		.ver = 18,
		.slice_mode = 1,
		.rgb_swap = 0,
		.dsc_cfg = 40,
		.rct_on = 1,
		.bit_per_channel = 10,
		.dsc_line_buf_depth = 11,
		.bp_enable = 1,
		.bit_per_pixel = 128,
		.pic_height = 2640,
		.pic_width = 1216,
		.slice_height = 20,
		.slice_width = 608,
		.chunk_size = 608,
		.xmit_delay = 512,
		.dec_delay = 586,
		.scale_value = 32,
		.increment_interval = 495,
		.decrement_interval = 8,
		.line_bpg_offset = 13,
		.nfl_bpg_offset = 1402,
		.slice_bpg_offset = 1147,
		.initial_offset = 6144,
		.final_offset = 4320,
		.flatness_minqp = 7,
		.flatness_maxqp = 16,
		.rc_model_size = 8192,
		.rc_edge_factor = 6,
		.rc_quant_incr_limit0 = 15,
		.rc_quant_incr_limit1 = 15,
		.rc_tgt_offset_hi = 3,
		.rc_tgt_offset_lo = 3,
	},
	.lfr_enable = 0,
	.lfr_minimum_fps = 60,

	.panel_cellid_reg = 0x80,
	.panel_cellid_len = 23,
	.panel_cellid_esd_dis =1,
	.panel_cellid_read_max =1,
	.page_pre_table = {
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x55},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x1D},
	},
	.page_read_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x03, 0xFD, 0x00, 0x81},
	},
	.page_post_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x00},
	},

	.pcd_params = {
		.check_en = 1,
		.reg_rlen = 1,
		.reg = 0xC5,
		.reg_read_delay_ms = 0,
	},

	.panel_ver = 1,
	.panel_name = "tm_ili97680a_632_1216_2640",
	.panel_supplier = "tm-ili97680a",

	.check_panel_feature = 1,
};

static struct mtk_panel_params ext_params_60hz = {
	.dyn_fps = {
		.switch_en = 1,
		.vact_timing_fps = 60,
		.data_rate = 502,
	},
	.data_rate = 502,
	.cust_esd_check = 1,
	.esd_check_enable = 1,
	.esd_check_period = 8000,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A,
		.count = 1,
		.para_list[0] = 0x9C,
	},
	.lcm_color_mode = MTK_DRM_COLOR_MODE_DISPLAY_P3,
	.physical_width_um = 67120,
	.physical_height_um = 145730,
	.lp_perline_en = 1,
	.vdo_per_frame_lp_enable = 1,
	.output_mode = MTK_PANEL_DSC_SINGLE_PORT,
	.dsc_param_load_mode = 0, //0: default flow; 1: key param only; 2: full control
	.dsc_params = {
		.enable = 1,
		.ver = 18,
		.slice_mode = 1,
		.rgb_swap = 0,
		.dsc_cfg = 40,
		.rct_on = 1,
		.bit_per_channel = 10,
		.dsc_line_buf_depth = 11,
		.bp_enable = 1,
		.bit_per_pixel = 128,
		.pic_height = 2640,
		.pic_width = 1216,
		.slice_height = 20,
		.slice_width = 608,
		.chunk_size = 608,
		.xmit_delay = 512,
		.dec_delay = 586,
		.scale_value = 32,
		.increment_interval = 495,
		.decrement_interval = 8,
		.line_bpg_offset = 13,
		.nfl_bpg_offset = 1402,
		.slice_bpg_offset = 1147,
		.initial_offset = 6144,
		.final_offset = 4320,
		.flatness_minqp = 7,
		.flatness_maxqp = 16,
		.rc_model_size = 8192,
		.rc_edge_factor = 6,
		.rc_quant_incr_limit0 = 15,
		.rc_quant_incr_limit1 = 15,
		.rc_tgt_offset_hi = 3,
		.rc_tgt_offset_lo = 3,
	},
	.lfr_enable = 0,
	.lfr_minimum_fps = 60,

	.panel_cellid_reg = 0x80,
	.panel_cellid_len = 23,
	.panel_cellid_esd_dis =1,
	.panel_cellid_read_max =1,
	.page_pre_table = {
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x55},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x1D},
	},
	.page_read_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x03, 0xFD, 0x00, 0x81},
	},
	.page_post_table = {
		{0x39, 0x03, 0xFD, 0x00, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x08},
		{0x15, 0x02, 0xB0, 0x00},
		{0x39, 0x04, 0xFF, 0x5A, 0xA5, 0x00},
	},

	.pcd_params = {
		.check_en = 1,
		.reg_rlen = 1,
		.reg = 0xC5,
		.reg_read_delay_ms = 0,
	},

	.panel_ver = 1,
	.panel_name = "tm_ili97680a_632_1216_2640",
	.panel_supplier = "tm-ili97680a",

	.check_panel_feature = 1,
};

static int panel_ata_check(struct drm_panel *panel)
{
	/* Customer test by own ATA tool */
	return 1;
}

static int lcm_setbacklight_cmdq(void *dsi, dcs_write_gce cb, void *handle,
				 unsigned int level)
{
	struct lcm *ctx = g_ctx;
	char bl_tb[] = {0x51, 0x0A, 0x28};
	char apl_page[] = {0xFF, 0x5A, 0xA5, 0x1E};
	char apl_on[] = {0x80, 0xA9};
	char apl_off[] = {0x80, 0x89};
	char def_page[] = {0xFF, 0x5A, 0xA5, 0x00};
	unsigned int current_bl;

	if (1 == atomic_read(&ctx->hbm_mode)) {
		pr_info("hbm_mode = %d, skip backlight(%d)\n", atomic_read(&ctx->hbm_mode), level);
		atomic_set(&ctx->current_bl, level);
		return 0;
	}

	if (!cb)
		return -1;

	current_bl = atomic_read(&ctx->current_bl);

	if (atomic_read(&ctx->apl_mode) && (level < APL_THRESHOLD)) {
		pr_info("%s: disable DIC APL (BL: %d -> %d)\n", __func__, current_bl, level);
		cb(dsi, handle, apl_page, ARRAY_SIZE(apl_page));
		cb(dsi, handle, apl_off, ARRAY_SIZE(apl_off));
		cb(dsi, handle, def_page, ARRAY_SIZE(def_page));
		atomic_set(&ctx->apl_mode, 0);
	} else if(!(atomic_read(&ctx->apl_mode)) && (level >= APL_THRESHOLD)) {
		pr_info("%s: enable DIC APL (BL: %d -> %d)\n", __func__, current_bl, level);
		cb(dsi, handle, apl_page, ARRAY_SIZE(apl_page));
		cb(dsi, handle, apl_on, ARRAY_SIZE(apl_on));
		cb(dsi, handle, def_page, ARRAY_SIZE(def_page));
		atomic_set(&ctx->apl_mode, 1);
	}

	bl_tb[1] = (level >> 8) & 0x3F;
	bl_tb[2] = level & 0xFF;
	cb(dsi, handle, bl_tb, ARRAY_SIZE(bl_tb));

	if (!(current_bl && level)) {
		char *envp[2];
		char brightness[36];
		struct mtk_dsi * mtk_dsi = (struct mtk_dsi *) dsi;

		snprintf(brightness, 36, "SOURCE=backlight-%u", level);
		envp[0] = brightness;
		envp[1] = NULL;
		kobject_uevent_env(&mtk_dsi->dev->kobj, KOBJ_CHANGE, envp);
		pr_info("backlight changed from %u to %u\n", current_bl, level);
	} else
		pr_debug("backlight changed from %u to %u\n", current_bl, level);

	atomic_set(&ctx->current_bl, level);
	if (!level)
		atomic_set(&ctx->hbm_mode, 0);

	return 0;
}

static int panel_ext_reset(struct drm_panel *panel, int on)
{
	struct lcm *ctx = panel_to_lcm(panel);

	ctx->reset_gpio =
		devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_HIGH);
	gpiod_set_value(ctx->reset_gpio, on);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);

	return 0;
}

struct drm_display_mode *get_mode_by_id(struct drm_connector *connector,
	unsigned int mode)
{
	struct drm_display_mode *m;
	unsigned int i = 0;
	list_for_each_entry(m, &connector->modes, head) {
		if (i == mode)
			return m;
		i++;
	}
	return NULL;
}

static int mtk_panel_ext_param_set(struct drm_panel *panel,
			struct drm_connector *connector, unsigned int mode)
{
	struct mtk_panel_ext *ext = find_panel_ext(panel);
	int ret = 0;
	struct drm_display_mode *m = get_mode_by_id(connector, mode);
	struct lcm *ctx = panel_to_lcm(panel);

	if (drm_mode_vrefresh(m) == 120) {
		ext->params = &ext_params_120hz;
	} else if (drm_mode_vrefresh(m) == 90) {
		ext->params = &ext_params_90hz;
	} else if (drm_mode_vrefresh(m) == 60) {
		ext->params = &ext_params_60hz;
	} else {
		pr_err("%s, errer\n", __func__);
		ret = -EINVAL;
	}

	printk("%s exit current_fps = %d \n",__func__,atomic_read(&ctx->current_fps));
	return ret;
}

static int mtk_panel_ext_param_get(struct drm_panel *panel,
	struct drm_connector *connector,
	struct mtk_panel_params **ext_param,
	unsigned int mode)
{
	int ret = 0;
	struct drm_display_mode *m = get_mode_by_id(connector, mode);

	if (drm_mode_vrefresh(m) == 120)
		*ext_param = &ext_params_120hz;
	else if (drm_mode_vrefresh(m) == 90)
		*ext_param = &ext_params_90hz;
	else if (drm_mode_vrefresh(m) == 60)
		*ext_param = &ext_params_60hz;
	else
		ret = 1;

	return ret;
}

static void mode_switch_to_120(struct drm_panel *panel,
	enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	if (stage == BEFORE_DSI_POWERDOWN) {
		struct lcm *ctx = panel_to_lcm(panel);

		lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x60, 0x00);
		atomic_set(&ctx->current_fps, 120);
	}
}

static void mode_switch_to_90(struct drm_panel *panel,
	enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	if (stage == BEFORE_DSI_POWERDOWN) {
		struct lcm *ctx = panel_to_lcm(panel);

		lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x60, 0x03);
		atomic_set(&ctx->current_fps, 90);
	}
}

static void mode_switch_to_60(struct drm_panel *panel,
	enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	if (stage == BEFORE_DSI_POWERDOWN) {
		struct lcm *ctx = panel_to_lcm(panel);

		lcm_dcs_write_seq_static(ctx, 0xFF, 0x5A, 0xA5, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x60, 0x04);
		atomic_set(&ctx->current_fps, 60);
	}
}

static int mode_switch(struct drm_panel *panel,
		struct drm_connector *connector, unsigned int cur_mode,
		unsigned int dst_mode, enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	int ret = 0;
	int dst_fps = 0;
	struct drm_display_mode *m = get_mode_by_id(connector, dst_mode);

	pr_info("%s cur_mode = %d dst_mode %d\n", __func__, cur_mode, dst_mode);

	dst_fps = m ? drm_mode_vrefresh(m) : -EINVAL;

	if (dst_fps == 60) { /* 60 switch to 120 */
		mode_switch_to_60(panel, stage);
	} else if (dst_fps == 90) { /* 1200 switch to 60 */
		mode_switch_to_90(panel, stage);
	} else if (dst_fps == 120) { /* 1200 switch to 60 */
		mode_switch_to_120(panel, stage);
	} else {
		pr_err("%s, dst_fps %d\n", __func__, dst_fps);
		ret = -EINVAL;
	}
	return ret;
}

static struct mtk_panel_para_table panel_lhbm_on[] = {
	{4, {0xff, 0x5a, 0xa5, 0x1e}},	// Enable SPR for LHBM
	{4, {0xc1, 0x70, 0x9c, 0xc9}},
	{4, {0xff, 0x5a, 0xa5, 0x00}},
	{2, {0x6e, 0x03}},
};

static struct mtk_panel_para_table panel_lhbm_off[] = {
	{4, {0xff, 0x5a, 0xa5, 0x00}},
	{2, {0x6e, 0x00}},
};

static int panel_lhbm_set_cmdq(void *dsi, dcs_grp_write_gce cb, void *handle, uint32_t on, uint32_t bl_level, uint32_t fps)
{
	if (on) {
		cb(dsi, handle, panel_lhbm_on, sizeof(panel_lhbm_on) / sizeof(struct mtk_panel_para_table));

	} else {
		cb(dsi, handle, panel_lhbm_off, sizeof(panel_lhbm_off) / sizeof(struct mtk_panel_para_table));
	}

	return 0;
}

static struct mtk_panel_para_table hbm_on_table[] = {
	{4, {0xFF, 0x5A, 0xA5, 0x1E}},
	{2, {0x80, 0xA9}},
	{4, {0xFF, 0x5A, 0xA5, 0x00}},
	{3, {0x51, 0x3F, 0xFC}},
};

static int panel_hbm_set_cmdq(struct lcm *ctx, void *dsi, dcs_grp_write_gce cb, void *handle, uint32_t hbm_state)
{
	unsigned int level = atomic_read(&ctx->current_bl);
	unsigned int fps = atomic_read(&ctx->current_fps);

	if (hbm_state > 2) return -1;

	pr_info("%s current_fps = %d hbm_state %d", __func__, atomic_read(&ctx->current_fps), hbm_state);

	switch (hbm_state)
	{
		case 0:
			if (ctx->lhbm_en){
				panel_lhbm_set_cmdq(dsi, cb, handle, 0, level,  fps);
			}
			break;
		case 1:
			cb(dsi, handle, hbm_on_table, ARRAY_SIZE(hbm_on_table));
			atomic_set(&ctx->apl_mode , 1);
			break;
		case 2:
			if (ctx->lhbm_en){
				panel_lhbm_set_cmdq(dsi, cb, handle, 1, level,  fps);
			}
			break;
		default:
			break;
	}

	atomic_set(&ctx->hbm_mode, hbm_state);
	return 0;
}
static struct mtk_panel_para_table panel_dc_off[] = {
	{4, {0xFF,0x5A,0xA5,0x08}},
	{2, {0x98,0x02}},
	{4, {0xFF,0x5A,0xA5,0x4F}},
	{2, {0x81,0x02}},
	{2, {0x88,0x78}},
	{4, {0xFF,0x5A,0xA5,0x24}},
	{2, {0x9D,0x0D}},
	{5, {0x91,0x01,0x00,0x23,0x00}},
	{4, {0xFF,0x5A,0xA5,0x23}},
	{2, {0x80,0x50}},
	{2, {0xA6,0xFF}},
	{2, {0xA7,0xF0}},
	{4, {0xFF,0x5A,0xA5,0x24}},
	{2, {0xA2,0x43}},
	{2, {0xA3,0x98}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{3, {0x95,0x10,0x00}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{2, {0xF0,0x01}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x63}},
	{6, {0xF1,0x20,0x20,0x20,0x20,0x20}},
	{6, {0xFE,0x20,0x20,0x20,0x20,0x20}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF2,0xF0,0xF0,0xF0,0xF0,0xF0}},
	{6, {0xFE,0xF0,0xF0,0xF0,0xF0,0xF0}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF3,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF4,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{2, {0xF0,0x00}},
	{4, {0xFF,0x5A,0xA5,0x08}},
	{2, {0x98,0xA6}},
	{4, {0xFF,0x5A,0xA5,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x4F}},
	{2, {0x8B,0x78}},
};

static struct mtk_panel_para_table panel_dc_on[] = {
	{4, {0xFF,0x5A,0xA5,0x08}},
	{2, {0x98,0x02}},
	{4, {0xFF,0x5A,0xA5,0x4F}},
	{2, {0x81,0x02}},
	{2, {0x88,0x78}},
	{4, {0xFF,0x5A,0xA5,0x24}},
	{2, {0x9D,0x8D}},
	{5, {0x91,0x44,0x00,0x56,0x00}},
	{4, {0xFF,0x5A,0xA5,0x23}},
	{2, {0x80,0x90}},
	{2, {0xA6,0xF8}},
	{2, {0xA7,0x00}},
	{4, {0xFF,0x5A,0xA5,0x24}},
	{2, {0xA2,0x00}},
	{2, {0xA3,0x00}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{3, {0x95,0xA0,0xA0}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{2, {0xF0,0x01}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x63}},
	{6, {0xF1,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF2,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF3,0x20,0x20,0x20,0x20,0x20}},
	{6, {0xFE,0x20,0x20,0x20,0x20,0x20}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{6, {0xF4,0xF0,0xF0,0xF0,0xF0,0xF0}},
	{6, {0xFE,0xF0,0xF0,0xF0,0xF0,0xF0}},
	{6, {0xFE,0x00,0x00,0x00,0x00,0x00}},
	{2, {0xFE,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x53}},
	{2, {0xF0,0x00}},
	{4, {0xFF,0x5A,0xA5,0x08}},
	{2, {0x98,0xA6}},
	{4, {0xFF,0x5A,0xA5,0x00}},
	{2, {0x00,0x00}},
	{4, {0xFF,0x5A,0xA5,0x4F}},
	{2, {0x8B,0x78}},
};

static int pane_dc_set_cmdq(struct lcm *ctx, void *dsi, dcs_grp_write_gce cb, void *handle, uint32_t dc_state)
{
	unsigned int para_count = 0;
	struct mtk_panel_para_table *pTable;

	if (dc_state) {
		para_count = sizeof(panel_dc_on) / sizeof(struct mtk_panel_para_table);
		pTable = panel_dc_on;
	} else {
		para_count = sizeof(panel_dc_off) / sizeof(struct mtk_panel_para_table);
		pTable = panel_dc_off;
	}
	cb(dsi, handle, pTable, para_count);
	atomic_set(&ctx->dc_mode, dc_state);
	pr_info("%s: current_fps %d\n", __func__, atomic_read(&ctx->current_fps));
	return 0;
}


static int panel_feature_get(struct drm_panel *panel, struct panel_param_info *param_info){

	struct lcm *ctx = panel_to_lcm(panel);
	int ret = 0;

	switch (param_info->param_idx) {
		case PARAM_CABC:
			break;
		case PARAM_ACL:
			ret = -1;
			break;
		case PARAM_HBM:
			param_info->value = atomic_read(&ctx->hbm_mode);
			break;
		case PARAM_DC:
			param_info->value = atomic_read(&ctx->dc_mode);
			break;
		default:
			ret = -1;
			break;
	}
	return ret;

}

static int panel_feature_set(struct drm_panel *panel, void *dsi,
			      dcs_grp_write_gce cb, void *handle, struct panel_param_info param_info)
{

	struct lcm *ctx = panel_to_lcm(panel);
	int ret = 0;
	if ((!cb) || (!ctx->enabled))
		return -1;
	pr_info("%s: set feature %d to %d\n", __func__, param_info.param_idx, param_info.value);

	switch (param_info.param_idx) {
		case PARAM_CABC:
			break;
		case PARAM_ACL:
			ret = -1;
			break;
		case PARAM_HBM:
			atomic_set(&ctx->hbm_mode, param_info.value);
			panel_hbm_set_cmdq(ctx, dsi, cb, handle, param_info.value);
			break;
		case PARAM_DC:
			pane_dc_set_cmdq(ctx, dsi, cb, handle, param_info.value);
			atomic_set(&ctx->dc_mode, param_info.value);
			break;
		default:
			ret = -1;
			break;
	}
	pr_info("%s: set feature %d to %d success\n", __func__, param_info.param_idx, param_info.value);
	return ret;
}

static struct mtk_panel_para_table panel_pcd_enable[] = {
	{4, {0xFF, 0x5A, 0xA5, 0x03}},
};
static struct mtk_panel_para_table panel_pcd_disable[] = {
	{4, {0xFF, 0x5A, 0xA5, 0x00}},
};

static int panel_pcd_enable_cmdq(struct drm_panel *panel, void *dsi,
			      dcs_grp_write_gce cb, void *handle, bool en)
{
	unsigned int para_count = 0;
	struct mtk_panel_para_table *pTable;

	if (!cb)
		return -1;

	if(en){
		para_count = sizeof(panel_pcd_enable) / sizeof(struct mtk_panel_para_table);
		pTable = panel_pcd_enable;
	} else {
		para_count = sizeof(panel_pcd_disable) / sizeof(struct mtk_panel_para_table);
		pTable = panel_pcd_disable;
	}

	cb(dsi, handle, pTable, para_count);

	pr_info("%s: set panel pcd to %d success\n", __func__, en);
	return 0;
}

static int panel_pcd_status_get(struct drm_panel *panel, int* status)
{
	struct lcm *ctx = panel_to_lcm(panel);
	*status = atomic_read(&ctx->pcd_status);
	return 0;
}

#define PCD_REG_VALUE_MAX 0x52
#define PCD_REG_VALUE_MIN 0x00
#define PCD_CHECK_INTERVAL_MINS 480
#define PANEL_PREPARE_INTERVAL 20
bool panel_check_pcd_read_valid(struct drm_panel *panel, bool force_get)
{
	struct lcm *ctx = panel_to_lcm(panel);
	ktime_t cur_ktime;
	struct timespec64 cur_ts;

	if(!ctx->prepared) {
		pr_info("%s: pcd reg support when screen on, skip and return\n", __func__);
		return 0;
	}

	if(force_get) {
		pr_info("%s: force_get is true, pcd_read is valid\n", __func__);
		return 1;
	}

	if(ctx->panel_prepare_count < PANEL_PREPARE_INTERVAL) {
		pr_info("%s: fpanel_prepare_count %d < %d, skip and return\n", __func__, ctx->panel_prepare_count, PANEL_PREPARE_INTERVAL);
		return 0;
	}

	if(ctx->pcd_check_last_timestamp == 0) {
		pr_info("%s: first time, pcd_read is valid\n", __func__);
		return 1;
	}

	cur_ktime = ktime_get_boottime();
	cur_ts = ktime_to_timespec64(cur_ktime);
	u64 time_gap = 0;

	time_gap = cur_ts.tv_sec - ctx->pcd_check_last_timestamp ;
	if (time_gap < PCD_CHECK_INTERVAL_MINS*60) {
		pr_info("%s: time gap:%lld NOT match check interval=%dmins, skip for next check session\n", __func__, time_gap, PCD_CHECK_INTERVAL_MINS);
		return 0;
	} else {
		ctx->panel_prepare_count = 0;
		pr_info("%s: time gap:%lld match check interval=%dmins, pcd_read is valid\n", __func__, time_gap, PCD_CHECK_INTERVAL_MINS);
		return 1;
	}
}

static int panel_pcd_reg_value_parse(struct drm_panel *panel, unsigned int *reg_value)
{
	unsigned int pcd_reg_value = 0;
	pcd_reg_value = *reg_value & 0x7F;
	ktime_t cur_ktime;
	struct timespec64 cur_ts;
	struct lcm *ctx = panel_to_lcm(panel);

	if ((pcd_reg_value > PCD_REG_VALUE_MAX) || (pcd_reg_value < PCD_REG_VALUE_MIN)) {
			atomic_set(&ctx->pcd_status, 0);
	} else {
			atomic_set(&ctx->pcd_status, 1);
	}
	pr_info("%s: pcd_reg_value = 0x%x\n", __func__, pcd_reg_value);

	cur_ktime = ktime_get_boottime();
	cur_ts = ktime_to_timespec64(cur_ktime);
	ctx->pcd_check_last_timestamp = cur_ts.tv_sec;

	return 0;
}

static int panel_ext_init_power(struct drm_panel *panel)
{
	int ret;
	struct lcm *ctx = panel_to_lcm(panel);

	ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_LOW);
	gpiod_set_value(ctx->reset_gpio, 0);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);

	ret = gate_ic_Power_on(panel, 1);
	return ret;
}

static int panel_ext_powerdown(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	pr_info("%s+\n", __func__);
	if (ctx->prepared)
	    return 0;

	ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_LOW);
	gpiod_set_value(ctx->reset_gpio, 0);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);
	usleep_range(1000, 1001);

	gate_ic_Power_on(panel, 0);

	return 0;
}

static struct mtk_panel_funcs ext_funcs = {
	.reset = panel_ext_reset,
	.set_backlight_cmdq = lcm_setbacklight_cmdq,
	.init_power = panel_ext_init_power,
	.power_down = panel_ext_powerdown,
	.ata_check = panel_ata_check,
	.ext_param_set = mtk_panel_ext_param_set,
	.ext_param_get = mtk_panel_ext_param_get,
	.mode_switch = mode_switch,
	.panel_feature_set = panel_feature_set,
	.panel_feature_get = panel_feature_get,
	.panel_pcd_enable_cmdq = panel_pcd_enable_cmdq,
	.panel_pcd_status_get = panel_pcd_status_get,
	.panel_check_pcd_read_valid = panel_check_pcd_read_valid,
	.panel_pcd_reg_value_parse =panel_pcd_reg_value_parse,
};
#endif

static int lcm_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode1;
	struct drm_display_mode *mode2;
	struct drm_display_mode *mode3;

	mode1 = drm_mode_duplicate(connector->dev, &mode_120hz);
	if (!mode1) {
		dev_info(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			 mode_120hz.hdisplay, mode_120hz.vdisplay,
			 drm_mode_vrefresh(&mode_120hz));
		return -ENOMEM;
	}

	drm_mode_set_name(mode1);
	mode1->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode1);

	mode2 = drm_mode_duplicate(connector->dev, &mode_90hz);
	if (!mode2) {
		dev_info(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			 mode_90hz.hdisplay, mode_90hz.vdisplay,
			 drm_mode_vrefresh(&mode_90hz));
		return -ENOMEM;
	}

	drm_mode_set_name(mode2);
	mode2->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode2);

	mode3 = drm_mode_duplicate(connector->dev, &mode_60hz);
	if (!mode3) {
		dev_info(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			 mode_60hz.hdisplay, mode_60hz.vdisplay,
			 drm_mode_vrefresh(&mode_60hz));
		return -ENOMEM;
	}
	drm_mode_set_name(mode3);
	mode3->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode3);

	connector->display_info.width_mm = 67;
	connector->display_info.height_mm = 146;
	printk("%s exit  \n",__func__);
	return 1;
}

static const struct drm_panel_funcs lcm_drm_funcs = {
	.disable = lcm_disable,
	.unprepare = lcm_unprepare,
	.prepare = lcm_prepare,
	.enable = lcm_enable,
	.get_modes = lcm_get_modes,
};

static int lcm_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct device_node *dsi_node, *remote_node = NULL, *endpoint = NULL;
	struct lcm *ctx;
	struct device_node *backlight;
//	unsigned int value;
	int ret;
	const u32 *val;

	pr_info("%s+ lcm,tm,ili97680a,cmd,632\n", __func__);

	dsi_node = of_get_parent(dev->of_node);
	if (dsi_node) {
		endpoint = of_graph_get_next_endpoint(dsi_node, NULL);
		if (endpoint) {
			remote_node = of_graph_get_remote_port_parent(endpoint);
			if (!remote_node) {
				pr_info("No panel connected,skip probe lcm\n");
				return -ENODEV;
			}
			pr_info("device node name:%s\n", remote_node->name);
		}
	}
	if (remote_node != dev->of_node) {
		pr_info("%s+ skip probe due to not current lcm\n", __func__);
		return -ENODEV;
	}

	ctx = devm_kzalloc(dev, sizeof(struct lcm), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mipi_dsi_set_drvdata(dsi, ctx);
	g_ctx = ctx;
	ctx->dev = dev;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET
			 | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	backlight = of_parse_phandle(dev->of_node, "backlight", 0);
	if (backlight) {
		ctx->backlight = of_find_backlight_by_node(backlight);
		of_node_put(backlight);

		if (!ctx->backlight)
			return -EPROBE_DEFER;
	}

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio)) {
		dev_info(dev, "cannot get reset-gpios %ld\n",
			 PTR_ERR(ctx->reset_gpio));
		return PTR_ERR(ctx->reset_gpio);
	}
	devm_gpiod_put(dev, ctx->reset_gpio);

	ctx->prepared = true;
	ctx->enabled = true;
	drm_panel_init(&ctx->panel, dev, &lcm_drm_funcs, DRM_MODE_CONNECTOR_DSI);

	drm_panel_add(&ctx->panel);

	val = of_get_property(dev->of_node, "panel-version", NULL);
	ctx->version = val ? be32_to_cpup(val) : 3;

	pr_info("%s: panel version 0x%x\n", __func__, ctx->version);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0)
		drm_panel_remove(&ctx->panel);

#if defined(CONFIG_MTK_PANEL_EXT)
	mtk_panel_tch_handle_reg(&ctx->panel);
	ret = mtk_panel_ext_create(dev, &ext_params_120hz, &ext_funcs, &ctx->panel);
	if (ret < 0)
		return ret;
#endif
	atomic_set(&ctx->hbm_mode, 0);
	atomic_set(&ctx->dc_mode, 0);
	atomic_set(&ctx->apl_mode, 0);
	atomic_set(&ctx->current_fps, 120);
	atomic_set(&ctx->pcd_status, 1);
	ctx->pcd_check_last_timestamp = 0;
	ctx->panel_prepare_count = 0;

	ctx->lhbm_en = 1;
	pr_info("%s- lcm,tm,ili97680a,cmd,632\n", __func__);

	return ret;
}

static void lcm_remove(struct mipi_dsi_device *dsi)
{
	struct lcm *ctx = mipi_dsi_get_drvdata(dsi);
#if defined(CONFIG_MTK_PANEL_EXT)
	struct mtk_panel_ctx *ext_ctx = find_panel_ctx(&ctx->panel);
#endif

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
#if defined(CONFIG_MTK_PANEL_EXT)
	mtk_panel_detach(ext_ctx);
	mtk_panel_remove(ext_ctx);
#endif

}

static const struct of_device_id lcm_of_match[] = {
	{
	    .compatible = "tm,ili97680a,cmd,632",
	},
	{}
};

MODULE_DEVICE_TABLE(of, lcm_of_match);

static struct mipi_dsi_driver lcm_driver = {
	.probe = lcm_probe,
	.remove = lcm_remove,
	.driver = {
		.name = "tm_ili97680a_632_1216_2640",
		.owner = THIS_MODULE,
		.of_match_table = lcm_of_match,
	},
};

module_mipi_dsi_driver(lcm_driver);

MODULE_AUTHOR("shaohua deng <shaohua.deng@mediatek.com>");
MODULE_DESCRIPTION("TM ILI97680A CMD 120HZ OLED Panel Driver");
MODULE_LICENSE("GPL v2");
