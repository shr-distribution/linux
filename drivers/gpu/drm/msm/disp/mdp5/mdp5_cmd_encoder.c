// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, The Linux Foundation. All rights reserved.
 */

#include <drm/drm_crtc.h>
#include <drm/drm_probe_helper.h>

#include "mdp5_kms.h"

#ifdef CONFIG_DRM_MSM_DSI

static struct mdp5_kms *get_kms(struct drm_encoder *encoder)
{
	struct msm_drm_private *priv = encoder->dev->dev_private;
	return to_mdp5_kms(to_mdp_kms(priv->kms));
}

#define VSYNC_CLK_RATE 19200000

/* Slave tear-check block of a ping-pong split display, 0 if there is none */
static u32 slave_pingpong_base(struct mdp5_kms *mdp5_kms,
			       struct mdp5_pipeline *pipeline)
{
	const struct mdp5_cfg_hw *hw = mdp5_cfg_get_hw_config(mdp5_kms->cfg);

	if (!hw || !hw->pp_split.ppb_ctl || pipeline->r_mixer)
		return 0;

	return hw->pp_split.slave_pp;
}

static int pingpong_tearcheck_setup(struct drm_encoder *encoder,
				    struct drm_display_mode *mode)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);
	struct mdp5_hw_mixer *mixers[] = { pipeline->mixer, pipeline->r_mixer };
	struct device *dev = encoder->dev->dev;
	u32 total_lines, vclks_line, cfg;
	long vsync_clk_speed;
	struct mdp5_hw_mixer *mixer = mdp5_crtc_get_mixer(encoder->crtc);

	if (IS_ERR_OR_NULL(mdp5_kms->vsync_clk)) {
		DRM_DEV_ERROR(dev, "vsync_clk is not initialized\n");
		return -EINVAL;
	}

	total_lines = mode->vtotal * drm_mode_vrefresh(mode);
	if (!total_lines) {
		DRM_DEV_ERROR(dev, "%s: vtotal(%d) or vrefresh(%d) is 0\n",
			      __func__, mode->vtotal, drm_mode_vrefresh(mode));
		return -EINVAL;
	}

	vsync_clk_speed = clk_round_rate(mdp5_kms->vsync_clk, VSYNC_CLK_RATE);
	if (vsync_clk_speed <= 0) {
		DRM_DEV_ERROR(dev, "vsync_clk round rate failed %ld\n",
							vsync_clk_speed);
		return -EINVAL;
	}
	vclks_line = vsync_clk_speed / total_lines;

	cfg = MDP5_PP_SYNC_CONFIG_VSYNC_COUNTER_EN
		| MDP5_PP_SYNC_CONFIG_VSYNC_IN_EN;
	cfg |= MDP5_PP_SYNC_CONFIG_VSYNC_COUNT(vclks_line);

	/*
	 * Tearcheck emits a blanking signal every vclks_line * vtotal * 2 ticks on
	 * the vsync_clk equating to roughly half the desired panel refresh rate.
	 * This is only necessary as stability fallback if interrupts from the
	 * panel arrive too late or not at all, but is currently used by default
	 * because these panel interrupts are not wired up yet.
	 */

	for (int i = 0; i < ARRAY_SIZE(mixers); i++) {
		if (!mixers[i] || mixers[i]->pp < 0)
			continue;
			
		int pp = mixers[i]->pp;	
		mdp5_write(mdp5_kms, REG_MDP5_PP_SYNC_CONFIG_VSYNC(pp), cfg);
		mdp5_write(mdp5_kms,
			REG_MDP5_PP_SYNC_CONFIG_HEIGHT(pp), (2 * mode->vtotal));
		mdp5_write(mdp5_kms,
			REG_MDP5_PP_VSYNC_INIT_VAL(pp), mode->vdisplay);
		mdp5_write(mdp5_kms, REG_MDP5_PP_RD_PTR_IRQ(pp), mode->vdisplay + 1);
		mdp5_write(mdp5_kms, REG_MDP5_PP_START_POS(pp), mode->vdisplay);
		mdp5_write(mdp5_kms, REG_MDP5_PP_SYNC_THRESH(pp),
				MDP5_PP_SYNC_THRESH_START(4) |
				MDP5_PP_SYNC_THRESH_CONTINUE(4));
		mdp5_write(mdp5_kms, REG_MDP5_PP_AUTOREFRESH_CONFIG(pp), 0x0);
	}

	u32 spp = slave_pingpong_base(mdp5_kms, pipeline);

	if (spp) {
		/* same layout as the master PP block */
		mdp5_write(mdp5_kms, spp + 0x04, cfg);
		mdp5_write(mdp5_kms, spp + 0x08, 2 * mode->vtotal);
		mdp5_write(mdp5_kms, spp + 0x10, mode->vdisplay);
		mdp5_write(mdp5_kms, spp + 0x18, MDP5_PP_SYNC_THRESH_START(4) |
			   MDP5_PP_SYNC_THRESH_CONTINUE(4));
		mdp5_write(mdp5_kms, spp + 0x1c, mode->vdisplay);
		mdp5_write(mdp5_kms, spp + 0x20, mode->vdisplay + 1);
	}

	return 0;
}

static int pingpong_tearcheck_enable(struct drm_encoder *encoder)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);
	struct mdp5_hw_mixer *mixers[] = { pipeline->mixer, pipeline->r_mixer };
	int ret;

	ret = clk_set_rate(mdp5_kms->vsync_clk,
		clk_round_rate(mdp5_kms->vsync_clk, VSYNC_CLK_RATE));
	if (ret) {
		DRM_DEV_ERROR(encoder->dev->dev,
			"vsync_clk clk_set_rate failed, %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(mdp5_kms->vsync_clk);
	if (ret) {
		DRM_DEV_ERROR(encoder->dev->dev,
			"vsync_clk clk_prepare_enable failed, %d\n", ret);
		return ret;
	}

	for (int i = 0; i < ARRAY_SIZE(mixers); i++) {
		if (!mixers[i] || mixers[i]->pp < 0)
			continue;
		mdp5_write(mdp5_kms, REG_MDP5_PP_TEAR_CHECK_EN(mixers[i]->pp), 1);
	}
	if (slave_pingpong_base(mdp5_kms, pipeline))
		mdp5_write(mdp5_kms, slave_pingpong_base(mdp5_kms, pipeline), 1);

	return 0;
}

static void pingpong_tearcheck_disable(struct drm_encoder *encoder)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	struct mdp5_hw_mixer *mixer = mdp5_crtc_get_mixer(encoder->crtc);
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);
	struct mdp5_hw_mixer *mixers[] = { pipeline->mixer, pipeline->r_mixer };

	for (int i = 0; i < ARRAY_SIZE(mixers); i++) {
		if (!mixers[i] || mixers[i]->pp < 0)
			continue;
		mdp5_write(mdp5_kms, REG_MDP5_PP_TEAR_CHECK_EN(mixers[i]->pp), 0);
	}
	if (slave_pingpong_base(mdp5_kms, pipeline))
		mdp5_write(mdp5_kms, slave_pingpong_base(mdp5_kms, pipeline), 0);
	clk_disable_unprepare(mdp5_kms->vsync_clk);
}

void mdp5_cmd_encoder_mode_set(struct drm_encoder *encoder,
			       struct drm_display_mode *mode,
			       struct drm_display_mode *adjusted_mode)
{
	mode = adjusted_mode;

	DBG("set mode: " DRM_MODE_FMT, DRM_MODE_ARG(mode));
	pingpong_tearcheck_setup(encoder, mode);
	mdp5_crtc_set_pipeline(encoder->crtc);
}

void mdp5_cmd_encoder_disable(struct drm_encoder *encoder)
{
	struct mdp5_encoder *mdp5_cmd_enc = to_mdp5_encoder(encoder);
	struct mdp5_ctl *ctl = mdp5_cmd_enc->ctl;
	struct mdp5_interface *intf = mdp5_cmd_enc->intf;
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);

	if (WARN_ON(!mdp5_cmd_enc->enabled))
		return;

	pingpong_tearcheck_disable(encoder);

	mdp5_ctl_set_encoder_state(ctl, pipeline, false);
	mdp5_ctl_commit(ctl, pipeline, mdp_ctl_flush_mask_encoder(intf), true);

	mdp5_cmd_enc->enabled = false;
}

void mdp5_cmd_encoder_enable(struct drm_encoder *encoder)
{
	struct mdp5_encoder *mdp5_cmd_enc = to_mdp5_encoder(encoder);
	struct mdp5_ctl *ctl = mdp5_cmd_enc->ctl;
	struct mdp5_interface *intf = mdp5_cmd_enc->intf;
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);

	if (WARN_ON(mdp5_cmd_enc->enabled))
		return;

	if (pingpong_tearcheck_enable(encoder))
		return;

	mdp5_ctl_commit(ctl, pipeline, mdp_ctl_flush_mask_encoder(intf), true);

	mdp5_ctl_set_encoder_state(ctl, pipeline, true);

	mdp5_cmd_enc->enabled = true;
}
#endif /* CONFIG_DRM_MSM_DSI */
