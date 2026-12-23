/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _DP_HDCP_H_
#define _DP_HDCP_H_

struct drm_dp_aux;
struct msm_dp_hdcp;
struct platform_device;

struct msm_dp_hdcp *msm_dp_hdcp_get(struct platform_device *pdev, struct drm_dp_aux *aux,
				    void __iomem *ahb_base, void __iomem *aux_base,
				    void __iomem *link_base);
void msm_dp_hdcp_start(struct msm_dp_hdcp *hdcp);
void msm_dp_hdcp_stop(struct msm_dp_hdcp *hdcp);

#endif /* _DP_HDCP_H_ */
