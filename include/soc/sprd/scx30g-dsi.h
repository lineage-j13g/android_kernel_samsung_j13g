/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOC_SPRD_SCX30G_DSI_H
#define __SOC_SPRD_SCX30G_DSI_H

struct device;
struct sprd_dsi;

/*
 * Takes over the link and the panel that the boot loader started.
 * ERR_PTR(-ENODEV): the panel is not described, so it has to stay on.
 */
struct sprd_dsi *sprd_dsi_init(struct device *dev);
/* the display controller must be running for the first, stopped for the rest */
int sprd_dsi_panel_off(struct sprd_dsi *dsi);
void sprd_dsi_link_off(struct sprd_dsi *dsi);
int sprd_dsi_panel_on(struct sprd_dsi *dsi);

#endif
