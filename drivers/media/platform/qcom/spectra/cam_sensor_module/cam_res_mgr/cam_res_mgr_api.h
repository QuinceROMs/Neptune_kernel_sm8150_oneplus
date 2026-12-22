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

#ifndef __CAM_RES_MGR_API_H__
#define __CAM_RES_MGR_API_H__

/* Every get that returned 0 needs one put. */
int cam_res_mgr_shared_mclk_get(void);
void cam_res_mgr_shared_mclk_put(void);

#endif /* __CAM_RES_MGR_API_H__ */
