/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Controls of the camera sensors that V4L2 has no number for */
#ifndef __SOC_SPRD_CAMERA_H__
#define __SOC_SPRD_CAMERA_H__

#include <linux/v4l2-controls.h>

#define SPRD_CID_BASE			(V4L2_CID_USER_BASE + 0x1f00)

/*
 * u16[4]: left, top, width and height of what the autofocus looks at, in
 * points of the largest picture.  Without width, it chooses by itself.
 */
#define SPRD_CID_FOCUS_WINDOW		(SPRD_CID_BASE + 0)

/* boolean, read only: the sensor finds it too dark to do without a light */
#define SPRD_CID_LOW_LIGHT		(SPRD_CID_BASE + 1)

#endif
