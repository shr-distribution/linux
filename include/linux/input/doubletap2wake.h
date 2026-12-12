/*
 * include/linux/input/doubletap2wake.h
 *
 * Copyright (c) 2013, Dennis Rassmann <showp1984@gmail.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
 */

#ifndef _LINUX_DOUBLETAP2WAKE_H
#define _LINUX_DOUBLETAP2WAKE_H

#include <linux/types.h>

#ifdef CONFIG_TOUCHSCREEN_DOUBLETAP2WAKE
/*
 * dt2w_arm() is called by the touch driver when the display starts to
 * blank. It latches the sysfs switch for this screen-off period and
 * returns the latched value, so that the touch driver and the panel
 * driver take the same decision even if the switch is written meanwhile.
 * dt2w_disarm() is called by the touch driver when the display is on again.
 * dt2w_armed() is what the panel driver asks before it puts the panel
 * (which the in-cell touch sensor depends on) to sleep.
 */
bool dt2w_arm(void);
void dt2w_disarm(void);
bool dt2w_armed(void);
#else
static inline bool dt2w_arm(void) { return false; }
static inline void dt2w_disarm(void) { }
static inline bool dt2w_armed(void) { return false; }
#endif

#endif	/* _LINUX_DOUBLETAP2WAKE_H */
