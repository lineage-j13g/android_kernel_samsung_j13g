/*
 * j13g 3.18 port: compatibility shim.
 *
 * The Spreadtrum 3.10 BSP includes <linux/ion.h>.  On android-3.18 ION lives
 * in drivers/staging/android/ion; point the old include at it instead of
 * importing a second copy of the ION core.
 */
#ifndef _LINUX_ION_SHIM_H
#define _LINUX_ION_SHIM_H

#include "../../drivers/staging/android/ion/ion.h"

#endif
