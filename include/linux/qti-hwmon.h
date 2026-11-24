/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _QTI_HWMON_H
#define _QTI_HWMON_H

struct device;

void devm_hwmon_device_unregister(struct device *hwdev);

#endif /* _QTI_HWMON_H */
