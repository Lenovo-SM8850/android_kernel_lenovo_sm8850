/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _QCOM_SYS_PM_VX_H
#define _QCOM_SYS_PM_VX_H

#if IS_ENABLED(CONFIG_QTI_SYS_PM_VX)
void trigger_dump_enable(void);
void trigger_dump_disable(void);
#else
static inline void trigger_dump_enable(void)
{
}

static inline void trigger_dump_disable(void)
{
}
#endif

#endif /* _QCOM_SYS_PM_VX_H */
