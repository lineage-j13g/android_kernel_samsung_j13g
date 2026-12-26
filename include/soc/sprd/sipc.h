/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Messages between the application processor and the modem of Spreadtrum SoCs
 *
 * From include/linux/sipc.h of the vendor 3.10 kernel.
 */
#ifndef __SOC_SPRD_SIPC_H
#define __SOC_SPRD_SIPC_H

#include <linux/types.h>

struct sprd_smsg {
	u8 channel;
	u8 type;
	__le16 flag;
	__le32 value;
};

enum sprd_smsg_channel {
	SMSG_CH_PIPE	= 4,	/* pipes for daemons */
	SMSG_CH_PLOG	= 5,	/* the modem's log */
	SMSG_CH_TTY	= 6,	/* AT commands */
	SMSG_CH_NR	= 18,
};

enum sprd_smsg_type {
	SMSG_TYPE_OPEN	= 1,
	SMSG_TYPE_CLOSE,
	SMSG_TYPE_DATA,
	SMSG_TYPE_EVENT,
	SMSG_TYPE_CMD,
	SMSG_TYPE_DONE,
	SMSG_TYPE_DIE	= 12,
};

#define SMSG_OPEN_MAGIC		0xbeee
#define SMSG_CLOSE_MAGIC	0xeddd

/* pipes: flags of CMD, DONE and EVENT */
#define SMSG_CMD_SBUF_INIT	1
#define SMSG_DONE_SBUF_INIT	2
#define SMSG_EVENT_SBUF_WRPTR	1
#define SMSG_EVENT_SBUF_RDPTR	2

#endif
