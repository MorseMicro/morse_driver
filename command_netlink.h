#ifndef _MORSE_CMD_NETLINK_H_
#define _MORSE_CMD_NETLINK_H_

/**
 *  Copyright 2026 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#define	MORSE_CMD_GENL_NAME	"morse_commands"
#define MORSE_CMD_GENL_VERSION	(1)

enum morse_cmd_genl_attrs {
	MORSE_CMD_GENL_A_UNSPEC = 0,
	MORSE_CMD_GENL_A_MSG,
	MORSE_CMD_GENL_A_IFINDEX,
	__MORSE_CMD_GENL_A_MAX,
};

#define MORSE_CMD_GENL_A_MAX	(__MORSE_CMD_GENL_A_MAX - 1)

enum morse_cmd_genl_cmds {
	MORSE_CMD_GENL_CMD_UNSPEC = 0,
	MORSE_CMD_GENL_CMD_DIRECT_TO_HW,
	__MORSE_CMD_GENL_CMD_MAX,
};

#define MORSE_CMD_GENL_CMD_MAX	(__MORSE_CMD_GENL_CMD_MAX - 1)

#endif /* !_MORSE_CMD_NETLINK_H_ */
