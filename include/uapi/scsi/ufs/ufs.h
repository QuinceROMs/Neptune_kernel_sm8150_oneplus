/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_SCSI_UFS_UFS_H
#define _UAPI_SCSI_UFS_UFS_H

/* UFS_IOCTL_QUERY boot LU selection on SM8150. */
enum attr_idn {
	QUERY_ATTR_IDN_BOOT_LU_EN = 0x00,
};

enum query_opcode {
	UPIU_QUERY_OPCODE_WRITE_ATTR = 0x04,
};

#endif /* _UAPI_SCSI_UFS_UFS_H */
