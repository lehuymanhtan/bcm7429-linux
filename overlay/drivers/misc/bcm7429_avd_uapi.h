/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * UAPI for Broadcom BCM7429 AVD0/SVD0 reserved contiguous memory driver
 * (/dev/bcm7429-avd).
 *
 * mmap():
 *   - Opened without O_SYNC: maps cached MIPS32 write-back RAM (CCA=3) for
 *     ~780 MB/s striped NV12 frame reads and CDB/ITB writes.
 *   - Opened with O_SYNC: maps uncached (CCA=2) for coherent control structs
 *     (FW mailbox, DeliveryQ/ReleaseQ, PPB headers, debug log).
 *
 * ioctl():
 *   - BCM7429_AVD_GET_INFO: query physical base address and byte size.
 *   - BCM7429_AVD_CACHE_INV: invalidate L1/L2 D-cache before CPU reads DMA
 *     output written by AVD0 (e.g. decoded striped NV12 luma/chroma planes).
 *   - BCM7429_AVD_CACHE_WBACK: writeback+invalidate L1/L2 D-cache after CPU
 *     writes DMA input read by AVD0 (e.g. CDB/ITB ring buffers).
 */

#ifndef _BCM7429_AVD_UAPI_H
#define _BCM7429_AVD_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

struct bcm7429_avd_info {
	__u32 phys_base;	/* Physical base address (0x0c000000) */
	__u32 size;		/* Total reserved size in bytes (0x04000000) */
};

struct bcm7429_avd_cache_range {
	__u32 offset;		/* Byte offset from phys_base */
	__u32 size;		/* Byte length to invalidate/writeback */
};

#define BCM7429_AVD_GET_INFO		_IOR('A', 0x01, struct bcm7429_avd_info)
#define BCM7429_AVD_CACHE_INV		_IOW('A', 0x02, struct bcm7429_avd_cache_range)
#define BCM7429_AVD_CACHE_WBACK		_IOW('A', 0x03, struct bcm7429_avd_cache_range)

#endif /* _BCM7429_AVD_UAPI_H */
