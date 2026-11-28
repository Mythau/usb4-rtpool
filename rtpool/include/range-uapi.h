/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef RTPOOL_RANGE_UAPI_H
#define RTPOOL_RANGE_UAPI_H
#include <linux/ioctl.h>
#include <linux/types.h>
#define RTPOOL_RANGE_VERSION 1
#define RTPOOL_RANGE_MAGIC 0x31524752u
#define RTPOOL_RANGE_ERROR_PROTOCOL 7
struct rtpool_range_mode { __u32 version, flags; __aligned_u64 epoch; };
/* Offset is relative to the persistently registered TX pool. Any byte offset
 * and nonzero length are supported if the range fits; there is no cyclic wrap.
 * id must increase strictly per open. Ownership is conservative per4KiB page.
 * Output first/nframes identify descriptor slots, NOT payload buffer positions.
 */
struct rtpool_range_tx {
    __aligned_u64 epoch, offset, id, flow, sequence, logical_offset;
    __u32 bytes, flags, first, nframes;
};
/* Wire header occupies one independent64-byte frame. Payload pages are never
 * copied into this header. Header and payload descriptors are one atomic batch.
 * All wire fields are little-endian. Header is read by the RX consumer.
 */
struct rtpool_range_header {
    __le32 magic, version, bytes, first_len;
    __le64 epoch, id, flow, sequence, logical_offset, source_offset;
};
struct rtpool_range_event {
    __u32 type, first, nframes, bytes;
    __aligned_u64 id, offset, epoch;
    __u32 first_len, reserved;
};
/* RX first is the header slot; payload starts at(first+1)%ring_size. nframes
 * includes the header. first_len is valid bytes in the first payload slot;
 * intermediate slots are4096 bytes; final length follows from bytes.
 * RX id is a local lease ID, not the transfer ID carried in the header.
 * REAP delivers ownership; release requires epoch and oldest delivered lease.
 */
struct rtpool_rx_release { __aligned_u64 epoch, id; __u32 first, nframes; };
/* Private qualification ABI. Each ioctl sends a bounded series of prevalidated
 * 64-byte ranges, one outstanding. Offsets start at zero for each batch. */
struct rtpool_series_sample {
    __u64 local_ns, setup_ns, teardown_ns, fence_ns, terminal_ns;
};
struct rtpool_series {
    __u64 epoch, first_id, samples;
    __u32 count, publisher; /* 0 CPU; 1 transient SDMA; 2 persistent SDMA */
    __u64 setup_ns, teardown_ns;
};
#define RTPOOL_SERIES _IOWR('R',0x7a,struct rtpool_series)

#define RTPOOL_RANGE_GPU64 _IOWR('R',0x79,struct rtpool_range_tx)
#define RTPOOL_RANGE_MODE _IOWR('R',0x75,struct rtpool_range_mode)
#define RTPOOL_RANGE_TX _IOWR('R',0x76,struct rtpool_range_tx)
#define RTPOOL_RANGE_REAP _IOWR('R',0x77,struct tbstream_zc_reap)
#define RTPOOL_RANGE_RELEASE _IOW('R',0x78,struct rtpool_rx_release)
#endif
