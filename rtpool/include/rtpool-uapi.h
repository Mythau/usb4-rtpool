/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef RTPOOL_UAPI_H
#define RTPOOL_UAPI_H
#include <linux/ioctl.h>
#include <linux/types.h>
#include "thunderbolt-stream.h"
#define RTPOOL_LINK_VERSION 3
struct rtpool_link {
    __u32 version, in_hopid, ring_size, frame_size;
    __u8 local_uuid[16], peer_uuid[16];
};
struct rtpool_bind {
    __u32 version, peer_in_hopid;
    __u8 peer_uuid[16];
    __u32 reserved[2];
};
#define RTPOOL_GET_LINK _IOR('R', 0x72, struct rtpool_link)
#define RTPOOL_BIND _IOW('R', 0x73, struct rtpool_bind)
/* Terminal, idempotent success. Caller must stop peer submission and wait for
 * producer/consumer work first. Failure retains all DMA resources. */
#define RTPOOL_RETIRE _IO('R', 0x71)
/* Additive diagnostics: existing 520-byte stats and transport ABI unchanged.
 * Times are local monotonic nanoseconds; zero means not observed. A stall
 * means >=5ms without observed TX completion while TX is outstanding.
 * max_observed_gap_ns includes sampling/scheduling delay, not wire latency.
 * The first stall snapshot is retained for the session. RX is captured to
 * help inspect descriptor availability, never treated as stalled when idle.
 */
#define RTPOOL_PROGRESS_VERSION 1
#define RTPOOL_PROGRESS_DIRECT_POLL 1
#define RTPOOL_PROGRESS_BATCH 2
#define RTPOOL_PROGRESS_DIAGNOSTICS 4
struct rtpool_progress {
	__u32 version, struct_size;
	__aligned_u64 mode;
	__aligned_u64 rx_primed_ns, enabled_ns, first_submit_ns;
	__aligned_u64 first_tx_complete_ns, first_rx_ns;
	__aligned_u64 collect_calls, collected_tx, collected_rx, collect_errors;
	__aligned_u64 watchdog_runs, watchdog_lock_misses;
	__aligned_u64 stall_episodes, max_observed_gap_ns, stall_open;
	__aligned_u64 first_stall_ns, last_watchdog_ns, max_watchdog_gap_ns;
	struct tbstream_zc_ring_stats stall_tx, stall_rx;
};
#define RTPOOL_GET_PROGRESS _IOR('R', 0x74, struct rtpool_progress)

#endif
