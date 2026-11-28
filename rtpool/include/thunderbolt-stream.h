/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Registered DMA-BUF frame pools. Import both directions before ENABLE.
 * One owner submits ordered TX spans, reaps completion, and reposts RX only
 * after its consumer finishes. Each direction owns complete 4096-byte frames;
 * final-frame padding beyond event.bytes is unspecified. No read/write/mmap.
 * Link protocol version 3; nonblocking REAP; diagnostics version 2.
 */

#ifndef _UAPI_LINUX_THUNDERBOLT_STREAM_H
#define _UAPI_LINUX_THUNDERBOLT_STREAM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define TBSTREAM_ZC_FRAME_SIZE	4096

/**
 * enum tbstream_zc_event_type - Completion event types
 * @TBSTREAM_ZC_EV_RX: Message received into the RX pool
 * @TBSTREAM_ZC_EV_TX_DONE: Previously submitted message left the ring
 */
enum tbstream_zc_event_type {
	TBSTREAM_ZC_EV_RX = 0,
	TBSTREAM_ZC_EV_TX_DONE = 1,
};

/**
 * struct tbstream_zc_event - One completion event
 * @type: One of &enum tbstream_zc_event_type
 * @first: Pool index of the first frame of the message
 * @nframes: Number of frames the message occupies
 * @bytes: Total payload bytes (RX only, 0 otherwise)
 */
struct tbstream_zc_event {
	__u32 type;
	__u32 first;
	__u32 nframes;
	__u32 bytes;
};

/**
 * struct tbstream_zc_tx - TBSTREAM_ZC_SUBMIT_TX argument
 * @nframes: Frames making up the message (>= 1)
 * @last_len: Payload bytes in the final frame (1..frame_size)
 * @first: Filled by the kernel: pool index of the first frame used
 * @reserved: Must be 0
 */
struct tbstream_zc_tx {
	__u32 nframes;
	__u32 last_len;
	__u32 first;
	__u32 reserved;
};

/**
 * struct tbstream_zc_reap - TBSTREAM_ZC_REAP argument
 * @max: Capacity of the @events array
 * @reserved: Must be zero
 * @events: Userspace pointer to struct tbstream_zc_event[]
 *
 * Always nonblocking, regardless of file flags. Returns the number of events
 * written, or -EAGAIN if none are ready. Use poll/epoll to wait for readiness.
 */
struct tbstream_zc_reap {
	__u32 max;
	__u32 reserved;
	__u64 events;
};

/**
 * struct tbstream_zc_ring_stats - Diagnostic snapshot of one NHI ring
 * @descriptors_posted: Descriptors posted to the NHI since ring allocation
 * @descriptors_completed: Completed descriptors harvested by ring work
 * @interrupts: Interrupts observed for this ring
 * @work_runs: Ring work executions
 * @kick_requests: Explicit diagnostic kick requests
 * @kick_pending: Kicks that found a completed descriptor awaiting harvest
 * @flags: %TBSTREAM_ZC_RING_F_* flags
 * @hop: Local NHI ring HopID
 * @irq: Linux MSI-X IRQ, or 0 when the shared MSI path is used
 * @vector: MSI-X vector index, or 0 for shared MSI
 * @size: Descriptor count
 * @sw_head: Next descriptor software will post
 * @sw_tail: Next descriptor software will complete
 * @hw_posted: NHI-visible posted-descriptor index
 * @hw_completed: NHI-visible completed-descriptor index
 * @queued: Frames waiting for descriptor space
 * @in_flight: Frames owned by the NHI
 * @tail_flags: Current software-tail descriptor flags
 * @tail_length: Current software-tail descriptor length
 * @tail_eof: Current software-tail descriptor EOF/PDF value
 * @tail_sof: Current software-tail descriptor SOF/PDF value
 * @options: Raw NHI ring options register
 * @interval_nsec: Configured interrupt-throttling interval
 * @reserved: Must be ignored
 *
 * Hardware and software can advance while this structure is copied. Fields
 * are one lock-consistent ring snapshot, not a cross-ring transaction.
 */
struct tbstream_zc_ring_stats {
	__aligned_u64 descriptors_posted;
	__aligned_u64 descriptors_completed;
	__aligned_u64 interrupts;
	__aligned_u64 work_runs;
	__aligned_u64 kick_requests;
	__aligned_u64 kick_pending;
	__u32 flags;
	__s32 hop;
	__s32 irq;
	__u32 vector;
	__u32 size;
	__u32 sw_head;
	__u32 sw_tail;
	__u32 hw_posted;
	__u32 hw_completed;
	__u32 queued;
	__u32 in_flight;
	__u32 tail_flags;
	__u32 tail_length;
	__u32 tail_eof;
	__u32 tail_sof;
	__u32 options;
	__u32 interval_nsec;
	__u32 reserved[2];
};

#define TBSTREAM_ZC_RING_F_TX			0x1
#define TBSTREAM_ZC_RING_F_RUNNING		0x2
#define TBSTREAM_ZC_RING_F_MSIX			0x4
#define TBSTREAM_ZC_RING_F_INTERRUPT_ENABLED	0x8
#define TBSTREAM_ZC_RING_F_TAIL_COMPLETED	0x10
#define TBSTREAM_ZC_RING_F_HW_VALID		0x20

/**
 * struct tbstream_zc_stats - Zero-copy and NHI progress snapshot
 * @version: %TBSTREAM_ZC_STATS_VERSION
 * @struct_size: Size of this structure in bytes
 * @tx_submit_calls: Successful or failed TX submit attempts
 * @tx_submit_frames: TX frames requested by submit calls
 * @tx_callbacks: Non-canceled TX frame callbacks
 * @tx_terminal_callbacks: TX callbacks carrying a message-ending PDF
 * @tx_events: TX completion events queued
 * @tx_enqueue_errors: TX frame enqueue failures
 * @rx_callbacks: Non-canceled RX frame callbacks
 * @rx_data_more: RX callbacks carrying a continuation PDF
 * @rx_data: RX callbacks carrying a message-ending DATA PDF
 * @rx_events: RX events queued
 * @rx_repost_calls: RX repost attempts
 * @rx_repost_frames: RX frames requested by repost calls
 * @rx_repost_errors: RX frame enqueue failures during repost
 * @reap_calls: Event reap attempts
 * @reaped_events: Events successfully copied and dequeued
 * @event_drops: Events that could not be queued
 * @crc_errors: RX descriptors reporting CRC errors
 * @overrun_errors: RX descriptors reporting buffer overrun
 * @canceled_callbacks: Ring callbacks canceled during shutdown
 * @failures: Times zero-copy mode entered its terminal error state
 * @tx_prod: Stream TX producer cursor
 * @tx_cons: Stream TX consumer cursor
 * @rx_prod: Stream RX producer cursor
 * @rx_cons: Stream RX consumer cursor
 * @tx_pending: Frames accumulated toward the next TX completion event
 * @tx_done: Frames represented by TX completion events
 * @rx_partial_frames: Frames accumulated toward the next RX message event
 * @rx_partial_bytes: Bytes accumulated toward the next RX message event
 * @fifo_len: Events currently queued
 * @fifo_avail: Unused event slots
 * @flags: %TBSTREAM_ZC_STATS_F_* flags
 * @in_hopid: Stream input path HopID
 * @out_hopid: Stream output path HopID
 * @throttling: Configured interrupt-throttling interval in ns
 * @last_error: First terminal zero-copy error, a %TBSTREAM_ZC_ERROR_* value
 * @reserved: Must be ignored
 * @tx: Transmit NHI ring snapshot
 * @rx: Receive NHI ring snapshot
 */
struct tbstream_zc_stats {
	__u32 version;
	__u32 struct_size;
	__aligned_u64 tx_submit_calls;
	__aligned_u64 tx_submit_frames;
	__aligned_u64 tx_callbacks;
	__aligned_u64 tx_terminal_callbacks;
	__aligned_u64 tx_events;
	__aligned_u64 tx_enqueue_errors;
	__aligned_u64 rx_callbacks;
	__aligned_u64 rx_data_more;
	__aligned_u64 rx_data;
	__aligned_u64 rx_events;
	__aligned_u64 rx_repost_calls;
	__aligned_u64 rx_repost_frames;
	__aligned_u64 rx_repost_errors;
	__aligned_u64 reap_calls;
	__aligned_u64 reaped_events;
	__aligned_u64 event_drops;
	__aligned_u64 crc_errors;
	__aligned_u64 overrun_errors;
	__aligned_u64 canceled_callbacks;
	__aligned_u64 failures;
	__aligned_u64 tx_prod;
	__aligned_u64 tx_cons;
	__aligned_u64 rx_prod;
	__aligned_u64 rx_cons;
	__u32 tx_pending;
	__u32 tx_done;
	__u32 rx_partial_frames;
	__u32 rx_partial_bytes;
	__u32 fifo_len;
	__u32 fifo_avail;
	__u32 flags;
	__s32 in_hopid;
	__s32 out_hopid;
	__u32 throttling;
	__u32 last_error;
	__u32 reserved[4];
	struct tbstream_zc_ring_stats tx;
	struct tbstream_zc_ring_stats rx;
};

#define TBSTREAM_ZC_STATS_VERSION	2
#define TBSTREAM_ZC_STATS_F_FAILED	0x1
#define TBSTREAM_ZC_STATS_F_REMOVED	0x4
#define TBSTREAM_ZC_STATS_F_TX_IMPORTED	0x8
#define TBSTREAM_ZC_STATS_F_RX_IMPORTED	0x10

#define TBSTREAM_ZC_ERROR_NONE		0
#define TBSTREAM_ZC_ERROR_RX_CRC	1
#define TBSTREAM_ZC_ERROR_RX_OVERRUN	2
#define TBSTREAM_ZC_ERROR_EVENT_DROP	3
#define TBSTREAM_ZC_ERROR_TX_PARTIAL	4
#define TBSTREAM_ZC_ERROR_RX_PARTIAL	5
#define TBSTREAM_ZC_ERROR_PROGRESS	6

/* Required directional DMA-BUF: nonnegative fd, flags=0, frame-aligned
 * offset, length exactly ring_size * 4096. TX/RX must be different objects. */
struct tbstream_zc_import_range {
	__s32 fd;
	__u32 flags;
	__aligned_u64 offset;
	__aligned_u64 length;
};

#define TBSTREAM_ZC_IMPORT_VERSION	1

/* Atomic two-pool registration before ENABLE. The NHI attachments stay pinned
 * and mapped until checked retirement/final close; quarantine retains them.
 * Requires CAP_SYS_RAWIO and thunderbolt_rtpool.allow_import=1.
 */
struct tbstream_zc_import {
	__u32 version;
	__u32 flags;
	struct tbstream_zc_import_range tx;
	struct tbstream_zc_import_range rx;
	__aligned_u64 reserved[4];
};

#define TBSTREAM_ZC_MAGIC	0xb4

#define TBSTREAM_ZC_ENABLE	_IO(TBSTREAM_ZC_MAGIC, 0x00)
#define TBSTREAM_ZC_SUBMIT_TX	_IOWR(TBSTREAM_ZC_MAGIC, 0x02, struct tbstream_zc_tx)
#define TBSTREAM_ZC_POST_RX	_IOW(TBSTREAM_ZC_MAGIC, 0x03, __u32)
#define TBSTREAM_ZC_REAP	_IOWR(TBSTREAM_ZC_MAGIC, 0x04, struct tbstream_zc_reap)
#define TBSTREAM_ZC_GET_STATS \
	_IOR(TBSTREAM_ZC_MAGIC, 0x06, struct tbstream_zc_stats)
#define TBSTREAM_ZC_IMPORT \
	_IOW(TBSTREAM_ZC_MAGIC, 0x09, struct tbstream_zc_import)

#endif /* _UAPI_LINUX_THUNDERBOLT_STREAM_H */
