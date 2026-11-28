#include <linux/types.h>
#include "usb4_trial.h"
#include "rtt_abi.h"
// SPDX-License-Identifier: GPL-2.0
/*
 * Stream data over Thunderbolt/USB4 cable
 *
 * Copyright (C) 2026, Intel Corporation
 * Authors: Alan Borzeszkowski <alan.borzeszkowski@linux.intel.com>
 *	    Mika Westerberg <mika.westerberg@linux.intel.com>
 */

#define pr_fmt(fmt) "rtpool: " fmt

#include <linux/capability.h>
#include <linux/dma-buf.h>
#include <linux/dma-resv.h>
#include <linux/dma-mapping.h>
#include <linux/bitmap.h>
#include <linux/random.h>
#include "range-uapi.h"
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include "thunderbolt-stream.h"
#include <linux/poll.h>
#include "thunderbolt-core.h"
#include <linux/pm_runtime.h>
#include "nhi_regs.h"
#include "rtpool-uapi.h"
#include <linux/uaccess.h>
#include <linux/uuid.h>
#include <linux/wait.h>

#include "stream-sg.h"
#include "progress-state.h"
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

/* TEST ONLY: bounded independent endpoints per discovered rtbytes link.
 * Each endpoint has one exclusive owner and unchanged DMA retirement rules.
 * RX HopIDs are allocated by the core. The control connection exchanges UUIDs
 * and receive HopIDs; BIND reserves only that peer's output path. No ConfigFS,
 * named streams, endpoint properties or mutable geometry. Payloads are bytes.
 */
#define TBSTREAM_DEV_RING_SIZE 1024
#define RTPOOL_TEST_MAX_RINGS 4
static uint rings_per_link = 1;
module_param(rings_per_link, uint, 0400);
MODULE_PARM_DESC(rings_per_link, "test-only independent ring pairs per cable (1, 2, 4)");
#define TBSTREAM_DEV_THROTTLING 8192

/* Immutable load-time switches allow independent qualification. */
static bool direct_poll, stall_diag;
/* Test selection is sampled once when an idle endpoint enables its rings. */
static bool rx_owner_poll;
module_param(rx_owner_poll, bool, 0600);
module_param(direct_poll, bool, 0400);
module_param(stall_diag, bool, 0400);
MODULE_PARM_DESC(direct_poll, "collect hardware completions in REAP/poll; 1ms fallback");
MODULE_PARM_DESC(stall_diag, "record TX progress stalls and peer-facing RX state");
static bool allow_import;
module_param(allow_import, bool, 0600);
MODULE_PARM_DESC(allow_import, "allow CAP_SYS_RAWIO DMA-BUF pool registration");

static_assert(sizeof(struct rtpool_range_header)==64);
static_assert(sizeof(struct rtpool_range_tx)==64);
static_assert(sizeof(struct rtpool_range_event)==48);
static_assert(sizeof(struct tbstream_zc_ring_stats) == 128);
static_assert(sizeof(struct tbstream_zc_stats) == 520);
static_assert(offsetof(struct tbstream_zc_stats, tx) == 264);
static_assert(sizeof(struct tbstream_zc_import_range) == 24);
static_assert(sizeof(struct tbstream_zc_import) == 88);
static_assert(offsetof(struct tbstream_zc_stats, rx) == 392);

/**
 * enum tbstream_frame_pdf - PDF numbers for tunneled frames
 * @TBSTREAM_FRAME_START: PDF of the start of the frame
 * @TBSTREAM_DATA: PDF of the DATA frame
 * @TBSTREAM_DATA_MORE: PDF of a DATA frame that is continued by the
 *			next frame of the same zero-copy message
 */
enum tbstream_frame_pdf {
	TBSTREAM_FRAME_START = 1,
	TBSTREAM_DATA = 2,
	TBSTREAM_RANGE_HEADER = 6,
	TBSTREAM_DATA_MORE = 4, /* PDF 3 is unused. */
};

/**
 * struct tbstream_frame - Frame submitted to/from the rings
 * @sdev: Pointer to the stream device
 * @frame: Underlying frame structure
 */
struct tbstream_frame {
	struct tbstream_dev *sdev;
	struct ring_frame frame;
	u64 range_id, range_offset;
	u32 range_bytes, range_first_len, range_pages;
};

/**
 * struct tbstream_zc_import_half - One imported directional frame pool
 * @dmabuf: Imported DMA-BUF; owns a file reference independent of the
 *	userspace fd
 * @attach: Attachment to the NHI DMA device
 * @sgt: DMA-mapped SG table, pinned for the life of the import
 * @iovas: One frame-aligned DMA address per pool slot (ring_size
 *	entries), flattened from @sgt
 *
 * The exporter owns payload memory and DMA synchronization. This driver owns
 * the attachment and frame descriptors; it never maps or copies payload pages.
 */
struct tbstream_zc_import_half {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	u64 *iovas;
};

/**
 * struct tbstream_ring - Stream RX/TX ring structure
 * @ring: Pointer to the API ring
 * @prod: Current value of producer
 * @cons: Current value of consumer
 * @frames: Holds the ring frames
 */
struct tbstream_ring {
	struct tb_ring *ring;
	unsigned long prod;
	unsigned long cons;
	struct tbstream_frame *frames;
	struct rtpool_range_header *headers;
	dma_addr_t headers_dma;
	struct device *headers_dev;
};

/**
 * struct tbstream_zc_counters - Monotonic counters for one zero-copy session
 * @tx_submit_calls: TX submit attempts
 * @tx_submit_frames: TX frames requested
 * @tx_callbacks: Non-canceled TX frame callbacks
 * @tx_terminal_callbacks: Message-ending TX callbacks
 * @tx_events: TX completion events queued
 * @tx_enqueue_errors: TX enqueue failures
 * @rx_callbacks: Non-canceled RX frame callbacks
 * @rx_data_more: Continuation RX callbacks
 * @rx_data: Message-ending DATA RX callbacks
 * @rx_events: RX events queued
 * @rx_repost_calls: RX repost attempts
 * @rx_repost_frames: RX frames requested for repost
 * @rx_repost_errors: RX enqueue failures during repost
 * @reap_calls: Event reap attempts
 * @reaped_events: Events copied and dequeued
 * @event_drops: Events that could not be queued
 * @crc_errors: RX CRC errors
 * @overrun_errors: RX buffer overruns
 * @canceled_callbacks: Ring callbacks canceled during shutdown
 * @failures: Transitions into terminal zero-copy failure
 */
struct tbstream_zc_counters {
	u64 tx_submit_calls;
	u64 tx_submit_frames;
	u64 tx_callbacks;
	u64 tx_terminal_callbacks;
	u64 tx_events;
	u64 tx_enqueue_errors;
	u64 rx_callbacks;
	u64 rx_data_more;
	u64 rx_data;
	u64 rx_events;
	u64 rx_repost_calls;
	u64 rx_repost_frames;
	u64 rx_repost_errors;
	u64 reap_calls;
	u64 reaped_events;
	u64 event_drops;
	u64 crc_errors;
	u64 overrun_errors;
	u64 canceled_callbacks;
	u64 failures;
};

/* Link object persists across exclusive opens. All DMA state belongs to the
 * current open. Successful retirement drains callbacks before reuse. A failed
 * retirement pins this object and module permanently instead of freeing DMA.
 */
struct rtpool_rx_lease {u64 id;u32 first,nframes;};
struct tbstream_dev {
	struct tb_service *svc;
	struct miscdevice misc;
	struct kref kref;
	int index;
	int in_hopid;
	int out_hopid;
	int users;
	bool started;
	bool range_mode;
	bool rx_owner;
	u64 range_epoch,range_tx_id,range_rx_head,range_rx_tail,range_rx_reaped;
	u32 range_rx_first_len;
	DECLARE_BITMAP(range_busy,TBSTREAM_DEV_RING_SIZE);
	struct rtpool_rx_lease range_leases[TBSTREAM_DEV_RING_SIZE];
	bool events_ready; /* Completion FIFO exists, including activation rollback. */
	bool retired;
	bool quarantined;
	bool removed;
	struct tbstream_zc_import_half *zc_tx_import;
	struct tbstream_zc_import_half *zc_rx_import;
	bool zc_failed;
	u32 zc_last_error;
	u32 zc_tx_pending;
	u64 zc_tx_done;
	u32 zc_rx_msg_frames;
	u32 zc_rx_msg_bytes;
	spinlock_t zc_lock;
	DECLARE_KFIFO_PTR(zc_events, struct rtpool_range_event);
	wait_queue_head_t wait;
	struct mutex lock;
	struct tbstream_ring tx_ring;
	struct tbstream_ring rx_ring;
	struct tbstream_zc_counters zc_counters;
	struct delayed_work progress_work;
	bool progress_active;
	struct rtpool_progress progress;
	struct rtpool_stall_state stall;
	atomic64_t watchdog_lock_misses;
};

static void tbstream_progress_work(struct work_struct *work);
static void tbstream_collect(struct tbstream_dev *sdev);
static void tbstream_progress_stop(struct tbstream_dev *sdev);
static void tbstream_observe_stall(struct tbstream_dev *sdev);
static DEFINE_IDA(tbstream_indices);
static const uuid_t tbstream_dir_uuid =
	UUID_INIT(0x1e40c5aa, 0xb387, 0x4bbf,
		  0xb1, 0x5e, 0xa9, 0x71, 0x02, 0x54, 0x6f, 0x22);
static struct tb_property_dir *tbstream_dir;

static void tbstream_ring_free(struct tbstream_ring *ring)
{
	ring->prod = 0;
	ring->cons = 0;
	kfree(ring->frames);
	if(ring->headers){dma_free_coherent(ring->headers_dev,TBSTREAM_DEV_RING_SIZE*sizeof(*ring->headers),ring->headers,ring->headers_dma);ring->headers=NULL;}
	ring->frames = NULL;
}

static inline struct tb_xdomain *tbstream_dev_xdomain(struct tbstream_dev *sdev)
{
	return tb_service_parent(sdev->svc);
}
static void tbstream_dev_release(struct kref *kref)
{
	struct tbstream_dev *sdev = container_of(kref, struct tbstream_dev, kref);
	struct tb_xdomain *xd = tbstream_dev_xdomain(sdev);

	if (sdev->out_hopid > 0)
		tb_xdomain_release_out_hopid(xd, sdev->out_hopid);
	if (sdev->in_hopid > 0)
		tb_xdomain_release_in_hopid(xd, sdev->in_hopid);
	tb_service_put(sdev->svc);
	ida_free(&tbstream_indices, sdev->index);
	kfree(sdev->misc.name);
	kfree(sdev);
}
static inline void tbstream_dev_put(struct tbstream_dev *sdev)
{
	kref_put(&sdev->kref, tbstream_dev_release);
}

static inline struct tbstream_dev *tbstream_dev_get(struct tbstream_dev *sdev)
{
	kref_get(&sdev->kref);
	return sdev;
}

static inline struct tbstream_dev *to_tbstream_dev(struct miscdevice *misc)
{
	return container_of(misc, struct tbstream_dev, misc);
}

static inline int tbstream_dev_valid(const struct tbstream_dev *sdev)
{
	if (READ_ONCE(sdev->removed) || tb_service_parent(sdev->svc)->is_unplugged)
		return -ENXIO;
	return 0;
}
/* sdev->zc_lock must be held. */
static bool tbstream_zc_fail_locked(struct tbstream_dev *sdev, u32 error)
{
	if (sdev->zc_failed)
		return false;

	sdev->zc_failed = true;
	sdev->zc_last_error = error;
	sdev->zc_counters.failures++;
	return true;
}

static void tbstream_dev_zc_fail(struct tbstream_dev *sdev, u32 error)
{
	unsigned long flags;
	bool wake;

	spin_lock_irqsave(&sdev->zc_lock, flags);
	wake = tbstream_zc_fail_locked(sdev, error);
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if (wake)
		wake_up_interruptible_poll(&sdev->wait, EPOLLHUP | EPOLLERR);
}

/* Called with zc_lock held. Metadata header stays in the registered RX pool;
 * the driver parses frame geometry only and never CPU-maps imported payload. */
static __poll_t tbstream_range_rx_locked(struct tbstream_dev *sdev,
                                       struct tbstream_frame *sf)
{
    u32 len=tb_ring_frame_size(&sf->frame);
    u32 count=sdev->zc_rx_msg_frames;
    struct rtpool_range_event ev={};
    struct rtpool_rx_lease *lease;

    if(sdev->zc_failed)return 0;
    if(!count){
        if(sf->frame.eof!=TBSTREAM_RANGE_HEADER || len!=sizeof(struct rtpool_range_header))goto protocol;
        sdev->zc_rx_msg_frames=1;sdev->zc_rx_msg_bytes=0;
        return 0;
    }
    if(sf->frame.eof!=TBSTREAM_DATA && sf->frame.eof!=TBSTREAM_DATA_MORE)goto protocol;
    if(!len || len>TB_MAX_FRAME_SIZE || count>=TBSTREAM_DEV_RING_SIZE-1)goto protocol;
    if(count==1)sdev->range_rx_first_len=len;
    else if(sf->frame.eof==TBSTREAM_DATA_MORE && len!=TB_MAX_FRAME_SIZE)goto protocol;
    sdev->zc_rx_msg_frames++;sdev->zc_rx_msg_bytes+=len;
    if(sf->frame.eof==TBSTREAM_DATA_MORE)return 0;
    if(sdev->range_rx_tail-sdev->range_rx_head>=TBSTREAM_DEV_RING_SIZE)goto protocol;
    ev.type=TBSTREAM_ZC_EV_RX;ev.nframes=sdev->zc_rx_msg_frames;
    ev.first=(sdev->rx_ring.prod-ev.nframes)%TBSTREAM_DEV_RING_SIZE;
    ev.bytes=sdev->zc_rx_msg_bytes;ev.id=++sdev->range_rx_tail;
    ev.epoch=sdev->range_epoch;ev.first_len=sdev->range_rx_first_len;
    lease=&sdev->range_leases[(ev.id-1)%TBSTREAM_DEV_RING_SIZE];
    lease->id=ev.id;lease->first=ev.first;lease->nframes=ev.nframes;
    sdev->zc_rx_msg_frames=0;sdev->zc_rx_msg_bytes=0;
    if(!kfifo_put(&sdev->zc_events,ev)){
        sdev->zc_counters.event_drops++;
        return tbstream_zc_fail_locked(sdev,TBSTREAM_ZC_ERROR_EVENT_DROP)?EPOLLHUP|EPOLLERR:0;
    }
    sdev->zc_counters.rx_events++;
    return EPOLLIN|EPOLLRDNORM;
protocol:
    return tbstream_zc_fail_locked(sdev,RTPOOL_RANGE_ERROR_PROTOCOL)?EPOLLHUP|EPOLLERR:0;
}

/* Caller holds zc_lock; return the notification to deliver after unlocking. */
static __poll_t
tbstream_dev_zc_rx_locked(struct tbstream_dev *sdev, struct tbstream_frame *sf)
{
	size_t size = tb_ring_size(sdev->rx_ring.ring);

	if (sdev->zc_failed)
		return 0;
	sdev->zc_rx_msg_frames++;
	sdev->zc_rx_msg_bytes += tb_ring_frame_size(&sf->frame);
	if (sf->frame.eof != TBSTREAM_DATA_MORE) {
		struct rtpool_range_event ev = {
			.type = TBSTREAM_ZC_EV_RX,
			.nframes = sdev->zc_rx_msg_frames,
			.bytes = sdev->zc_rx_msg_bytes,
		};

		ev.first = (sdev->rx_ring.prod - sdev->zc_rx_msg_frames) % size;
		sdev->zc_rx_msg_frames = 0;
		sdev->zc_rx_msg_bytes = 0;
		if (!kfifo_put(&sdev->zc_events, ev)) {
			sdev->zc_counters.event_drops++;
			return tbstream_zc_fail_locked(sdev, TBSTREAM_ZC_ERROR_EVENT_DROP) ?
				EPOLLHUP | EPOLLERR : 0;
		}
		sdev->zc_counters.rx_events++;
		return EPOLLIN | EPOLLRDNORM;
	}
	return 0;
}

static void
tbstream_dev_rx_callback(struct tb_ring *ring, struct ring_frame *frame,
			 bool canceled)
{
	struct tbstream_frame *sf = container_of(frame, typeof(*sf), frame);
	struct tbstream_dev *sdev = sf->sdev;
	unsigned long flags;
	__poll_t wake = 0;

	spin_lock_irqsave(&sdev->zc_lock, flags);
	if (canceled) {
		sdev->zc_counters.canceled_callbacks++;
		goto unlock;
	}
	sdev->rx_ring.prod++;
	sdev->zc_counters.rx_callbacks++;
	if (stall_diag && !sdev->progress.first_rx_ns)
		sdev->progress.first_rx_ns = ktime_get_ns();
	switch (sf->frame.eof) {
	case TBSTREAM_DATA_MORE:
		sdev->zc_counters.rx_data_more++;
		break;
	case TBSTREAM_DATA:
		sdev->zc_counters.rx_data++;
		break;
	default:
		break;
	}
	if (sf->frame.flags & RING_DESC_CRC_ERROR)
		sdev->zc_counters.crc_errors++;
	if (sf->frame.flags & RING_DESC_BUFFER_OVERRUN)
		sdev->zc_counters.overrun_errors++;
	if (sf->frame.flags & (RING_DESC_CRC_ERROR | RING_DESC_BUFFER_OVERRUN)) {
		u32 error = sf->frame.flags & RING_DESC_CRC_ERROR ?
			TBSTREAM_ZC_ERROR_RX_CRC : TBSTREAM_ZC_ERROR_RX_OVERRUN;

		if (tbstream_zc_fail_locked(sdev, error))
			wake = EPOLLHUP | EPOLLERR;
	} else {
		wake = sdev->range_mode ? tbstream_range_rx_locked(sdev,sf) : tbstream_dev_zc_rx_locked(sdev, sf);
	}
unlock:
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if (!canceled) {
		if (sf->frame.flags & RING_DESC_CRC_ERROR)
			pr_warn("RX CRC error\n");
		else if (sf->frame.flags & RING_DESC_BUFFER_OVERRUN)
			pr_warn("RX buffer overrun\n");
	}
	if (wake)
		wake_up_interruptible_poll(&sdev->wait, wake);
}

static int tbstream_dev_alloc_rx_buffers(struct tbstream_dev *sdev)
{
	struct tbstream_ring *ring = &sdev->rx_ring;
	size_t size = tb_ring_size(ring->ring);
	int i, ret;
	LIST_HEAD(batch);

	ring->frames = kcalloc(size, sizeof(*ring->frames), GFP_KERNEL);
	if (!ring->frames)
		return -ENOMEM;
	ring->cons = 0;
	ring->prod = 0;
	for (i = 0; i < size; i++) {
		struct tbstream_frame *sf = &ring->frames[i];
		sf->sdev = sdev;
		sf->frame.callback = tbstream_dev_rx_callback;
		sf->frame.buffer_phy = sdev->zc_rx_import->iovas[i];
		list_add_tail(&sf->frame.list, &batch);
	}
	ret = tb_ring_enqueue_batch(ring->ring, &batch);
	if (ret)
		while (!list_empty(&batch))
			list_del_init(batch.next);
	return ret;
}

static void
tbstream_dev_tx_callback(struct tb_ring *ring, struct ring_frame *frame,
			 bool canceled)
{
	struct tbstream_frame *sf = container_of(frame, typeof(*sf), frame);
	struct tbstream_dev *sdev = sf->sdev;
	unsigned long flags;
	bool wake_error = false;
	bool wake = false;

	if (canceled) {
		spin_lock_irqsave(&sdev->zc_lock, flags);
		sdev->zc_counters.canceled_callbacks++;
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		return;
	}

	spin_lock_irqsave(&sdev->zc_lock, flags);
	sdev->tx_ring.prod++;
	sdev->zc_counters.tx_callbacks++;
	if (stall_diag && !sdev->progress.first_tx_complete_ns)
		sdev->progress.first_tx_complete_ns = ktime_get_ns();
	if (sf->frame.eof == TBSTREAM_DATA)
		sdev->zc_counters.tx_terminal_callbacks++;
	if (sdev->zc_failed) {
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		return;
	}
	sdev->zc_tx_pending++;
	if (sf->frame.eof == TBSTREAM_DATA) {
		struct rtpool_range_event ev = {
			.type = TBSTREAM_ZC_EV_TX_DONE,
			.nframes = sdev->zc_tx_pending,
		};
		size_t size = tb_ring_size(ring);

		sdev->zc_tx_done += sdev->zc_tx_pending;
		ev.first = (sdev->zc_tx_done - sdev->zc_tx_pending) % size;
		sdev->zc_tx_pending = 0;
        if(sdev->range_mode){
            ev.id=sf->range_id;ev.offset=sf->range_offset;ev.bytes=sf->range_bytes;
            ev.first_len=sf->range_first_len;ev.epoch=sdev->range_epoch;
            bitmap_clear(sdev->range_busy,sf->range_offset/TB_MAX_FRAME_SIZE,sf->range_pages);
        }
        if (!kfifo_put(&sdev->zc_events, ev)) {
			sdev->zc_counters.event_drops++;
			wake_error = tbstream_zc_fail_locked(sdev,
							     TBSTREAM_ZC_ERROR_EVENT_DROP);
		} else {
			sdev->zc_counters.tx_events++;
			wake = true;
		}
	}
	spin_unlock_irqrestore(&sdev->zc_lock, flags);

	if (wake_error)
		wake_up_interruptible_poll(&sdev->wait,
					   EPOLLHUP | EPOLLERR);
	else if (wake)
		wake_up_interruptible_poll(&sdev->wait,
				EPOLLIN | EPOLLOUT | EPOLLWRNORM);
}

static int tbstream_dev_alloc_tx_buffers(struct tbstream_dev *sdev)
{
	struct tbstream_ring *ring = &sdev->tx_ring;
	size_t size = tb_ring_size(ring->ring);
	int i;

	ring->frames = kcalloc(size, sizeof(*ring->frames), GFP_KERNEL);
	if (!ring->frames)
		return -ENOMEM;
	if(sdev->range_mode){
        ring->headers_dev=ring->ring->nhi->dev;
        ring->headers=dma_alloc_coherent(ring->headers_dev,size*sizeof(*ring->headers),&ring->headers_dma,GFP_KERNEL);
        if(!ring->headers){kfree(ring->frames);ring->frames=NULL;return -ENOMEM;}
    }
    ring->cons = 0;
	ring->prod = size - 1;
	for (i = 0; i < size; i++) {
		struct tbstream_frame *sf = &ring->frames[i];
		sf->sdev = sdev;
		sf->frame.callback = tbstream_dev_tx_callback;
		sf->frame.buffer_phy = sdev->zc_tx_import->iovas[i];
		sf->frame.sof = TBSTREAM_FRAME_START;
	}
	return 0;
}

static int tbstream_quarantine(struct tbstream_dev *sdev, int error);

static int tbstream_dev_start(struct tbstream_dev *sdev)
{
	struct tb_xdomain *xd = tbstream_dev_xdomain(sdev);
	u16 sof_mask, eof_mask;
	struct tb_ring *ring;
	int ret, e2e_tx_hop;
	unsigned int ring_flags = RING_FLAG_FRAME | RING_FLAG_E2E |
		RING_FLAG_BATCH | (direct_poll ? RING_FLAG_DIRECT_POLL : 0);

	ring = tb_ring_alloc_tx(xd->tb->nhi, -1, TBSTREAM_DEV_RING_SIZE,
				ring_flags);
	if (!ring)
		return -ENOMEM;
	sdev->tx_ring.ring = ring;

	ret = tbstream_dev_alloc_tx_buffers(sdev);
	if (ret)
		goto err_free_tx_buffers;

	e2e_tx_hop = ring->hop;
	sof_mask = BIT(TBSTREAM_FRAME_START);
	eof_mask = BIT(TBSTREAM_DATA) | BIT(TBSTREAM_DATA_MORE) | (sdev->range_mode?BIT(TBSTREAM_RANGE_HEADER):0);

	ring = tb_ring_alloc_rx(xd->tb->nhi, -1, TBSTREAM_DEV_RING_SIZE,
				ring_flags | (sdev->rx_owner ? RING_FLAG_DIRECT_POLL : 0), e2e_tx_hop,
				sof_mask, eof_mask, NULL, NULL);
	if (!ring) {
		ret = -ENOMEM;
		goto err_free_tx_buffers;
	}
	sdev->rx_ring.ring = ring;

	tb_ring_throttling(sdev->tx_ring.ring, TBSTREAM_DEV_THROTTLING);
	tb_ring_throttling(sdev->rx_ring.ring, TBSTREAM_DEV_THROTTLING);

	tb_ring_start(sdev->tx_ring.ring);
	tb_ring_start(sdev->rx_ring.ring);

	ret = tbstream_dev_alloc_rx_buffers(sdev);
	if (ret)
		goto err_stop;

	/*
	 * Enable the DMA paths only after the receive ring is running and
	 * fully primed. Otherwise the remote host can transmit before there
	 * are receive descriptors available, which can leave E2E flow control
	 * without credits when the device is reopened.
	 */
	if (stall_diag)
		sdev->progress.rx_primed_ns = ktime_get_ns();
	ret = tb_xdomain_enable_paths(xd, sdev->out_hopid,
				      sdev->tx_ring.ring->hop,
				      sdev->in_hopid,
				      sdev->rx_ring.ring->hop);
	if (ret)
		goto err_stop;

	return 0;

err_stop:
	tb_ring_stop(sdev->rx_ring.ring);
	tb_ring_stop(sdev->tx_ring.ring);
	/* Activation may already have published descriptors: retain on failure. */
	sdev->started = true;
	return tbstream_quarantine(sdev, ret);
err_free_tx_buffers:
	tbstream_ring_free(&sdev->tx_ring);
	tb_ring_free(sdev->tx_ring.ring);
	sdev->tx_ring.ring = NULL;

	return ret;
}

/* Failed retirement holds module, endpoint and DMA-BUFs until controlled
 * device reset/reboot. Milestone 1 intentionally has no force-release API. */
static int tbstream_quarantine(struct tbstream_dev *sdev, int error)
{
	if (!sdev->quarantined) {
		sdev->quarantined = true;
		tbstream_dev_get(sdev);
		__module_get(THIS_MODULE);
		pr_err("rtpool device %d QUARANTINED error=%d; DMA resources retained\n",
		       sdev->index, error);
	}
	return error;
}

/* Read only our stopped rings. Pinned 7.2.9 register layout. Readback flushes
 * posted MMIO; callback drain alone does not prove the ring was disabled. */
static bool tbstream_stopped(struct tb_ring *ring)
{
	struct tb_nhi *nhi = ring->nhi;
	void __iomem *desc = nhi->iobase +
		(ring->is_tx ? REG_TX_RING_BASE : REG_RX_RING_BASE) + ring->hop * 16;
	void __iomem *options = nhi->iobase +
		(ring->is_tx ? REG_TX_OPTIONS_BASE : REG_RX_OPTIONS_BASE) + ring->hop * 32;
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&nhi->lock, flags);
	spin_lock(&ring->lock);
	ok = !nhi->going_away && !ring->running &&
		list_empty(&ring->queue) && list_empty(&ring->in_flight) &&
		ioread32(options) == 0 && ioread32(desc) == 0 &&
		ioread32(desc + 4) == 0 && ioread32(desc + 8) == 0 &&
		ioread32(desc + 12) == 0;
	spin_unlock(&ring->lock);
	spin_unlock_irqrestore(&nhi->lock, flags);
	return ok;
}

static int tbstream_dev_stop(struct tbstream_dev *sdev)
{
	struct tb_xdomain *xd = tbstream_dev_xdomain(sdev);
	struct device *dev = sdev->tx_ring.ring->nhi->dev;
	int ret, path_ret;
	bool drained, stopped;

	tbstream_progress_stop(sdev);
	if (sdev->quarantined)
		return -EIO;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return tbstream_quarantine(sdev, ret);
	if (direct_poll || sdev->rx_owner) {
		u64 deadline = ktime_get_ns() + 500 * NSEC_PER_MSEC;
		do {
			tbstream_collect(sdev);
			drained = tb_ring_flush(sdev->tx_ring.ring, 0);
			if (drained)
				break;
			usleep_range(100, 200);
		} while (ktime_get_ns() < deadline);
	} else {
		drained = tb_ring_flush(sdev->tx_ring.ring, 500);
	}
	path_ret = xd ? tb_xdomain_disable_paths(xd, sdev->out_hopid,
		sdev->tx_ring.ring->hop, sdev->in_hopid,
		sdev->rx_ring.ring->hop) : -ENODEV;
	tb_ring_stop(sdev->tx_ring.ring);
	tb_ring_stop(sdev->rx_ring.ring);
	stopped = tbstream_stopped(sdev->tx_ring.ring) &&
		tbstream_stopped(sdev->rx_ring.ring);
	pm_runtime_put(dev);
	if (!drained || path_ret || !stopped)
		return tbstream_quarantine(sdev, path_ret ?: -EIO);

	tbstream_ring_free(&sdev->rx_ring);
	tb_ring_free(sdev->rx_ring.ring);
	sdev->rx_ring.ring = NULL;
	tbstream_ring_free(&sdev->tx_ring);
	tb_ring_free(sdev->tx_ring.ring);
	sdev->tx_ring.ring = NULL;
	if (sdev->events_ready) {
		sdev->events_ready = false;
		kfifo_free(&sdev->zc_events);
	}
	sdev->started = false;
	sdev->retired = true;
	return 0;
}

static __poll_t
tbstream_dev_fops_poll(struct file *file, struct poll_table_struct *wait)
{
	struct tbstream_dev *sdev = to_tbstream_dev(file->private_data);
	unsigned long flags;
	__poll_t mask = 0;

	poll_wait(file, &sdev->wait, wait);
	guard(mutex)(&sdev->lock);
	if (sdev->retired || sdev->quarantined || tbstream_dev_valid(sdev))
		return EPOLLHUP | EPOLLERR;
	if (!sdev->started)
		return 0;
	tbstream_collect(sdev);
	/* Completion callbacks update all three readiness conditions here. */
	spin_lock_irqsave(&sdev->zc_lock, flags);
	if (!kfifo_is_empty(&sdev->zc_events))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (sdev->zc_failed)
		mask |= EPOLLHUP | EPOLLERR;
	else if (sdev->tx_ring.prod > sdev->tx_ring.cons)
		mask |= EPOLLOUT | EPOLLWRNORM;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	return mask;
}

static int tbstream_dev_zc_enable(struct tbstream_dev *sdev)
{
	int ret;

	if (PAGE_SIZE != TB_MAX_FRAME_SIZE)
		return -EOPNOTSUPP;
	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;
	ret = tbstream_dev_valid(sdev);
	if (ret)
		goto out_unlock;
	if (sdev->retired || sdev->quarantined) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}
	if (sdev->users != 1 || sdev->out_hopid <= 0 ||
	    !sdev->zc_tx_import || !sdev->zc_rx_import) {
		ret = -EINVAL;
		goto out_unlock;
	}
	if (sdev->started)
		goto out_unlock;

	atomic64_set(&sdev->watchdog_lock_misses, 0);
	memset(&sdev->progress, 0, sizeof(sdev->progress));
	memset(&sdev->stall, 0, sizeof(sdev->stall));
	sdev->progress.version = RTPOOL_PROGRESS_VERSION;
	sdev->progress.struct_size = sizeof(sdev->progress);
	sdev->rx_owner = !direct_poll && !sdev->range_mode && READ_ONCE(rx_owner_poll);
	sdev->progress.mode = (sdev->rx_owner ? 0x100 : 0) | (direct_poll ? 1 : 0) | RTPOOL_PROGRESS_BATCH |
		(stall_diag ? 4 : 0);
	/* Initialize completion state before posting any RX descriptor. */
	sdev->zc_tx_pending = 0;
	sdev->zc_tx_done = 0;
    sdev->range_tx_id=0;sdev->range_rx_head=0;sdev->range_rx_tail=0;sdev->range_rx_reaped=0;
    bitmap_zero(sdev->range_busy,TBSTREAM_DEV_RING_SIZE);
	sdev->zc_rx_msg_frames = 0;
	sdev->zc_rx_msg_bytes = 0;
	sdev->zc_failed = false;
	sdev->zc_last_error = TBSTREAM_ZC_ERROR_NONE;
	memset(&sdev->zc_counters, 0, sizeof(sdev->zc_counters));
	ret = kfifo_alloc(&sdev->zc_events, TBSTREAM_DEV_RING_SIZE * 2, GFP_KERNEL);
	if (ret)
		goto out_unlock;
	smp_wmb();
	WRITE_ONCE(sdev->events_ready, true);
	ret = tbstream_dev_start(sdev);
	if (!ret) {
		sdev->started = true;
		if (stall_diag)
			sdev->progress.enabled_ns = ktime_get_ns();
		if (direct_poll || sdev->rx_owner || stall_diag) {
			WRITE_ONCE(sdev->progress_active, true);
			schedule_delayed_work(&sdev->progress_work, msecs_to_jiffies(1));
		}
		wake_up_interruptible(&sdev->wait);
	} else if (!sdev->quarantined) {
		sdev->events_ready = false;
		kfifo_free(&sdev->zc_events);
	}
out_unlock:
	mutex_unlock(&sdev->lock);
	return ret;
}

static int tbstream_dev_zc_submit_tx(struct tbstream_dev *sdev, void __user *arg)
{
	struct tbstream_zc_tx tx;
	unsigned long flags;
	size_t size;
	u32 i;
	int ret;
	LIST_HEAD(batch);

	if (copy_from_user(&tx, arg, sizeof(tx)))
		return -EFAULT;
	if (!tx.nframes || !tx.last_len || tx.last_len > TB_MAX_FRAME_SIZE || tx.reserved)
		return -EINVAL;
	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;
	if(sdev->range_mode){ret=-EOPNOTSUPP;goto out;}
	ret = tbstream_dev_valid(sdev);
	if (ret)
		goto out;
	if (!sdev->started || !sdev->events_ready) {
		ret = -EINVAL;
		goto out;
	}
	spin_lock_irqsave(&sdev->zc_lock, flags);
	sdev->zc_counters.tx_submit_calls++;
	sdev->zc_counters.tx_submit_frames += tx.nframes;
	size = tb_ring_size(sdev->tx_ring.ring);
	ret = sdev->zc_failed ? -EIO :
		tx.nframes >= size ? -EINVAL :
		tx.nframes > sdev->tx_ring.prod - sdev->tx_ring.cons ? -ENOBUFS : 0;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if (ret)
		goto out;
	tx.first = sdev->tx_ring.cons % size;
	if (copy_to_user(arg, &tx, sizeof(tx))) {
		ret = -EFAULT;
		goto out;
	}
	if (stall_diag) {
		u64 now = ktime_get_ns();
		u64 completed;
		spin_lock_irqsave(&sdev->zc_lock, flags);
		completed = sdev->zc_counters.tx_callbacks;
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		if (!sdev->progress.first_submit_ns)
			sdev->progress.first_submit_ns = now;
		/* Observe before adding work: new submissions must not postpone
		 * detection of an older pending transfer. */
		tbstream_observe_stall(sdev);
		if (!sdev->stall.pending) {
			sdev->stall.pending = true;
			sdev->stall.since_ns = now;
			sdev->stall.completed = completed;
		}
	}
	for (i = 0; i < tx.nframes; i++) {
		struct tbstream_frame *sf = &sdev->tx_ring.frames[(tx.first + i) % size];
		bool last = i == tx.nframes - 1;
		u32 len = last ? tx.last_len : TB_MAX_FRAME_SIZE;
		sf->frame.size = len < TB_MAX_FRAME_SIZE ? len : 0;
		sf->frame.eof = last ? TBSTREAM_DATA : TBSTREAM_DATA_MORE;
		sf->frame.flags = last ? 0 : RING_FRAME_NO_INTERRUPT;
		list_add_tail(&sf->frame.list, &batch);
	}
	/* Account before publication; callbacks may run immediately. */
	spin_lock_irqsave(&sdev->zc_lock, flags);
	sdev->tx_ring.cons += tx.nframes;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	ret = tb_ring_enqueue_batch(sdev->tx_ring.ring, &batch);
	if (ret) {
		spin_lock_irqsave(&sdev->zc_lock, flags);
		sdev->tx_ring.cons -= tx.nframes;
		sdev->zc_counters.tx_enqueue_errors++;
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		while (!list_empty(&batch))
			list_del_init(batch.next);
	}

out:
	mutex_unlock(&sdev->lock);
	return ret;
}

static int range_publish_locked(struct tbstream_dev *sdev, struct rtpool_range_tx tx, void __user *arg, bool defer)
{
    struct tbstream_ring *ring=&sdev->tx_ring;
    struct rtpool_range_header *header;
    unsigned long flags;
    u32 pages, first_page, first_len, i, remain, page, sub;
    int ret;
    LIST_HEAD(batch);
    if(!tx.bytes || tx.flags || !tx.id || tx.offset>TBSTREAM_DEV_RING_SIZE*TB_MAX_FRAME_SIZE ||
       tx.bytes>TBSTREAM_DEV_RING_SIZE*TB_MAX_FRAME_SIZE-tx.offset)return -EINVAL;
    first_page=tx.offset/TB_MAX_FRAME_SIZE;sub=tx.offset%TB_MAX_FRAME_SIZE;
    pages=DIV_ROUND_UP(sub+tx.bytes,TB_MAX_FRAME_SIZE);
    if(pages+1>=TBSTREAM_DEV_RING_SIZE)return -EMSGSIZE;
    first_len=min_t(u32,TB_MAX_FRAME_SIZE-sub,tx.bytes);
    ret=tbstream_dev_valid(sdev);if(ret)goto out;
    if(!sdev->range_mode || !sdev->started || !sdev->events_ready){ret=-EOPNOTSUPP;goto out;}
    if(tx.epoch!=sdev->range_epoch){ret=-ESTALE;goto out;}
    if(tx.id<=sdev->range_tx_id){ret=-EINVAL;goto out;}
    spin_lock_irqsave(&sdev->zc_lock,flags);
    sdev->zc_counters.tx_submit_calls++;sdev->zc_counters.tx_submit_frames+=pages+1;
    ret=sdev->zc_failed?-EIO:pages+1>ring->prod-ring->cons?-ENOBUFS:0;
    if(!ret)for(i=0;i<pages;++i)if(test_bit(first_page+i,sdev->range_busy)){ret=-EBUSY;break;}
    spin_unlock_irqrestore(&sdev->zc_lock,flags);
    if(ret)goto out;
    tx.first=ring->cons%TBSTREAM_DEV_RING_SIZE;tx.nframes=pages+1;
    /* Copy result before publication: EFAULT never means ambiguous acceptance. */
    if(arg && copy_to_user(arg,&tx,sizeof(tx))){ret=-EFAULT;goto out;}
    header=&ring->headers[tx.first];
    *header=(struct rtpool_range_header){
        .magic=cpu_to_le32(RTPOOL_RANGE_MAGIC),.version=cpu_to_le32(RTPOOL_RANGE_VERSION),
        .bytes=cpu_to_le32(tx.bytes),.first_len=cpu_to_le32(first_len),
        .epoch=cpu_to_le64(tx.epoch),.id=cpu_to_le64(tx.id),.flow=cpu_to_le64(tx.flow),
        .sequence=cpu_to_le64(tx.sequence),.logical_offset=cpu_to_le64(tx.logical_offset),
        .source_offset=cpu_to_le64(tx.offset)};
    remain=tx.bytes;page=first_page;
    for(i=0;i<tx.nframes;++i){
        struct tbstream_frame *sf=&ring->frames[(tx.first+i)%TBSTREAM_DEV_RING_SIZE];
        bool last=i==tx.nframes-1;
        u32 len;
        if(!i){len=sizeof(*header);sf->frame.buffer_phy=ring->headers_dma+tx.first*sizeof(*header);}
        else {len=min_t(u32,TB_MAX_FRAME_SIZE-sub,remain);sf->frame.buffer_phy=sdev->zc_tx_import->iovas[page++]+sub;remain-=len;sub=0;}
        sf->frame.size=len<TB_MAX_FRAME_SIZE?len:0;
        sf->frame.eof=!i?TBSTREAM_RANGE_HEADER:last?TBSTREAM_DATA:TBSTREAM_DATA_MORE;
        sf->frame.flags=last?0:RING_FRAME_NO_INTERRUPT;
        if(last){sf->range_id=tx.id;sf->range_offset=tx.offset;sf->range_bytes=tx.bytes;sf->range_first_len=first_len;sf->range_pages=pages;}
        list_add_tail(&sf->frame.list,&batch);
    }
    if(stall_diag){
        u64 now=ktime_get_ns();
        if(!sdev->progress.first_submit_ns)sdev->progress.first_submit_ns=now;
        tbstream_observe_stall(sdev);
        if(!sdev->stall.pending){sdev->stall.pending=true;sdev->stall.since_ns=now;
            spin_lock_irqsave(&sdev->zc_lock,flags);sdev->stall.completed=sdev->zc_counters.tx_callbacks;spin_unlock_irqrestore(&sdev->zc_lock,flags);}
    }
    dma_wmb();
    spin_lock_irqsave(&sdev->zc_lock,flags);
    bitmap_set(sdev->range_busy,first_page,pages);ring->cons+=tx.nframes;
    spin_unlock_irqrestore(&sdev->zc_lock,flags);
    if (!defer) ret=tb_ring_enqueue_batch(ring->ring,&batch);
#ifdef RTPOOL_GPU_TRIALS
    else if (tx.bytes==65536 && !tx.offset && tx.nframes==17)
        ret=tb_ring_arm_gpu64k(ring->ring,&batch,17*(tx.id-1));
    else ret=tb_ring_arm_gpu64(ring->ring,&batch,2*(tx.id-1));
#else
    else ret=-EOPNOTSUPP;
#endif
    if(ret){
        spin_lock_irqsave(&sdev->zc_lock,flags);ring->cons-=tx.nframes;
        bitmap_clear(sdev->range_busy,first_page,pages);sdev->zc_counters.tx_enqueue_errors++;
        spin_unlock_irqrestore(&sdev->zc_lock,flags);
        while(!list_empty(&batch))list_del_init(batch.next);
    }else sdev->range_tx_id=tx.id;
out:
    return ret;
}


static int tbstream_range_submit(struct tbstream_dev *sdev, void __user *arg)
{
    struct rtpool_range_tx tx;int ret;
    if(copy_from_user(&tx,arg,sizeof(tx)))return -EFAULT;
    if(mutex_lock_interruptible(&sdev->lock))return -ERESTARTSYS;
    ret=range_publish_locked(sdev,tx,arg,false);
    mutex_unlock(&sdev->lock);return ret;
}
#ifdef RTPOOL_GPU_TRIALS
/* Invoked under the exclusive endpoint mutex for the entire group. */
struct series_context {
	struct tbstream_dev *sdev;
	u64 epoch, first_id;
	unsigned int offset_index, publisher, bytes;
 struct rtpool_rtt_gate __user *gate;
 unsigned long session_deadline;
	u64 id;
};
static int series_arm(void *owner)
{
	struct series_context *c = owner;
	struct rtpool_range_tx tx = {
		.epoch = c->epoch, .id = c->id, .flow = 1, .sequence = c->id,
		.offset = c->gate ? 0 : c->offset_index * 64, .bytes = c->bytes ?: 64,
	};
	return range_publish_locked(c->sdev, tx, NULL, c->publisher != 0);
}
static int series_complete(void *owner)
{
	struct series_context *c = owner;
	struct tbstream_dev *sdev = c->sdev;
	struct tb_ring *ring = sdev->tx_ring.ring;
	struct rtpool_range_event event;
	unsigned long flags;
	unsigned int n=1+DIV_ROUND_UP(c->bytes ?: 64,4096);
 bool valid;

	if (!tb_ring_flush(ring, 2000))
		return -ETIMEDOUT;
	flush_work(&ring->work);
	spin_lock_irqsave(&sdev->zc_lock, flags);
	valid = !sdev->zc_failed && sdev->zc_tx_done == n*c->id &&
		sdev->zc_counters.tx_callbacks == n*c->id &&
		sdev->zc_counters.tx_events == c->id && !sdev->zc_counters.canceled_callbacks &&
		kfifo_peek(&sdev->zc_events, &event) && event.type==TBSTREAM_ZC_EV_TX_DONE &&
		event.id==c->id && event.epoch==c->epoch && event.bytes==(c->bytes ?: 64) &&
		event.offset==(c->gate ? 0 : c->offset_index*64) && event.nframes==n &&
		event.first==((n*(c->id-1))%1024);
	if (valid) {
		kfifo_skip(&sdev->zc_events);
		sdev->zc_counters.reaped_events++;
	}
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if(valid && c->gate && put_user((u32)c->id,&c->gate->completed))return -EFAULT;
 return valid ? 0 : -EPROTO;
}
static void series_select(void *owner, unsigned int index)
{
	struct series_context *c = owner;
	c->id = c->first_id + index;
	c->offset_index = index;
}
static int rtt_wait(void *owner, unsigned index)
{
    struct series_context *c=owner;
    unsigned long until=jiffies+msecs_to_jiffies(4000);
    u32 ready;
    if (!index && put_user((u32)c->first_id,&c->gate->armed)) return -EFAULT;
    do {
        if (c->session_deadline && time_after_eq(jiffies,c->session_deadline)) return -ETIMEDOUT;
        if (get_user(ready,&c->gate->ready)) return -EFAULT;
        if (ready==c->first_id+index) { smp_rmb(); return 0; }
        if (ready>c->first_id+index) return -EPROTO;
        if (signal_pending(current)) return -EINTR;
        cpu_relax(); cond_resched();
    } while (time_before(jiffies,until));
    return -ETIMEDOUT;
}

static int rtt_run(struct tbstream_dev *sdev, void __user *arg)
{
    struct rtpool_rtt_req req;
    struct usb4_trial t={};
    struct series_context c={ .sdev=sdev, .publisher=2 };
    struct rtpool_series_sample *samples;
    int ret;
    if (!capable(CAP_SYS_RAWIO) || direct_poll || sdev->rx_owner) return -EACCES;
    if (copy_from_user(&req,arg,sizeof(req))) return -EFAULT;
    if (!req.count || req.count > RTPOOL_RTT_MAX_COUNT || req.count % RTPOOL_RTT_GROUP || (req.bytes!=64 && req.bytes!=65536) ||
        !req.first || req.first>U32_MAX-req.count || !req.gate || !req.items) return -EINVAL;
    c.first_id=req.first;c.bytes=req.bytes;c.epoch=req.epoch;
    c.gate=u64_to_user_ptr(req.gate);
    samples=kvcalloc(req.count,sizeof(*samples),GFP_KERNEL);
    if (!samples) return -ENOMEM;
    t.rtt=kvcalloc(req.count,sizeof(*t.rtt),GFP_KERNEL);
    if (!t.rtt){kvfree(samples);return -ENOMEM;}
    mutex_lock(&sdev->lock);
    if (tbstream_dev_valid(sdev) || sdev->quarantined || sdev->retired ||
        !sdev->range_mode || !sdev->started || !sdev->events_ready ||
        req.epoch!=sdev->range_epoch || req.first!=sdev->range_tx_id+1 ||
        !kfifo_is_empty(&sdev->zc_events)) {ret=-EINVAL;goto out;}
    t.provider=sdev->tx_ring.ring->nhi->dev;t.hop=sdev->tx_ring.ring->hop;
    t.count=req.count;t.first_id=req.first;t.samples=samples;t.owner=&c;
    t.select=series_select;t.arm=series_arm;t.complete=series_complete;t.before=rtt_wait;
    t.frames=1+DIV_ROUND_UP(req.bytes,4096);
    if (req.count > RTPOOL_RTT_GROUP)
        c.session_deadline = jiffies + msecs_to_jiffies(10000);
    ret=amdgpu_usb4_gpu64(&t);
    if (ret && t.accepted) {
        unsigned long flags;
        spin_lock_irqsave(&sdev->zc_lock,flags);
        tbstream_zc_fail_locked(sdev,RTPOOL_RANGE_ERROR_PROTOCOL);
        bitmap_set(sdev->range_busy,0,DIV_ROUND_UP(req.bytes,4096));
        spin_unlock_irqrestore(&sdev->zc_lock,flags);
        tbstream_quarantine(sdev,ret);
        ret=-EOWNERDEAD;
    }
    if(!ret && copy_to_user(u64_to_user_ptr(req.items),t.rtt,req.count*sizeof(*t.rtt)))ret=-EFAULT;
out:
    mutex_unlock(&sdev->lock);kvfree(t.rtt);kvfree(samples);return ret;
}

static int series_run(struct tbstream_dev *sdev, void __user *arg)
{
	struct rtpool_series req;
	struct usb4_trial trial = {};
	struct series_context c = { .sdev=sdev };
	struct rtpool_series_sample *samples;
	unsigned int i;
	int ret = 0;

	if (!capable(CAP_SYS_RAWIO) || direct_poll || sdev->rx_owner || copy_from_user(&req,arg,sizeof(req)))
		return -EACCES;
	if (!req.count || req.count>128 || req.publisher>2 || !req.samples ||
	    !req.first_id || req.first_id>U32_MAX-req.count)
		return -EINVAL;
	samples=kcalloc(req.count,sizeof(*samples),GFP_KERNEL);
	if (!samples)return -ENOMEM;
	mutex_lock(&sdev->lock);
	if (tbstream_dev_valid(sdev) || sdev->quarantined || sdev->retired ||
	    !sdev->range_mode || !sdev->started || !sdev->events_ready ||
	    req.epoch!=sdev->range_epoch || req.first_id!=sdev->range_tx_id+1 ||
	    !kfifo_is_empty(&sdev->zc_events)) {ret=-EINVAL;goto out;}
	c.epoch=req.epoch;c.first_id=req.first_id;c.publisher=req.publisher;
	trial.provider=sdev->tx_ring.ring->nhi->dev;trial.hop=sdev->tx_ring.ring->hop;
	trial.arm=series_arm;trial.complete=series_complete;trial.select=series_select;trial.owner=&c;
	trial.first_id=req.first_id;
	trial.samples=samples;
	req.setup_ns=req.teardown_ns=0;
	if (req.publisher==2) {
		trial.count=req.count;
		ret=amdgpu_usb4_gpu64(&trial);
		req.setup_ns=trial.setup_ns;req.teardown_ns=trial.teardown_ns;
	} else {
		for (i=0;i<req.count && !ret;++i) {
			u64 begin=ktime_get_ns();
			series_select(&c,i);
			trial.accepted=false;
			if (!req.publisher) {
				ret=series_arm(&c);
				if (!ret){trial.accepted=true;ret=series_complete(&c);}
				samples[i].local_ns=ktime_get_ns()-begin;
			} else {
				trial.count=1;trial.index_base=i;trial.samples=samples+i;
				ret=amdgpu_usb4_gpu64(&trial);
				samples[i].setup_ns=trial.setup_ns;samples[i].teardown_ns=trial.teardown_ns;
				samples[i].local_ns=ktime_get_ns()-begin;
			}
		}
	}
	if (ret && trial.accepted) {
		unsigned long flags;
		spin_lock_irqsave(&sdev->zc_lock,flags);
		tbstream_zc_fail_locked(sdev,RTPOOL_RANGE_ERROR_PROTOCOL);
		bitmap_set(sdev->range_busy,(c.offset_index*64)/4096,1);
		spin_unlock_irqrestore(&sdev->zc_lock,flags);
		tbstream_quarantine(sdev,ret);ret=-EOWNERDEAD;
	}
	if (!ret && (copy_to_user(u64_to_user_ptr(req.samples),samples,req.count*sizeof(*samples)) ||
		     copy_to_user(arg,&req,sizeof(req))))ret=-EFAULT;
out:
	mutex_unlock(&sdev->lock);
	kfree(samples);
	return ret;
}

#endif /* RTPOOL_GPU_TRIALS */

static int tbstream_dev_zc_post_rx(struct tbstream_dev *sdev, u32 nframes, const struct rtpool_rx_release *lease)
{
	unsigned long flags;
	u32 i, first, size;
	int ret;
	LIST_HEAD(batch);

	if (!nframes)
		return -EINVAL;
	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;
	ret = tbstream_dev_valid(sdev);
	if (ret)
		goto out;
	if (!sdev->started || !sdev->events_ready) {
		ret = -EINVAL;
		goto out;
	}
	spin_lock_irqsave(&sdev->zc_lock, flags);
	if(sdev->range_mode){
        struct rtpool_rx_lease *held=&sdev->range_leases[sdev->range_rx_head%TBSTREAM_DEV_RING_SIZE];
        ret=!lease?-EOPNOTSUPP:lease->epoch!=sdev->range_epoch?-ESTALE:
            lease->id!=sdev->range_rx_head+1 || lease->id>sdev->range_rx_tail ||
            held->id!=lease->id || held->first!=lease->first || held->nframes!=lease->nframes?-EINVAL:
            lease->id>sdev->range_rx_reaped?-EAGAIN:0;
        if(ret){spin_unlock_irqrestore(&sdev->zc_lock,flags);goto out;}
    }else if(lease){ret=-EOPNOTSUPP;spin_unlock_irqrestore(&sdev->zc_lock,flags);goto out;}
    sdev->zc_counters.rx_repost_calls++;
	sdev->zc_counters.rx_repost_frames += nframes;
	ret = sdev->zc_failed ? -EIO :
		nframes > sdev->rx_ring.prod - sdev->rx_ring.cons ? -EINVAL : 0;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if (ret)
		goto out;
	size = tb_ring_size(sdev->rx_ring.ring);
	first = sdev->rx_ring.cons % size;
	for (i = 0; i < nframes; i++) {
		struct tbstream_frame *sf = &sdev->rx_ring.frames[(first + i) % size];
		sf->frame.flags = 0;
		sf->frame.size = 0;
		list_add_tail(&sf->frame.list, &batch);
	}
	/* Account before publication; callbacks may run immediately. */
	spin_lock_irqsave(&sdev->zc_lock, flags);
	sdev->rx_ring.cons += nframes;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	ret = tb_ring_enqueue_batch(sdev->rx_ring.ring, &batch);
	if (ret) {
		spin_lock_irqsave(&sdev->zc_lock, flags);
		sdev->rx_ring.cons -= nframes;
		sdev->zc_counters.rx_repost_errors++;
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		while (!list_empty(&batch))
			list_del_init(batch.next);
	}

    if(!ret && lease){spin_lock_irqsave(&sdev->zc_lock,flags);sdev->range_rx_head++;spin_unlock_irqrestore(&sdev->zc_lock,flags);}
out:
	mutex_unlock(&sdev->lock);
	return ret;
}

static int tbstream_dev_zc_reap(struct tbstream_dev *sdev, void __user *arg, bool range)
{
	char __user *uevents;
	size_t event_size=range?sizeof(struct rtpool_range_event):sizeof(struct tbstream_zc_event);
	struct tbstream_zc_reap reap;
	struct rtpool_range_event ev;
	unsigned long flags;
	unsigned int n = 0;
	int ret;

	if (copy_from_user(&reap, arg, sizeof(reap)))
		return -EFAULT;
	if (!reap.max || reap.reserved)
		return -EINVAL;
	uevents = u64_to_user_ptr(reap.events);
	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;
	if(sdev->quarantined){ret=-EOWNERDEAD;goto out_unlock;}
    if(range!=sdev->range_mode){ret=-EOPNOTSUPP;goto out_unlock;}
	if (!sdev->events_ready) {
		ret = -EINVAL;
		goto out_unlock;
	}
	ret = tbstream_dev_valid(sdev);
	if (!ret)
		tbstream_collect(sdev);

	/* Inspect the event and terminal state together. An empty polling
	 * attempt needs only this one IRQ-safe lock acquisition. */
	spin_lock_irqsave(&sdev->zc_lock, flags);
	sdev->zc_counters.reap_calls++;
	if (ret)
		goto out_spin;
	while (n < reap.max) {
		if (!kfifo_peek(&sdev->zc_events, &ev)) {
			ret = n ? (int)n : (sdev->zc_failed ? -EIO : -EAGAIN);
			goto out_spin;
		}
		spin_unlock_irqrestore(&sdev->zc_lock, flags);
		if (copy_to_user(uevents+n*event_size, &ev, event_size)) {
			ret = n ? (int)n : -EFAULT;
			goto out_unlock;
		}
		/* The device mutex keeps the peeked head stable across the copy.
		 * Producers may append while the IRQ-safe lock is released. */
		spin_lock_irqsave(&sdev->zc_lock, flags);
		kfifo_skip(&sdev->zc_events);
		if(range && ev.type==TBSTREAM_ZC_EV_RX)sdev->range_rx_reaped=ev.id;
		sdev->zc_counters.reaped_events++;
		n++;
	}
	ret = n;
out_spin:
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
out_unlock:
	mutex_unlock(&sdev->lock);
	return ret;
}

static void
tbstream_dev_zc_copy_ring_stats(struct tbstream_zc_ring_stats *dst,
				const struct tb_ring_stats *src)
{
	dst->descriptors_posted = src->descriptors_posted;
	dst->descriptors_completed = src->descriptors_completed;
	dst->interrupts = src->interrupts;
	dst->work_runs = src->work_runs;
	dst->kick_requests = src->kick_requests;
	dst->kick_pending = src->kick_pending;
	if (src->is_tx)
		dst->flags |= TBSTREAM_ZC_RING_F_TX;
	if (src->running)
		dst->flags |= TBSTREAM_ZC_RING_F_RUNNING;
	if (src->irq > 0)
		dst->flags |= TBSTREAM_ZC_RING_F_MSIX;
	if (src->interrupt_enabled)
		dst->flags |= TBSTREAM_ZC_RING_F_INTERRUPT_ENABLED;
	if (src->tail_flags & RING_DESC_COMPLETED)
		dst->flags |= TBSTREAM_ZC_RING_F_TAIL_COMPLETED;
	if (src->hw_valid)
		dst->flags |= TBSTREAM_ZC_RING_F_HW_VALID;
	dst->hop = src->hop;
	dst->irq = src->irq;
	dst->vector = src->vector;
	dst->size = src->size;
	dst->sw_head = src->head;
	dst->sw_tail = src->tail;
	dst->hw_posted = src->hw_posted;
	dst->hw_completed = src->hw_completed;
	dst->queued = src->queued;
	dst->in_flight = src->in_flight;
	dst->tail_flags = src->tail_flags;
	dst->tail_length = src->tail_length;
	dst->tail_eof = src->tail_eof;
	dst->tail_sof = src->tail_sof;
	dst->options = src->options;
	dst->interval_nsec = src->interval_nsec;
}

/* All collection paths hold sdev->lock through callbacks and retirement.
 * The watchdog uses trylock so cancel_delayed_work_sync is safe under that
 * mutex. Stop clears progress_active before canceling and freeing anything. */
static void tbstream_collect(struct tbstream_dev *sdev)
{
	int tx, rx;
	if ((!direct_poll && !sdev->rx_owner) || !sdev->started || sdev->quarantined)
		return;
	tx = direct_poll ? tb_ring_collect_direct(sdev->tx_ring.ring, 64) : 0;
	rx = tb_ring_collect_direct(sdev->rx_ring.ring, 64);
	sdev->progress.collect_calls++;
	if (tx < 0 || rx < 0) {
		sdev->progress.collect_errors++;
		tbstream_dev_zc_fail(sdev, TBSTREAM_ZC_ERROR_PROGRESS);
	}
	if (tx > 0)
		sdev->progress.collected_tx += tx;
	if (rx > 0)
		sdev->progress.collected_rx += rx;
}

static void tbstream_observe_stall(struct tbstream_dev *sdev)
{
	unsigned long flags;
	u64 completed;
	bool pending;
	if (!stall_diag || !sdev->started || sdev->quarantined)
		return;
	spin_lock_irqsave(&sdev->zc_lock, flags);
	completed = sdev->zc_counters.tx_callbacks;
	pending = sdev->tx_ring.cons > completed;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	if (rtpool_stall_observe(&sdev->stall, ktime_get_ns(), completed, pending) &&
	    !sdev->progress.first_stall_ns) {
		struct tb_ring_stats tx, rx;
		sdev->progress.first_stall_ns = ktime_get_ns();
		tb_ring_get_stats(sdev->tx_ring.ring, &tx);
		tb_ring_get_stats(sdev->rx_ring.ring, &rx);
		tbstream_dev_zc_copy_ring_stats(&sdev->progress.stall_tx, &tx);
		tbstream_dev_zc_copy_ring_stats(&sdev->progress.stall_rx, &rx);
	}
	sdev->progress.stall_episodes = sdev->stall.episodes;
	sdev->progress.max_observed_gap_ns = sdev->stall.max_ns;
	sdev->progress.stall_open = sdev->stall.open;
}

static void tbstream_progress_work(struct work_struct *work)
{
	struct tbstream_dev *sdev = container_of(to_delayed_work(work),
		struct tbstream_dev, progress_work);
	if (!mutex_trylock(&sdev->lock)) {
		atomic64_inc(&sdev->watchdog_lock_misses);
		goto requeue;
	}
	if (READ_ONCE(sdev->progress_active)) {
		u64 now = ktime_get_ns();
		u64 last = sdev->progress.last_watchdog_ns;
		if (last && now - last > sdev->progress.max_watchdog_gap_ns)
			sdev->progress.max_watchdog_gap_ns = now - last;
		sdev->progress.last_watchdog_ns = now;
		sdev->progress.watchdog_runs++;
		/* Snapshot before collecting: COMPLETED at the front distinguishes
		 * delayed software observation from no hardware completion yet. */
		tbstream_observe_stall(sdev);
		tbstream_collect(sdev);
	}
	mutex_unlock(&sdev->lock);
requeue:
	if (READ_ONCE(sdev->progress_active))
		schedule_delayed_work(&sdev->progress_work, msecs_to_jiffies(1));
}

static void tbstream_progress_stop(struct tbstream_dev *sdev)
{
	WRITE_ONCE(sdev->progress_active, false);
	cancel_delayed_work_sync(&sdev->progress_work);
}

static int tbstream_get_progress(struct tbstream_dev *sdev, void __user *arg)
{
	struct rtpool_progress result;
	unsigned long flags;
	guard(mutex)(&sdev->lock);
	/* No MMIO or forced collection here; preserves first-stall evidence. */
	spin_lock_irqsave(&sdev->zc_lock, flags);
	result = sdev->progress;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);
	result.watchdog_lock_misses = atomic64_read(&sdev->watchdog_lock_misses);
	return copy_to_user(arg, &result, sizeof(result)) ? -EFAULT : 0;
}

static int tbstream_dev_zc_get_stats(struct tbstream_dev *sdev,
				     void __user *arg)
{
	struct tbstream_zc_counters *c = &sdev->zc_counters;
	struct tbstream_zc_stats stats = {
		.version = TBSTREAM_ZC_STATS_VERSION,
		.struct_size = sizeof(stats),
	};
	struct tb_ring_stats tx, rx;
	unsigned long flags;
	int ret;

	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;

	if (!sdev->events_ready || !sdev->tx_ring.ring || !sdev->rx_ring.ring) {
		ret = -EINVAL;
		goto out_unlock;
	}

	spin_lock_irqsave(&sdev->zc_lock, flags);
	stats.tx_submit_calls = c->tx_submit_calls;
	stats.tx_submit_frames = c->tx_submit_frames;
	stats.tx_callbacks = c->tx_callbacks;
	stats.tx_terminal_callbacks = c->tx_terminal_callbacks;
	stats.tx_events = c->tx_events;
	stats.tx_enqueue_errors = c->tx_enqueue_errors;
	stats.rx_callbacks = c->rx_callbacks;
	stats.rx_data_more = c->rx_data_more;
	stats.rx_data = c->rx_data;
	stats.rx_events = c->rx_events;
	stats.rx_repost_calls = c->rx_repost_calls;
	stats.rx_repost_frames = c->rx_repost_frames;
	stats.rx_repost_errors = c->rx_repost_errors;
	stats.reap_calls = c->reap_calls;
	stats.reaped_events = c->reaped_events;
	stats.event_drops = c->event_drops;
	stats.crc_errors = c->crc_errors;
	stats.overrun_errors = c->overrun_errors;
	stats.canceled_callbacks = c->canceled_callbacks;
	stats.failures = c->failures;
	stats.tx_prod = sdev->tx_ring.prod;
	stats.tx_cons = sdev->tx_ring.cons;
	stats.rx_prod = sdev->rx_ring.prod;
	stats.rx_cons = sdev->rx_ring.cons;
	stats.tx_pending = sdev->zc_tx_pending;
	stats.tx_done = sdev->zc_tx_done;
	stats.rx_partial_frames = sdev->zc_rx_msg_frames;
	stats.rx_partial_bytes = sdev->zc_rx_msg_bytes;
	stats.fifo_len = kfifo_len(&sdev->zc_events);
	stats.fifo_avail = kfifo_avail(&sdev->zc_events);
	if (sdev->zc_failed)
		stats.flags |= TBSTREAM_ZC_STATS_F_FAILED;
	stats.last_error = sdev->zc_last_error;
	spin_unlock_irqrestore(&sdev->zc_lock, flags);

	if (READ_ONCE(sdev->removed))
		stats.flags |= TBSTREAM_ZC_STATS_F_REMOVED;
	if (sdev->zc_tx_import)
		stats.flags |= TBSTREAM_ZC_STATS_F_TX_IMPORTED;
	if (sdev->zc_rx_import)
		stats.flags |= TBSTREAM_ZC_STATS_F_RX_IMPORTED;
	stats.in_hopid = sdev->in_hopid;
	stats.out_hopid = sdev->out_hopid;
	stats.throttling = TBSTREAM_DEV_THROTTLING;

	ret = tb_ring_get_stats(sdev->tx_ring.ring, &tx);
	if (ret)
		goto out_unlock;
	ret = tb_ring_get_stats(sdev->rx_ring.ring, &rx);
	if (ret)
		goto out_unlock;
	tbstream_dev_zc_copy_ring_stats(&stats.tx, &tx);
	tbstream_dev_zc_copy_ring_stats(&stats.rx, &rx);

	mutex_unlock(&sdev->lock);
	return copy_to_user(arg, &stats, sizeof(stats)) ? -EFAULT : 0;

out_unlock:
	mutex_unlock(&sdev->lock);
	return ret;
}

static const struct dma_buf_attach_ops tbstream_dmabuf_attach_ops = {
	.allow_peer2peer = true,
};

/*
 * Walk only the DMA-mapped SG entries. The exporter's original table
 * may differ from what the NHI device mapped, and its entries must
 * never supply DMA addresses nor be modified.
 */
static int tbstream_sg_flatten(struct sg_table *sgt, u64 offset, u64 length,
			       u64 *frames, u32 frame_cap,
			       struct tbstream_sg_frames *query)
{
	struct scatterlist *sg;
	int ret, i;

	ret = tbstream_sg_frames_init(query, offset, length, frames,
				     frame_cap);
	if (ret)
		return ret;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		ret = tbstream_sg_segment(query, sg_dma_address(sg),
					  sg_dma_len(sg));
		if (ret)
			return ret;
	}
	return 0;
}

static void
tbstream_dev_zc_import_half_release(struct tbstream_zc_import_half *half,
				    enum dma_data_direction dir)
{
	if (!half)
		return;
	kvfree(half->iovas);
	dma_resv_lock(half->dmabuf->resv, NULL);
	dma_buf_unmap_attachment(half->attach, half->sgt, dir);
	dma_buf_unpin(half->attach);
	dma_resv_unlock(half->dmabuf->resv);
	dma_buf_detach(half->dmabuf, half->attach);
	dma_buf_put(half->dmabuf);
	kfree(half);
}

/* sdev->lock must be held and the rings must not be running. */
static void tbstream_dev_zc_import_release(struct tbstream_dev *sdev)
{
	tbstream_dev_zc_import_half_release(sdev->zc_tx_import, DMA_TO_DEVICE);
	sdev->zc_tx_import = NULL;
	tbstream_dev_zc_import_half_release(sdev->zc_rx_import,
					    DMA_FROM_DEVICE);
	sdev->zc_rx_import = NULL;
}

/*
 * Import one directional pool. Every acquired object is released in
 * reverse order on any failure, leaving the device unchanged.
 */
static struct tbstream_zc_import_half *
tbstream_dev_zc_import_half(struct tbstream_dev *sdev,
			    const struct tbstream_zc_import_range *range,
			    enum dma_data_direction dir, u64 pool_bytes,
			    struct device *dma_dev)
{
	struct tbstream_zc_import_half *half;
	struct tbstream_sg_frames query;
	int ret;

	if (range->flags)
		return ERR_PTR(-EINVAL);
	if (!IS_ALIGNED(range->offset, TBSTREAM_ZC_FRAME_SIZE) ||
	    range->length != pool_bytes)
		return ERR_PTR(-EINVAL);

	half = kzalloc_obj(*half);
	if (!half)
		return ERR_PTR(-ENOMEM);

	half->dmabuf = dma_buf_get(range->fd);
	if (IS_ERR(half->dmabuf)) {
		ret = PTR_ERR(half->dmabuf);
		goto err_free;
	}
	/* RX hardware writes the buffer; reject a read-only object. */
	if (dir == DMA_FROM_DEVICE &&
	    !(half->dmabuf->file->f_mode & FMODE_WRITE)) {
		ret = -EBADF;
		goto err_put;
	}
	if (range->offset > half->dmabuf->size ||
	    range->length > half->dmabuf->size - range->offset) {
		ret = -EINVAL;
		goto err_put;
	}

	half->attach = dma_buf_dynamic_attach(half->dmabuf, dma_dev,
					      &tbstream_dmabuf_attach_ops,
					      NULL);
	if (IS_ERR(half->attach)) {
		ret = PTR_ERR(half->attach);
		goto err_put;
	}

	/* Dynamic attachment pin/map APIs require the exporter reservation lock. */
	ret = dma_resv_lock_interruptible(half->dmabuf->resv, NULL);
	if (ret)
		goto err_detach;
	ret = dma_buf_pin(half->attach);
	if (ret)
		goto err_unlock;
	/* Complete any exporter storage move before consuming its DMA mapping. */
	ret = dma_resv_wait_timeout(half->dmabuf->resv, DMA_RESV_USAGE_KERNEL,
				    true, msecs_to_jiffies(5000));
	if (ret <= 0) {
		if (!ret)
			ret = -ETIMEDOUT;
		goto err_unpin;
	}

	half->sgt = dma_buf_map_attachment(half->attach, dir);
	if (IS_ERR(half->sgt)) {
		ret = PTR_ERR(half->sgt);
		goto err_unpin;
	}

	half->iovas = kvcalloc(TBSTREAM_DEV_RING_SIZE, sizeof(*half->iovas),
			       GFP_KERNEL);
	if (!half->iovas) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	ret = tbstream_sg_flatten(half->sgt, range->offset, range->length,
				  half->iovas, TBSTREAM_DEV_RING_SIZE, &query);
	if (ret)
		goto err_free_iovas;
	if (query.covered != range->length ||
	    query.frames != TBSTREAM_DEV_RING_SIZE) {
		ret = -EINVAL;
		goto err_free_iovas;
	}
	dma_resv_unlock(half->dmabuf->resv);
	return half;

err_free_iovas:
	kvfree(half->iovas);
err_unmap:
	dma_buf_unmap_attachment(half->attach, half->sgt, dir);
err_unpin:
	dma_buf_unpin(half->attach);
err_unlock:
	dma_resv_unlock(half->dmabuf->resv);
err_detach:
	dma_buf_detach(half->dmabuf, half->attach);
err_put:
	dma_buf_put(half->dmabuf);
err_free:
	kfree(half);
	return ERR_PTR(ret);
}

/*
 * Atomically select DMA-BUF backed frame pools for the zero-copy
 * session a following TBSTREAM_ZC_ENABLE will start. Must run on an
 * exclusively opened, never-activated device so no path can carry
 * traffic into or out of a partially configured pool.
 */
static int tbstream_dev_zc_import(struct tbstream_dev *sdev,
				  void __user *arg)
{
	struct tbstream_zc_import_half *tx_half = NULL, *rx_half = NULL;
	struct tbstream_zc_import imp;
	struct device *dma_dev;
	struct tb_xdomain *xd;
	u64 pool_bytes;
	int ret;

	if (!allow_import)
		return -EACCES;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (copy_from_user(&imp, arg, sizeof(imp)))
		return -EFAULT;
	if (imp.version != TBSTREAM_ZC_IMPORT_VERSION || imp.flags ||
	    imp.reserved[0] || imp.reserved[1] || imp.reserved[2] ||
	    imp.reserved[3])
		return -EINVAL;
	if (imp.tx.fd < 0 || imp.rx.fd < 0)
		return -EINVAL;

	if (mutex_lock_interruptible(&sdev->lock))
		return -ERESTARTSYS;

	ret = tbstream_dev_valid(sdev);
	if (ret)
		goto out_unlock;
	if (sdev->users != 1) {
		ret = -EBUSY;
		goto out_unlock;
	}
	/* Import must precede ring construction and path activation. */
	if (sdev->started || sdev->events_ready || sdev->zc_tx_import ||
	    sdev->zc_rx_import) {
		ret = -EBUSY;
		goto out_unlock;
	}

	pool_bytes = (u64)TBSTREAM_DEV_RING_SIZE * TBSTREAM_ZC_FRAME_SIZE;
	xd = tbstream_dev_xdomain(sdev);
	dma_dev = xd->tb->nhi->dev;

	tx_half = tbstream_dev_zc_import_half(sdev, &imp.tx,
					      DMA_TO_DEVICE,
					      pool_bytes, dma_dev);
	if (IS_ERR(tx_half)) {
		ret = PTR_ERR(tx_half);
		goto out_unlock;
	}

	rx_half = tbstream_dev_zc_import_half(sdev, &imp.rx,
					      DMA_FROM_DEVICE,
					      pool_bytes, dma_dev);
	if (IS_ERR(rx_half)) {
		ret = PTR_ERR(rx_half);
		goto err_release_tx;
	}

	/* One buffer must not be DMA-mapped in both directions at once. */
	if (tx_half->dmabuf == rx_half->dmabuf) {
		ret = -EINVAL;
		goto err_release_rx;
	}

	sdev->zc_tx_import = tx_half;
	sdev->zc_rx_import = rx_half;
	mutex_unlock(&sdev->lock);
	return 0;

err_release_rx:
	tbstream_dev_zc_import_half_release(rx_half, DMA_FROM_DEVICE);
err_release_tx:
	tbstream_dev_zc_import_half_release(tx_half, DMA_TO_DEVICE);
out_unlock:
	mutex_unlock(&sdev->lock);
	return ret;
}

static int tbstream_get_link(struct tbstream_dev *sdev, void __user *arg)
{
	struct tb_xdomain *xd = tbstream_dev_xdomain(sdev);
	struct rtpool_link link = {
		.version = RTPOOL_LINK_VERSION,
		.in_hopid = sdev->in_hopid,
		.ring_size = TBSTREAM_DEV_RING_SIZE,
		.frame_size = TBSTREAM_ZC_FRAME_SIZE,
	};
	int ret;

	guard(mutex)(&sdev->lock);
	ret = tbstream_dev_valid(sdev);
	if (ret)
		return ret;
	memcpy(link.local_uuid, xd->local_uuid->b, 16);
	memcpy(link.peer_uuid, xd->remote_uuid->b, 16);
	return copy_to_user(arg, &link, sizeof(link)) ? -EFAULT : 0;
}

static int tbstream_bind(struct tbstream_dev *sdev, void __user *arg)
{
	struct tb_xdomain *xd = tbstream_dev_xdomain(sdev);
	struct rtpool_bind bind;
	int hop, ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (copy_from_user(&bind, arg, sizeof(bind)))
		return -EFAULT;
	if (bind.version != RTPOOL_LINK_VERSION || bind.reserved[0] ||
	    bind.reserved[1] || bind.peer_in_hopid < 8 ||
	    bind.peer_in_hopid > xd->remote_max_hopid)
		return -EINVAL;
	guard(mutex)(&sdev->lock);
	ret = tbstream_dev_valid(sdev);
	if (ret)
		return ret;
	if (sdev->retired || sdev->quarantined)
		return -ESHUTDOWN;
	if (sdev->started || sdev->out_hopid)
		return -EBUSY;
	if (memcmp(bind.peer_uuid, xd->remote_uuid->b, 16))
		return -EXDEV;
	hop = tb_xdomain_alloc_out_hopid(xd, bind.peer_in_hopid);
	if (hop < 0)
		return hop;
	if (hop != bind.peer_in_hopid) {
		tb_xdomain_release_out_hopid(xd, hop);
		return -EBUSY;
	}
	sdev->out_hopid = hop;
	return 0;
}

static int tbstream_range_mode(struct tbstream_dev *sdev, void __user *arg)
{
    struct rtpool_range_mode mode;int ret;
    if(copy_from_user(&mode,arg,sizeof(mode)))return -EFAULT;
    if(mode.version!=RTPOOL_RANGE_VERSION || mode.flags || mode.epoch)return -EINVAL;
    if(mutex_lock_interruptible(&sdev->lock))return -ERESTARTSYS;
    ret=tbstream_dev_valid(sdev);if(ret)goto out;
    if(sdev->started || sdev->events_ready || sdev->zc_tx_import){ret=-EBUSY;goto out;}
    if(!sdev->range_mode){do{sdev->range_epoch=get_random_u64();}while(!sdev->range_epoch);sdev->range_mode=true;}
    mode.epoch=sdev->range_epoch;ret=copy_to_user(arg,&mode,sizeof(mode))?-EFAULT:0;
out:mutex_unlock(&sdev->lock);return ret;
}
static int tbstream_range_release(struct tbstream_dev *sdev, void __user *arg)
{
    struct rtpool_rx_release lease;
    if(copy_from_user(&lease,arg,sizeof(lease)))return -EFAULT;
    return tbstream_dev_zc_post_rx(sdev,lease.nframes,&lease);
}
static long
tbstream_dev_fops_ioctl(struct file *file, unsigned int cmd,
			unsigned long arg)
{
	struct tbstream_dev *sdev = to_tbstream_dev(file->private_data);
	u32 nframes;
	void __user *uarg = (void __user *)arg;

	if (cmd == RTPOOL_GET_PROGRESS)
		return tbstream_get_progress(sdev, uarg);
	if (cmd == RTPOOL_GET_LINK)
		return tbstream_get_link(sdev, uarg);
	if (cmd == RTPOOL_BIND)
		return tbstream_bind(sdev, uarg);
	if (cmd == RTPOOL_RETIRE) {
		int ret;
		mutex_lock(&sdev->lock);
		ret = sdev->quarantined ? -EIO :
			(sdev->started ? tbstream_dev_stop(sdev) : 0);
		if (!ret) {
			sdev->retired = true;
			tbstream_dev_zc_import_release(sdev);
		}
		mutex_unlock(&sdev->lock);
		return ret;
	}
	if (READ_ONCE(sdev->quarantined) || READ_ONCE(sdev->retired))
		return -ESHUTDOWN;
	switch (cmd) {
#ifdef RTPOOL_GPU_TRIALS
    case RTPOOL_RTT:return rtt_run(sdev,uarg);
    case RTPOOL_SERIES:return series_run(sdev,uarg);
#else
    case RTPOOL_RTT:
    case RTPOOL_SERIES:
        return -EOPNOTSUPP;
#endif
    case RTPOOL_RANGE_MODE:return tbstream_range_mode(sdev,uarg);
    case RTPOOL_RANGE_TX:return tbstream_range_submit(sdev,uarg);
    case RTPOOL_RANGE_REAP:return tbstream_dev_zc_reap(sdev,uarg,true);
    case RTPOOL_RANGE_RELEASE:return tbstream_range_release(sdev,uarg);
	case TBSTREAM_ZC_ENABLE:
		return tbstream_dev_zc_enable(sdev);
	case TBSTREAM_ZC_SUBMIT_TX:
		return tbstream_dev_zc_submit_tx(sdev, uarg);
	case TBSTREAM_ZC_POST_RX:
		if (get_user(nframes, (u32 __user *)uarg))
			return -EFAULT;
		return tbstream_dev_zc_post_rx(sdev, nframes, NULL);
	case TBSTREAM_ZC_REAP:
		return tbstream_dev_zc_reap(sdev, uarg, false);
	case TBSTREAM_ZC_GET_STATS:
		return tbstream_dev_zc_get_stats(sdev, uarg);
	case TBSTREAM_ZC_IMPORT:
		return tbstream_dev_zc_import(sdev, uarg);
	default:
		return -ENOTTY;
	}
}

static int tbstream_dev_fops_open(struct inode *inode, struct file *file)
{
	struct tbstream_dev *sdev = to_tbstream_dev(file->private_data);
	int ret;

	/* misc_open holds the registration lock until our open returns. */
	tbstream_dev_get(sdev);
	mutex_lock(&sdev->lock);
	ret = tbstream_dev_valid(sdev);
	if (!ret && sdev->quarantined)
		ret = -EIO;
	if (!ret && sdev->users)
		ret = -EBUSY;
	if (!ret) {
		sdev->users = 1;
		sdev->range_mode=false;sdev->range_epoch=0;
		sdev->retired = false;
	}
	mutex_unlock(&sdev->lock);
	if (ret)
		tbstream_dev_put(sdev);
	return ret;
}
static int tbstream_dev_fops_release(struct inode *inode, struct file *file)
{
	struct tbstream_dev *sdev = to_tbstream_dev(file->private_data);
	int ret;

	mutex_lock(&sdev->lock);
	if (--sdev->users == 0) {
		if (sdev->started)
			ret = tbstream_dev_stop(sdev);
		else
			ret = sdev->quarantined ? -EIO : 0;
		if (!ret) {
			tbstream_dev_zc_import_release(sdev);
			if (sdev->out_hopid > 0) {
				tb_xdomain_release_out_hopid(tbstream_dev_xdomain(sdev), sdev->out_hopid);
				sdev->out_hopid = 0;
			}
		}
	}
	mutex_unlock(&sdev->lock);

	tbstream_dev_put(sdev);
	return 0;
}

static const struct file_operations tbstream_dev_fops = {
	.owner = THIS_MODULE,
	.llseek = noop_llseek,
	.poll = tbstream_dev_fops_poll,
	.unlocked_ioctl = tbstream_dev_fops_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.open = tbstream_dev_fops_open,
	.release = tbstream_dev_fops_release,
};

static int tbstream_endpoint_create(struct tb_service *svc, struct tbstream_dev **result)
{
	struct tb_xdomain *xd = tb_service_parent(svc);
	struct tbstream_dev *sdev;
	int index, ret;

	if (svc->prtcvers != RTPOOL_LINK_VERSION || !xd->local_uuid || !xd->remote_uuid)
		return -EPROTONOSUPPORT;
	sdev = kzalloc_obj(*sdev, GFP_KERNEL);
	if (!sdev)
		return -ENOMEM;
	index = ida_alloc(&tbstream_indices, GFP_KERNEL);
	if (index < 0) {
		kfree(sdev);
		return index;
	}
	sdev->index = index;
	sdev->svc = tb_service_get(svc);
	mutex_init(&sdev->lock);
	INIT_DELAYED_WORK(&sdev->progress_work, tbstream_progress_work);
	spin_lock_init(&sdev->zc_lock);
	init_waitqueue_head(&sdev->wait);
	kref_init(&sdev->kref);
	ret = tb_xdomain_alloc_in_hopid(xd, -1);
	if (ret < 0)
		goto err_put;
	sdev->in_hopid = ret;
	sdev->misc.name = kasprintf(GFP_KERNEL, "tbrt%d", index);
	if (!sdev->misc.name) {
		ret = -ENOMEM;
		goto err_put;
	}
	sdev->misc.minor = MISC_DYNAMIC_MINOR;
	sdev->misc.mode = 0600;
	sdev->misc.fops = &tbstream_dev_fops;
	sdev->misc.parent = &svc->dev;
	ret = misc_register(&sdev->misc);
	if (ret)
		goto err_put;
	*result = sdev;
	return 0;
err_put:
	tbstream_dev_put(sdev);
	return ret;
}

static void tbstream_endpoint_remove(struct tbstream_dev *sdev)
{

	mutex_lock(&sdev->lock);
	WRITE_ONCE(sdev->removed, true);
	tbstream_progress_stop(sdev);
	if (sdev->started && !sdev->quarantined) {
		/* Unexpected removal is not a successful retirement handshake. */
		tb_ring_stop(sdev->tx_ring.ring);
		tb_ring_stop(sdev->rx_ring.ring);
		tbstream_quarantine(sdev, -ENODEV);
	}
	mutex_unlock(&sdev->lock);
	wake_up_interruptible_poll(&sdev->wait, EPOLLHUP | EPOLLERR);
	misc_deregister(&sdev->misc);
	tbstream_dev_put(sdev);
}

/* The wrapper only owns endpoint references. Quarantined endpoints retain
 * their existing independent object/module references after service removal.
 */
struct tbstream_test_service {
    unsigned int count;
    struct tbstream_dev *endpoints[RTPOOL_TEST_MAX_RINGS];
};
static int tbstream_probe(struct tb_service *svc, const struct tb_service_id *id)
{
    struct tbstream_test_service *group;
    unsigned int i;
    int ret;

    group = kzalloc_obj(*group, GFP_KERNEL);
    if (!group)
        return -ENOMEM;
    for (i = 0; i < rings_per_link; i++) {
        ret = tbstream_endpoint_create(svc, &group->endpoints[i]);
        if (ret)
            goto rollback;
        group->count++;
    }
    tb_service_set_drvdata(svc, group);
    return 0;
rollback:
    while (group->count)
        tbstream_endpoint_remove(group->endpoints[--group->count]);
    kfree(group);
    return ret;
}
static void tbstream_remove(struct tb_service *svc)
{
    struct tbstream_test_service *group = tb_service_get_drvdata(svc);

    while (group->count)
        tbstream_endpoint_remove(group->endpoints[--group->count]);
    kfree(group);
}
static int __maybe_unused tbstream_suspend(struct device *dev)
{
    struct tbstream_test_service *group = tb_service_get_drvdata(tb_to_service(dev));
    unsigned int i;

    for (i = 0; i < group->count; i++) {
        struct tbstream_dev *sdev = group->endpoints[i];
        guard(mutex)(&sdev->lock);
        if (sdev->users || sdev->quarantined)
            return -EBUSY;
    }
    return 0;
}

static const struct dev_pm_ops tbstream_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(tbstream_suspend, NULL)
};
static const struct tb_service_id tbstream_ids[] = {
	{ TB_SERVICE("rtbytes", 1) },
	{ },
};
MODULE_DEVICE_TABLE(tbsvc, tbstream_ids);

static struct tb_service_driver tbstream_driver = {
	.driver = {
		.owner = THIS_MODULE,
		.name = "thunderbolt_rtpool",
		.pm = &tbstream_pm_ops,
	},
	.probe = tbstream_probe,
	.remove = tbstream_remove,
	.id_table = tbstream_ids,
};

static int __init tbstream_init(void)
{
	int ret;
	if (rings_per_link != 1 && rings_per_link != 2 && rings_per_link != 4)
		return -EINVAL;
	tbstream_dir = tb_property_create_dir(&tbstream_dir_uuid);
	if (!tbstream_dir)
		return -ENOMEM;
	ret = tb_property_add_immediate(tbstream_dir, "prtcid", 1);
	if (ret)
		goto err_free;
	ret = tb_property_add_immediate(tbstream_dir, "prtcvers", RTPOOL_LINK_VERSION);
	if (ret)
		goto err_free;
	ret = tb_property_add_immediate(tbstream_dir, "prtcrevs", 0);
	if (ret)
		goto err_free;
	ret = tb_property_add_immediate(tbstream_dir, "prtcstns", 0);
	if (ret)
		goto err_free;
	ret = tb_register_property_dir("rtbytes", tbstream_dir);
	if (ret)
		goto err_free;
	ret = tb_register_service_driver(&tbstream_driver);
	if (!ret)
		return 0;
	tb_unregister_property_dir("rtbytes", tbstream_dir);
err_free:
	tb_property_free_dir(tbstream_dir);
	return ret;
}
module_init(tbstream_init);

static void __exit tbstream_exit(void)
{
	tb_unregister_service_driver(&tbstream_driver);
	tb_unregister_property_dir("rtbytes", tbstream_dir);
	tb_property_free_dir(tbstream_dir);
	ida_destroy(&tbstream_indices);
}
module_exit(tbstream_exit);
MODULE_AUTHOR("Alan Borzeszkowski <alan.borzeszkowski@linux.intel.com>");
MODULE_AUTHOR("Mika Westerberg <mika.westerberg@linux.intel.com>");
MODULE_DESCRIPTION("Exclusive registered byte transport per USB4 link");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
