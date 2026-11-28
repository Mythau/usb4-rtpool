/* SPDX-License-Identifier: GPL-2.0 */
/* Validate DMA-mapped segments and emit one address per registered 4 KiB
 * frame. No payload mapping or copying; the kernel glue supplies only mapped
 * DMA addresses. Kept independent of kernel types for CPU boundary tests.
 */
#ifndef _TBSTREAM_STREAM_SG_H
#define _TBSTREAM_STREAM_SG_H

/*
 * The kernel build provides u64/u32/U32_MAX/U64_MAX through the
 * usual headers. Non-kernel includers (the userspace series test)
 * must define them before including this file.
 */
#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/types.h>
#endif

#define TBSTREAM_SG_FRAME_SIZE	4096
#define TBSTREAM_SG_FRAME_MASK	(TBSTREAM_SG_FRAME_SIZE - 1)

struct tbstream_sg_frames {
	u64 range_start;
	u64 range_end;
	u64 table_bytes;
	u64 covered;
	u32 frames;
	u64 *frame_out;
	u32 frame_cap;
};

static inline int tbstream_sg_frames_init(struct tbstream_sg_frames *q,
					 u64 offset, u64 length,
					 u64 *frame_out, u32 frame_cap)
{
	if (!frame_out || !frame_cap || !length ||
	    (offset & TBSTREAM_SG_FRAME_MASK) ||
	    (length & TBSTREAM_SG_FRAME_MASK))
		return -EINVAL;
	if (offset > U64_MAX - length)
		return -EOVERFLOW;

	q->range_start = offset;
	q->range_end = offset + length;
	q->table_bytes = 0;
	q->covered = 0;
	q->frames = 0;
	q->frame_out = frame_out;
	q->frame_cap = frame_cap;
	return 0;
}

static inline int tbstream_sg_segment(struct tbstream_sg_frames *q,
				      u64 addr, u64 len)
{
	u64 seg_start = q->table_bytes;
	u64 lo, hi, first, navail;
	u32 nframes, i;

	if (!len || (addr & TBSTREAM_SG_FRAME_MASK) ||
	    (len & TBSTREAM_SG_FRAME_MASK))
		return -EINVAL;
	if (addr > U64_MAX - len || seg_start > U64_MAX - len)
		return -EOVERFLOW;

	q->table_bytes = seg_start + len;

	lo = seg_start > q->range_start ? seg_start : q->range_start;
	hi = seg_start + len < q->range_end ? seg_start + len : q->range_end;
	if (lo >= hi)
		return 0;

	q->covered += hi - lo;
	navail = (hi - lo) / TBSTREAM_SG_FRAME_SIZE;
	if (navail > U32_MAX - q->frames)
		return -EOVERFLOW;
	nframes = (u32)navail;

	first = addr + (lo - seg_start);
	if (nframes > q->frame_cap - q->frames)
		return -ENOSPC;
	for (i = 0; i < nframes; i++)
		q->frame_out[q->frames + i] =
			first + (u64)i * TBSTREAM_SG_FRAME_SIZE;
	q->frames += nframes;
	return 0;
}

#endif /* _TBSTREAM_STREAM_SG_H */
