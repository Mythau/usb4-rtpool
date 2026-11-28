/* SPDX-License-Identifier: GPL-2.0 */
#ifndef RTPOOL_PROGRESS_STATE_H
#define RTPOOL_PROGRESS_STATE_H
/* Sampled software progress, not a claim about the controller's credit state.
 * Caller serializes observations. Idle RX descriptors are never a TX stall. */
struct rtpool_stall_state {
	unsigned long long completed, since_ns, episodes, max_ns;
	int pending, open;
};
static inline int rtpool_stall_observe(struct rtpool_stall_state *s,
	unsigned long long now, unsigned long long completed, int pending)
{
	int opened = 0;
	if (s->pending) {
		unsigned long long gap = now - s->since_ns;
		if (gap > s->max_ns)
			s->max_ns = gap;
		/* A completion between observations is not evidence it was stalled
		 * for that entire interval. Only unchanged progress opens an episode. */
		if (pending && completed == s->completed && gap >= 5000000 && !s->open) {
			s->open = 1;
			s->episodes++;
			opened = 1;
		}
	}
	if (!pending || !s->pending || completed != s->completed) {
		s->since_ns = now;
		s->open = 0;
	}
	s->pending = pending;
	s->completed = completed;
	return opened;
}
#endif
