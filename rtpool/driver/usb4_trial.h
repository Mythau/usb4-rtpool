/* Private, synchronous maintenance ABI. All arguments originate in rtpool.
 * The caller owns the endpoint mutex throughout arm, issue and completion. */
#ifndef USB4_TRIAL_H
#define USB4_TRIAL_H
struct device;
struct tb_ring;
struct list_head;
int tb_ring_arm_gpu64(struct tb_ring *ring, struct list_head *frames, u64 previous_frames);
int tb_ring_arm_gpu64k(struct tb_ring *ring, struct list_head *frames, u64 previous_frames);
void tb_gpu64_block_reprobe(struct device *nhi_dev);
struct rtpool_rtt_item;
struct usb4_trial {
	struct device *provider;
	unsigned int hop;
	int (*arm)(void *);
	int (*complete)(void *);
	void *owner;
	bool accepted;
	unsigned int count, index_base;
	u64 first_id, setup_ns, teardown_ns;
	struct rtpool_series_sample *samples;
	void (*select)(void *, unsigned int);
 int (*before)(void *, unsigned int);
 struct rtpool_rtt_item *rtt;
 unsigned int frames;
};
int amdgpu_usb4_gpu64(struct usb4_trial *t);
#endif
