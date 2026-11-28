/* Private RTT fixture. One outstanding transfer regardless of session length. */
#define RTPOOL_RTT_GROUP 128U
#define RTPOOL_RTT_MAX_COUNT 2048U
struct rtpool_rtt_item {
    __u64 scheduled_input_ns, submitted_ns, finished_ns, ring_tick, pre_tick, post_tick;
};
struct rtpool_rtt_req {
    __u64 epoch, first, gate, items;
    __u32 bytes, count;
};
struct rtpool_rtt_gate { __u32 armed, ready, completed; };
#define RTPOOL_RTT _IOW('R',0x7b,struct rtpool_rtt_req)
