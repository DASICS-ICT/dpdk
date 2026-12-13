/* Experimental worker-only PMU. Events and packet counters share burst boundaries. */
#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <sys/ioctl.h>
#include <sched.h>
#include <errno.h>

struct sp_counts {
    uint64_t packets, bytes, bursts, empty, tx_calls, tx_zero, tx_partial;
    uint64_t alloc_retry, bad_packets;
};
static struct sp_counts sp_count, sp_begin_count;
static int sp_fds[7], sp_state, sp_group, sp_pmu;
static uint32_t sp_type;
static uint64_t sp_origin, sp_begin_tsc, sp_begin_ns;
static const char *sp_names[2][7] = {
    {"cycles", "instructions", "load_stall", "store_stall", "icache_stall", "agu_stall", "l2d_refill"},
    {"cycles", "instructions", "l1i_refill", "l1d_refill", "l2d_refill", "loads", "stores"}
};
static const uint64_t sp_events[2][7] = {
    {0, 0, 0xe7, 0xe8, 0xe1, 0xe5, 0x17},
    {0, 0, 0x01, 0x03, 0x17, 0x06, 0x07}
};
static uint64_t sp_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + t.tv_nsec;
}
static void sp_check(int r, const char *s) {
    if (r < 0) { perror(s); exit(1); }
}
static void sp_open(void) {
    for (int i = 0; i < 7; i++) {
        struct perf_event_attr a = {0};
        a.size = sizeof(a);
        a.type = i < 2 ? PERF_TYPE_HARDWARE : sp_type;
        a.config = i == 0 ? PERF_COUNT_HW_CPU_CYCLES :
            i == 1 ? PERF_COUNT_HW_INSTRUCTIONS : sp_events[sp_group][i];
        a.disabled = i == 0; a.pinned = i == 0;
        a.exclude_kernel = 1; a.exclude_hv = 1;
        a.read_format = PERF_FORMAT_GROUP | PERF_FORMAT_TOTAL_TIME_ENABLED |
            PERF_FORMAT_TOTAL_TIME_RUNNING;
        sp_fds[i] = syscall(__NR_perf_event_open, &a, 0, -1,
            i == 0 ? -1 : sp_fds[0], 0);
        sp_check(sp_fds[i], "simpleperf perf_event_open");
    }
}
static void sp_init(void) {
    sp_pmu = getenv("BC_PMU") && atoi(getenv("BC_PMU"));
    if (!sp_pmu) return;
    FILE *f = fopen("/sys/bus/event_source/devices/armv8_cortex_a53/type", "r");
    if (!f) f = fopen("/sys/bus/event_source/devices/armv8_pmuv3/type", "r");
    if (!f || fscanf(f, "%u", &sp_type) != 1)
        rte_exit(EXIT_FAILURE, "Cannot identify Cortex-A53 PMU type\n");
    fclose(f);
    sp_open();
}
extern uint64_t sp_rx_metadata_failures;
static struct rte_eth_stats sp_nic_begin;
static uint64_t sp_nic_begin_ns, sp_nic_begin_end_ns, sp_meta_begin;
static void sp_nic_start(void) {
    sp_nic_begin_ns=sp_ns();
    sp_check(rte_eth_stats_get(g_port_id,&sp_nic_begin),"RX stats begin");
    sp_nic_begin_end_ns=sp_ns();
    sp_meta_begin=sp_rx_metadata_failures;
}
static void sp_nic_end(void) {
    struct rte_eth_stats st;
    uint64_t a=sp_ns();
    sp_check(rte_eth_stats_get(g_port_id,&st),"RX stats end");
    uint64_t b=sp_ns();
    printf("RX_WINDOW_NIC {\"group\":\"%s\",\"begin_call_ns\":%"PRIu64",\"begin_return_ns\":%"PRIu64",\"end_call_ns\":%"PRIu64",\"end_return_ns\":%"PRIu64,
        sp_group ? "cache":"stalls",sp_nic_begin_ns,sp_nic_begin_end_ns,a,b);
#define SP_NIC_DELTA(field) printf(",\"" #field "\":%"PRIu64, st.field-sp_nic_begin.field)
    SP_NIC_DELTA(ipackets); SP_NIC_DELTA(ibytes); SP_NIC_DELTA(imissed);
    SP_NIC_DELTA(ierrors); SP_NIC_DELTA(oerrors); SP_NIC_DELTA(rx_nombuf);
#undef SP_NIC_DELTA
    printf(",\"metadata_failures\":%"PRIu64"}\n",sp_rx_metadata_failures-sp_meta_begin);
}
extern void dbchecker_hw_snapshot(uint32_t *);
static uint32_t sp_hw_begin[12];static uint64_t sp_hw_begin_ns;
static void sp_enable(uint64_t tsc) {
    sp_hw_begin_ns=sp_ns();dbchecker_hw_snapshot(sp_hw_begin);
    if(!g_mode_tx) sp_nic_start();
    sp_check(ioctl(sp_fds[0], PERF_EVENT_IOC_RESET, PERF_IOC_FLAG_GROUP), "PMU reset");
    sp_begin_count = sp_count;
    sp_begin_tsc = tsc;
    sp_begin_ns = sp_ns();
    sp_check(ioctl(sp_fds[0], PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP), "PMU enable");
}
static void sp_disable(int complete) {
    sp_check(ioctl(sp_fds[0], PERF_EVENT_IOC_DISABLE, PERF_IOC_FLAG_GROUP), "PMU disable");
    uint64_t end = sp_ns();
    struct { uint64_t nr, enabled, running, values[7]; } v;
    ssize_t n = read(sp_fds[0], &v, sizeof(v));
    if (n != sizeof(v) || v.nr != 7 || !v.running || v.running != v.enabled)
        rte_exit(EXIT_FAILURE, "PMU unavailable or multiplexed: read=%zd\n", n);
    printf("WORKER_PMU {\"direction\":\"%s\",\"group\":\"%s\",\"complete\":%d,"
        "\"cpu\":%d,\"begin_ns\":%"PRIu64",\"end_ns\":%"PRIu64","
        "\"elapsed_ns\":%"PRIu64",\"enabled_ns\":%"PRIu64",\"running_ns\":%"PRIu64,
        g_mode_tx ? "tx" : "rx", sp_group ? "cache" : "stalls", complete,
        sched_getcpu(), sp_begin_ns, end, end - sp_begin_ns, v.enabled, v.running);
    for (int i = 0; i < 7; i++)
        printf(",\"%s\":%"PRIu64, sp_names[sp_group][i], v.values[i]);
#define SP_DELTA(field) printf(",\"" #field "\":%"PRIu64, sp_count.field - sp_begin_count.field)
    SP_DELTA(packets); SP_DELTA(bytes); SP_DELTA(bursts); SP_DELTA(empty);
    SP_DELTA(tx_calls); SP_DELTA(tx_zero); SP_DELTA(tx_partial);
    SP_DELTA(alloc_retry); SP_DELTA(bad_packets);
#undef SP_DELTA
    printf("}\n"); fflush(stdout);
    if(!g_mode_tx) sp_nic_end();
    uint32_t hw[12];dbchecker_hw_snapshot(hw);uint64_t hw_end=sp_ns();
    const char *names[]={"en","errors","cache_hits","refills","accepted","retired","lookups","reg58","reg5c","input_stall","reg68","reg6c"};
    printf("HW_WINDOW {\"group\":\"%s\",\"begin_ns\":%"PRIu64",\"end_ns\":%"PRIu64,sp_group?"cache":"stalls",sp_hw_begin_ns,hw_end);
    for(unsigned i=0;i<12;i++)printf(",\"%s\":%u",names[i],i==0?hw[i]:(uint32_t)(hw[i]-sp_hw_begin[i]));
    printf("}\n");
    for (int i = 0; i < 7; i++) close(sp_fds[i]);
}
static void sp_tick(uint64_t now) {
    if (!sp_pmu || sp_state == 3) return;
    /* RX warmup starts with first delivered packet, not initial empty polling. */
    if (!sp_origin && sp_count.packets) sp_origin = now;
    if (!sp_origin) return;
    if (sp_state == 0 && now - sp_origin >= 5 * rte_get_tsc_hz()) {
        sp_enable(now); sp_state = 1;
    } else if ((sp_state == 1 || sp_state == 2) &&
               now - sp_begin_tsc >= 6 * rte_get_tsc_hz()) {
        sp_disable(1);
        if (sp_state == 1) {
            sp_group = 1; sp_open(); sp_enable(rte_rdtsc()); sp_state = 2;
        } else sp_state = 3;
    }
}
static void sp_finish(void) {
    extern void dbchecker_next_report(void);dbchecker_next_report();
    printf("RX_METADATA_FAILURES total=%"PRIu64"\n",sp_rx_metadata_failures);
    if (sp_pmu && (sp_state == 1 || sp_state == 2)) sp_disable(0);
    if (sp_pmu && sp_state == 0)
        for (int i = 0; i < 7; i++) close(sp_fds[i]);
    printf("WORKER_TOTAL packets=%"PRIu64" bytes=%"PRIu64" bursts=%"PRIu64
        " empty=%"PRIu64" tx_calls=%"PRIu64" tx_zero=%"PRIu64" tx_partial=%"PRIu64
        " alloc_retry=%"PRIu64" bad_packets=%"PRIu64" pmu_complete=%d\n",
        sp_count.packets, sp_count.bytes, sp_count.bursts, sp_count.empty,
        sp_count.tx_calls, sp_count.tx_zero, sp_count.tx_partial,
        sp_count.alloc_retry, sp_count.bad_packets, sp_pmu && sp_state == 3);
}
