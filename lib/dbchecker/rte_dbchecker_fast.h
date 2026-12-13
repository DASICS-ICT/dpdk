/* Experimental initialized-driver API; no metadata table or allocator state
 * is exposed to callers. Call only between successful init and teardown, using
 * the same single-owner allocator contract as the existing scalar path. */
#ifndef RTE_DBCHECKER_FAST_H
#define RTE_DBCHECKER_FAST_H
#include <rte_dbchecker.h>

struct dbchecker_dma_request {
    dma_addr_t addr;
    size_t size;
    enum dma_data_direction dir;
    uint16_t dev_id;
    bool no_cache;
};

dma_addr_t dbchecker_alloc_mtdt_ready(dma_addr_t addr, size_t size,
        enum dma_data_direction dir, uint16_t dev_id, bool no_cache);
void dbchecker_free_mtdt_ready(dma_addr_t addr);
/* Each request carries its own policy. Results retain per-request -1 failure. */
void dbchecker_alloc_mtdt_bulk(const struct dbchecker_dma_request *requests,
        dma_addr_t *results, unsigned count);
void dbchecker_free_mtdt_bulk(const dma_addr_t *addresses, unsigned count);

struct dbchecker_buffer_request { dma_addr_t addr; size_t size; };
void dbchecker_alloc_mtdt_uniform(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,
    enum dma_data_direction,uint16_t,bool);
void dbchecker_free_mtdt_grouped(const dma_addr_t *,unsigned);
void dbchecker_alloc_mtdt_publish_batch(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_next_bitmap_start(void);
void dbchecker_next_selftest(void);
void dbchecker_next_hwtest(void);
void dbchecker_alloc_mtdt_scan_batch(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_scan_batch_selftest(void);
void dbchecker_alloc_mtdt_uniform_cached(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_free_mtdt_grouped_cached(const dma_addr_t *,unsigned);
void dbchecker_alloc_mtdt_reference_batch(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_free_mtdt_reference_batch(const dma_addr_t *,unsigned);
void dbchecker_policy_start(bool,unsigned);
void dbchecker_hw_snapshot(uint32_t *);
void dbchecker_policy_audit(const struct dbchecker_buffer_request *,const dma_addr_t *,unsigned,enum dma_data_direction,unsigned,bool);

void dbchecker_capture_alloc(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_capture_free(const dma_addr_t *,unsigned);
void dbchecker_capture_finish(void);
void dbchecker_replay_run(const char *);

#endif

struct rte_mbuf;
void dbchecker_alloc_mtdt_mbufs(struct rte_mbuf *const *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void dbchecker_free_mtdt_span(const void *,size_t,unsigned);

void review_alloc_likely(struct rte_mbuf *const *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
void review_free_down(const void *,size_t,unsigned);

bool dbchecker_alloc_mtdt_all_ok(struct rte_mbuf *const *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);

void dbchecker_alloc_mtdt_uniform_loop(const struct dbchecker_buffer_request *,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);

/* Read-only mbuf-pointer span; results remain caller-owned. RX default headroom. */
bool dbchecker_alloc_mtdt_rx_span(const void *,size_t,dma_addr_t *,unsigned,enum dma_data_direction,uint16_t,bool);
