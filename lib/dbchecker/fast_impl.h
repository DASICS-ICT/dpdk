/* Included only in rte_dbchecker.c. All table pointers/cursors stay private. */
#include "rte_dbchecker_fast.h"
struct bc_private_batch {
    dbchecker_mtdt_u *table;
    uint16_t cursor, first, last;
};
static __rte_always_inline struct bc_private_batch bc_begin(void)
{
    return (struct bc_private_batch){dbte_table, dbte_alloc_id,
        study_compact_first ? study_compact_first : 1,
        study_compact_first ? study_compact_last : DBCHECKER_NORMAL_LAST};
}
static __rte_always_inline dma_addr_t bc_alloc(struct bc_private_batch *b,
        dma_addr_t addr, size_t size, enum dma_data_direction dir,
        uint16_t dev, bool nc)
{
    uint16_t start=b->cursor, idx=start;
    bool found=false;
    do {
        if(idx && !(b->table[idx].raw1 & (UINT64_C(1)<<39))) { found=true;break; }
        idx=idx>=b->last ? b->first : idx+1;
    } while(idx!=start);
    if(unlikely(!found)) {next_allocation_failures++;return (dma_addr_t)-1;}
    uint64_t end=addr+size;
    unsigned wr=dir<=DMA_TO_DEVICE ? dma_to_db_map[dir] : DBCHECKER_RWMODE_INVALID;
    uint64_t raw0=(addr&UINT64_C(0xffffffffffff)) | (end<<48);
    uint64_t raw1=((end>>16)&UINT64_C(0xffffffff)) | ((uint64_t)(dev&31)<<32) |
        ((uint64_t)wr<<37) | (UINT64_C(1)<<39) | ((uint64_t)nc<<40) |
        ((uint64_t)(idx&15)<<60);
    b->table[idx].raw0=raw0;
    rte_wmb();
    b->table[idx].raw1=raw1;
    b->cursor=idx>=b->last ? b->first : idx+1;
    return (addr&UINT64_C(0xffffffffffff)) | ((uint64_t)idx<<48);
}
static __rte_always_inline void bc_free(dbchecker_mtdt_u *table,dma_addr_t addr)
{
    unsigned idx=addr>>48;
    if(!idx) return;
    uint64_t word=table[idx].raw1;
    table[idx].raw1=word&~(UINT64_C(1)<<39);
    rte_wmb();
    if(!(word & (UINT64_C(1)<<40))) {
        dbchecker_cmd_u command={.imm=idx,.op=DBCHECKER_OP_FREE,.v=1};
        dbchecker_command(command.raw);
    }
}
dma_addr_t dbchecker_alloc_mtdt_ready(dma_addr_t addr, size_t size,
        enum dma_data_direction dir, uint16_t dev_id, bool no_cache)
{
    if(next_bitmap_active) return next_bitmap_alloc(addr,size,dir,dev_id,no_cache,0);
    struct bc_private_batch b=bc_begin();
    dma_addr_t result=bc_alloc(&b,addr,size,dir,dev_id,no_cache);
    dbte_alloc_id=b.cursor;
    return result;
}
void dbchecker_free_mtdt_ready(dma_addr_t addr)
{
    if(next_bitmap_active) {next_bitmap_free(addr);return;}
    bc_free(dbte_table,addr);
}
void dbchecker_alloc_mtdt_bulk(const struct dbchecker_dma_request *requests,
        dma_addr_t *results,unsigned count)
{
    if(next_bitmap_active) {
        for(unsigned i=0;i<count;i++) {const struct dbchecker_dma_request *r=&requests[i];
            results[i]=next_bitmap_alloc(r->addr,r->size,r->dir,r->dev_id,r->no_cache,0);}
        return;
    }
    struct bc_private_batch b=bc_begin();
    for(unsigned i=0;i<count;i++) {
        const struct dbchecker_dma_request *r=&requests[i];
        results[i]=bc_alloc(&b,r->addr,r->size,r->dir,r->dev_id,r->no_cache);
    }
    dbte_alloc_id=b.cursor;
}
void dbchecker_free_mtdt_bulk(const dma_addr_t *addresses,unsigned count)
{
    if(next_bitmap_active) {for(unsigned i=0;i<count;i++)next_bitmap_free(addresses[i]);return;}
    dbchecker_mtdt_u *table=dbte_table;
    for(unsigned i=0;i<count;i++) bc_free(table,addresses[i]);
}
