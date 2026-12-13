/* Serialized driver call: reserve by visiting each slot at most once per chunk.
 * No allocator entry point can interleave before V publication and return. */
void dbchecker_alloc_mtdt_scan_batch(const struct dbchecker_buffer_request *requests,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(next_bitmap_active)rte_panic("scan batch requires scan ownership\n");
    uint64_t policy=next_policy(dir,dev,nc);
    struct bc_private_batch b=bc_begin();
    for(unsigned begin=0;begin<count;begin+=32) {
        unsigned n=RTE_MIN(count-begin,32u),walk=b.cursor;
        unsigned remaining=(unsigned)b.last-b.first+1;
        uint64_t words[32];
        for(unsigned i=0;i<n;i++) {
            unsigned idx=0;
            while(remaining) {
                unsigned candidate=walk;
                walk=walk>=b.last?b.first:walk+1;remaining--;
                if(!(b.table[candidate].raw1&(UINT64_C(1)<<39))) {idx=candidate;break;}
            }
            if(!idx){next_allocation_failures++;results[begin+i]=(dma_addr_t)-1;continue;}
            uint64_t addr=requests[begin+i].addr,end=addr+requests[begin+i].size;
            b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
            words[i]=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
            results[begin+i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
            b.cursor=walk; /* preserve last-success cursor even when later requests fail */
        }
        rte_wmb();
        for(unsigned i=0;i<n;i++)if(results[begin+i]!=(dma_addr_t)-1)
            b.table[results[begin+i]>>48].raw1=words[i];
    }
    dbte_alloc_id=b.cursor;
}
