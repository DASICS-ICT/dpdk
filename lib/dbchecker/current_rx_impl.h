/* Same private base as bc_begin(): initialized and stable for this driver call. */
void dbchecker_alloc_mtdt_uniform_loop(const struct dbchecker_buffer_request *requests,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(next_bitmap_active){dbchecker_alloc_mtdt_uniform(requests,results,count,dir,dev,nc);return;}
    uint64_t policy=next_policy(dir,dev,nc);
    struct bc_private_batch b=bc_begin();
    unsigned cursor=b.cursor;
    for(unsigned i=0;i<count;i++) {
        unsigned idx=cursor,start=idx;bool found=false;
        do {
            if(likely(idx&&!(b.table[idx].raw1&(UINT64_C(1)<<39)))){found=true;break;}
            idx=idx>=b.last?b.first:idx+1;
        }while(idx!=start);
        if(!found){next_allocation_failures++;results[i]=(dma_addr_t)-1;continue;}
        uint64_t addr=requests[i].addr,end=addr+requests[i].size;
        b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
        rte_wmb();
        b.table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
        results[i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=cursor;
}
