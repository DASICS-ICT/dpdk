/* Same private base as bc_begin(): initialized and stable for this driver call. */
void dbchecker_alloc_mtdt_uniform_cached(const struct dbchecker_buffer_request *requests,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(next_bitmap_active){dbchecker_alloc_mtdt_uniform(requests,results,count,dir,dev,nc);return;}
    uint64_t policy=next_policy(dir,dev,nc);
    struct bc_private_batch b=bc_begin();
    for(unsigned i=0;i<count;i++) {
        unsigned idx=b.cursor,start=idx;bool found=false;
        do {
            if(idx&&!(b.table[idx].raw1&(UINT64_C(1)<<39))){found=true;break;}
            idx=idx>=b.last?b.first:idx+1;
        }while(idx!=start);
        if(!found){next_allocation_failures++;results[i]=(dma_addr_t)-1;continue;}
        uint64_t addr=requests[i].addr,end=addr+requests[i].size;
        b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
        rte_wmb();
        b.table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
        results[i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        b.cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=b.cursor;
}
void dbchecker_free_mtdt_grouped_cached(const dma_addr_t *addresses,unsigned count)
{
    dbchecker_mtdt_u *table=dbte_table;
    if(next_bitmap_active) {
        bool pending=false;
        for(unsigned i=0;i<count;i++) {
            unsigned idx=addresses[i]>>48;if(!idx)continue;
            uint64_t word=table[idx].raw1;
            if(!(word&(UINT64_C(1)<<39)))continue;
            table[idx].raw1=word&~(UINT64_C(1)<<39);pending=true;
            if(!(word&(UINT64_C(1)<<40))) {
                rte_wmb();pending=false;
                uint32_t cmd=UINT32_C(0x80000000)|idx;
                if(next_mock_commands){dbchecker_command(cmd);fake_command_count++;}
                else if(dbchecker_command_sync(cmd))rte_panic("grouped bitmap C invalidation timeout\n");
            }
        }
        if(pending)rte_wmb();
        /* Return ownership only after the release barrier/C completion. */
        for(unsigned i=0;i<count;i++) {
            unsigned idx=addresses[i]>>48;
            if((idx>=next_first&&idx<=next_last)||idx>=DBCHECKER_PINNED_FIRST)
                next_free_bits[idx/64]|=UINT64_C(1)<<(idx&63);
        }
        return;
    }
    bool pending=false;
    for(unsigned i=0;i<count;i++) {
        unsigned idx=addresses[i]>>48;if(!idx)continue;
        uint64_t word=table[idx].raw1;
        table[idx].raw1=word&~(UINT64_C(1)<<39);
        pending=true;
        if(!(word&(UINT64_C(1)<<40))) {
            rte_wmb();
            if(next_mock_commands)dbchecker_command(UINT32_C(0x80000000)|idx);
            else if(dbchecker_command_sync(UINT32_C(0x80000000)|idx))rte_panic("scan C invalidation completion\n");
            pending=false;
        }
    }
    if(pending)rte_wmb();
}
