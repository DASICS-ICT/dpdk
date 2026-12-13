/* Input is a read-only strided sequence of rte_mbuf pointers. RX uses default
 * headroom, never stale data_off. No knowledge of PMD ring layout or writes. */
bool dbchecker_alloc_mtdt_rx_span(const void *first,size_t stride,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    bool all_ok=true;
    const unsigned char *p=first;
    if(next_bitmap_active){
        for(unsigned i=0;i<count;i++,p+=stride) {
            struct rte_mbuf *packet;memcpy(&packet,p,sizeof(packet));
            results[i]=next_bitmap_alloc(rte_mbuf_data_iova_default(packet),packet->buf_len,dir,dev,nc,0);
            if(results[i]==(dma_addr_t)-1)all_ok=false;
        }
        return all_ok;
    }
    uint64_t policy=next_policy(dir,dev,nc);
    struct bc_private_batch b=bc_begin();
    unsigned cursor=b.cursor;
    for(unsigned i=0;i<count;i++,p+=stride) {
        unsigned idx=cursor,start=idx;bool found=false;
        do {
            if(likely(idx&&!(b.table[idx].raw1&(UINT64_C(1)<<39)))){found=true;break;}
            idx=idx>=b.last?b.first:idx+1;
        }while(idx!=start);
        if(!found){all_ok=false;next_allocation_failures++;results[i]=(dma_addr_t)-1;continue;}
        struct rte_mbuf *packet;memcpy(&packet,p,sizeof(packet));
        uint64_t addr=rte_mbuf_data_iova_default(packet),end=addr+packet->buf_len;
        b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
        rte_wmb();
        b.table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
        results[i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=cursor;
    return all_ok;
}

