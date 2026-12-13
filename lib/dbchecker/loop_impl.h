/* Review prototypes: preserve all metadata operations and per-item barriers. */
void review_alloc_wide(struct rte_mbuf *const *packets,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(next_bitmap_active){
        for(unsigned i=0;i<count;i++) results[i]=next_bitmap_alloc(rte_mbuf_data_iova(packets[i]),packets[i]->buf_len,dir,dev,nc,0);
        return;
    }
    uint64_t policy=next_policy(dir,dev,nc);
    struct bc_private_batch b=bc_begin();
    unsigned cursor=b.cursor;
    for(unsigned i=0;i<count;i++) {
        unsigned idx=cursor,start=idx;bool found=false;
        do {
            if(idx&&!(b.table[idx].raw1&(UINT64_C(1)<<39))){found=true;break;}
            idx=idx>=b.last?b.first:idx+1;
        }while(idx!=start);
        if(!found){next_allocation_failures++;results[i]=(dma_addr_t)-1;continue;}
        uint64_t addr=rte_mbuf_data_iova(packets[i]),end=addr+packets[i]->buf_len;
        b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
        rte_wmb();
        b.table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
        results[i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=cursor;
}

void review_alloc_likely(struct rte_mbuf *const *packets,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(next_bitmap_active){
        for(unsigned i=0;i<count;i++) results[i]=next_bitmap_alloc(rte_mbuf_data_iova(packets[i]),packets[i]->buf_len,dir,dev,nc,0);
        return;
    }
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
        uint64_t addr=rte_mbuf_data_iova(packets[i]),end=addr+packets[i]->buf_len;
        b.table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
        rte_wmb();
        b.table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
        results[i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=cursor;
}

void review_free_down(const void *first,size_t stride,unsigned count)
{
    const unsigned char *p=first;
    if(next_bitmap_active) {
        for(;count;--count,p+=stride) {
            dma_addr_t address;memcpy(&address,p,sizeof(address));next_bitmap_free(address);
        }
        return;
    }
    dbchecker_mtdt_u *table=dbte_table;
    for(;count;--count,p+=stride) {
        dma_addr_t address;memcpy(&address,p,sizeof(address));bc_free(table,address);
    }
}
void review_free_unroll(const void *first,size_t stride,unsigned count)
{
    const unsigned char *p=first;
    if(next_bitmap_active) {
        for(;count;--count,p+=stride) {
            dma_addr_t address;memcpy(&address,p,sizeof(address));next_bitmap_free(address);
        }
        return;
    }
    dbchecker_mtdt_u *table=dbte_table;
    for(;count>=2;count-=2,p+=2*stride) {
        dma_addr_t a,b;memcpy(&a,p,sizeof(a));bc_free(table,a);
        memcpy(&b,p+stride,sizeof(b));bc_free(table,b);
    }
    for(;count;--count,p+=stride) {
        dma_addr_t address;memcpy(&address,p,sizeof(address));bc_free(table,address);
    }
}
