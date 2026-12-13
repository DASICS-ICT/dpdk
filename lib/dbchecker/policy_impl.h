/* Experimental controls and validation; called outside the measured fast path. */
void dbchecker_policy_start(bool nc,unsigned enable)
{
    if(dbchecker_en_get())rte_panic("policy change requires disabled checker\n");
    unsigned ordinary=0,pinned=0;
    for(unsigned i=1;i<MAX_DBTE_TABLE_SIZE;i++)if(dbte_table[i].v) {
        if(i>=DBCHECKER_PINNED_FIRST){if(dbte_table[i].no_cache)abort();pinned++;}
        else {dbte_table[i].no_cache=nc;ordinary++;}
    }
    rte_wmb();
    if(dbchecker_clear_all_sync()||dbchecker_clear_errors_sync())abort();
    dbchecker_en_set(enable);
    if(dbchecker_en_get()!=enable)abort();
    printf("POLICY_CONFIG packet_nc=%u queue_nc=0 hw=%u startup_packets=%u pinned=%u\n",nc,enable,ordinary,pinned);
}
void dbchecker_hw_snapshot(uint32_t *out)
{
    const unsigned offsets[]={0,0x1c,0x20,0x24,0x4c,0x50,0x54,0x58,0x5c,0x64,0x68,0x6c};
    for(unsigned i=0;i<12;i++)out[i]=dbchecker_reg_read32(offsets[i]);
}
void dbchecker_policy_audit(const struct dbchecker_buffer_request *r,
        const dma_addr_t *tags,unsigned count,enum dma_data_direction dir,unsigned dev,bool nc)
{
    uint64_t seen[1024]={0};
    for(unsigned i=0;i<count;i++) {
        unsigned idx=tags[i]>>48;
        if(!idx||idx>=DBCHECKER_PINNED_FIRST||(seen[idx/64]&(UINT64_C(1)<<(idx&63))))abort();
        seen[idx/64]|=UINT64_C(1)<<(idx&63);
        uint64_t end=r[i].addr+r[i].size;
        uint64_t lo=(r[i].addr&UINT64_C(0xffffffffffff))|(end<<48);
        uint64_t hi=((end>>16)&UINT32_MAX)|next_policy(dir,dev,nc)|((uint64_t)(idx&15)<<60);
        if(dbte_table[idx].raw0!=lo||dbte_table[idx].raw1!=hi||
           (tags[i]&UINT64_C(0xffffffffffff))!=r[i].addr)abort();
    }
    printf("POLICY_AUDIT live=%u unique=1 bounds=1 permissions=1 valid=1 packet_nc=%u\n",count,nc);
}
/* Full-semantics reference sides for an alloc/free 2x2 implementation comparison. */
void dbchecker_alloc_mtdt_reference_batch(const struct dbchecker_buffer_request *r,
        dma_addr_t *out,unsigned n,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    for(unsigned i=0;i<n;i++)out[i]=study_original_alloc(r[i].addr,r[i].size,dir,dev,nc);
}
void dbchecker_free_mtdt_reference_batch(const dma_addr_t *tags,unsigned n)
{
    for(unsigned i=0;i<n;i++)study_original_free(tags[i]);
}
