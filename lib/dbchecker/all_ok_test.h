/* Differential tests on private tables; original command code targets mock MMIO. */
#define SCHK(x) do{if(!(x))rte_panic("stream selftest line %d\n",__LINE__);checks++;}while(0)
void dbchecker_all_ok_selftest(void)
{
    unsigned checks=0,cases=0;
    dbchecker_mtdt_u *saved=dbte_table;
    uint16_t cursor=dbte_alloc_id;unsigned first=study_compact_first,last=study_compact_last;
    uint64_t failures=next_allocation_failures;
    __typeof__(dbchecker_vfio.regs) regs=dbchecker_vfio.regs;
    uint32_t fake[1024]={0};dbchecker_vfio.regs=(void*)fake;
    dbchecker_mtdt_u *a=calloc(65536,sizeof(*a)),*b=calloc(65536,sizeof(*b));SCHK(a&&b);
    size_t bytes=65536*sizeof(*a);unsigned lengths[]={0,1,3,7,31,32,33};
    struct rte_mbuf mb[33]={0},*packets[33];struct dbchecker_buffer_request req[33];
    dma_addr_t want[33],got[33];struct {uint64_t guard,tag,padding;} span[33];
    study_compact_first=16384;study_compact_last=16447;
    SCHK(!next_bitmap_active);
    for(unsigned i=0;i<33;i++) {
        packets[i]=&mb[i];mb[i].buf_iova=UINT64_C(0x12345678ff00)+i*8191;
        mb[i].data_off=i*3+128;mb[i].buf_len=i*113+1;
        req[i]=(struct dbchecker_buffer_request){rte_mbuf_data_iova(&mb[i]),mb[i].buf_len};
    }
    for(unsigned dir=0;dir<4;dir++)for(unsigned dev=0;dev<32;dev+=7)for(unsigned nc=0;nc<2;nc++)
    for(unsigned pattern=0;pattern<4;pattern++)for(unsigned c=0;c<RTE_DIM(lengths);c++) {
        unsigned n=lengths[c];memset(a,0,bytes);
        for(unsigned i=16384;i<=16447;i++)
            if((pattern==1&&(i&1))||(pattern==2&&i!=16443)||pattern==3)a[i].v=1;
        a[DBCHECKER_PINNED_FIRST].v=1;memcpy(b,a,bytes);
        dbte_table=a;dbte_alloc_id=16443;next_allocation_failures=0;
        review_alloc_likely(packets,want,n,dir,dev,nc);
        unsigned end=dbte_alloc_id;uint64_t failed=next_allocation_failures;
        dbte_table=b;dbte_alloc_id=16443;next_allocation_failures=0;
        bool ok=dbchecker_alloc_mtdt_all_ok(packets,got,n,dir,dev,nc);
        bool expected=true;for(unsigned j=0;j<n;j++)if(want[j]==(dma_addr_t)-1)expected=false;
        SCHK(ok==expected);
        SCHK(dbte_alloc_id==end);SCHK(next_allocation_failures==failed);
        SCHK(!memcmp(a,b,bytes));SCHK(!memcmp(want,got,n*sizeof(*want)));
        for(unsigned i=0;i<n;i++) {
            if(want[i]==(dma_addr_t)-1)want[i]=got[i]=0;
            span[i].guard=0x1234;span[i].tag=got[i];span[i].padding=0x5678;
        }
        dbte_table=a;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;
        dbchecker_free_mtdt_bulk(want,n);unsigned cmd=fake[DBCHECKER_CMD_OFFSET/4];
        dbte_table=b;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;
        review_free_down(&span[0].tag,sizeof(span[0]),n);
        SCHK(fake[DBCHECKER_CMD_OFFSET/4]==cmd);SCHK(!memcmp(a,b,bytes));
        for(unsigned i=0;i<n;i++)SCHK(span[i].guard==0x1234&&span[i].padding==0x5678&&span[i].tag==got[i]);
        cases++;
    }
    /* Mixed C/NC and interleaved old/new APIs share the same ownership. */
    memset(b,0,bytes);dbte_table=b;dbte_alloc_id=16443;
    for(unsigned i=0;i<32;i++) {
        if(i&1)dbchecker_alloc_mtdt_uniform_cached(&req[i],&got[i],1,i%3,i%32,i%2);
        else SCHK(dbchecker_alloc_mtdt_all_ok(&packets[i],&got[i],1,i%3,i%32,i%2));
        SCHK(got[i]!=(dma_addr_t)-1);
        for(unsigned j=0;j<i;j++)SCHK((got[j]>>48)!=(got[i]>>48));
        span[i].tag=got[i];
    }
    memcpy(a,b,bytes);
    for(unsigned i=0;i<32;i++) {
        dbte_table=a;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;dbchecker_free_mtdt_bulk(&got[i],1);unsigned cmd=fake[DBCHECKER_CMD_OFFSET/4];
        dbte_table=b;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;review_free_down(&span[i].tag,sizeof(span[i]),1);
        SCHK(fake[DBCHECKER_CMD_OFFSET/4]==cmd);SCHK(!memcmp(a,b,bytes));
    }
    dbte_table=saved;dbte_alloc_id=cursor;study_compact_first=first;study_compact_last=last;
    next_allocation_failures=failures;dbchecker_vfio.regs=regs;free(a);free(b);
    printf("ALL_OK_SELFTEST checks=%u cases=%u full_pool=1 mixed_policy=1 shared_indices=1 mock_MMIO=1\n",checks,cases);
}
#undef SCHK
