void dbchecker_scan_batch_selftest(void)
{
    unsigned checks=0;dbchecker_mtdt_u *saved=dbte_table;
    unsigned first=study_compact_first,last=study_compact_last;uint16_t cursor=dbte_alloc_id;
    dbchecker_mtdt_u *a=calloc(65536,sizeof(*a)),*b=calloc(65536,sizeof(*b));
    if(!a||!b)abort();unsigned counts[]={0,1,7,32,40,64},capacities[]={1,17,32,65};
    for(unsigned cap=0;cap<4;cap++)for(unsigned c=0;c<6;c++)for(unsigned dir=0;dir<4;dir++)for(unsigned nc=0;nc<2;nc++) {
        memset(a,0,65536*sizeof(*a));memset(b,0,65536*sizeof(*b));
        study_compact_first=16384;study_compact_last=16384+capacities[cap]-1;
        for(unsigned i=16384;i<=study_compact_last;i++)if(i%7==0)a[i].v=b[i].v=1;
        a[65504].v=b[65504].v=1;
        struct dbchecker_buffer_request r[64];dma_addr_t want[64],got[64];
        for(unsigned i=0;i<64;i++)r[i]=(struct dbchecker_buffer_request){UINT64_C(0x12345678fff0)+i*8191,1+i*17};
        dbte_table=a;dbte_alloc_id=study_compact_last;
        dbchecker_alloc_mtdt_uniform(r,want,counts[c],dir,(cap+c)%32,nc);unsigned end=dbte_alloc_id;
        dbte_table=b;dbte_alloc_id=study_compact_last;
        dbchecker_alloc_mtdt_scan_batch(r,got,counts[c],dir,(cap+c)%32,nc);
        if(end!=dbte_alloc_id||memcmp(a,b,65536*sizeof(*a))||memcmp(want,got,counts[c]*sizeof(*got)))rte_panic("scan batch differential cap=%u count=%u dir=%u nc=%u\n",capacities[cap],counts[c],dir,nc);
        checks+=3;
    }
    free(a);free(b);dbte_table=saved;study_compact_first=first;study_compact_last=last;dbte_alloc_id=cursor;
    printf("SCAN_BATCH_SELFTEST checks=%u partial_full=1 wrap=1 zero=1 multi_chunk=1 C_NC=1\n",checks);
}
