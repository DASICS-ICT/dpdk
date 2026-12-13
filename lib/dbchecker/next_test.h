#define NCHK(x) do{if(!(x))rte_panic("next selftest line %d\n",__LINE__);checks++;}while(0)
void dbchecker_next_selftest(void)
{
    unsigned checks=0;next_mock_commands=1;
    dbchecker_mtdt_u *saved=dbte_table;
    uint16_t cursor=dbte_alloc_id;unsigned first=study_compact_first,last=study_compact_last;
    __typeof__(dbchecker_vfio.regs) regs=dbchecker_vfio.regs;
    uint32_t fake[1024]={0};dbchecker_vfio.regs=(void*)fake;
    dbchecker_mtdt_u *a=calloc(65536,sizeof(*a)),*b=calloc(65536,sizeof(*b));NCHK(a&&b);
    study_compact_first=16384;study_compact_last=16447;
    for(unsigned dir=0;dir<4;dir++)for(unsigned dev=0;dev<32;dev++)for(unsigned nc=0;nc<2;nc++) {
        memset(a,0,65536*sizeof(*a));memset(b,0,65536*sizeof(*b));
        a[16386].v=b[16386].v=1;a[16446].v=b[16446].v=1;
        struct dbchecker_dma_request mixed[32];struct dbchecker_buffer_request same[32];
        dma_addr_t want[32],got[32];
        for(unsigned i=0;i<32;i++) {
            same[i]=(struct dbchecker_buffer_request){UINT64_C(0x12345678fff0)+i*8191,1+i*113};
            mixed[i]=(struct dbchecker_dma_request){same[i].addr,same[i].size,dir,dev,nc};
        }
        unsigned count=(dev%4==0)?0:(dev%4==1)?1:(dev%4==2)?7:32;
        dbte_table=a;dbte_alloc_id=16443;dbchecker_alloc_mtdt_bulk(mixed,want,count);unsigned end=dbte_alloc_id;
        dbte_table=b;dbte_alloc_id=16443;dbchecker_alloc_mtdt_uniform_cached(same,got,count,dir,dev,nc);
        NCHK(end==dbte_alloc_id);NCHK(!memcmp(want,got,count*sizeof(*want)));NCHK(!memcmp(a,b,65536*sizeof(*a)));
        dbte_table=a;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;dbchecker_free_mtdt_bulk(want,count);unsigned cmd=fake[DBCHECKER_CMD_OFFSET/4];
        dbte_table=b;fake[DBCHECKER_CMD_OFFSET/4]=0x1234;dbchecker_free_mtdt_grouped_cached(got,count);
        NCHK(fake[DBCHECKER_CMD_OFFSET/4]==cmd);NCHK(!memcmp(a,b,65536*sizeof(*a)));
    }
    /* Mixed policy remains supported; varied devices share one live index set. */
    memset(b,0,65536*sizeof(*b));dbte_table=b;dbte_alloc_id=16384;
    b[16385].v=1;b[DBCHECKER_PINNED_FIRST].v=1;
    next_mock_commands=1;dbchecker_next_bitmap_start();
    dma_addr_t held[100];unsigned total=0;
    for(unsigned i=0;i<63;i++) {
        dma_addr_t addr=UINT64_C(0x123400000000)+i*4097;size_t size=i*31+1;
        enum dma_data_direction dir=i%4;unsigned dev=i%32;bool nc=i%2;
        struct dbchecker_dma_request req={addr,size,dir,dev,nc};
        struct dbchecker_buffer_request buf={addr,size};dma_addr_t got;
        switch(i%6) {
        case 0:got=dbchecker_alloc_mtdt(addr,size,dir,dev,nc);break;
        case 1:got=dbchecker_alloc_mtdt_generic(addr,size,dir,dev,nc);break;
        case 2:got=dbchecker_alloc_mtdt_ready(addr,size,dir,dev,nc);break;
        case 3:dbchecker_alloc_mtdt_bulk(&req,&got,1);break;
        case 4:dbchecker_alloc_mtdt_uniform(&buf,&got,1,dir,dev,nc);break;
        default:got=study_original_alloc(addr,size,dir,dev,nc);break;
        }
        NCHK(got!=(dma_addr_t)-1);unsigned idx=got>>48;NCHK(idx>=16384&&idx<=16447&&idx!=16385);
        for(unsigned j=0;j<total;j++)NCHK((held[j]>>48)!=idx);
        dbchecker_mtdt_u expected={.raw0=0,.raw1=0};uint64_t end=addr+size;
        expected.lo_bnd=addr&UINT64_C(0xffffffffffff);expected.up_bnd_lo=end;expected.up_bnd_hi=end>>16;
        expected.dev_id=dev;expected.wr=dir<=2?dma_to_db_map[dir]:0;expected.v=1;expected.no_cache=nc;expected.index_off=idx&15;
        NCHK(b[idx].raw0==expected.raw0&&b[idx].raw1==expected.raw1);held[total++]=got;
    }
    NCHK(dbchecker_alloc_mtdt_ready(1,1,DMA_TO_DEVICE,1,true)==(dma_addr_t)-1);
    for(unsigned i=0;i<31;i++) {
        dma_addr_t v=dbchecker_alloc_mtdt_pinned(0x400000+i*4096,64,DMA_TO_DEVICE,i%32);
        NCHK(v!=(dma_addr_t)-1);NCHK((v>>48)>DBCHECKER_PINNED_FIRST);held[total++]=v;
    }
    NCHK(dbchecker_alloc_mtdt_pinned(0,1,DMA_TO_DEVICE,0)==(dma_addr_t)-1);
    for(unsigned i=0;i<total;i++) {
        switch(i%5) {
        case 0:dbchecker_free_mtdt(held[i]);break;
        case 1:dbchecker_free_mtdt_generic(held[i]);break;
        case 2:dbchecker_free_mtdt_ready(held[i]);break;
        case 3:dbchecker_free_mtdt_bulk(&held[i],1);break;
        default:dbchecker_free_mtdt_grouped(&held[i],1);break;
        }
        NCHK(!b[held[i]>>48].v);
    }
    NCHK(b[16385].v&&b[DBCHECKER_PINNED_FIRST].v);
    for(unsigned i=0;i<63;i++)held[i]=dbchecker_alloc_mtdt_ready(0x800000+i*4096,64,DMA_FROM_DEVICE,i%32,true);
    for(unsigned i=0;i<63;i++){NCHK(held[i]!=(dma_addr_t)-1);for(unsigned j=0;j<i;j++)NCHK((held[i]>>48)!=(held[j]>>48));}
    NCHK(dbchecker_alloc_mtdt_ready(1,1,DMA_TO_DEVICE,1,true)==(dma_addr_t)-1);
    /* Imported live records outside the compact pool may be freed but not inserted. */
    b[17].v=1;b[17].no_cache=1;next_bitmap_free((dma_addr_t)17<<48);NCHK(!(next_free_bits[0]&(UINT64_C(1)<<17)));
    /* Full default-range boundary: ordinary slots must not consume pinned bits
     * even when both pools share bitmap word 1023. */
    next_bitmap_active=0;memset(b,0,65536*sizeof(*b));
    study_compact_first=65472;study_compact_last=65503;dbchecker_next_bitmap_start();
    struct dbchecker_buffer_request buffers[40];dma_addr_t published[40];
    for(unsigned i=0;i<40;i++)buffers[i]=(struct dbchecker_buffer_request){0x900000+i*4097,64+i};
    dbchecker_alloc_mtdt_publish_batch(buffers,published,40,DMA_TO_DEVICE,7,false);
    for(unsigned i=0;i<40;i++) {
        if(i<32){NCHK((published[i]>>48)==65472+i);NCHK(b[65472+i].v);NCHK(b[65472+i].lo_bnd==buffers[i].addr);NCHK(b[65472+i].dev_id==7);NCHK(!b[65472+i].no_cache);}
        else NCHK(published[i]==(dma_addr_t)-1);
    }
    NCHK(dbchecker_alloc_mtdt_ready(1,1,DMA_TO_DEVICE,0,true)==(dma_addr_t)-1);
    for(unsigned i=0;i<32;i++){dma_addr_t p=dbchecker_alloc_mtdt_pinned(0xa00000+i*4096,64,DMA_TO_DEVICE,0);NCHK((p>>48)==65504+i);}
    NCHK(dbchecker_alloc_mtdt_pinned(1,1,DMA_TO_DEVICE,0)==(dma_addr_t)-1);
    dbchecker_free_mtdt_bulk(published,32);
    dbchecker_alloc_mtdt_publish_batch(buffers,published,0,DMA_FROM_DEVICE,3,true);
    dbchecker_alloc_mtdt_publish_batch(buffers,published,32,DMA_FROM_DEVICE,3,true);
    for(unsigned i=0;i<32;i++){NCHK(published[i]!=(dma_addr_t)-1);NCHK(b[published[i]>>48].no_cache);NCHK(b[published[i]>>48].wr==dma_to_db_map[DMA_FROM_DEVICE]);}
    next_bitmap_active=0;next_mock_commands=0;fake_command_count=0;
    dbte_table=saved;dbte_alloc_id=cursor;study_compact_first=first;study_compact_last=last;dbchecker_vfio.regs=regs;
    free(a);free(b);printf("NEXT_SELFTEST checks=%u mixed_policy=1 shared_ownership=1 full_pool=1 pinned=1\n",checks);
}
#undef NCHK
