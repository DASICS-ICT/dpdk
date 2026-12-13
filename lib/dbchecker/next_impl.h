/* Driver-private alternatives. The caller contract remains serialized allocation. */
static uint64_t next_free_bits[1024];
static unsigned next_first,next_last,next_cursor,next_pin_cursor;
static uint64_t next_policy(enum dma_data_direction dir,uint16_t dev,bool nc)
{
    unsigned wr=dir<=DMA_TO_DEVICE?dma_to_db_map[dir]:DBCHECKER_RWMODE_INVALID;
    return ((uint64_t)(dev&31)<<32)|((uint64_t)wr<<37)|(UINT64_C(1)<<39)|((uint64_t)nc<<40);
}
static __rte_always_inline dma_addr_t next_publish(unsigned idx,dma_addr_t addr,size_t size,uint64_t policy)
{
    uint64_t end=addr+size;
    dbte_table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
    rte_wmb();
    dbte_table[idx].raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
    return (addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
}
static __rte_always_inline uint64_t next_word(unsigned w,unsigned first,unsigned last)
{
    uint64_t bits=next_free_bits[w];
    if(w==first/64)bits &= UINT64_MAX<<(first&63);
    if(w==last/64)bits &= UINT64_MAX>>(63-(last&63));
    return bits;
}
static __rte_always_inline unsigned next_take(unsigned first,unsigned last,unsigned *cursor)
{
    unsigned start=*cursor>>6,w=start;
    uint64_t bits=next_word(w,first,last) & (UINT64_MAX<<(*cursor&63));
    if(!bits) {
        do {
            w=w>=last/64?first/64:w+1;
            bits=next_word(w,first,last);
            if(w==start) {
                bits &= (UINT64_C(1)<<(*cursor&63))-1;
                break;
            }
        } while(!bits);
    }
    if(!bits) return 0;
    unsigned idx=w*64+__builtin_ctzll(bits);
    next_free_bits[w]&=~(UINT64_C(1)<<(idx&63)); /* reserve before publication */
    *cursor=idx>=last?first:idx+1;
    return idx;
}
void dbchecker_next_bitmap_start(void)
{
    if(next_bitmap_active) abort();
    next_first=study_compact_first?study_compact_first:1;
    next_last=study_compact_first?study_compact_last:DBCHECKER_NORMAL_LAST;
    next_cursor=next_first;next_pin_cursor=DBCHECKER_PINNED_FIRST;
    memset(next_free_bits,0,sizeof(next_free_bits));
    for(unsigned i=1;i<65536;i++)
        if(((i>=next_first&&i<=next_last)||i>=DBCHECKER_PINNED_FIRST) && !dbte_table[i].v)
            next_free_bits[i/64]|=UINT64_C(1)<<(i&63);
    next_bitmap_active=1;
}
static dma_addr_t next_bitmap_alloc(dma_addr_t addr,size_t size,enum dma_data_direction dir,uint16_t dev,bool nc,int pinned)
{
    unsigned idx=pinned?next_take(DBCHECKER_PINNED_FIRST,65535,&next_pin_cursor):next_take(next_first,next_last,&next_cursor);
    if(!idx)next_allocation_failures++;
    return idx?next_publish(idx,addr,size,next_policy(dir,dev,nc)):(dma_addr_t)-1;
}
static void next_bitmap_free(dma_addr_t addr)
{
    unsigned idx=addr>>48;if(!idx)return;
    uint64_t word=dbte_table[idx].raw1;
    if(!(word&(UINT64_C(1)<<39))) return; /* already free: never duplicate ownership */
    dbte_table[idx].raw1=word&~(UINT64_C(1)<<39);
    rte_wmb();
    if(!(word&(UINT64_C(1)<<40))) {
        uint32_t cmd=UINT32_C(0x80000000)|idx;
        /* Do not advertise a cached slot as reusable until invalidation completes. */
        if(next_mock_commands) { dbchecker_command(cmd);fake_command_count++; }
        else if(dbchecker_command_sync(cmd)) rte_panic("bitmap C invalidation timeout\n");
    }
    if((idx>=next_first&&idx<=next_last)||idx>=DBCHECKER_PINNED_FIRST)
        next_free_bits[idx/64]|=UINT64_C(1)<<(idx&63);
}
void dbchecker_alloc_mtdt_uniform(const struct dbchecker_buffer_request *requests,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    uint64_t policy=next_policy(dir,dev,nc);
    if(next_bitmap_active) {
        for(unsigned i=0;i<count;i++) {
            unsigned idx=next_take(next_first,next_last,&next_cursor);
            if(!idx)next_allocation_failures++;
            results[i]=idx?next_publish(idx,requests[i].addr,requests[i].size,policy):(dma_addr_t)-1;
        }
        return;
    }
    struct bc_private_batch b=bc_begin();
    for(unsigned i=0;i<count;i++) {
        unsigned idx=b.cursor,start=idx;bool found=false;
        do {
            if(idx&&!(b.table[idx].raw1&(UINT64_C(1)<<39))) {found=true;break;}
            idx=idx>=b.last?b.first:idx+1;
        } while(idx!=start);
        if(!found) {next_allocation_failures++;results[i]=(dma_addr_t)-1;continue;}
        results[i]=next_publish(idx,requests[i].addr,requests[i].size,policy);
        b.cursor=idx>=b.last?b.first:idx+1;
    }
    dbte_alloc_id=b.cursor;
}
/* NC stores are ordered before return/reallocation. Every C command keeps its
 * own preceding barrier. No command is merged or omitted. Bitmap uses its
 * completion-aware release path, so this variant is a separate scan comparison. */
void dbchecker_free_mtdt_grouped(const dma_addr_t *addresses,unsigned count)
{
    if(next_bitmap_active) {
        bool pending=false;
        for(unsigned i=0;i<count;i++) {
            unsigned idx=addresses[i]>>48;if(!idx)continue;
            uint64_t word=dbte_table[idx].raw1;
            if(!(word&(UINT64_C(1)<<39)))continue;
            dbte_table[idx].raw1=word&~(UINT64_C(1)<<39);pending=true;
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
        uint64_t word=dbte_table[idx].raw1;
        dbte_table[idx].raw1=word&~(UINT64_C(1)<<39);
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
/* Two-phase publication requires bitmap reservation: V stays zero during the
 * first pass but other allocator entry points cannot take reserved slots. */
void dbchecker_alloc_mtdt_publish_batch(const struct dbchecker_buffer_request *requests,
        dma_addr_t *results,unsigned count,enum dma_data_direction dir,uint16_t dev,bool nc)
{
    if(!next_bitmap_active)rte_panic("two-phase publication requires ownership bitmap\n");
    uint64_t policy=next_policy(dir,dev,nc);
    for(unsigned begin=0;begin<count;begin+=32) {
        unsigned n=RTE_MIN(count-begin,32u);uint64_t words[32];
        for(unsigned i=0;i<n;i++) {
            unsigned idx=next_take(next_first,next_last,&next_cursor);
            if(!idx){next_allocation_failures++;results[begin+i]=(dma_addr_t)-1;continue;}
            uint64_t addr=requests[begin+i].addr,end=addr+requests[begin+i].size;
            dbte_table[idx].raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
            words[i]=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60);
            results[begin+i]=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48);
        }
        rte_wmb();
        for(unsigned i=0;i<n;i++)if(results[begin+i]!=(dma_addr_t)-1)
            dbte_table[results[begin+i]>>48].raw1=words[i];
    }
}

void dbchecker_next_report(void){printf("NEXT_ALLOCATION_FAILURES total=%lu\n",next_allocation_failures);}
