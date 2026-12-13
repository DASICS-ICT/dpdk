/* Diagnostic only; all table/state access stays inside checker driver. */
#include <inttypes.h>
#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <time.h>
#include <sched.h>
#define RP_FAIL() do {fprintf(stderr,"REPLAY_FAILURE line=%d errno=%d\n",__LINE__,errno);abort();}while(0)
#define RP_MAGIC UINT64_C(0x53505245504c4159)
#define RP_V (UINT64_C(1)<<39)
struct rp_event {
    uint32_t kind,n,dir,dev,nc,cursor_after,pad[2];
    struct dbchecker_buffer_request req[32];
    dma_addr_t tag[32];
};
static struct rp_event rp_capture[1024];
static dbchecker_mtdt_u rp_initial[65536];
static unsigned rp_count,rp_cursor,rp_skip;
static struct rp_event *rp_capture_begin(unsigned kind,unsigned n) {
    if(rp_count==1024)return NULL;
    if(!rp_count) {
        if(kind!=1||rp_skip<262144){if(kind==1)rp_skip+=n;return NULL;}
        memcpy(rp_initial,dbte_table,sizeof(rp_initial));rp_cursor=dbte_alloc_id;
    }
    if(n>32)RP_FAIL();
    struct rp_event *e=&rp_capture[rp_count++];e->kind=kind;e->n=n;return e;
}
void dbchecker_capture_alloc(const struct dbchecker_buffer_request *r,dma_addr_t *out,unsigned n,enum dma_data_direction dir,uint16_t dev,bool nc) {
    struct rp_event *e=rp_capture_begin(1,n);
    if(e){e->dir=dir;e->dev=dev;e->nc=nc;memcpy(e->req,r,n*sizeof(*r));}
    dbchecker_alloc_mtdt_uniform_cached(r,out,n,dir,dev,nc);
    if(e){memcpy(e->tag,out,n*sizeof(*out));e->cursor_after=dbte_alloc_id;}
}
void dbchecker_capture_free(const dma_addr_t *tags,unsigned n) {
    struct rp_event *e=rp_capture_begin(2,n);
    if(e)memcpy(e->tag,tags,n*sizeof(*tags));
    dbchecker_free_mtdt_bulk(tags,n);
    if(e)e->cursor_after=dbte_alloc_id;
}
void dbchecker_capture_finish(void) {
    const char *path=getenv("BC_TRACE_OUT");if(!path)return;
    if(!rp_count)RP_FAIL();
    uint64_t hdr[8]={RP_MAGIC,rp_count,rp_cursor,study_compact_first,study_compact_last,0,0,0};
    FILE *f=fopen(path,"wb");if(!f)RP_FAIL();
    if(fwrite(hdr,sizeof(hdr),1,f)!=1||fwrite(rp_initial,sizeof(rp_initial),1,f)!=1||fwrite(rp_capture,sizeof(*rp_capture),rp_count,f)!=rp_count)RP_FAIL();
    fclose(f);printf("REPLAY_CAPTURE events=%u cursor=%u sizeof_event=%zu\n",rp_count,rp_cursor,sizeof(struct rp_event));
}
struct rp_plan {uint64_t raw0,raw1,tag;dbchecker_mtdt_u *entry;};
/* Four kernels from one template. Policy still comes from the runtime caller. */
#define RP_ALLOC(NAME,PLANNED,FIELDS) \
static __attribute__((noinline)) void NAME(const struct rp_event *e,const struct rp_plan *p,dma_addr_t *out) { \
    unsigned count=e->n;struct bc_private_batch b=bc_begin();uint64_t policy=next_policy(e->dir,e->dev,e->nc); \
    for(unsigned i=0;i<count;i++){ \
        unsigned idx; \
        if(PLANNED)idx=e->tag[i]>>48; \
        else {idx=b.cursor;unsigned start=idx; \
            while(!idx||(b.table[idx].raw1&RP_V)){idx=idx>=b.last?b.first:idx+1;if(idx==start)RP_FAIL();} \
        } \
        uint64_t raw0,raw1,tag,addr=e->req[i].addr; \
        if(FIELDS){raw0=e->req[i].addr;raw1=e->req[i].size;} \
        else {uint64_t end=addr+e->req[i].size; \
            raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48); \
            raw1=((end>>16)&UINT32_MAX)|policy|((uint64_t)(idx&15)<<60); \
        } \
        tag=(addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48); \
        b.table[idx].raw0=raw0;rte_wmb();b.table[idx].raw1=raw1;out[i]=tag; \
        b.cursor=idx>=b.last?b.first:idx+1; \
    }dbte_alloc_id=b.cursor; \
}
RP_ALLOC(rp_alloc_A,0,0)
RP_ALLOC(rp_alloc_B,1,0)
RP_ALLOC(rp_alloc_C,0,1)
RP_ALLOC(rp_alloc_D,1,1)
static __attribute__((noinline)) void rp_free_pointer(const struct rp_event *e,const struct rp_plan *p) {
    unsigned count=e->n;
    for(unsigned i=0;i<count;i++){
        dbchecker_mtdt_u *entry=p[i].entry;uint64_t word=entry->raw1;
        entry->raw1=word&~RP_V;rte_wmb();
        if(!(word&(UINT64_C(1)<<40)))dbchecker_command(UINT32_C(0x80000000)|(unsigned)(e->tag[i]>>48));
    }
}
static __attribute__((noinline)) void rp_original_alloc(const struct rp_event *e,const struct rp_plan *p,dma_addr_t *out) {
    (void)p;dbchecker_alloc_mtdt_uniform_cached(e->req,out,e->n,e->dir,e->dev,e->nc);
}
static __attribute__((noinline)) void rp_original_free(const struct rp_event *e,const struct rp_plan *p) {
    (void)p;dbchecker_free_mtdt_bulk(e->tag,e->n);
}
static __attribute__((noinline)) void rp_control_alloc(const struct rp_event *e,const struct rp_plan *p,dma_addr_t *out) {
    (void)e;(void)p;asm volatile("" : : "r"(out) : "memory");
}
static __attribute__((noinline)) void rp_control_free(const struct rp_event *e,const struct rp_plan *p) {
    asm volatile("" : : "r"(e),"r"(p) : "memory");
}
typedef void (*rp_alloc_fn)(const struct rp_event*,const struct rp_plan*,dma_addr_t*);
typedef void (*rp_free_fn)(const struct rp_event*,const struct rp_plan*);
static __attribute__((noinline)) void rp_loop(const struct rp_event *e,const struct rp_plan *p,unsigned n,unsigned loops,rp_alloc_fn alloc,rp_free_fn release) {
    dma_addr_t out[32];
    for(unsigned k=0;k<loops;k++)for(unsigned j=0;j<n;j++) {
        if(e[j].kind==1)alloc(&e[j],&p[j*32],out);else release(&e[j],&p[j*32]);
    }
}
static uint64_t rp_ns(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*UINT64_C(1000000000)+t.tv_nsec;}
static const char *rp_names[2][7]={{"cycles","instructions","load_stall","store_stall","icache_stall","agu_stall","l2d_refill"},{"cycles","instructions","l1i_refill","l1d_refill","l2d_refill","loads","stores"}};
static const unsigned rp_codes[2][7]={{0,0,0xe7,0xe8,0xe1,0xe5,0x17},{0,0,1,3,0x17,6,7}};
static void rp_measure(const char *name,const struct rp_event *e,const struct rp_plan *p,unsigned n,unsigned loops,unsigned group,unsigned repeat,unsigned packets,rp_alloc_fn alloc,rp_free_fn release) {
    int fd[7];unsigned type=0;FILE*f=fopen("/sys/bus/event_source/devices/armv8_cortex_a53/type","r");if(!f)f=fopen("/sys/bus/event_source/devices/armv8_pmuv3/type","r");if(!f||fscanf(f,"%u",&type)!=1)RP_FAIL();fclose(f);
    for(unsigned i=0;i<7;i++){
        struct perf_event_attr a={0};a.size=sizeof(a);a.type=i<2?PERF_TYPE_HARDWARE:type;
        a.config=i==0?PERF_COUNT_HW_CPU_CYCLES:i==1?PERF_COUNT_HW_INSTRUCTIONS:rp_codes[group][i];
        a.disabled=i==0;a.pinned=i==0;a.exclude_kernel=1;a.exclude_hv=1;
        a.read_format=PERF_FORMAT_GROUP|PERF_FORMAT_TOTAL_TIME_ENABLED|PERF_FORMAT_TOTAL_TIME_RUNNING;
        fd[i]=syscall(__NR_perf_event_open,&a,0,-1,i?fd[0]:-1,0);if(fd[i]<0){perror("replay PMU");RP_FAIL();}
    }
    if(ioctl(fd[0],PERF_EVENT_IOC_RESET,PERF_IOC_FLAG_GROUP))RP_FAIL();
    uint64_t begin=rp_ns();if(ioctl(fd[0],PERF_EVENT_IOC_ENABLE,PERF_IOC_FLAG_GROUP))RP_FAIL();
    rp_loop(e,p,n,loops,alloc,release);
    if(ioctl(fd[0],PERF_EVENT_IOC_DISABLE,PERF_IOC_FLAG_GROUP))RP_FAIL();uint64_t end=rp_ns();
    struct {uint64_t nr,enabled,running,v[7];}v;
    ssize_t bytes=read(fd[0],&v,sizeof(v));if(bytes!=sizeof(v)||v.nr!=7||!v.running||v.running!=v.enabled){fprintf(stderr,"PMU_READ bytes=%zd nr=%lu enabled=%lu running=%lu\n",bytes,v.nr,v.enabled,v.running);RP_FAIL();}
    printf("REPLAY_PMU {\"mode\":\"%s\",\"group\":\"%s\",\"repeat\":%u,\"loops\":%u,\"events\":%u,\"packets\":%"PRIu64",\"cpu\":%d,\"elapsed_ns\":%"PRIu64",\"enabled_ns\":%"PRIu64",\"running_ns\":%"PRIu64,name,group?"cache":"stalls",repeat,loops,n,(uint64_t)packets*loops,sched_getcpu(),end-begin,v.enabled,v.running);
    for(unsigned i=0;i<7;i++){printf(",\"%s\":%"PRIu64,rp_names[group][i],v.v[i]);close(fd[i]);}puts("}");fflush(stdout);
}
/* Both field modes use the SAME 16-byte input slot at the SAME virtual address. */
static void rp_prepare_inputs(struct rp_event *dst,const struct rp_event *src,const struct rp_plan *p,unsigned n,bool fields) {
    memcpy(dst,src,n*sizeof(*dst));
    if(fields)for(unsigned j=0;j<n;j++)if(dst[j].kind==1)for(unsigned i=0;i<dst[j].n;i++){
        dst[j].req[i].addr=p[j*32+i].raw0;dst[j].req[i].size=p[j*32+i].raw1;
    }
}
void dbchecker_replay_run(const char *path) {
    FILE *f=fopen(path,"rb");uint64_t h[8];if(!f||fread(h,sizeof(h),1,f)!=1||h[0]!=RP_MAGIC)RP_FAIL();
    unsigned n=h[1];if(!n||n>1024)RP_FAIL();
    dbchecker_mtdt_u *saved_table=dbte_table;unsigned saved_cursor=dbte_alloc_id,saved_first=study_compact_first,saved_last=study_compact_last;
    dbchecker_mtdt_u *initial=calloc(65536,sizeof(*initial)),*work=calloc(65536,sizeof(*work)),*reference=calloc(65536,sizeof(*reference));
    struct rp_event *events=calloc(n,sizeof(*events)),*original_events=calloc(n,sizeof(*events));struct rp_plan *plans=calloc(n*32,sizeof(*plans));
    if(!initial||!work||!reference||!events||!original_events||!plans)RP_FAIL();
    if(fread(initial,65536*sizeof(*initial),1,f)!=1||fread(events,sizeof(*events),n,f)!=n)RP_FAIL();fclose(f);memcpy(original_events,events,n*sizeof(*events));
    dbte_table=work;study_compact_first=h[3];study_compact_last=h[4];if(next_bitmap_active||dbchecker_en_get())RP_FAIL();
    unsigned packets=0,frees=0;uint64_t scans=0,maxscan=0;
    memcpy(work,initial,65536*sizeof(*work));dbte_alloc_id=h[2];
    for(unsigned j=0;j<n;j++) {
        struct rp_event *e=&events[j];if(!e->n||e->n>32)RP_FAIL();
        for(unsigned i=0;i<e->n;i++) {
            unsigned idx=e->tag[i]>>48;if(!idx||idx>65535)RP_FAIL();
            struct rp_plan *p=&plans[j*32+i];p->tag=e->tag[i];p->entry=&work[idx];
            if(e->kind==1){
                if(!e->nc||work[idx].raw1&RP_V)RP_FAIL();
                unsigned cur=dbte_alloc_id,tries=1;
                while(!cur||(work[cur].raw1&RP_V)){cur=cur>=h[4]?h[3]:cur+1;tries++;if(tries>65536)RP_FAIL();}
                if(cur!=idx)RP_FAIL();scans+=tries;if(tries>maxscan)maxscan=tries;
                uint64_t addr=e->req[i].addr,end=addr+e->req[i].size;
                p->raw0=(addr&UINT64_C(0xffffffffffff))|(end<<48);
                p->raw1=((end>>16)&UINT32_MAX)|next_policy(e->dir,e->dev,e->nc)|((uint64_t)(idx&15)<<60);
                if(((addr&UINT64_C(0xffffffffffff))|((uint64_t)idx<<48))!=p->tag)RP_FAIL();
                work[idx].raw0=p->raw0;work[idx].raw1=p->raw1;dbte_alloc_id=idx>=h[4]?h[3]:idx+1;packets++;
            }else{if(!(work[idx].raw1&RP_V)||!(work[idx].raw1&(UINT64_C(1)<<40)))RP_FAIL();work[idx].raw1&=~RP_V;frees++;}
        }
        if(dbte_alloc_id!=e->cursor_after)RP_FAIL();
    }
    if(packets!=frees||dbte_alloc_id!=h[2])RP_FAIL();
    for(unsigned i=0;i<65536;i++)if((work[i].raw1^initial[i].raw1)&RP_V)RP_FAIL();
    printf("REPLAY_TRACE events=%u alloc=%u free=%u cursor=%u scan_total=%"PRIu64" scan_max=%"PRIu64" input_bytes=%zu plan_bytes=%zu active_table_bytes=%u\n",n,packets,frees,dbte_alloc_id,scans,maxscan,n*sizeof(*events),n*32*sizeof(*plans),(unsigned)(h[4]-h[3]+1)*16);
    const char *names[]={"original","A","B","C","D","free_pointer","control"};
    rp_alloc_fn af[]={rp_original_alloc,rp_alloc_A,rp_alloc_B,rp_alloc_C,rp_alloc_D,rp_alloc_A,rp_control_alloc};
    rp_free_fn ff[]={rp_original_free,rp_original_free,rp_original_free,rp_original_free,rp_original_free,rp_free_pointer,rp_control_free};
    /* Per-operation equality, availability and tag validation, outside PMU. */
    uint64_t checks=0;
    for(unsigned m=0;m<6;m++) {
        rp_prepare_inputs(events,original_events,plans,n,m==3||m==4);
        memcpy(work,initial,65536*sizeof(*work));memcpy(reference,initial,65536*sizeof(*work));dbte_alloc_id=h[2];
        for(unsigned pass=0;pass<2;pass++)for(unsigned j=0;j<n;j++) {
            struct rp_event *e=&events[j];dma_addr_t out[32];
            for(unsigned i=0;i<e->n;i++){unsigned idx=e->tag[i]>>48;struct rp_plan*p=&plans[j*32+i];
                if(e->kind==1){if(reference[idx].raw1&RP_V)RP_FAIL();reference[idx].raw0=p->raw0;reference[idx].raw1=p->raw1;}
                else {if(!(reference[idx].raw1&RP_V))RP_FAIL();reference[idx].raw1&=~RP_V;}
            }
            if(e->kind==1){af[m](e,&plans[j*32],out);if(memcmp(out,e->tag,e->n*sizeof(*out)))RP_FAIL();}
            else ff[m](e,&plans[j*32]);
            if(dbte_alloc_id!=e->cursor_after||memcmp(work,reference,65536*sizeof(*work)))RP_FAIL();checks++;
        }
    }
    printf("REPLAY_EQUIVALENCE checks=%"PRIu64" modes=6 two_pass=1 full_table=1 tags=1 cursor=1 unique_lifecycle=1\n",checks);fflush(stdout);
    if(!getenv("BC_REPLAY_VALIDATE_ONLY")) {
        unsigned loops=getenv("BC_REPLAY_LOOPS")?strtoul(getenv("BC_REPLAY_LOOPS"),0,0):8192;
        for(unsigned rep=1;rep<=2;rep++)for(unsigned pos=0;pos<7;pos++){
            unsigned m=rep==1?pos:6-pos;
            rp_prepare_inputs(events,original_events,plans,n,m==3||m==4);
            for(unsigned group=0;group<2;group++){
                memcpy(work,initial,65536*sizeof(*work));dbte_alloc_id=h[2];
                /* Common read warmup of inputs/plans; no diagnostic counters in kernels. */
                volatile uint64_t sink=0;const unsigned char *q=(const unsigned char*)plans;
                for(size_t z=0;z<n*32*sizeof(*plans);z+=64)sink+=q[z];(void)sink;
                rp_loop(events,plans,n,64,af[m],ff[m]);
                rp_measure(names[m],events,plans,n,loops,group,rep,packets,af[m],ff[m]);
                if(m<6&&(dbte_alloc_id!=h[2]||memcmp(work,reference,65536*sizeof(*work))))RP_FAIL();
            }
        }
    }
    dbte_table=saved_table;dbte_alloc_id=saved_cursor;study_compact_first=saved_first;study_compact_last=saved_last;
    free(initial);free(work);free(reference);free(events);free(original_events);free(plans);
}
