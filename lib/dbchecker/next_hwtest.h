#include "../cdma/rte_cdma.h"
#include "../cdma/cdma_hw.h"
static uint32_t next_cdma_copy(struct cdma_dev *d,dma_addr_t src,dma_addr_t dst)
{
#define CW(o,v) rte_write32(v,(volatile void*)((uintptr_t)d->regs+(o)))
#define CR(o) rte_read32((volatile void*)((uintptr_t)d->regs+(o)))
    CW(XAXICDMA_SR_OFFSET,XAXICDMA_XR_IRQ_ALL_MASK);
    CW(XAXICDMA_SRCADDR_OFFSET,(uint32_t)src);CW(XAXICDMA_SRCADDR_MSB_OFFSET,src>>32);
    CW(XAXICDMA_DSTADDR_OFFSET,(uint32_t)dst);CW(XAXICDMA_DSTADDR_MSB_OFFSET,dst>>32);
    rte_io_wmb();CW(XAXICDMA_BTT_OFFSET,64);
    uint64_t end=rte_get_timer_cycles()+rte_get_timer_hz();uint32_t sr;
    do {sr=CR(XAXICDMA_SR_OFFSET);if(sr&(XAXICDMA_SR_IDLE_MASK|XAXICDMA_SR_ERR_ALL_MASK))break;}while(rte_get_timer_cycles()<end);
    if(!(sr&(XAXICDMA_SR_IDLE_MASK|XAXICDMA_SR_ERR_ALL_MASK)))rte_panic("CDMA timeout\n");
    rte_io_rmb();return sr;
#undef CW
#undef CR
}
static void next_hw_free(unsigned mode,dma_addr_t *a,unsigned n)
{
    if(mode==2||mode==4||mode==6)dbchecker_free_mtdt_grouped_cached(a,n);else dbchecker_free_mtdt_bulk(a,n);
    if(dbchecker_wait_command())rte_panic("HW command completion\n");
}
void dbchecker_next_hwtest(void)
{
    struct cdma_dev d=CDMA_DEV_INITIALIZER;struct cdma_params params;cdma_default_params(&params);
    if(cdma_open(&d,&params)||cdma_reset(&d))rte_panic("CDMA unavailable\n");
    void *src=rte_zmalloc(NULL,4096,4096),*dst=rte_zmalloc(NULL,4096,4096);
    if(!src||!dst)rte_panic("HW buffers\n");
    uint64_t sa=rte_mem_virt2iova(src),da=rte_mem_virt2iova(dst);
    unsigned failures=0,cases=0;uint16_t saved_cursor=dbte_alloc_id;
    void (*allocate)(const struct dbchecker_buffer_request*,dma_addr_t*,unsigned,enum dma_data_direction,uint16_t,bool);
    for(unsigned mode=5;mode<7;mode++) {
        allocate=dbchecker_alloc_mtdt_uniform_cached;
        if(mode==1||mode==3||mode==4)dbchecker_next_bitmap_start();
        for(unsigned nc=0;nc<2;nc++)for(unsigned round=0;round<16;round++) {
            dma_addr_t tags[2];struct dbchecker_buffer_request req={sa,64};
            allocate(&req,&tags[0],1,DMA_TO_DEVICE,1,nc);
            req=(struct dbchecker_buffer_request){da,64};allocate(&req,&tags[1],1,DMA_FROM_DEVICE,1,nc);
            if(tags[0]==(dma_addr_t)-1||tags[1]==(dma_addr_t)-1)rte_panic("HW alloc\n");
            unsigned idx=tags[0]>>48;memset(src,round+1,64);memset(dst,0,64);
            dbchecker_en_set(3);if(dbchecker_clear_errors_sync())rte_panic("HW clear\n");
            uint32_t sr=next_cdma_copy(&d,tags[0],tags[1]);
            unsigned ok=!(sr&XAXICDMA_SR_ERR_ALL_MASK)&&!dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET)&&!memcmp(src,dst,64);
            failures+=!ok;cases++;
            next_hw_free(mode,tags,1);
            if(dbchecker_clear_errors_sync())rte_panic("HW clear\n");
            next_cdma_copy(&d,tags[0],tags[1]);
            ok=!!dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET);failures+=!ok;cases++;
            if(cdma_reset(&d))rte_panic("HW reset\n");
            for(unsigned condition=0;condition<3;condition++) {
                if(next_bitmap_active)next_cursor=idx;else dbte_alloc_id=idx;
                req=(struct dbchecker_buffer_request){sa,condition==0?32:64};
                allocate(&req,&tags[0],1,condition==1?DMA_FROM_DEVICE:DMA_TO_DEVICE,1,nc);
                if((tags[0]>>48)!=idx)rte_panic("HW index not reused\n");
                if(dbchecker_clear_errors_sync())rte_panic("HW clear\n");
                memset(dst,0,64);sr=next_cdma_copy(&d,tags[0],tags[1]);
                unsigned errors=dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET);
                ok=condition<2?!!errors:(!errors&&!(sr&XAXICDMA_SR_ERR_ALL_MASK)&&!memcmp(src,dst,64));
                failures+=!ok;cases++;
                printf("HW_CASE mode=%u nc=%u round=%u condition=%u ok=%u errors=%u sr=%x\n",mode,nc,round,condition,ok,errors,sr);
                if(cdma_reset(&d))rte_panic("HW reset\n");
                next_hw_free(mode,tags,1);
            }
            next_hw_free(mode,&tags[1],1);
            dbchecker_en_set(0);if(dbchecker_clear_errors_sync())rte_panic("HW clear\n");
        }
        for(unsigned nc=0;nc<2;nc++) {
            struct dbchecker_buffer_request req[32];dma_addr_t out[32];
            for(unsigned i=0;i<32;i++)req[i]=(struct dbchecker_buffer_request){i%2?da:sa,64};
            allocate(req,out,32,DMA_BIDIRECTIONAL,1,nc);
            dbchecker_en_set(3);dbchecker_clear_errors_sync();
            for(unsigned i=0;i<32;i+=2){memset(dst,0,64);uint32_t sr=next_cdma_copy(&d,out[i],out[i+1]);unsigned ok=!(sr&XAXICDMA_SR_ERR_ALL_MASK)&&!dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET)&&!memcmp(src,dst,64);failures+=!ok;cases++;}
            next_hw_free(mode,out,32);
            for(unsigned i=0;i<32;i+=2){dbchecker_clear_errors_sync();next_cdma_copy(&d,out[i],out[i+1]);unsigned ok=!!dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET);failures+=!ok;cases++;cdma_reset(&d);}
            dbchecker_en_set(0);dbchecker_clear_errors_sync();
        }
        next_bitmap_active=0;
    }
    dbte_alloc_id=saved_cursor;dbchecker_en_set(0);dbchecker_clear_all_sync();dbchecker_clear_errors_sync();
    cdma_reset(&d);cdma_close(&d);rte_free(src);rte_free(dst);
    printf("NEXT_HWTEST cases=%u failures=%u publication=1 stale_after_free=1 same_index_reuse=1 bounds=1 permission=1 C_NC=1\n",cases,failures);
    if(failures)rte_panic("hardware functional failures\n");
}
