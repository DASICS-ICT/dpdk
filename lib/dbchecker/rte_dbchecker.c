/*
 * User-space DBChecker for DPDK: MMIO via vfio-platform (rte_platform_vfio_helper).
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>

#include <eal_export.h>
#include <rte_io.h>
#include <rte_cycles.h>
#include <rte_malloc.h>
#include <rte_memory.h>
#include <rte_platform_vfio_helper.h>

#include "rte_dbchecker.h"

static uint16_t dbte_alloc_id;
static unsigned one_diag_enabled;
static uint16_t one_diag_mask;
static unsigned study_compact_first, study_compact_last;
static uint8_t dbchecker_enable;
static uint8_t dbchecker_metadata_bypass;
static bool dbchecker_pinned_supported;
static struct rte_platform_vfio_device dbchecker_vfio = RTE_PLATFORM_VFIO_DEVICE_INITIALIZER;
static dbchecker_mtdt_u *dbte_table;

static int next_bitmap_active;
static unsigned fake_command_count;
static uint64_t next_allocation_failures;
static int next_mock_commands;
static dma_addr_t next_bitmap_alloc(dma_addr_t,size_t,enum dma_data_direction,uint16_t,bool,int);
static void next_bitmap_free(dma_addr_t);
#define DBCHECKER_POLL_INTERVAL_US 10U
#define DBCHECKER_QUIESCE_TIMEOUT_US 1000000U

static inline uint32_t
dbchecker_reg_read32(uint32_t off)
{
	if (unlikely(dbchecker_vfio.regs == NULL))
		return 0;
	return rte_read32((volatile void *)((uintptr_t)dbchecker_vfio.regs + off));
}

static inline void
dbchecker_reg_write32(uint32_t off, uint32_t v)
{
	if (unlikely(dbchecker_vfio.regs == NULL))
		return;
	rte_write32(v, (volatile void *)((uintptr_t)dbchecker_vfio.regs + off));
}

static int
dbchecker_wait_mask_clear(uint32_t off, uint32_t mask, const char *what)
{
	uint32_t waited;
	uint32_t value = 0;

	for (waited = 0; waited < DBCHECKER_QUIESCE_TIMEOUT_US;
			waited += DBCHECKER_POLL_INTERVAL_US) {
		value = dbchecker_reg_read32(off);
		if ((value & mask) == 0)
			return 0;
		rte_delay_us_sleep(DBCHECKER_POLL_INTERVAL_US);
	}

	fprintf(stderr, "DBCHECKER: timeout waiting for %s (reg 0x%x = 0x%08x)\n",
		what, off, value);
	return -ETIMEDOUT;
}

static int
dbchecker_wait_command(void)
{
	return dbchecker_wait_mask_clear(DBCHECKER_CMD_OFFSET, 1U << 31,
		"command completion");
}

static int
dbchecker_wait_datapath_idle(void)
{
	return dbchecker_wait_mask_clear(DBCHECKER_STATUS_OFFSET,
		DBCHECKER_STATUS_BUSY_MASK, "datapath idle");
}

static int
dbchecker_command_sync(uint32_t cmd)
{
	int ret;

	ret = dbchecker_wait_command();
	if (ret)
		return ret;
	dbchecker_reg_write32(DBCHECKER_CMD_OFFSET, cmd);
	/* The read also orders the posted MMIO write before polling completion. */
	(void)dbchecker_reg_read32(DBCHECKER_CMD_OFFSET);
	return dbchecker_wait_command();
}

static int
dbchecker_clear_all_sync(void)
{
	dbchecker_cmd_u cmd = {
		.imm = 1U << 16,
		.op = DBCHECKER_OP_FREE,
		.v = 1
	};

	return dbchecker_command_sync(cmd.raw);
}

static int
dbchecker_clear_errors_sync(void)
{
	dbchecker_cmd_u cmd = {
		.op = DBCHECKER_OP_CLEAR,
		.v = 1
	};

	return dbchecker_command_sync(cmd.raw);
}

static int
dbchecker_quiesce(void)
{
	int ret;

	dbchecker_reg_write32(DBCHECKER_EN_OFFSET, DBCHECKER_DISABLE_MASK);
	if (dbchecker_reg_read32(DBCHECKER_EN_OFFSET) != DBCHECKER_DISABLE_MASK) {
		fprintf(stderr, "DBCHECKER: failed to disable checker\n");
		return -EIO;
	}

	ret = dbchecker_wait_command();
	if (ret)
		return ret;
	return dbchecker_wait_datapath_idle();
}

static int
dbchecker_program_base(uint64_t base)
{
	uint32_t lo = (uint32_t)base;
	uint32_t hi = (uint32_t)(base >> 32);
	uint32_t waited;

	/* Base writes receive SLVERR until the complete hardware pipeline is idle.
	 * MMIO stores cannot report that response here, so verify both readbacks and
	 * retry for the output-register tail that is not represented in STATUS.
	 */
	for (waited = 0; waited < DBCHECKER_QUIESCE_TIMEOUT_US;
			waited += DBCHECKER_POLL_INTERVAL_US) {
		dbchecker_reg_write32(DBCHECKER_DBTE_MB_LO_OFFSET, lo);
		dbchecker_reg_write32(DBCHECKER_DBTE_MB_HI_OFFSET, hi);
		if (dbchecker_reg_read32(DBCHECKER_DBTE_MB_LO_OFFSET) == lo &&
				dbchecker_reg_read32(DBCHECKER_DBTE_MB_HI_OFFSET) == hi)
			return 0;
		rte_delay_us_sleep(DBCHECKER_POLL_INTERVAL_US);
	}

	fprintf(stderr, "DBCHECKER: failed to program DBTE base 0x%llx\n",
		(unsigned long long)base);
	return -EIO;
}

static inline uint16_t
dbte_next_id(uint16_t id)
{
	/* Sequential IDs distribute consecutive packet metadata across all direct-
	 * mapped cache sets. Ordinary buffers never enter the pinned index range.
	 */
	if (study_compact_first) return id >= study_compact_last ? study_compact_first : id+1;
	return id >= DBCHECKER_NORMAL_LAST ? 1 : (uint16_t)(id + 1);
}

int
dbchecker_command(uint32_t cmd)
{
	dbchecker_reg_write32(DBCHECKER_CMD_OFFSET, cmd);
	return 0;
}

RTE_EXPORT_SYMBOL(dbchecker_en_set)
void
dbchecker_en_set(uint32_t dev_mask)
{
	dbchecker_reg_write32(DBCHECKER_EN_OFFSET, dev_mask);
}

RTE_EXPORT_SYMBOL(dbchecker_en_get)
uint32_t
dbchecker_en_get(void)
{
	return dbchecker_reg_read32(DBCHECKER_EN_OFFSET);
}

RTE_EXPORT_SYMBOL(dbchecker_metadata_bypass_set)
void
dbchecker_metadata_bypass_set(bool bypass)
{
	dbchecker_metadata_bypass = bypass ? 1 : 0;
}


dma_addr_t
study_original_alloc(dma_addr_t addr, size_t size, enum dma_data_direction dir, uint16_t dev_id, bool no_cache)
{
	if (unlikely(dbchecker_metadata_bypass))
		return addr & 0xFFFFFFFFFFFFULL;
	if (!dbchecker_enable) {
		if (dbchecker_init() < 0)
			return (dma_addr_t)-1;
	}
    if (one_diag_enabled) {
        uint16_t logical=dbte_alloc_id;
        uint16_t slot=((logical-1U)&one_diag_mask)+1U;
        volatile dbchecker_mtdt_u *entry=&dbte_table[slot];
        (void)entry->raw1;
        dbchecker_mtdt_u wide={.raw0=0,.raw1=0};
        wide.lo_bnd=0;wide.up_bnd_lo=UINT16_MAX;wide.up_bnd_hi=UINT32_MAX;
        wide.wr=DBCHECKER_RWMODE_RW;wide.dev_id=0;wide.no_cache=1;
        wide.index_off=slot&15;wide.v=1;
        entry->raw0=wide.raw0;
        __asm__ volatile(".global sp_one_alloc_fence\nsp_one_alloc_fence: dmb oshst" ::: "memory");
        entry->raw1=wide.raw1;
        dbte_alloc_id=dbte_next_id(logical);
        return (addr&UINT64_C(0xffffffffffff))|((uint64_t)slot<<48);
    }
    if(next_bitmap_active) return next_bitmap_alloc(addr,size,dir,dev_id,no_cache,0);

	dbchecker_mtdt_u mtdt = { .raw0 = 0, .raw1 = 0 };
	if (likely(dir <= DMA_TO_DEVICE))
		mtdt.wr = dma_to_db_map[dir];
	else
		mtdt.wr = DBCHECKER_RWMODE_INVALID;

	dma_addr_t alloc_addr = (dma_addr_t)-1;

	mtdt.lo_bnd = addr & 0xFFFFFFFFFFFFULL;
	mtdt.up_bnd_lo = (uint16_t)((addr + size) & 0xFFFFULL);
	mtdt.up_bnd_hi = (uint32_t)(((addr + size) >> 16) & 0xFFFFFFFFUL);
	mtdt.dev_id = dev_id & 0x1F;
	mtdt.no_cache = no_cache ? 1 : 0;

	uint16_t start = dbte_alloc_id;
	uint16_t idx = start;
	bool found = false;
	const uint64_t v_mask = (1ULL << 39);

	do {
		if (idx != 0 && (dbte_table[idx].raw1 & v_mask) == 0) {
			found = true;
			break;
		}
		idx = dbte_next_id(idx);
	} while (idx != start);

	if (unlikely(!found)) {
		printf("DBCHECKER: alloc failed, table full (start idx %u)\n", start);
		return alloc_addr;
	}

	mtdt.index_off = (idx & 0xFUL);
	mtdt.v = 1;

	alloc_addr = (addr & 0xFFFFFFFFFFFFULL) | ((uint64_t)idx << 48);

	dbte_table[idx].raw0 = mtdt.raw0;
	rte_wmb();
	dbte_table[idx].raw1 = mtdt.raw1;
	dbte_alloc_id = dbte_next_id(idx);
	// printf("DBCHECKER: alloc mtdt idx %u for addr 0x%lx size 0x%zx (use iova 0x%lx)\n",
	// 	idx, (unsigned long long)addr, size, (unsigned long long)alloc_addr);
	return alloc_addr;
}

RTE_EXPORT_SYMBOL(dbchecker_alloc_mtdt_pinned)
dma_addr_t
dbchecker_alloc_mtdt_pinned(dma_addr_t addr, size_t size,
	enum dma_data_direction dir, uint16_t dev_id)
{
	if (!dbchecker_enable && dbchecker_init() < 0)
		return (dma_addr_t)-1;
	if (!dbchecker_pinned_supported) {
		fprintf(stderr, "DBCHECKER: pinned metadata requires BC12\n");
		return (dma_addr_t)-1;
	}

    if(next_bitmap_active) return next_bitmap_alloc(addr,size,dir,dev_id,false,1);

	for (uint32_t idx = DBCHECKER_PINNED_FIRST;
			idx < MAX_DBTE_TABLE_SIZE; idx++) {
		if (dbte_table[idx].raw1 & (1ULL << 39))
			continue;

		dbchecker_mtdt_u mtdt = { .raw0 = 0, .raw1 = 0 };
		mtdt.lo_bnd = addr & 0xFFFFFFFFFFFFULL;
		mtdt.up_bnd_lo = (uint16_t)((addr + size) & 0xFFFFULL);
		mtdt.up_bnd_hi = (uint32_t)((addr + size) >> 16);
		mtdt.dev_id = dev_id & 0x1F;
		mtdt.wr = dir <= DMA_TO_DEVICE ? dma_to_db_map[dir] :
			DBCHECKER_RWMODE_INVALID;
		mtdt.index_off = idx & 0xF;
		mtdt.v = 1;
		/* no_cache stays zero: only an explicit FREE revokes this entry. */
		dbte_table[idx].raw0 = mtdt.raw0;
		rte_wmb();
		dbte_table[idx].raw1 = mtdt.raw1;
		return (addr & 0xFFFFFFFFFFFFULL) | ((uint64_t)idx << 48);
	}

	fprintf(stderr, "DBCHECKER: all %u pinned metadata entries are in use\n",
		DBCHECKER_PINNED_COUNT);
	return (dma_addr_t)-1;
}


dma_addr_t
study_original_free(dma_addr_t addr)
{
	if (unlikely(dbchecker_metadata_bypass))
		return addr & 0xFFFFFFFFFFFFULL;
	if (!dbchecker_enable)
		return addr;

	uint16_t index = (uint16_t)((addr >> 48) & 0xFFFFUL);
	if (index == 0 || dbte_table == NULL)
		return addr;

    if (one_diag_enabled && index < DBCHECKER_PINNED_FIRST) {
        uint16_t slot=((index-1U)&one_diag_mask)+1U;
        volatile dbchecker_mtdt_u *entry=&dbte_table[slot];
        uint64_t word=entry->raw1;
        entry->raw1=word&~(UINT64_C(1)<<39);
        __asm__ volatile(".global sp_one_free_fence\nsp_one_free_fence: dmb oshst" ::: "memory");
        return addr&UINT64_C(0xffffffffffff);
    }
    if(next_bitmap_active) {next_bitmap_free(addr);return addr&UINT64_C(0xffffffffffff);}

	dbchecker_mtdt_u mtdt = { .raw0 = 0, .raw1 = 0 };

	mtdt.raw1 = dbte_table[index].raw1;
	mtdt.v = 0;

	dbte_table[index].raw1 = mtdt.raw1;
	rte_wmb();
	if (!mtdt.no_cache) {
		dbchecker_cmd_u free_cmd = {
			.imm = index,
			.op  = DBCHECKER_OP_FREE,
			.v   = 1
		};
		dbchecker_command(free_cmd.raw);
	}

	return addr & 0xFFFFFFFFFFFFULL;
}

void
dbchecker_free_all_mtdt(void)
{
	dbchecker_cmd_u free_cmd = {
		.imm = 1 << 16,
		.op  = DBCHECKER_OP_FREE,
		.v   = 1
	};
	dbchecker_command(free_cmd.raw);
}

RTE_EXPORT_SYMBOL(dbchecker_err_handler)
int
dbchecker_err_handler(void)
{
	if (dbchecker_vfio.regs == NULL || !dbchecker_enable)
		return 0;

	uint32_t cnt = dbchecker_reg_read32(DBCHECKER_ERR_CNT_OFFSET);
	uint32_t info = dbchecker_reg_read32(DBCHECKER_ERR_INFO_OFFSET);
	uint32_t addr_lo = dbchecker_reg_read32(DBCHECKER_ERR_ADDR_LO_OFFSET);
	uint32_t addr_hi = dbchecker_reg_read32(DBCHECKER_ERR_ADDR_HI_OFFSET);
	uint64_t addr = ((uint64_t)addr_hi << 32) | addr_lo;
	uint16_t index = (uint16_t)((addr >> 48) & 0xFFFFUL);

	if (cnt & ~0xF) {
		fprintf(stderr, "DBCHECKER: error detected!\n");
		fprintf(stderr, "DBCHECKER: error count: 0x%llx, info: 0x%llx, addr: 0x%llx\n",
			(unsigned long long)cnt, (unsigned long long)info, (unsigned long long)addr);
		/* index is 16-bit and the table contains the full 16-bit space. */
		if (dbte_table != NULL)
			fprintf(stderr, "DBCHECKER: error mtdt raw0 : 0x%llx, raw1: 0x%llx\n",
				(unsigned long long)dbte_table[index].raw0,
				(unsigned long long)dbte_table[index].raw1);
		fprintf(stderr, "DBCHECKER: error type: %s\n",
			((cnt >> 4)  & 0x7F) ? "cross boundary violation" :
			((cnt >> 11) & 0x7F) ? "write-read violation" :
			((cnt >> 18) & 0x7F) ? "invalid metadata" :
			((cnt >> 25) & 0x7F) ? "device mismatch" : "unknown");
		dbchecker_cmd_u err_cmd = {
			.op  = DBCHECKER_OP_CLEAR,
			.v   = 1
		};
		dbchecker_command(err_cmd.raw);
		return -1;
	}
	return 0;
}

static void
dbchecker_resolve_params(const struct dbchecker_params *params, struct dbchecker_params *cfg)
{
	dbchecker_default_params(cfg);
	if (params == NULL)
		return;
	if (params->bus_devices_path != NULL)
		cfg->bus_devices_path = params->bus_devices_path;
	if (params->device_name != NULL)
		cfg->device_name = params->device_name;
	if (params->region_index != 0)
		cfg->region_index = params->region_index;
	cfg->debug_log = params->debug_log;
}

RTE_EXPORT_SYMBOL(dbchecker_default_params)
void
dbchecker_default_params(struct dbchecker_params *params)
{
	if (params == NULL)
		return;
	params->bus_devices_path = DBCHECKER_DEFAULT_PLATFORM_BUS_DEVICES_PATH;
	params->device_name = DBCHECKER_DEFAULT_DEVICE_NAME;
	params->region_index = DBCHECKER_DEFAULT_REGION_INDEX;
	params->debug_log = 0;
}

RTE_EXPORT_SYMBOL(dbchecker_init_with_params)
int
dbchecker_init_with_params(const struct dbchecker_params *params)
{
	struct dbchecker_params cfg;
	struct rte_platform_vfio_params vparams;
	uint32_t signature;
	int ret;

	if (dbchecker_vfio.regs != NULL)
		return -EBUSY;

	dbchecker_resolve_params(params, &cfg);

	rte_platform_vfio_default_params(&vparams);
	vparams.bus_devices_path = cfg.bus_devices_path;
	vparams.device_name = cfg.device_name;
	vparams.region_index = cfg.region_index;
	vparams.debug_log = cfg.debug_log;

	ret = rte_platform_vfio_open(&dbchecker_vfio, &vparams);
	if (ret)
		return ret;

	signature = dbchecker_reg_read32(DBCHECKER_SIGNATURE_OFFSET);
	if (signature != DBCHECKER_SIGNATURE_BC11 &&
			signature != DBCHECKER_SIGNATURE_BC12) {
		fprintf(stderr, "DBCHECKER: unsupported hardware signature 0x%08x\n",
			signature);
		ret = -ENODEV;
		goto fail_close;
	}

	/* A previous process may have died without running the PMD close path.
	 * Reclaim the checker only after disabling it and draining all stale work.
	 */
	ret = dbchecker_quiesce();
	if (ret)
		goto fail_close;
	ret = dbchecker_clear_all_sync();
	if (ret)
		goto fail_close;
	ret = dbchecker_clear_errors_sync();
	if (ret)
		goto fail_close;

	dbte_table = (dbchecker_mtdt_u *)rte_zmalloc("dbte_table",
		sizeof(dbchecker_mtdt_u) * MAX_DBTE_TABLE_SIZE,
		RTE_CACHE_LINE_SIZE);
	if (!dbte_table) {
		printf("DBChecker: alloc dbte table failed\n");
		ret = -ENOMEM;
		goto fail_close;
	}

	uint64_t dbte_table_phys = rte_mem_virt2iova((const void *)dbte_table);
	if (dbte_table_phys == RTE_BAD_IOVA) {
		fprintf(stderr, "DBCHECKER: failed to translate DBTE table IOVA\n");
		ret = -EFAULT;
		goto fail_table;
	}

	DBCHECKER_DEBUG_LOG("DBChecker: dbte_table_iova = %lx\n", dbte_table_phys);
	ret = dbchecker_program_base(dbte_table_phys);
	if (ret)
		goto fail_table;
	dbte_alloc_id = 1;
	dbchecker_pinned_supported = signature == DBCHECKER_SIGNATURE_BC12;
	dbchecker_en_set(DBCHECKER_ENABLE_MASK);
	if (dbchecker_en_get() != DBCHECKER_ENABLE_MASK) {
		fprintf(stderr, "DBCHECKER: failed to enable checker\n");
		ret = -EIO;
		goto fail_table;
	}
	dbchecker_enable = 1;
	printf("DBCHECKER (userspace): init vfio-platform device %s, signature 0x%08x\n",
		cfg.device_name, signature);
	return 0;

fail_table:
	dbchecker_en_set(DBCHECKER_DISABLE_MASK);
	rte_free(dbte_table);
	dbte_table = NULL;
fail_close:
	rte_platform_vfio_close(&dbchecker_vfio);
	return ret;
}

int
dbchecker_init(void)
{
	struct dbchecker_params params;

	dbchecker_default_params(&params);
	return dbchecker_init_with_params(&params);
}

void
dbchecker_exit(void)
{
	int ret;

	if (dbchecker_vfio.regs == NULL)
		return;

	/* The PMD calls this after stopping the device and freeing its queues. */
	dbchecker_enable = 0;
	ret = dbchecker_quiesce();
	if (ret == 0)
		ret = dbchecker_clear_all_sync();
	if (ret != 0)
		fprintf(stderr, "DBCHECKER: unsafe shutdown, hardware did not quiesce\n");

	if (dbte_table != NULL) {
		rte_free(dbte_table);
		dbte_table = NULL;
	}

	rte_platform_vfio_close(&dbchecker_vfio);
	next_bitmap_active = 0;
	dbte_alloc_id = 0;
	dbchecker_pinned_supported = false;
	dbchecker_metadata_bypass = 0;
	printf("DBCHECKER (userspace): exit\n");
}

RTE_EXPORT_SYMBOL(dbchecker_module_init_hook)
int
dbchecker_module_init_hook(void)
{
	return dbchecker_init();
}

RTE_EXPORT_SYMBOL(dbchecker_module_exit_hook)
void
dbchecker_module_exit_hook(void)
{
	dbchecker_exit();
}

dma_addr_t
dbchecker_alloc_mtdt_generic(dma_addr_t addr, size_t size,
	enum dma_data_direction dir, uint16_t dev_id, bool no_cache)
{
	if (unlikely(dbchecker_metadata_bypass))
		return addr & 0xFFFFFFFFFFFFULL;
	if (!dbchecker_enable) {
		if (dbchecker_init() < 0)
			return (dma_addr_t)-1;
	}

    if(next_bitmap_active) return next_bitmap_alloc(addr,size,dir,dev_id,no_cache,0);

	dbchecker_mtdt_u mtdt = { .raw0 = 0, .raw1 = 0 };
	if (likely(dir <= DMA_TO_DEVICE))
		mtdt.wr = dma_to_db_map[dir];
	else
		mtdt.wr = DBCHECKER_RWMODE_INVALID;

	dma_addr_t alloc_addr = (dma_addr_t)-1;

	mtdt.lo_bnd = addr & 0xFFFFFFFFFFFFULL;
	mtdt.up_bnd_lo = (uint16_t)((addr + size) & 0xFFFFULL);
	mtdt.up_bnd_hi = (uint32_t)(((addr + size) >> 16) & 0xFFFFFFFFUL);
	mtdt.dev_id = dev_id;
	mtdt.no_cache = no_cache ? 1 : 0;

	uint16_t start = dbte_alloc_id;
	uint16_t idx = start;
	bool found = false;
	const uint64_t v_mask = (1ULL << 39);

	do {
		if (idx != 0 && (dbte_table[idx].raw1 & v_mask) == 0) {
			found = true;
			break;
		}
		idx = dbte_next_id(idx);
	} while (idx != start);

	if (unlikely(!found)) {
		printf("DBCHECKER: alloc failed, table full (start idx %u)\n", start);
		return alloc_addr;
	}

	mtdt.index_off = (idx & 0xFUL);
	mtdt.v = 1;

	alloc_addr = (addr & 0xFFFFFFFFFFFFULL) | ((uint64_t)idx << 48);

	dbte_table[idx].raw0 = mtdt.raw0;
	rte_wmb();
	dbte_table[idx].raw1 = mtdt.raw1;
	dbte_alloc_id = dbte_next_id(idx);
	return alloc_addr;
}

dma_addr_t
dbchecker_free_mtdt_generic(dma_addr_t addr)
{
	if (unlikely(dbchecker_metadata_bypass))
		return addr & 0xFFFFFFFFFFFFULL;
	if (!dbchecker_enable)
		return addr;

	uint16_t index = (uint16_t)((addr >> 48) & 0xFFFFUL);

	if (index == 0 || dbte_table == NULL)
		return addr;

    if(next_bitmap_active) {next_bitmap_free(addr);return addr&UINT64_C(0xffffffffffff);}

	dbchecker_mtdt_u mtdt = { .raw0 = 0, .raw1 = 0 };

	mtdt.raw1 = dbte_table[index].raw1;
	mtdt.v = 0;

	dbte_table[index].raw1 = mtdt.raw1;
	rte_wmb();
	dbchecker_cmd_u free_cmd = {
		.imm = index,
		.op  = DBCHECKER_OP_FREE,
		.v   = 1
	};
	dbchecker_command(free_cmd.raw);

	return addr & 0xFFFFFFFFFFFFULL;
}

/* Experimental NC allocator. Each worker owns a disjoint, cache-line aligned range. */
#include <rte_lcore.h>
#include <rte_spinlock.h>

enum { STUDY_ORIGINAL, STUDY_NATIVE, STUDY_COMPACT, STUDY_FAST,
       STUDY_PRIVATE_LOCK, STUDY_GLOBAL_LOCK, STUDY_DIAG_FULL, STUDY_DIAG_ONE, STUDY_NATIVE_DIRECT };
static int study_mode;
static unsigned study_workers;
static unsigned study_pool_size = 4096;
struct study_pool {
    rte_spinlock_t lock;
    unsigned cursor;
    unsigned first;
    unsigned last;
} __attribute__((aligned(64)));
static struct study_pool study_pools[4];
static rte_spinlock_t study_global_lock = RTE_SPINLOCK_INITIALIZER;

static inline uint64_t study_word1(uint64_t end, unsigned idx,
        enum dma_data_direction dir, unsigned dev) {
    unsigned permission = dir <= DMA_TO_DEVICE ? dma_to_db_map[dir] : 0;
    return ((end >> 16) & UINT32_MAX) | ((uint64_t)(dev & 31) << 32) |
        ((uint64_t)permission << 37) | (UINT64_C(3) << 39) |
        ((uint64_t)(idx & 15) << 60);
}

void dbchecker_study_start(const char *mode, unsigned workers, unsigned pool) {
    const char *names[] = {"original", "native", "compact", "fast", "private_lock", "global_lock", "diag_full", "diag_one", "native_direct"};
    int found = 0;
    for (unsigned i=0;i<sizeof(names)/sizeof(names[0]);i++)
        if (!strcmp(mode,names[i])) { study_mode=i; found=1; }
    if (!found || workers<1 || workers>4 || pool<2048 || pool>8192 ||
            ((study_mode==STUDY_ORIGINAL || study_mode==STUDY_COMPACT) && workers!=1)) abort();
    if (study_mode==STUDY_DIAG_FULL || study_mode==STUDY_DIAG_ONE) {
        one_diag_mask=study_mode==STUDY_DIAG_ONE?0:UINT16_MAX;
        one_diag_enabled=1;study_mode=STUDY_ORIGINAL;
    } else if(study_mode==STUDY_NATIVE_DIRECT) study_mode=STUDY_NATIVE;
    study_workers=workers; study_pool_size=pool;
    for (unsigned c=0;c<workers;c++) {
        struct study_pool *p=&study_pools[c];
        p->cursor=p->first=16384+c*8192;
        p->last=p->first+pool-1;
        for (unsigned i=p->first;i<=p->last;i++)
            if (dbte_table[i].v) { fprintf(stderr,"pool overlaps startup DBTE %u\n",i); abort(); }
    }
    if (study_mode==STUDY_COMPACT) { dbte_alloc_id=study_compact_first=study_pools[0].first; study_compact_last=study_pools[0].last; }
    if (study_mode==STUDY_NATIVE) dbchecker_metadata_bypass_set(true);
    /* Check explicit packing against the production bitfield layout. */
    for (unsigned dir=0;dir<4;dir++) for(unsigned i=0;i<32;i++) {
        uint64_t end=UINT64_C(0x12345678ffff)+i;
        dbchecker_mtdt_u v={.raw0=0,.raw1=0};
        v.up_bnd_hi=end>>16; v.dev_id=i; v.wr=dir<=2?dma_to_db_map[dir]:0;
        v.v=1; v.no_cache=1; v.index_off=i&15;
        if(v.raw1!=study_word1(end,i,dir,i)) abort();
    }
    unsigned packet_nc=0,packet_c=0,pinned_c=0;
    for(unsigned i=1;i<MAX_DBTE_TABLE_SIZE;i++) if(dbte_table[i].v) {
        if(i>=DBCHECKER_PINNED_FIRST) pinned_c+=!dbte_table[i].no_cache;
        else if(dbte_table[i].no_cache) packet_nc++; else packet_c++;
    }
    printf("STUDY_CONFIG mode=%s workers=%u pool=%u packet_no_cache=1 queue_no_cache=0 startup_packet_nc=%u startup_packet_c=%u pinned_c=%u\n",
        mode,workers,pool,packet_nc,packet_c,pinned_c);
    if(packet_c) abort();
    fflush(stdout);
}

static inline rte_spinlock_t *study_lock(struct study_pool *p) {
    return study_mode==STUDY_GLOBAL_LOCK ? &study_global_lock : &p->lock;
}

dma_addr_t dbchecker_alloc_mtdt(dma_addr_t addr, size_t size,
        enum dma_data_direction dir, uint16_t dev_id, bool no_cache) {
    if(next_bitmap_active) return next_bitmap_alloc(addr,size,dir,dev_id,no_cache,0);
    if(study_mode<STUDY_FAST)
        return study_original_alloc(addr,size,dir,dev_id,no_cache);
    unsigned cpu=rte_lcore_id();
    if(cpu>=study_workers || !no_cache) abort();
    struct study_pool *p=&study_pools[cpu];
    if(study_mode>=STUDY_PRIVATE_LOCK) rte_spinlock_lock(study_lock(p));
    unsigned idx=p->cursor, start=idx;
    while(dbte_table[idx].raw1 & (UINT64_C(1)<<39)) {
        idx=idx==p->last?p->first:idx+1;
        if(idx==start) { fprintf(stderr,"study pool exhausted\n"); abort(); }
    }
    uint64_t end=addr+size;
    dbte_table[idx].raw0=(addr & UINT64_C(0xffffffffffff)) | (end<<48);
    rte_wmb();
    dbte_table[idx].raw1=study_word1(end,idx,dir,dev_id);
    p->cursor=idx==p->last?p->first:idx+1;
    if(study_mode>=STUDY_PRIVATE_LOCK) rte_spinlock_unlock(study_lock(p));
    return (addr & UINT64_C(0xffffffffffff)) | ((uint64_t)idx<<48);
}

dma_addr_t dbchecker_free_mtdt(dma_addr_t addr) {
    if(next_bitmap_active) {next_bitmap_free(addr);return addr&UINT64_C(0xffffffffffff);}
    unsigned idx=addr>>48;
    if(study_mode<STUDY_FAST || idx<16384 || idx>=49152)
        return study_original_free(addr);
    /* Also used by the control core during queue teardown: owner comes from index. */
    struct study_pool *p=&study_pools[(idx-16384)/8192];
    if(study_mode>=STUDY_PRIVATE_LOCK) rte_spinlock_lock(study_lock(p));
    dbte_table[idx].raw1 &= ~(UINT64_C(1)<<39);
    rte_wmb();
    if(study_mode>=STUDY_PRIVATE_LOCK) rte_spinlock_unlock(study_lock(p));
    return addr & UINT64_C(0xffffffffffff);
}

RTE_EXPORT_SYMBOL(dbchecker_alloc_mtdt)
RTE_EXPORT_SYMBOL(dbchecker_free_mtdt)

#include "fast_impl.h"
/* Startup-only differential tests, including mixed C/NC. A private mock MMIO
 * page captures the actual command path, so no hardware cache state is changed. */
#define BC_CHECK(x) do {if(!(x)) rte_panic("driver API selftest line %d\n",__LINE__);}while(0)
void dbchecker_fast_selftest(void)
{
    dbchecker_mtdt_u *saved_table=dbte_table;
    uint16_t saved_cursor=dbte_alloc_id;
    unsigned saved_first=study_compact_first,saved_last=study_compact_last;
    __typeof__(dbchecker_vfio.regs) saved_regs=dbchecker_vfio.regs;
    uint32_t fake_regs[1024]={0};
    dbchecker_vfio.regs=(void*)fake_regs;
    size_t bytes=65536*sizeof(dbchecker_mtdt_u);
    dbchecker_mtdt_u *a=calloc(65536,sizeof(*a)),*b=calloc(65536,sizeof(*b));
    BC_CHECK(a && b);
    study_compact_first=16384;study_compact_last=16415;
    unsigned cases=0;
    for(unsigned bulk=0;bulk<2;bulk++) {
        memset(a,0,bytes);memset(b,0,bytes);
        a[16385].v=b[16385].v=1;
        a[16415].v=b[16415].v=1;
        struct dbchecker_dma_request req[20];dma_addr_t want[20],got[20];
        dbte_table=a;dbte_alloc_id=16414;
        for(unsigned i=0;i<20;i++) {
            req[i]=(struct dbchecker_dma_request){UINT64_C(0x12345678fff0)+i*4097,
                512+i,i%4,i%32,(bool)(i%2)};
            want[i]=study_original_alloc(req[i].addr,req[i].size,req[i].dir,req[i].dev_id,req[i].no_cache);
        }
        uint16_t next=dbte_alloc_id;
        dbte_table=b;dbte_alloc_id=16414;
        if(bulk) dbchecker_alloc_mtdt_bulk(req,got,20);
        else for(unsigned i=0;i<20;i++) got[i]=dbchecker_alloc_mtdt_ready(
            req[i].addr,req[i].size,req[i].dir,req[i].dev_id,req[i].no_cache);
        BC_CHECK(!memcmp(want,got,sizeof(want)) && next==dbte_alloc_id && !memcmp(a,b,bytes));
        cases+=20;
        for(unsigned i=0;i<20;i++) {
            dbte_table=a;fake_regs[DBCHECKER_CMD_OFFSET/4]=0x1234;
            study_original_free(want[i]);
            uint32_t expected=fake_regs[DBCHECKER_CMD_OFFSET/4];
            BC_CHECK((req[i].no_cache && expected==0x1234) ||
                (!req[i].no_cache && expected==(UINT32_C(0x80000000)|(want[i]>>48))));
            dbte_table=b;fake_regs[DBCHECKER_CMD_OFFSET/4]=0x1234;
            if(bulk) dbchecker_free_mtdt_bulk(&got[i],1);
            else dbchecker_free_mtdt_ready(got[i]);
            BC_CHECK(fake_regs[DBCHECKER_CMD_OFFSET/4]==expected && !memcmp(a,b,bytes));
            cases++;
        }
        for(unsigned i=16384;i<=16415;i++) b[i].v=1;
        dbte_table=b;
        BC_CHECK(dbchecker_alloc_mtdt_ready(req[0].addr,512,DMA_TO_DEVICE,0,false)==(dma_addr_t)-1);
        dbchecker_alloc_mtdt_bulk(req,got,20);
        for(unsigned i=0;i<20;i++) BC_CHECK(got[i]==(dma_addr_t)-1);
        cases+=21;
    }
    dbte_table=saved_table;dbte_alloc_id=saved_cursor;
    study_compact_first=saved_first;study_compact_last=saved_last;
    dbchecker_vfio.regs=saved_regs;free(a);free(b);
    printf("DRIVER_SELFTEST passed=%u mixed_C_NC=1 mock_MMIO=1\n",cases);
}
#undef BC_CHECK

#include "next_impl.h"
#include "cached_impl.h"
#include "scan_batch.h"
#include "scan_test.h"
#include "next_test.h"
#include "next_hwtest.h"

#include "policy_impl.h"

#include "replay_impl.h"

#include "stream_impl.h"
#include "stream_test.h"

#include "loop_impl.h"
#include "loop_test.h"

#include "all_ok_impl.h"
#include "all_ok_test.h"

#include "current_rx_impl.h"
#include "current_rx_test.h"

#include "rx_span_impl.h"
#include "rx_span_test.h"
