/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef IXGBE_OFFLOADING_CTRL_H
#define IXGBE_OFFLOADING_CTRL_H

#include <errno.h>
#include <stdint.h>

/* Port management MMIO. The transaction functions are also used by
 * the Verilator replay so that the PMD and the RTL share the same ABI. */
struct offloading_io {
	void *ctx;
	uint32_t (*read)(void *ctx, uint32_t offset);
	void (*write)(void *ctx, uint32_t offset, uint32_t value);
	void (*barrier)(void);
	void (*delay_us)(unsigned int us);
};

struct offloading_ring {
	uint64_t base;
	uint32_t count;
	uint32_t capacity;
};

enum offloading_reg {
	OFF_CMD = 0, OFF_STATE = 4, OFF_ERROR = 8, OFF_QS = 12,
	OFF_ADDR_LO = 16, OFF_ADDR_HI = 20, OFF_DENIED = 24,
	OFF_RX = 0x100, OFF_TX = 0x120
};

enum offloading_state {
	OFF_IDLE, OFF_RUN, OFF_DRAIN, OFF_HALTED, OFF_FAULT, OFF_BUSY
};

static inline int
offloading_valid(const struct offloading_ring *q, uint32_t capacity)
{
	return (q->count == 64 || q->count == 128 || q->count == 256 || q->count == 512) &&
		!(q->base & 127) && q->base <= (UINT64_C(1) << 48) - 16 * q->count &&
		q->capacity == capacity;
}

static inline int
offloading_command(const struct offloading_io *io, uint32_t cmd, uint32_t target)
{
	unsigned int i;
	io->barrier();
	io->write(io->ctx, OFF_CMD, cmd);
	io->barrier();
	for (i = 0; i < 10000; ++i) {
		uint32_t state = io->read(io->ctx, OFF_STATE);
		if (state == target)
			return 0;
		if ((state == OFF_FAULT && cmd != 2) || state > OFF_BUSY)
			return -EIO;
		io->delay_us(10);
	}
	return -ETIMEDOUT;
}

static inline int
offloading_program(const struct offloading_io *io, uint32_t source,
		const struct offloading_ring *rx, const struct offloading_ring *tx)
{
	const struct offloading_ring *rings[2] = {rx, tx};
	unsigned int i, j;
	if ((!rx && !tx) || (rx && !offloading_valid(rx, 2048)) ||
			(tx && !offloading_valid(tx, 0)) ||
			(rx && tx && rx->base < tx->base + tx->count * 16 &&
			 tx->base < rx->base + rx->count * 16))
		return -EINVAL;
	if (io->read(io->ctx, OFF_STATE) != OFF_IDLE)
		return -EBUSY;

	for (i = 0; i < 2; ++i) {
		const struct offloading_ring *q = rings[i];
		uint32_t offset = i == 0 ? OFF_RX : OFF_TX;
		if (!q) {
			if (io->read(io->ctx, offset + 16) != 0)
				return -EINVAL;
			continue;
		}
		const uint32_t fields[] = {source, (uint32_t)q->base, (uint32_t)(q->base >> 32),
			q->count * 16, i + 1, q->capacity};
		for (j = 0; j < 6; ++j)
			io->write(io->ctx, offset + 4*j, fields[j]);
		io->barrier();
		for (j = 0; j < 6; ++j)
			if (io->read(io->ctx, offset + 4*j) != fields[j])
				return -EIO;
	}
	return offloading_command(io, 1, OFF_RUN);
}

/* Stop the adapter first. HALTED covers the checker, not upstream queues. */
static inline int
offloading_halt(const struct offloading_io *io)
{
	uint32_t state = io->read(io->ctx, OFF_STATE);
	if (state == OFF_HALTED)
		return 0;
	if (state != OFF_RUN && state != OFF_FAULT)
		return -EBUSY;
	return offloading_command(io, 2, OFF_HALTED);
}
#endif
