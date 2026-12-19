/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef IXGBE_OFFLOADING_H
#define IXGBE_OFFLOADING_H

#include <rte_platform_vfio_helper.h>
#include "ixgbe_offloading_ctrl.h"

/* One trusted primary process, one physical function and a fixed S00 prefix.
 * Neither the port ID nor an arbitrary AXI transaction ID is a device ID. */
static struct rte_platform_vfio_device checker = RTE_PLATFORM_VFIO_DEVICE_INITIALIZER;
static struct rte_eth_dev *off_owner;

static uint32_t
off_read(void *ctx, uint32_t off)
{
	struct rte_platform_vfio_device *d = ctx;
	return rte_read32((volatile uint8_t *)d->regs + off);
}

static void
off_write(void *ctx, uint32_t off, uint32_t v)
{
	struct rte_platform_vfio_device *d = ctx;
	rte_write32(v, (volatile uint8_t *)d->regs + off);
}

static void off_barrier(void) { rte_io_mb(); }
static void off_delay(unsigned int us) { rte_delay_us_block(us); }

static const struct offloading_io off_io = {
	&checker, off_read, off_write, off_barrier, off_delay
};

static int
off_configure(struct rte_eth_dev *dev)
{
	struct ixgbe_hw *hw = IXGBE_DEV_PRIVATE_TO_HW(dev->data->dev_private);
	struct rte_platform_vfio_params params;
	struct offloading_ring rx, tx;
	struct ci_rx_queue *r;
	struct ci_tx_queue *t;
	uint32_t srrctl;
	int ret;

	if (off_owner || hw->mac.type != ixgbe_mac_82599EB ||
			dev->data->nb_rx_queues > 1 || dev->data->nb_tx_queues > 1 ||
			dev->data->scattered_rx || dev->data->lro ||
			RTE_ETH_DEV_SRIOV(dev).active || dev->data->mtu != 1500)
		return -ENOTSUP;
	r = dev->data->nb_rx_queues ? dev->data->rx_queues[0] : NULL;
	t = dev->data->nb_tx_queues ? dev->data->tx_queues[0] : NULL;
	if (r) {
		srrctl = IXGBE_READ_REG(hw, IXGBE_SRRCTL(0));
		rx.base = r->rx_ring_phys_addr;
		rx.count = r->nb_rx_desc;
		rx.capacity = (srrctl & IXGBE_SRRCTL_BSIZEPKT_MASK) <<
			IXGBE_SRRCTL_BSIZEPKT_SHIFT;
		if (r->reg_idx || r->rx_deferred_start || r->offloads ||
				dev->rx_pkt_burst != ixgbe_recv_pkts ||
				(srrctl & IXGBE_SRRCTL_DESCTYPE_MASK) != IXGBE_SRRCTL_DESCTYPE_ADV_ONEBUF ||
				IXGBE_READ_REG(hw, IXGBE_RDBAL(0)) != (uint32_t)rx.base ||
				IXGBE_READ_REG(hw, IXGBE_RDBAH(0)) != rx.base >> 32 ||
				IXGBE_READ_REG(hw, IXGBE_RDLEN(0)) != rx.count * 16)
			return -EINVAL;
	}
	if (t) {
		tx.base = t->tx_ring_dma;
		tx.count = t->nb_tx_desc;
		tx.capacity = 0;
		if (t->reg_idx || t->tx_deferred_start || t->offloads ||
				dev->tx_pkt_burst != ixgbe_xmit_pkts_simple ||
				t->tx_rs_thresh < IXGBE_TX_MAX_BURST ||
				t->tx_free_thresh != 32 || t->wthresh ||
				(IXGBE_READ_REG(hw, IXGBE_DCA_TXCTRL_82599(t->reg_idx)) &
				 IXGBE_DCA_TXCTRL_DESC_WRO_EN) ||
				(IXGBE_READ_REG(hw, IXGBE_TDWBAL(0)) & IXGBE_TDWBAL_HEAD_WB_ENABLE) ||
				IXGBE_READ_REG(hw, IXGBE_TDBAL(0)) != (uint32_t)tx.base ||
				IXGBE_READ_REG(hw, IXGBE_TDBAH(0)) != tx.base >> 32 ||
				IXGBE_READ_REG(hw, IXGBE_TDLEN(0)) != tx.count * 16)
			return -EINVAL;
		PMD_INIT_LOG(NOTICE, "offloading TX Scalar simple RS=%u free=%u WB_RO=0",
			     t->tx_rs_thresh, t->tx_free_thresh);
	}
	rte_platform_vfio_default_params(&params);
	params.device_name = "81000000.dbchecker";
	ret = rte_platform_vfio_open(&checker, &params);
	if (ret)
		return ret;
	if (checker.regs_size < OFF_TX + 24 || off_read(&checker, OFF_STATE) != OFF_IDLE) {
		rte_platform_vfio_close(&checker);
		return -EBUSY;
	}
	off_owner = dev;
	ret = offloading_program(&off_io, 0, r ? &rx : NULL, t ? &tx : NULL);
	if (ret && off_read(&checker, OFF_STATE) == OFF_IDLE) {
		rte_platform_vfio_close(&checker);
		off_owner = NULL;
	}
	return ret;
}

static int
off_quiesce(struct rte_eth_dev *dev, int stop_status)
{
	int ret;

	if (dev != off_owner)
		return 0;
	if (stop_status)
		return -EIO;
	/* This is port shutdown only. The checker denies new traffic and
	 * accounts for previously admitted AXI transactions before HALTED.
	 * In normal operation DD retires each grant without PMD intervention.
	 */
	ret = offloading_halt(&off_io);
	PMD_INIT_LOG(NOTICE, "offloading halt=%d state=%u error=%u qs=%08x addr=%08x%08x denied=%u",
		ret, off_read(&checker, OFF_STATE), off_read(&checker, OFF_ERROR),
		off_read(&checker, OFF_QS), off_read(&checker, OFF_ADDR_HI),
		off_read(&checker, OFF_ADDR_LO), off_read(&checker, OFF_DENIED));
	if (ret)
		return ret;
	ret = offloading_command(&off_io, 4, OFF_IDLE);
	if (ret)
		return ret;
	rte_platform_vfio_close(&checker);
	off_owner = NULL;
	return 0;
}
#endif
