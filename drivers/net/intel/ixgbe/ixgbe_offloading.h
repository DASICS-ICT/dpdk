/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef IXGBE_OFFLOADING_H
#define IXGBE_OFFLOADING_H

#include <poll.h>
#include <sys/socket.h>
#include <rte_platform_vfio_helper.h>
#include "ixgbe_offloading_ctrl.h"

/* One trusted primary process, one physical function and a fixed S00 prefix.
 * Neither the port ID nor an arbitrary AXI transaction ID is a device ID. */
static struct rte_platform_vfio_device checker = RTE_PLATFORM_VFIO_DEVICE_INITIALIZER;
static struct rte_eth_dev *off_owner;
static int manager_fd = -1;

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

/* The platform owner supplies an inherited local control channel. A PMD
 * cannot infer bridge drain from the NIC's PCIe transaction-pending bit.
 * Require a fresh acknowledgement for each phase, including recovery. */
static int
off_platform(char phase)
{
	struct pollfd wait = {.fd = manager_fd, .events = POLLIN};
	char reply[2];

	if (send(manager_fd, &phase, 1, MSG_NOSIGNAL | MSG_DONTWAIT) != 1)
		return -EIO;
	if (poll(&wait, 1, 1000) != 1 || !(wait.revents & POLLIN))
		return -ETIMEDOUT;
	if (recv(manager_fd, reply, sizeof(reply), MSG_DONTWAIT) != 1 || reply[0] != phase)
		return -EIO;
	return 0;
}

static int
off_preflight(void)
{
	const char *s = getenv("SKIO_OFFLOADING_CONTROL_FD");
	char *end;
	long fd;
	int type, domain;
	socklen_t len = sizeof(type);

	if (!s || !*s)
		return -ENOTSUP;
	fd = strtol(s, &end, 10);
	if (*end || fd < 3 || fd > INT_MAX ||
			getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &len) ||
			type != SOCK_SEQPACKET ||
			getsockopt(fd, SOL_SOCKET, SO_DOMAIN, &domain, &len) ||
			domain != AF_UNIX)
		return -EINVAL;
	manager_fd = fd;
	return off_platform('P');
}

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
				dev->tx_pkt_burst != ixgbe_xmit_pkts ||
				t->tx_rs_thresh != 1 || t->tx_free_thresh != 32 || t->wthresh ||
				(IXGBE_READ_REG(hw, IXGBE_TDWBAL(0)) & IXGBE_TDWBAL_HEAD_WB_ENABLE) ||
				IXGBE_READ_REG(hw, IXGBE_TDBAL(0)) != (uint32_t)tx.base ||
				IXGBE_READ_REG(hw, IXGBE_TDBAH(0)) != tx.base >> 32 ||
				IXGBE_READ_REG(hw, IXGBE_TDLEN(0)) != tx.count * 16)
			return -EINVAL;
	}
	ret = off_preflight();
	if (ret) {
		PMD_INIT_LOG(ERR, "offloading requires verified bridge and platform manager (%d)", ret);
		return ret;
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
	ret = off_platform('D');
	if (ret)
		return ret;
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
