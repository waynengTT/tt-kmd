// SPDX-FileCopyrightText: © 2026 Tenstorrent Inc.
// SPDX-License-Identifier: GPL-2.0-only

#ifndef TTDRIVER_BLACKHOLE_DMA_H_INCLUDED
#define TTDRIVER_BLACKHOLE_DMA_H_INCLUDED

#include <linux/types.h>

#include "ioctl.h"

struct blackhole_device;

// Host-to-device DMA on HDMA read channel 1 (TENSTORRENT_URING_CMD_DMA_WRITE).
struct bh_dma {
	// Fixed at probe and held while the driver is bound.
	unsigned int list_tlb;		// 2M window the engine reads its list through
	void *list;			// Engine linked list, coherent; NULL if allocation failed
	dma_addr_t list_iova;
};

void bh_dma_init(struct blackhole_device *bh, unsigned int list_tlb);
void bh_dma_cleanup(struct blackhole_device *bh);

#endif
