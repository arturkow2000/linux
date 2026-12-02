/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Tegra host1x engine hardware contexts
 */

#ifndef __HOST1X_HWCTX_H
#define __HOST1X_HWCTX_H

#include <linux/dma-fence.h>
#include <linux/host1x.h>
#include <linux/kref.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct host1x;
struct host1x_channel;
struct host1x_syncpt;

struct host1x_hwctx {
	struct kref ref;
	struct host1x *host;
	const struct host1x_hwctx_desc *desc;
	enum host1x_class class;

	/* Reads of the registers into the channel's output FIFO. */
	u32 *save;
	dma_addr_t save_dma;
	unsigned int save_words;

	/* Writes of the registers, with the values of the last save. */
	u32 *restore;
	dma_addr_t restore_dma;
	unsigned int restore_words;

	/* Whether a save filled restore, or will once it runs. */
	bool valid;
};

/*
 * A context save in flight: once the engine is idle, the CPU drains the
 * register values the channel reads into its output FIFO.
 */
struct host1x_hwctx_save {
	struct dma_fence *fence;
	struct dma_fence_cb cb;
	struct work_struct work;
	struct host1x_hwctx *ctx;
	struct host1x_channel *channel;
	struct host1x_syncpt *syncpt;
};

struct host1x_hwctx_save *host1x_hwctx_save_alloc(void);
void host1x_hwctx_save_free(struct host1x_hwctx_save *save);
void host1x_hwctx_save_start(struct host1x_hwctx_save *save,
			     struct host1x_hwctx *ctx,
			     struct host1x_channel *channel,
			     struct host1x_syncpt *syncpt, u32 idle);

#endif
