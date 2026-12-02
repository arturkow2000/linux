// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra host1x engine hardware contexts
 *
 * Engines like the Tegra20 3D engine keep state in their registers that the
 * jobs of a context rely on. When jobs of different contexts share an engine,
 * the channel saves the state of the context that ran before and restores
 * that of the next one, see submit_hwctx_switch():
 *
 * - the save reads all of the context's registers into the channel's output
 *   FIFO (host1x INDOFF/INDDATA), which the CPU drains into the context's
 *   restore buffer, while the channel waits for it;
 * - the restore buffer is a gather writing all of them back.
 *
 * Based on the downstream nvhost driver. Only host1x01 is supported.
 */

#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/slab.h>

#include "channel.h"
#include "dev.h"
#include "hwctx.h"
#include "syncpt.h"

#include "hw/hw_host1x01_channel.h"
#include "hw/hw_host1x01_uclass.h"
#include "hw/opcodes.h"

/* The most words of a gather. */
#define HWCTX_MAX_WORDS		0x3fff

/* How long the CPU waits for each output FIFO entry of a save. */
#define HWCTX_SAVE_TIMEOUT	(HZ / 2)

static unsigned int hwctx_save_words(const struct host1x_hwctx_desc *desc)
{
	unsigned int i, words = 0;

	for (i = 0; i < desc->num_regs; i++)
		words += (desc->regs[i].data ? 5 : 3) + desc->regs[i].count;

	return words;
}

static unsigned int hwctx_restore_words(const struct host1x_hwctx_desc *desc)
{
	unsigned int i, words = 1 + desc->num_prologue;

	for (i = 0; i < desc->num_regs; i++)
		words += (desc->regs[i].data ? 2 : 1) + desc->regs[i].count;

	return words;
}

/*
 * Entered in host1x class, reads every register into the output FIFO. The
 * words following each INDDATA are only there for host1x to consume.
 */
static void hwctx_build_save(struct host1x_hwctx *ctx)
{
	const struct host1x_hwctx_desc *desc = ctx->desc;
	u32 *p = ctx->save;
	unsigned int i;

	for (i = 0; i < desc->num_regs; i++) {
		const struct host1x_hwctx_reg *reg = &desc->regs[i];

		if (!reg->data) {
			*p++ = host1x_opcode_nonincr(host1x_uclass_indoff_r(), 1);
			*p++ = host1x_class_host_indoff_reg_read(desc->module,
								 reg->offset,
								 true);
		} else {
			/* indirect: from index 0, the data register reads on */
			*p++ = host1x_opcode_setclass(ctx->class, reg->offset, 1);
			*p++ = 0;
			*p++ = host1x_opcode_setclass(HOST1X_CLASS_HOST1X,
						      host1x_uclass_indoff_r(),
						      1);
			*p++ = host1x_class_host_indoff_reg_read(desc->module,
								 reg->data,
								 false);
		}

		*p++ = host1x_opcode_nonincr(host1x_uclass_inddata_r(),
					     reg->count);
		memset32(p, 0, reg->count);
		p += reg->count;
	}
}

/* Writes every register, the values are filled in by saves. */
static void hwctx_build_restore(struct host1x_hwctx *ctx)
{
	const struct host1x_hwctx_desc *desc = ctx->desc;
	u32 *p = ctx->restore;
	unsigned int i;

	*p++ = host1x_opcode_setclass(ctx->class, 0, 0);
	memcpy(p, desc->prologue, desc->num_prologue * sizeof(*p));
	p += desc->num_prologue;

	for (i = 0; i < desc->num_regs; i++) {
		const struct host1x_hwctx_reg *reg = &desc->regs[i];

		if (!reg->data) {
			*p++ = host1x_opcode_incr(reg->offset, reg->count);
		} else {
			*p++ = host1x_opcode_imm(reg->offset, 0);
			*p++ = host1x_opcode_nonincr(reg->data, reg->count);
		}

		memset32(p, 0, reg->count);
		p += reg->count;
	}
}

/**
 * host1x_hwctx_alloc() - allocate a hardware context of an engine
 * @client: the engine's client
 *
 * Jobs that have a context are only run after the engine's state of any
 * other context was saved, and that of their own restored. Engines without
 * a context description, or that host1x can't switch, get NULL.
 *
 * Return: the context, NULL if there is none, or an ERR_PTR() on failure.
 */
struct host1x_hwctx *host1x_hwctx_alloc(struct host1x_client *client)
{
	struct host1x *host = dev_get_drvdata(client->host->parent);
	const struct host1x_hwctx_desc *desc = client->hwctx;
	struct host1x_hwctx *ctx;

	/* the buffers are gathered at their DMA API addresses */
	if (!desc || host->domain)
		return NULL;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return ERR_PTR(-ENOMEM);

	kref_init(&ctx->ref);
	ctx->host = host;
	ctx->desc = desc;
	ctx->class = client->class;
	ctx->save_words = hwctx_save_words(desc);
	ctx->restore_words = hwctx_restore_words(desc);

	if (WARN_ON(ctx->save_words > HWCTX_MAX_WORDS ||
		    ctx->restore_words > HWCTX_MAX_WORDS))
		goto free;

	ctx->save = dma_alloc_wc(host->dev, ctx->save_words * sizeof(u32),
				 &ctx->save_dma, GFP_KERNEL);
	if (!ctx->save)
		goto free;

	ctx->restore = dma_alloc_wc(host->dev,
				    ctx->restore_words * sizeof(u32),
				    &ctx->restore_dma, GFP_KERNEL);
	if (!ctx->restore)
		goto free_save;

	hwctx_build_save(ctx);
	hwctx_build_restore(ctx);

	return ctx;

free_save:
	dma_free_wc(host->dev, ctx->save_words * sizeof(u32), ctx->save,
		    ctx->save_dma);
free:
	kfree(ctx);
	return ERR_PTR(-ENOMEM);
}
EXPORT_SYMBOL(host1x_hwctx_alloc);

struct host1x_hwctx *host1x_hwctx_get(struct host1x_hwctx *ctx)
{
	kref_get(&ctx->ref);
	return ctx;
}
EXPORT_SYMBOL(host1x_hwctx_get);

static void hwctx_release(struct kref *ref)
{
	struct host1x_hwctx *ctx = container_of(ref, struct host1x_hwctx, ref);
	struct device *dev = ctx->host->dev;

	dma_free_wc(dev, ctx->restore_words * sizeof(u32), ctx->restore,
		    ctx->restore_dma);
	dma_free_wc(dev, ctx->save_words * sizeof(u32), ctx->save,
		    ctx->save_dma);
	kfree(ctx);
}

void host1x_hwctx_put(struct host1x_hwctx *ctx)
{
	kref_put(&ctx->ref, hwctx_release);
}
EXPORT_SYMBOL(host1x_hwctx_put);

/* Reads count words from the output FIFO, of which entries are ready. */
static int hwctx_read_fifo(struct host1x_channel *ch, u32 *data,
			   unsigned int count, unsigned int *entries)
{
	while (count) {
		unsigned long timeout = jiffies + HWCTX_SAVE_TIMEOUT;
		unsigned int num;

		while (!*entries) {
			u32 val = host1x_ch_readl(ch, HOST1X_CHANNEL_FIFOSTAT);

			*entries = HOST1X_CHANNEL_FIFOSTAT_OUTFENTRIES_V(val);
			if (*entries)
				break;
			if (time_after(jiffies, timeout))
				return -ETIMEDOUT;
			cpu_relax();
		}

		num = min(*entries, count);
		*entries -= num;
		count -= num;
		while (num--)
			*data++ = host1x_ch_readl(ch, HOST1X_CHANNEL_INDDATA);
	}

	return 0;
}

/* Fills the restore buffer's values from the output FIFO, in its layout. */
static int hwctx_drain(struct host1x_hwctx *ctx, struct host1x_channel *ch)
{
	const struct host1x_hwctx_desc *desc = ctx->desc;
	u32 *p = ctx->restore + 1 + desc->num_prologue;
	unsigned int i, entries = 0;
	int err;

	for (i = 0; i < desc->num_regs; i++) {
		const struct host1x_hwctx_reg *reg = &desc->regs[i];

		p += reg->data ? 2 : 1;
		err = hwctx_read_fifo(ch, p, reg->count, &entries);
		if (err)
			return err;
		p += reg->count;
	}

	return 0;
}

struct host1x_hwctx_save *host1x_hwctx_save_alloc(void)
{
	return kzalloc_obj(struct host1x_hwctx_save);
}

/* Only for saves that host1x_hwctx_save_start() wasn't called for. */
void host1x_hwctx_save_free(struct host1x_hwctx_save *save)
{
	kfree(save);
}

static void hwctx_save_work(struct work_struct *work)
{
	struct host1x_hwctx_save *save =
		container_of(work, struct host1x_hwctx_save, work);
	struct host1x_hwctx *ctx = save->ctx;
	int err;

	/* an error means the job was cancelled, and the save never ran */
	err = dma_fence_get_status(save->fence);
	if (err >= 0) {
		err = hwctx_drain(ctx, save->channel);
		/* the values must be in memory before the channel goes on */
		wmb();
		/* which it waits for, even after a failed save */
		host1x_syncpt_incr(save->syncpt);
	}

	if (err < 0) {
		dev_err(ctx->host->dev, "%s: saving context failed: %d\n",
			dev_name(save->channel->dev), err);
		WRITE_ONCE(ctx->valid, false);
	}

	dma_fence_put(save->fence);
	host1x_syncpt_put(save->syncpt);
	host1x_channel_put(save->channel);
	host1x_hwctx_put(ctx);
	kfree(save);
}

static void hwctx_save_idle(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct host1x_hwctx_save *save =
		container_of(cb, struct host1x_hwctx_save, cb);

	/* draining takes a while, and the channel is stalled until it's done */
	queue_work(system_highpri_wq, &save->work);
}

/**
 * host1x_hwctx_save_start() - drain a save pushed to a channel
 * @save: from host1x_hwctx_save_alloc(), freed once done
 * @ctx: the context saved, whose reference this takes over
 * @channel: the channel the save runs on
 * @syncpt: the syncpoint the save increments
 * @idle: the syncpoint value the engine is idle at, before the reads
 *
 * Once the syncpoint reaches @idle, the CPU drains the register values into
 * the context's restore buffer, then increments it once more.
 */
void host1x_hwctx_save_start(struct host1x_hwctx_save *save,
			     struct host1x_hwctx *ctx,
			     struct host1x_channel *channel,
			     struct host1x_syncpt *syncpt, u32 idle)
{
	int err = -ENOMEM;

	INIT_WORK(&save->work, hwctx_save_work);
	save->ctx = ctx;
	save->channel = host1x_channel_get(channel);
	save->syncpt = host1x_syncpt_get(syncpt);

	/* with a timeout, it completes even if the save never runs */
	save->fence = host1x_fence_create(syncpt, idle, true);
	if (!IS_ERR(save->fence))
		err = dma_fence_add_callback(save->fence, &save->cb,
					     hwctx_save_idle);
	if (err) {
		if (IS_ERR(save->fence))
			save->fence = dma_fence_get_stub();
		queue_work(system_highpri_wq, &save->work);
	}
}
