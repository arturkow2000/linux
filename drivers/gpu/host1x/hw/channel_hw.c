// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra host1x Channel
 *
 * Copyright (c) 2010-2013, NVIDIA Corporation.
 */

#include <linux/host1x.h>
#include <linux/iommu.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include <trace/events/host1x.h>

#include "../channel.h"
#include "../context.h"
#include "../dev.h"
#include "../hwctx.h"
#include "../intr.h"
#include "../job.h"

#define TRACE_MAX_LENGTH 128U

static void trace_write_gather(struct host1x_cdma *cdma, struct host1x_bo *bo,
			       u32 offset, u32 words)
{
	struct device *dev = cdma_to_channel(cdma)->dev;
	void *mem = NULL;

	if (host1x_debug_trace_cmdbuf)
		mem = host1x_bo_mmap(bo);

	if (mem) {
		u32 i;
		/*
		 * Write in batches of 128 as there seems to be a limit
		 * of how much you can output to ftrace at once.
		 */
		for (i = 0; i < words; i += TRACE_MAX_LENGTH) {
			u32 num_words = min(words - i, TRACE_MAX_LENGTH);

			trace_host1x_cdma_push_gather(dev_name(dev), bo,
						      num_words,
						      offset + i * sizeof(u32),
						      mem);
		}

		host1x_bo_munmap(bo, mem);
	}
}

static void submit_wait(struct host1x_job *job, u32 id, u32 threshold)
{
	struct host1x_cdma *cdma = &job->channel->cdma;

#if HOST1X_HW >= 2
	host1x_cdma_push_wide(cdma,
		host1x_opcode_setclass(
			HOST1X_CLASS_HOST1X,
			HOST1X_UCLASS_LOAD_SYNCPT_PAYLOAD_32,
			/* WAIT_SYNCPT_32 is at SYNCPT_PAYLOAD_32+2 */
			BIT(0) | BIT(2)
		),
		threshold,
		id,
		HOST1X_OPCODE_NOP
	);
#else
	/* TODO add waitchk or use waitbases or other mitigation */
	host1x_cdma_push(cdma,
		host1x_opcode_setclass(
			HOST1X_CLASS_HOST1X,
			host1x_uclass_wait_syncpt_r(),
			BIT(0)
		),
		host1x_class_host_wait_syncpt(id, threshold)
	);
#endif
}

static void submit_setclass(struct host1x_job *job, u32 next_class)
{
	struct host1x_cdma *cdma = &job->channel->cdma;

#if HOST1X_HW >= 6
	u32 stream_id;

	/*
	 * If a memory context has been set, use it. Otherwise
	 * (if context isolation is disabled) use the engine's
	 * firmware stream ID.
	 */
	if (job->memory_context)
		stream_id = job->memory_context->hw->stream_id;
	else
		stream_id = job->engine_fallback_streamid;

	host1x_cdma_push_wide(cdma,
		host1x_opcode_setclass(next_class, 0, 0),
		host1x_opcode_setpayload(stream_id),
		host1x_opcode_setstreamid(job->engine_streamid_offset / 4),
		HOST1X_OPCODE_NOP);
#else
	host1x_cdma_push(cdma,
		host1x_opcode_setclass(next_class, 0, 0),
		HOST1X_OPCODE_NOP
	);
#endif
}

static void submit_gathers(struct host1x_job *job, struct host1x_job_cmd *cmds, u32 num_cmds,
			   u32 job_syncpt_base)
{
	struct host1x_cdma *cdma = &job->channel->cdma;
#if HOST1X_HW < 6
	struct device *dev = job->channel->dev;
#endif
	unsigned int i;
	u32 threshold;

	for (i = 0; i < num_cmds; i++) {
		struct host1x_job_cmd *cmd = &cmds[i];

		if (cmd->is_wait) {
			if (cmd->wait.relative)
				threshold = wrapping_add(u32, job_syncpt_base,
							 cmd->wait.threshold);
			else
				threshold = cmd->wait.threshold;

			submit_wait(job, cmd->wait.id, threshold);
			submit_setclass(job, cmd->wait.next_class);
		} else {
			struct host1x_job_gather *g = &cmd->gather;

			dma_addr_t addr = g->base + g->offset;
			u32 op2, op3;

			op2 = lower_32_bits(addr);
			op3 = upper_32_bits(addr);

			trace_write_gather(cdma, g->bo, g->offset, g->words);

			if (op3 != 0) {
#if HOST1X_HW >= 6
				u32 op1 = host1x_opcode_gather_wide(g->words);
				u32 op4 = HOST1X_OPCODE_NOP;

				host1x_cdma_push_wide(cdma, op1, op2, op3, op4);
#else
				dev_err(dev, "invalid gather for push buffer %pad\n",
					&addr);
				continue;
#endif
			} else {
				u32 op1 = host1x_opcode_gather(g->words);

				host1x_cdma_push(cdma, op1, op2);
			}
		}
	}
}

static inline void synchronize_syncpt_base(struct host1x_job *job)
{
	struct host1x_syncpt *sp = job->syncpt;
	unsigned int id;
	u32 value;

	value = host1x_syncpt_read_max(sp);
	id = sp->base->id;

	host1x_cdma_push(&job->channel->cdma,
			 host1x_opcode_setclass(HOST1X_CLASS_HOST1X,
				HOST1X_UCLASS_LOAD_SYNCPT_BASE, 1),
			 HOST1X_UCLASS_LOAD_SYNCPT_BASE_BASE_INDX_F(id) |
			 HOST1X_UCLASS_LOAD_SYNCPT_BASE_VALUE_F(value));
}

static void host1x_channel_set_streamid(struct host1x_channel *channel)
{
#if HOST1X_HW >= 6
	u32 stream_id;

	if (!tegra_dev_iommu_get_stream_id(channel->dev->parent, &stream_id))
		stream_id = TEGRA_STREAM_ID_BYPASS;

	host1x_ch_writel(channel, stream_id, HOST1X_CHANNEL_SMMU_STREAMID);
#endif
}

static void host1x_enable_gather_filter(struct host1x_channel *ch)
{
#if HOST1X_HW >= 6
	struct host1x *host = dev_get_drvdata(ch->dev->parent);
	u32 val;

	if (!host->hv_regs)
		return;

	val = host1x_hypervisor_readl(
		host, HOST1X_HV_CH_KERNEL_FILTER_GBUFFER(ch->id / 32));
	val |= BIT(ch->id % 32);
	host1x_hypervisor_writel(
		host, val, HOST1X_HV_CH_KERNEL_FILTER_GBUFFER(ch->id / 32));
#elif HOST1X_HW >= 4
	host1x_ch_writel(ch,
			 HOST1X_CHANNEL_CHANNELCTRL_KERNEL_FILTER_GBUFFER(1),
			 HOST1X_CHANNEL_CHANNELCTRL);
#endif
}

#if HOST1X_HW < 6
/* Push buffer slots of submit_hwctx_switch(). */
#define HWCTX_SWITCH_SLOTS 5

/* The engine is done with all earlier work: a 3D class increment. */
#define SYNCPT_COND_OP_DONE 1

/*
 * Before the job, saves the state of the context the engine ran before, and
 * restores the job's own, see hwctx.c. With no save, the state is dropped.
 * The increments come before the job's, which its relative waits count from.
 */
static void submit_hwctx_switch(struct host1x_job *job,
				struct host1x_hwctx_save **save)
{
	struct host1x_channel *ch = job->channel;
	struct host1x_cdma *cdma = &ch->cdma;
	struct host1x_syncpt *sp = job->syncpt;
	struct host1x_hwctx *prev = ch->hwctx;
	struct host1x_hwctx *next = job->hwctx;
	u32 idle, drained, op;

	/* an engine reset leaves nothing to save */
	if (ch->hwctx_lost) {
		if (prev)
			host1x_hwctx_put(prev);
		prev = NULL;
		ch->hwctx = NULL;
		ch->hwctx_lost = false;
	}

	if (!next || next == prev)
		return;

	if (prev && *save) {
		/* wait for the engine to be idle */
		idle = host1x_syncpt_incr_max(sp, 1);
		host1x_cdma_push(cdma,
				 host1x_opcode_setclass(prev->class, 0, 0),
				 host1x_opcode_imm_incr_syncpt(SYNCPT_COND_OP_DONE,
							       sp->id));
		op = host1x_opcode_setclass(HOST1X_CLASS_HOST1X,
					    host1x_uclass_wait_syncpt_r(), 1);
		host1x_cdma_push(cdma, op,
				 host1x_class_host_wait_syncpt(sp->id, idle));

		/* read the registers, and wait for the CPU to drain them */
		host1x_cdma_push(cdma, host1x_opcode_gather(prev->save_words),
				 lower_32_bits(prev->save_dma));
		drained = host1x_syncpt_incr_max(sp, 1);
		host1x_cdma_push(cdma, op,
				 host1x_class_host_wait_syncpt(sp->id, drained));

		WRITE_ONCE(prev->valid, true);
		host1x_hwctx_save_start(*save, prev, ch, sp, idle);
		*save = NULL;
	} else if (prev) {
		dev_warn_ratelimited(ch->dev, "dropping context state\n");
		WRITE_ONCE(prev->valid, false);
		host1x_hwctx_put(prev);
	}

	ch->hwctx = host1x_hwctx_get(next);
	if (READ_ONCE(next->valid))
		host1x_cdma_push(cdma, host1x_opcode_gather(next->restore_words),
				 lower_32_bits(next->restore_dma));
}
#endif

static void channel_program_cdma(struct host1x_job *job,
				 struct host1x_hwctx_save **save)
{
	struct host1x_cdma *cdma = &job->channel->cdma;
	struct host1x_syncpt *sp = job->syncpt;

#if HOST1X_HW >= 6
	u32 fence;
	int i = 0;

	if (job->num_cmds == 0)
		goto prefences_done;
	if (!job->cmds[0].is_wait || job->cmds[0].wait.relative)
		goto prefences_done;

	/* Enter host1x class with invalid stream ID for prefence waits. */
	host1x_cdma_push_wide(cdma,
		host1x_opcode_acquire_mlock(1),
		host1x_opcode_setclass(1, 0, 0),
		host1x_opcode_setpayload(0),
		host1x_opcode_setstreamid(0x1fffff));

	for (i = 0; i < job->num_cmds; i++) {
		struct host1x_job_cmd *cmd = &job->cmds[i];

		if (!cmd->is_wait || cmd->wait.relative)
			break;

		submit_wait(job, cmd->wait.id, cmd->wait.threshold);
	}

	host1x_cdma_push(cdma,
		HOST1X_OPCODE_NOP,
		host1x_opcode_release_mlock(1));

prefences_done:
	/* Enter engine class with invalid stream ID. */
	host1x_cdma_push_wide(cdma,
		host1x_opcode_acquire_mlock(job->class),
		host1x_opcode_setclass(job->class, 0, 0),
		host1x_opcode_setpayload(0),
		host1x_opcode_setstreamid(job->engine_streamid_offset / 4));

	/* Before switching stream ID to real stream ID, ensure engine is idle. */
	fence = host1x_syncpt_incr_max(sp, 1);
	host1x_cdma_push(&job->channel->cdma,
		host1x_opcode_nonincr(HOST1X_UCLASS_INCR_SYNCPT, 1),
		HOST1X_UCLASS_INCR_SYNCPT_INDX_F(job->syncpt->id) |
			HOST1X_UCLASS_INCR_SYNCPT_COND_F(4));
	submit_wait(job, job->syncpt->id, fence);
	submit_setclass(job, job->class);

	/* Submit work. */
	job->syncpt_end = host1x_syncpt_incr_max(sp, job->syncpt_incrs);
	submit_gathers(job, job->cmds + i, job->num_cmds - i,
		       wrapping_sub(u32, job->syncpt_end, job->syncpt_incrs));

	/* Before releasing MLOCK, ensure engine is idle again. */
	fence = host1x_syncpt_incr_max(sp, 1);
	host1x_cdma_push(&job->channel->cdma,
		host1x_opcode_nonincr(HOST1X_UCLASS_INCR_SYNCPT, 1),
		HOST1X_UCLASS_INCR_SYNCPT_INDX_F(job->syncpt->id) |
			HOST1X_UCLASS_INCR_SYNCPT_COND_F(4));
	submit_wait(job, job->syncpt->id, fence);

	/* Release MLOCK. */
	host1x_cdma_push(cdma,
		HOST1X_OPCODE_NOP, host1x_opcode_release_mlock(job->class));
#else
	if (job->serialize) {
		/*
		 * Force serialization by inserting a host wait for the
		 * previous job to finish before this one can commence.
		 */
		host1x_cdma_push(cdma,
				 host1x_opcode_setclass(HOST1X_CLASS_HOST1X,
					host1x_uclass_wait_syncpt_r(), 1),
				 host1x_class_host_wait_syncpt(job->syncpt->id,
					host1x_syncpt_read_max(sp)));
	}

	submit_hwctx_switch(job, save);

	/* Synchronize base register to allow using it for relative waiting */
	if (sp->base)
		synchronize_syncpt_base(job);

	/* add a setclass for modules that require it */
	if (job->class)
		host1x_cdma_push(cdma,
				 host1x_opcode_setclass(job->class, 0, 0),
				 HOST1X_OPCODE_NOP);

	job->syncpt_end = host1x_syncpt_incr_max(sp, job->syncpt_incrs);

	submit_gathers(job, job->cmds, job->num_cmds,
		       wrapping_sub(u32, job->syncpt_end, job->syncpt_incrs));
#endif
}

#define PUSH_SLOTS 1
#define PUSH_WIDE_SLOTS 2

#if HOST1X_HW >= 2
#define SUBMIT_WAIT_SLOTS PUSH_WIDE_SLOTS
#else
#define SUBMIT_WAIT_SLOTS PUSH_SLOTS
#endif

#if HOST1X_HW >= 6
#define SUBMIT_SETCLASS_SLOTS PUSH_WIDE_SLOTS
#else
#define SUBMIT_SETCLASS_SLOTS PUSH_SLOTS
#endif

/*
 * The most push buffer slots channel_program_cdma() may use for the job. Waits
 * are counted as relative waits, which are followed by a SETCLASS, prefences
 * use fewer.
 */
static unsigned int job_push_slots(struct host1x_job *job)
{
	unsigned int slots = 0, i;

	for (i = 0; i < job->num_cmds; i++) {
		struct host1x_job_cmd *cmd = &job->cmds[i];

		if (cmd->is_wait) {
			slots += SUBMIT_WAIT_SLOTS + SUBMIT_SETCLASS_SLOTS;
		} else {
			dma_addr_t addr = cmd->gather.base + cmd->gather.offset;

			/* see submit_gathers() */
			slots += upper_32_bits(addr) ? PUSH_WIDE_SLOTS : PUSH_SLOTS;
		}
	}

#if HOST1X_HW >= 6
	/* prefences: MLOCK and host1x class, MLOCK release */
	slots += PUSH_WIDE_SLOTS + PUSH_SLOTS;
	/* engine class, idle before and after the gathers, MLOCK release */
	slots += PUSH_WIDE_SLOTS;
	slots += PUSH_SLOTS + SUBMIT_WAIT_SLOTS + SUBMIT_SETCLASS_SLOTS;
	slots += PUSH_SLOTS + SUBMIT_WAIT_SLOTS + PUSH_SLOTS;
#else
	/* serialization, wait base synchronization and SETCLASS */
	slots += 3 * PUSH_SLOTS;
	if (job->hwctx)
		slots += HWCTX_SWITCH_SLOTS * PUSH_SLOTS;
#endif

	/*
	 * A job smaller than the push buffer wraps around its end at most once,
	 * where host1x_cdma_push_wide() may pad one slot.
	 */
	return slots + 1;
}

static void job_complete_callback(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct host1x_job *job = container_of(cb, struct host1x_job, fence_cb);

	/* Schedules CDMA update. */
	host1x_cdma_update(&job->channel->cdma);
}

static int channel_submit(struct host1x_job *job)
{
	struct host1x_channel *ch = job->channel;
	struct host1x_syncpt *sp = job->syncpt;
	struct host1x_hwctx_save *save = NULL;
	u32 prev_max = 0;
	u32 syncval;
	int err;
	struct host1x *host = dev_get_drvdata(ch->dev->parent);

	trace_host1x_channel_submit(dev_name(ch->dev),
				    job->num_cmds, job->num_relocs,
				    job->syncpt->id, job->syncpt_incrs);

	/* before error checks, return current max */
	prev_max = job->syncpt_end = host1x_syncpt_read_max(sp);

	/*
	 * Only completed jobs give push buffer space back, a job that doesn't
	 * fit into the empty push buffer would wait for space forever.
	 */
	if (job_push_slots(job) > HOST1X_PUSHBUFFER_SLOTS - 1)
		return -E2BIG;

	/* get submit lock */
	err = mutex_lock_interruptible(&ch->submitlock);
	if (err)
		return err;

	/*
	 * A save may be needed, which can't be allocated under the CDMA lock.
	 * Only submits change the channel's context, under the submit lock.
	 */
	if (HOST1X_HW < 6 && job->hwctx && ch->hwctx && ch->hwctx != job->hwctx)
		save = host1x_hwctx_save_alloc();

	host1x_channel_set_streamid(ch);
	host1x_enable_gather_filter(ch);
	host1x_hw_syncpt_assign_to_channel(host, sp, ch);

	/* begin a CDMA submit */
	err = host1x_cdma_begin(&ch->cdma, job);
	if (err) {
		mutex_unlock(&ch->submitlock);
		host1x_hwctx_save_free(save);
		return err;
	}

	channel_program_cdma(job, &save);
	syncval = host1x_syncpt_read_max(sp);

	/*
	 * Create fence before submitting job to HW to avoid job completing
	 * before the fence is set up.
	 */
	job->fence = host1x_fence_create(sp, syncval, true);
	if (WARN(IS_ERR(job->fence), "Failed to create submit complete fence")) {
		job->fence = NULL;
	} else {
		err = dma_fence_add_callback(job->fence, &job->fence_cb,
					     job_complete_callback);
	}

	/* end CDMA submit & stash pinned hMems into sync queue */
	host1x_cdma_end(&ch->cdma, job);

	trace_host1x_channel_submitted(dev_name(ch->dev), prev_max, syncval);

	mutex_unlock(&ch->submitlock);

	/* unused if the switch went away, e.g. with a reset */
	host1x_hwctx_save_free(save);

	if (err == -ENOENT)
		host1x_cdma_update(&ch->cdma);
	else
		WARN(err, "Failed to set submit complete interrupt");

	return 0;
}

static int host1x_channel_init(struct host1x_channel *ch, struct host1x *dev,
			       unsigned int index)
{
#if HOST1X_HW < 6
	ch->regs = dev->regs + index * 0x4000;
#else
	ch->regs = dev->regs + index * 0x100;
#endif
	return 0;
}

static const struct host1x_channel_ops host1x_channel_ops = {
	.init = host1x_channel_init,
	.submit = channel_submit,
};
