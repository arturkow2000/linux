// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tegra host1x virtual syncpoints
 *
 * Tegra20 and Tegra30 have 32 syncpoints, and userspace that allocates one
 * for each GL context runs out of them. A virtual syncpoint has an ID and a
 * value like a hardware one, but holds a hardware syncpoint only while it is
 * pinned: by the jobs that increment it or wait for it, and by CPU waits.
 * Unpinned, it keeps its hardware syncpoint until another virtual one needs
 * it, which then saves its value and loads its own.
 *
 * Jobs use the IDs of virtual syncpoints in their command streams, which the
 * DRM firewall replaces with those of the hardware syncpoints they are bound
 * to, see host1x_job_pin_vsyncpt().
 *
 * Fences are made on the hardware syncpoints. Those of a bound one get their
 * signaling enabled at once, so that they are signalled by the time the last
 * pin goes, rather than looking at a hardware syncpoint that moved on.
 */

#include <linux/dma-fence.h>
#include <linux/host1x.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/xarray.h>

#include "dev.h"
#include "syncpt.h"

/* IDs fit the 8-bit syncpoint fields of command streams. */
#define HOST1X_VSYNCPT_ID_END 255

/*
 * How long a bind waits for a pin to go when all hardware syncpoints are
 * pinned: longer than a job's timeout, after which its pins go.
 */
#define HOST1X_VSYNCPT_BIND_TIMEOUT (12 * HZ)

struct host1x_vsyncpt {
	struct kref ref;
	struct host1x *host;
	u32 id;
	const char *name;
	/* its own: seqnos are values, which aren't those of another */
	u64 fence_context;

	/* The rest is under host->vsyncpt_lock. */

	/* bound hardware syncpoint, or NULL */
	struct host1x_syncpt *hw;
	/* jobs and waits needing hw */
	unsigned int pins;
	/* in host->vsyncpt_lru while bound */
	struct list_head node;

	/* While unbound, also under host->vsyncpt_mutex: */
	u32 value;
	/* a job of it timed out, see host1x_syncpt.locked */
	bool locked;
};

/**
 * host1x_vsyncpt_supported() - whether virtual syncpoints can be allocated
 * @host: host1x controller
 *
 * They need the 8-bit syncpoint IDs of command streams before Tegra186, and
 * no syncpoint protection.
 */
bool host1x_vsyncpt_supported(struct host1x *host)
{
	return !host->info->has_hypervisor &&
	       host->info->nb_pts < HOST1X_VSYNCPT_ID_END;
}
EXPORT_SYMBOL(host1x_vsyncpt_supported);

void host1x_vsyncpt_init(struct host1x *host)
{
	xa_init_flags(&host->vsyncpts, XA_FLAGS_ALLOC);
	mutex_init(&host->vsyncpt_mutex);
	spin_lock_init(&host->vsyncpt_lock);
	INIT_LIST_HEAD(&host->vsyncpt_lru);
	init_waitqueue_head(&host->vsyncpt_wq);
	atomic_set(&host->vsyncpt_unpins, 0);
}

void host1x_vsyncpt_deinit(struct host1x *host)
{
	WARN_ON(!xa_empty(&host->vsyncpts));
	xa_destroy(&host->vsyncpts);
}

/**
 * host1x_vsyncpt_alloc() - allocate a virtual syncpoint
 * @host: host1x controller
 * @name: name for debug prints
 *
 * Returns NULL if none are left or virtual syncpoints aren't supported.
 */
struct host1x_vsyncpt *host1x_vsyncpt_alloc(struct host1x *host,
					    const char *name)
{
	struct host1x_vsyncpt *vsp;
	int err;

	if (!host1x_vsyncpt_supported(host) || !name)
		return NULL;

	vsp = kzalloc_obj(*vsp);
	if (!vsp)
		return NULL;

	vsp->name = kstrdup(name, GFP_KERNEL);
	if (!vsp->name)
		goto free;

	kref_init(&vsp->ref);
	vsp->host = host;
	vsp->fence_context = dma_fence_context_alloc(1);
	INIT_LIST_HEAD(&vsp->node);

	err = xa_alloc(&host->vsyncpts, &vsp->id, vsp,
		       XA_LIMIT(host->info->nb_pts, HOST1X_VSYNCPT_ID_END - 1),
		       GFP_KERNEL);
	if (err)
		goto free_name;

	return vsp;

free_name:
	kfree(vsp->name);
free:
	kfree(vsp);
	return NULL;
}
EXPORT_SYMBOL(host1x_vsyncpt_alloc);

u32 host1x_vsyncpt_id(struct host1x_vsyncpt *vsp)
{
	return vsp->id;
}
EXPORT_SYMBOL(host1x_vsyncpt_id);

/**
 * host1x_vsyncpt_get_by_id() - obtain a reference to a virtual syncpoint
 * @host: host1x controller
 * @id: its ID
 */
struct host1x_vsyncpt *host1x_vsyncpt_get_by_id(struct host1x *host, u32 id)
{
	struct host1x_vsyncpt *vsp;

	xa_lock(&host->vsyncpts);
	vsp = xa_load(&host->vsyncpts, id);
	if (vsp && !kref_get_unless_zero(&vsp->ref))
		vsp = NULL;
	xa_unlock(&host->vsyncpts);

	return vsp;
}
EXPORT_SYMBOL(host1x_vsyncpt_get_by_id);

struct host1x_vsyncpt *host1x_vsyncpt_get(struct host1x_vsyncpt *vsp)
{
	kref_get(&vsp->ref);

	return vsp;
}
EXPORT_SYMBOL(host1x_vsyncpt_get);

/*
 * Takes the hardware syncpoint of an unpinned bound one, saving its state, or
 * returns NULL. With host->vsyncpt_lock held.
 */
static struct host1x_syncpt *vsyncpt_steal(struct host1x *host)
{
	struct host1x_vsyncpt *victim;
	struct host1x_syncpt *sp;
	unsigned long flags;
	bool waiters;

	list_for_each_entry(victim, &host->vsyncpt_lru, node) {
		if (victim->pins)
			continue;

		sp = victim->hw;

		/* fences are only made while pinned, see the top */
		spin_lock_irqsave(&sp->fences.lock, flags);
		waiters = !list_empty(&sp->fences.list);
		spin_unlock_irqrestore(&sp->fences.lock, flags);
		if (WARN_ON_ONCE(waiters))
			continue;

		victim->value = host1x_syncpt_load(sp);
		victim->locked = sp->locked;
		victim->hw = NULL;
		list_del_init(&victim->node);
		sp->vsp = NULL;

		return sp;
	}

	return NULL;
}

/* With host->vsyncpt_lock held. */
static void vsyncpt_attach(struct host1x_vsyncpt *vsp, struct host1x_syncpt *sp)
{
	struct host1x *host = vsp->host;

	atomic_set(&sp->min_val, vsp->value);
	atomic_set(&sp->max_val, vsp->value);
	sp->locked = vsp->locked;
	host1x_hw_syncpt_restore(host, sp);

	sp->vsp = vsp;
	vsp->hw = sp;
	list_add_tail(&vsp->node, &host->vsyncpt_lru);
}

/* Binds and pins it, or returns NULL if all hardware syncpoints are pinned. */
static struct host1x_syncpt *vsyncpt_bind(struct host1x_vsyncpt *vsp)
{
	struct host1x *host = vsp->host;
	struct host1x_syncpt *sp;

	/* binding and stealing take the mutex, so vsp->hw stays as it is */
	mutex_lock(&host->vsyncpt_mutex);

	sp = vsp->hw;
	if (!sp) {
		/* a free one, without reclaiming one of ours */
		sp = host1x_syncpt_alloc_unreclaimed(host,
						     HOST1X_SYNCPT_CLIENT_MANAGED,
						     "virtual");
		if (sp)
			sp->is_virtual = true;
	}

	spin_lock(&host->vsyncpt_lock);
	if (!sp)
		sp = vsyncpt_steal(host);
	if (sp && !vsp->hw)
		vsyncpt_attach(vsp, sp);
	if (sp) {
		vsp->pins++;
		list_move_tail(&vsp->node, &host->vsyncpt_lru);
	}
	spin_unlock(&host->vsyncpt_lock);

	mutex_unlock(&host->vsyncpt_mutex);

	return sp;
}

static bool vsyncpt_unpinned(struct host1x *host, int unpins)
{
	return atomic_read(&host->vsyncpt_unpins) != unpins;
}

/**
 * host1x_vsyncpt_pin() - bind a virtual syncpoint until unpinned
 * @vsp: virtual syncpoint
 *
 * Returns the hardware syncpoint it is bound to. If all of them are pinned,
 * waits for a pin to go, ERR_PTR(-EBUSY) if none does in time. The pin holds
 * a reference to @vsp.
 */
struct host1x_syncpt *host1x_vsyncpt_pin(struct host1x_vsyncpt *vsp)
{
	long timeout = HOST1X_VSYNCPT_BIND_TIMEOUT;
	struct host1x *host = vsp->host;
	struct host1x_syncpt *sp;
	int unpins;

	spin_lock(&host->vsyncpt_lock);
	sp = vsp->hw;
	if (sp) {
		vsp->pins++;
		list_move_tail(&vsp->node, &host->vsyncpt_lru);
	}
	spin_unlock(&host->vsyncpt_lock);

	while (!sp) {
		unpins = atomic_read(&host->vsyncpt_unpins);

		sp = vsyncpt_bind(vsp);
		if (sp)
			break;

		/* jobs release their pins a little after they are done */
		timeout = wait_event_interruptible_timeout(host->vsyncpt_wq,
							   vsyncpt_unpinned(host, unpins),
							   timeout);
		if (timeout < 0)
			return ERR_PTR(timeout);
		if (!timeout)
			return ERR_PTR(-EBUSY);
	}

	host1x_vsyncpt_get(vsp);

	return sp;
}
EXPORT_SYMBOL(host1x_vsyncpt_pin);

/**
 * host1x_vsyncpt_unpin() - drop a pin taken by host1x_vsyncpt_pin()
 * @vsp: virtual syncpoint
 *
 * May sleep.
 */
void host1x_vsyncpt_unpin(struct host1x_vsyncpt *vsp)
{
	struct host1x *host = vsp->host;
	bool idle = false;

	spin_lock(&host->vsyncpt_lock);
	if (!WARN_ON(!vsp->pins))
		idle = !--vsp->pins;
	spin_unlock(&host->vsyncpt_lock);

	if (idle) {
		atomic_inc(&host->vsyncpt_unpins);
		wake_up_all(&host->vsyncpt_wq);
	}

	host1x_vsyncpt_put(vsp);
}
EXPORT_SYMBOL(host1x_vsyncpt_unpin);

/**
 * host1x_vsyncpt_reclaim() - free the hardware syncpoint of an unpinned one
 * @host: host1x controller
 *
 * For host1x_syncpt_alloc() when all are taken. Returns whether it did.
 */
bool host1x_vsyncpt_reclaim(struct host1x *host)
{
	struct host1x_syncpt *sp;

	if (!host1x_vsyncpt_supported(host))
		return false;

	mutex_lock(&host->vsyncpt_mutex);
	spin_lock(&host->vsyncpt_lock);
	sp = vsyncpt_steal(host);
	spin_unlock(&host->vsyncpt_lock);
	mutex_unlock(&host->vsyncpt_mutex);

	if (!sp)
		return false;

	host1x_syncpt_put(sp);

	return true;
}

static void vsyncpt_release(struct kref *ref)
{
	struct host1x_vsyncpt *vsp = container_of(ref, struct host1x_vsyncpt, ref);
	struct host1x *host = vsp->host;
	struct host1x_syncpt *sp;

	xa_erase(&host->vsyncpts, vsp->id);

	mutex_lock(&host->vsyncpt_mutex);
	spin_lock(&host->vsyncpt_lock);
	sp = vsp->hw;
	if (sp) {
		WARN_ON(vsp->pins);
		list_del(&vsp->node);
		sp->vsp = NULL;
		vsp->hw = NULL;
	}
	spin_unlock(&host->vsyncpt_lock);
	mutex_unlock(&host->vsyncpt_mutex);

	if (sp) {
		host1x_syncpt_put(sp);
		/* a free one for binds that wait */
		atomic_inc(&host->vsyncpt_unpins);
		wake_up_all(&host->vsyncpt_wq);
	}

	kfree(vsp->name);
	kfree(vsp);
}

/**
 * host1x_vsyncpt_put() - drop a reference to a virtual syncpoint
 * @vsp: virtual syncpoint, or NULL
 *
 * May sleep.
 */
void host1x_vsyncpt_put(struct host1x_vsyncpt *vsp)
{
	if (vsp)
		kref_put(&vsp->ref, vsyncpt_release);
}
EXPORT_SYMBOL(host1x_vsyncpt_put);

/**
 * host1x_vsyncpt_read() - read the current value of a virtual syncpoint
 * @vsp: virtual syncpoint
 */
u32 host1x_vsyncpt_read(struct host1x_vsyncpt *vsp)
{
	struct host1x *host = vsp->host;
	u32 value;

	/* the mutex keeps it from being stolen */
	mutex_lock(&host->vsyncpt_mutex);
	if (vsp->hw)
		value = host1x_syncpt_load(vsp->hw);
	else
		value = vsp->value;
	mutex_unlock(&host->vsyncpt_mutex);

	return value;
}
EXPORT_SYMBOL(host1x_vsyncpt_read);

/**
 * host1x_vsyncpt_incr() - increment a virtual syncpoint from the CPU
 * @vsp: virtual syncpoint
 *
 * Unbound, no fence or job waits for it, see the top.
 */
int host1x_vsyncpt_incr(struct host1x_vsyncpt *vsp)
{
	struct host1x *host = vsp->host;
	int err = 0;

	mutex_lock(&host->vsyncpt_mutex);
	if (vsp->hw)
		err = host1x_syncpt_incr(vsp->hw);
	else
		vsp->value++;
	mutex_unlock(&host->vsyncpt_mutex);

	return err;
}
EXPORT_SYMBOL(host1x_vsyncpt_incr);

/**
 * host1x_vsyncpt_wait() - wait for a virtual syncpoint to reach a value
 * @vsp: virtual syncpoint
 * @thresh: threshold
 * @timeout: in jiffies, negative to wait forever, 0 to only check
 * @value: return location for its value, or NULL
 *
 * Like host1x_syncpt_wait(). A wait that isn't done yet binds it.
 */
int host1x_vsyncpt_wait(struct host1x_vsyncpt *vsp, u32 thresh, long timeout,
			u32 *value)
{
	struct host1x *host = vsp->host;
	struct host1x_syncpt *sp;
	u32 current_val;
	int err;

	mutex_lock(&host->vsyncpt_mutex);
	if (!vsp->hw) {
		current_val = vsp->value;
		if (value)
			*value = current_val;
		if ((s32)(current_val - thresh) >= 0) {
			mutex_unlock(&host->vsyncpt_mutex);
			return 0;
		}
		if (timeout == 0) {
			mutex_unlock(&host->vsyncpt_mutex);
			return -EAGAIN;
		}
	}
	mutex_unlock(&host->vsyncpt_mutex);

	sp = host1x_vsyncpt_pin(vsp);
	if (IS_ERR(sp))
		return PTR_ERR(sp);

	err = host1x_syncpt_wait(sp, thresh, timeout, value);
	host1x_vsyncpt_unpin(vsp);

	return err;
}
EXPORT_SYMBOL(host1x_vsyncpt_wait);

/*
 * The fence context for fences of a hardware syncpoint, which the caller
 * keeps bound if it is bound to a virtual one.
 */
u64 host1x_vsyncpt_fence_context(struct host1x_syncpt *sp)
{
	struct host1x_vsyncpt *vsp = READ_ONCE(sp->vsp);

	return vsp ? vsp->fence_context : sp->fences.context;
}

/**
 * host1x_syncpt_is_virtual() - whether a hardware syncpoint is bound to a
 *	virtual one
 * @sp: hardware syncpoint
 *
 * Userspace must not use those by their hardware ID: they move between
 * virtual syncpoints.
 */
bool host1x_syncpt_is_virtual(struct host1x_syncpt *sp)
{
	return READ_ONCE(sp->is_virtual);
}
EXPORT_SYMBOL(host1x_syncpt_is_virtual);

static int job_reserve_vsyncpt(struct host1x_job *job)
{
	struct host1x_vsyncpt **vsps;
	unsigned int max;

	if (job->num_vsyncpts < job->max_vsyncpts)
		return 0;

	max = max(4U, job->max_vsyncpts * 2);
	vsps = krealloc_array(job->vsyncpts, max, sizeof(*vsps), GFP_KERNEL);
	if (!vsps)
		return -ENOMEM;

	job->vsyncpts = vsps;
	job->max_vsyncpts = max;

	return 0;
}

static bool job_has_vsyncpt(struct host1x_job *job, struct host1x_vsyncpt *vsp)
{
	unsigned int i;

	for (i = 0; i < job->num_vsyncpts; i++)
		if (job->vsyncpts[i] == vsp)
			return true;

	return false;
}

/**
 * host1x_job_pin_vsyncpt() - keep a virtual syncpoint bound for a job
 * @job: job that increments or waits for it
 * @vsp: virtual syncpoint
 *
 * Returns the hardware syncpoint it is bound to, or an ERR_PTR(). The pin is
 * dropped when the job is freed, after it completed.
 */
struct host1x_syncpt *host1x_job_pin_vsyncpt(struct host1x_job *job,
					     struct host1x_vsyncpt *vsp)
{
	struct host1x_syncpt *sp;
	int err;

	/* pinned, so bound */
	if (job_has_vsyncpt(job, vsp))
		return vsp->hw;

	err = job_reserve_vsyncpt(job);
	if (err)
		return ERR_PTR(err);

	sp = host1x_vsyncpt_pin(vsp);
	if (IS_ERR(sp))
		return sp;

	job->vsyncpts[job->num_vsyncpts++] = vsp;

	return sp;
}
EXPORT_SYMBOL(host1x_job_pin_vsyncpt);

/**
 * host1x_job_pin_syncpt_id() - keep a hardware syncpoint's virtual one bound
 *	for a job
 * @job: job that waits for it
 * @id: hardware syncpoint ID, from a fence
 *
 * For a wait on a fence of another job: once that job is done, the hardware
 * syncpoint may move to another virtual one before the wait runs. The caller
 * then checks the fence again: if it signalled in the meantime, the pin may
 * be of the wrong virtual syncpoint, but the wait isn't needed.
 */
int host1x_job_pin_syncpt_id(struct host1x_job *job, u32 id)
{
	struct host1x *host = dev_get_drvdata(job->channel->dev->parent);
	struct host1x_vsyncpt *vsp;
	int err;

	if (id >= host->info->nb_pts)
		return -EINVAL;

	err = job_reserve_vsyncpt(job);
	if (err)
		return err;

	spin_lock(&host->vsyncpt_lock);
	vsp = host->syncpt[id].vsp;
	/* one being freed has no jobs left, the fence signalled */
	if (vsp && !job_has_vsyncpt(job, vsp) && kref_get_unless_zero(&vsp->ref))
		vsp->pins++;
	else
		vsp = NULL;
	spin_unlock(&host->vsyncpt_lock);

	if (vsp)
		job->vsyncpts[job->num_vsyncpts++] = vsp;

	return 0;
}
EXPORT_SYMBOL(host1x_job_pin_syncpt_id);

void host1x_job_unpin_vsyncpts(struct host1x_job *job)
{
	unsigned int i;

	for (i = 0; i < job->num_vsyncpts; i++)
		host1x_vsyncpt_unpin(job->vsyncpts[i]);

	kfree(job->vsyncpts);
	job->vsyncpts = NULL;
	job->num_vsyncpts = 0;
	job->max_vsyncpts = 0;
}

/**
 * host1x_vsyncpt_show() - debug output of the virtual syncpoints
 * @host: host1x controller
 * @show: called for each, with its hardware syncpoint ID or -1
 * @data: for @show
 */
void host1x_vsyncpt_show(struct host1x *host,
			 void (*show)(void *data, u32 id, const char *name,
				      int hw, u32 value, unsigned int pins),
			 void *data)
{
	struct host1x_vsyncpt *vsp;
	unsigned long id;
	unsigned int pins;
	u32 value;
	int hw;

	mutex_lock(&host->vsyncpt_mutex);
	xa_for_each(&host->vsyncpts, id, vsp) {
		spin_lock(&host->vsyncpt_lock);
		hw = vsp->hw ? vsp->hw->id : -1;
		pins = vsp->pins;
		value = vsp->hw ? host1x_syncpt_read_min(vsp->hw) : vsp->value;
		spin_unlock(&host->vsyncpt_lock);

		show(data, id, vsp->name, hw, value, pins);
	}
	mutex_unlock(&host->vsyncpt_mutex);
}
