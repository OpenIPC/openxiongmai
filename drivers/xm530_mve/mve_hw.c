// SPDX-License-Identifier: GPL-2.0
/*
 * xm530_mve: the engine's registers and interrupt, and the scheduler that
 * puts sessions in it.
 *
 * The engine has slots (four on the XM550) that each hold a session: its page
 * tables and its scheduling state. A job queue of four entries says which
 * slot runs next. A session with work gets a free slot, and stays in it until
 * it goes idle or, when all slots are taken, until another one needs it.
 *
 * Written from the vendor mve_rsrc.ko's disassembly. What differs:
 *  - its clock, power and frequency hooks only log (the engine always runs at
 *    one clock), so there are none here;
 *  - a wait for the scheduler's lock is not cut short by a signal, after which
 *    mve_rsrc.ko goes on without it;
 *  - every wait for the engine ends, at reset too. A slot that does not stop
 *    is not used again, and its session's memory, which the engine may still
 *    write to, is not freed; the job queue is changed only once the engine
 *    has confirmed that it does not serve it.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "mve.h"

#define MVE_BASE 0x21000000
#define MVE_SIZE 0x10000
#define MVE_IRQ 78

#define REG_VERSION 0x00
#define REG_ENABLE 0x04 /* the job queue is served */
#define REG_NCORES 0x08
#define REG_NSLOTS 0x0c
#define REG_RUNNING 0x10 /* the slot each core runs, 4 bits a core */
#define REG_JOBS 0x14 /* 8 bits a job: slot, cores - 1 */
#define REG_IRQ 0x18 /* a bit a slot */
#define REG_FORCE_CLOCK 0x24
#define REG_FUSE 0x34
#define REG_RESET 0x50

#define SLOT(n, reg) (0x200 + 0x40 * (n) + (reg))
#define SLOT_CTRL 0x00 /* cores not to use, how many it may have << 8 */
#define SLOT_MMU 0x04
#define SLOT_ALLOC 0x0c /* 1 taken, 2 taken by a secure session */
#define SLOT_FLUSH_TLB 0x10
#define SLOT_SCHED 0x14
#define SLOT_TERMINATE 0x18
#define SLOT_IRQ 0x1c /* from the firmware */
#define SLOT_SIGNAL 0x20 /* to the firmware */
#define SLOT_BUS(i) (0x30 + 4 * (i))

#define NO_SLOT 0xf
#define NO_JOB 0x0fu
#define NO_JOBS 0x0f0f0f0fu
#define JOBS 4
#define MAX_SLOTS 8

static void __iomem *regs;
static u32 version, fuse;
static int ncores, nslots;

/* The registers that take more than one access, and a session's slot */
static DEFINE_SPINLOCK(reg_lock);

/* Everything below; held when a session's callbacks run */
static DEFINE_MUTEX(sched_lock);
static struct mve_sched *slots[MAX_SLOTS];
static LIST_HEAD(queued); /* sessions that wait for the engine */
static bool slot_wanted;
static u32 slots_lost; /* a bit for each that did not stop */

static unsigned long irq_slots;
static struct workqueue_struct *irq_wq;
static void irq_work_fn(struct work_struct *work);
static DECLARE_WORK(irq_work, irq_work_fn);

static u32 rd(u32 reg)
{
	return readl(regs + reg);
}

static void wr(u32 reg, u32 val)
{
	writel(val, regs + reg);
}

u32 mve_hw_version(void)
{
	return version;
}

u32 mve_hw_fuse(void)
{
	return fuse;
}

int mve_hw_ncores(void)
{
	return ncores;
}

/* Reads a register until it is 0 */
static bool reads_zero(u32 reg)
{
	int i;

	for (i = 0; i < 1000; i++) {
		if (!rd(reg))
			return true;
		udelay(1);
	}
	return false;
}

static bool on_a_core(int slot)
{
	u32 running = rd(REG_RUNNING);
	int i;

	for (i = 0; i < ncores; i++, running >>= 4)
		if ((running & 0xf) == slot)
			return true;
	return false;
}

static int jobs_of(int slot)
{
	u32 jobs = rd(REG_JOBS);
	int i, n = 0;

	for (i = 0; i < JOBS; i++, jobs >>= 8)
		n += (jobs & 0xf) == slot;
	return n;
}

/* The job queue changes only while it is not served; under reg_lock */
static bool jobs_stop(void)
{
	wr(REG_ENABLE, 0);
	if (!WARN_ON(!reads_zero(REG_ENABLE)))
		return true;
	wr(REG_ENABLE, 1);
	return false;
}

static void jobs_start(void)
{
	wr(REG_ENABLE, 1);
}

static bool job_add(int slot, int cores)
{
	u32 jobs;
	int i;

	if (!jobs_stop())
		return false;
	jobs = rd(REG_JOBS);
	for (i = 0; i < 8 * JOBS; i += 8)
		if ((jobs >> i & 0xff) == NO_JOB) {
			jobs &= ~(0xffu << i);
			jobs |= (u32)(slot | (cores - 1) << 4) << i;
			wr(REG_JOBS, jobs);
			break;
		}
	jobs_start();
	return i < 8 * JOBS;
}

/* The slot's jobs out, the others moved up, and it is not scheduled again */
static bool jobs_drop(int slot)
{
	u32 jobs, left = NO_JOBS;
	int i;

	wr(SLOT(slot, SLOT_SCHED), 0);
	if (!jobs_stop())
		return false;
	jobs = rd(REG_JOBS);
	for (i = 24; i >= 0; i -= 8)
		if ((jobs >> i & 0xf) != slot)
			left = left << 8 | (jobs >> i & 0xff);
	wr(REG_JOBS, left);
	jobs_start();
	return true;
}

/*
 * Slots; all under sched_lock
 */
static bool executing(int slot)
{
	unsigned long flags;
	bool ret;

	spin_lock_irqsave(&reg_lock, flags);
	ret = on_a_core(slot) || jobs_of(slot);
	spin_unlock_irqrestore(&reg_lock, flags);
	return ret;
}

static void slot_give_back(struct mve_sched *s, bool stopped)
{
	if (stopped)
		wr(SLOT(s->slot, SLOT_ALLOC), 0);
	else
		slots_lost |= 1u << s->slot;
	slots[s->slot] = NULL;
	s->slot = -1;
	s->entered = false;
	s->told = false;
	slot_wanted = false;
}

static bool slot_take(struct mve_sched *s, int slot)
{
	unsigned long flags;
	bool ok;
	int i;

	spin_lock_irqsave(&reg_lock, flags);
	WARN_ON(rd(SLOT(slot, SLOT_ALLOC)));
	s->slot = slot;
	slots[slot] = s;
	wr(SLOT(slot, SLOT_ALLOC), 1);
	wr(SLOT(slot, SLOT_TERMINATE), 1);
	ok = reads_zero(SLOT(slot, SLOT_TERMINATE));
	if (ok) {
		wr(SLOT(slot, SLOT_MMU), s->mmu_ctrl);
		wr(SLOT(slot, SLOT_CTRL),
		   (0xffu << ncores & 0xff) | ncores << 8);
		for (i = 0; i < 4; i++)
			wr(SLOT(slot, SLOT_BUS(i)), i < 2 ? 0 : 0x33);
		wr(SLOT(slot, SLOT_FLUSH_TLB), 0);
		wr(SLOT(slot, SLOT_IRQ), 0);
		wr(SLOT(slot, SLOT_SIGNAL), 0);
		wr(SLOT(slot, SLOT_SCHED), 1);
	} else {
		slot_give_back(s, false);
	}
	spin_unlock_irqrestore(&reg_lock, flags);
	if (!ok)
		pr_err("mve: slot %d does not reset\n", slot);
	return ok;
}

static void queue_session(struct mve_sched *s)
{
	if (list_empty(&s->node))
		list_add_tail(&s->node, &queued);
}

/* The queued sessions, as far as there are slots and jobs for them */
static void switch_in_queued(void)
{
	struct mve_sched *s;
	unsigned long flags;
	u32 jobs, running;
	bool added;
	int i;

	while (!list_empty(&queued)) {
		s = list_first_entry(&queued, struct mve_sched, node);
		if (rd(REG_JOBS) >> 24 != NO_JOB)
			break;
		if (s->slot < 0) {
			for (i = 0; i < nslots; i++)
				if (!slots[i] && !(slots_lost & 1u << i))
					break;
			if (i == nslots) {
				slot_wanted = true;
				break;
			}
			if (!slot_take(s, i))
				continue; /* another one */
		}
		spin_lock_irqsave(&reg_lock, flags);
		i = jobs_of(s->slot);
		spin_unlock_irqrestore(&reg_lock, flags);
		if (i > 1)
			break;
		if (!s->told)
			s->ops->switchin(s);
		s->told = true;
		spin_lock_irqsave(&reg_lock, flags);
		added = job_add(s->slot, ncores);
		spin_unlock_irqrestore(&reg_lock, flags);
		if (!added)
			break; /* it stays queued */
		s->told = false;
		list_del_init(&s->node);
		mve_hw_signal(s);
		/* only now can its messages be answered */
		s->entered = true;
		wake_up_all(&s->in_engine);
	}
	if (list_empty(&queued))
		return;

	/* one still waits: what runs with nothing to do makes room */
	spin_lock_irqsave(&reg_lock, flags);
	jobs = rd(REG_JOBS);
	running = rd(REG_RUNNING);
	spin_unlock_irqrestore(&reg_lock, flags);
	if (jobs == NO_JOBS)
		return;
	for (i = 0; i < ncores; i++, running >>= 4) {
		if ((running & 0xf) == NO_SLOT)
			continue;
		s = (running & 0xf) < nslots ? slots[running & 0xf] : NULL;
		if (s && s->ops->has_work(s) == MVE_WORK_IDLE)
			s->ops->switchout(s, true);
		break;
	}
}

static void switch_out(struct mve_sched *s)
{
	unsigned long flags;
	int i, slot = s->slot;
	bool out;

	spin_lock_irqsave(&reg_lock, flags);
	out = jobs_drop(slot);
	for (i = 0; i < 100 && on_a_core(slot); i++)
		udelay(1);
	if (!out || i == 100) {
		/* it stays, until the next time */
		wr(SLOT(slot, SLOT_SCHED), 1);
		spin_unlock_irqrestore(&reg_lock, flags);
		return;
	}
	slot_give_back(s, true);
	spin_unlock_irqrestore(&reg_lock, flags);
	s->ops->switchout_completed(s);
	if (s->ops->has_work(s) != MVE_WORK_GONE)
		queue_session(s);
}

/* Sessions that no longer run leave their slots to those that wait */
static void switch_out_done(void)
{
	int i;

	for (i = 0; i < nslots; i++)
		if (slots[i] && !executing(i))
			switch_out(slots[i]);
	switch_in_queued();
}

static void serve(struct mve_sched *s)
{
	unsigned long flags;
	int n;

	s->ops->irq(s);
	switch (s->ops->has_work(s)) {
	case MVE_WORK_IDLE:
	case MVE_WORK_WANTS_OUT:
		s->ops->switchout(s, true);
		break;
	case MVE_WORK_SOME:
		n = 0;
		if (s->slot >= 0) {
			spin_lock_irqsave(&reg_lock, flags);
			n = jobs_of(s->slot);
			spin_unlock_irqrestore(&reg_lock, flags);
		}
		if (!n)
			queue_session(s);
		break;
	default:
		break;
	}
}

/*
 * The interrupt: the firmware of a slot has something to say
 */
static void irq_work_fn(struct work_struct *work)
{
	int i;

	for (i = 0; i < nslots; i++) {
		if (!test_and_clear_bit(i, &irq_slots))
			continue;
		mutex_lock(&sched_lock);
		if (slots[i])
			serve(slots[i]);
		if (slot_wanted)
			switch_out_done();
		else
			switch_in_queued();
		mutex_unlock(&sched_lock);
	}
}

static irqreturn_t irq_handler(int irq, void *dev)
{
	u32 from = rd(REG_IRQ);
	int i;

	if (!from)
		return IRQ_NONE;
	for (i = 0; i < nslots; i++)
		if (from & 1u << i) {
			set_bit(i, &irq_slots);
			wr(SLOT(i, SLOT_IRQ), 0);
		}
	queue_work(irq_wq, &irq_work);
	return IRQ_HANDLED;
}

/*
 * What the sessions call
 */
void mve_sched_init(struct mve_sched *s, const struct mve_sched_ops *ops)
{
	s->ops = ops;
	s->slot = -1;
	s->registered = false;
	s->entered = false;
	s->told = false;
	INIT_LIST_HEAD(&s->node);
	init_waitqueue_head(&s->in_engine);
}

void mve_sched_register(struct mve_sched *s, u32 mmu_ctrl)
{
	mutex_lock(&sched_lock);
	s->mmu_ctrl = mmu_ctrl;
	s->registered = true;
	mutex_unlock(&sched_lock);
}

/* The session leaves the engine at once, whatever it does there, and does not
 * come back. False if the engine did not let go of it: what it was given must
 * then stay where it is. */
bool mve_sched_unregister(struct mve_sched *s)
{
	unsigned long flags;
	bool stopped = true;

	mutex_lock(&sched_lock);
	s->registered = false;
	list_del_init(&s->node);
	if (s->slot >= 0) {
		spin_lock_irqsave(&reg_lock, flags);
		stopped = jobs_drop(s->slot);
		wr(SLOT(s->slot, SLOT_TERMINATE), 1);
		stopped &= reads_zero(SLOT(s->slot, SLOT_TERMINATE));
		slot_give_back(s, stopped);
		spin_unlock_irqrestore(&reg_lock, flags);
		if (!stopped)
			pr_err("mve: a session does not stop, its slot is lost\n");
		switch_in_queued();
	}
	mutex_unlock(&sched_lock);
	return stopped;
}

/* Puts the session in the engine, waiting a moment for a slot. False if it did
 * not get one: it stays queued. Runs its callbacks. */
bool mve_sched_execute(struct mve_sched *s)
{
	mutex_lock(&sched_lock);
	if (!s->registered) {
		mutex_unlock(&sched_lock);
		return false;
	}
	serve(s);
	if (s->slot < 0 || !executing(s->slot))
		queue_session(s);
	if (slot_wanted)
		switch_out_done();
	else
		switch_in_queued();
	if (!s->entered)
		switch_out_done();
	mutex_unlock(&sched_lock);
	if (!wait_event_timeout(s->in_engine, ACCESS_ONCE(s->entered),
				msecs_to_jiffies(15)))
		return false;
	mve_hw_signal(s);
	return true;
}

/* Tells the session's firmware to look at its queues */
void mve_hw_signal(struct mve_sched *s)
{
	unsigned long flags;

	spin_lock_irqsave(&reg_lock, flags);
	if (s->slot >= 0)
		wr(SLOT(s->slot, SLOT_SIGNAL), 1);
	spin_unlock_irqrestore(&reg_lock, flags);
}

void mve_hw_flush_tlb(struct mve_sched *s)
{
	unsigned long flags;

	spin_lock_irqsave(&reg_lock, flags);
	if (s->slot >= 0)
		wr(SLOT(s->slot, SLOT_FLUSH_TLB), 0);
	spin_unlock_irqrestore(&reg_lock, flags);
}

int mve_hw_init(void)
{
	u32 none = 0;
	int i, ret;

	if (!request_mem_region(MVE_BASE, MVE_SIZE, "open_mve")) {
		pr_err("mve: the registers are taken: is mve_rsrc.ko loaded?\n");
		return -EBUSY;
	}
	ret = -ENOMEM;
	regs = ioremap(MVE_BASE, MVE_SIZE);
	if (!regs)
		goto no_map;
	version = rd(REG_VERSION);
	ncores = rd(REG_NCORES);
	nslots = rd(REG_NSLOTS);
	fuse = rd(REG_FUSE);
	ret = -ENODEV;
	if (version >> 16 != 0x5655 || ncores < 1 || ncores > 8 || nslots < 1) {
		pr_err("mve: no Mali-V550 (version %08x, %d cores, %d slots)\n",
		       version, ncores, nslots);
		goto no_engine;
	}
	nslots = min(nslots, MAX_SLOTS);
	for (i = 0; i < ncores; i++)
		none = none << 4 | NO_SLOT;
	wr(REG_RESET, 1);
	for (i = 0; i < 1000 && rd(REG_RUNNING) != none; i++)
		udelay(10);
	if (i == 1000) {
		pr_err("mve: the engine does not reset\n");
		goto no_engine;
	}
	wr(REG_FORCE_CLOCK, 0);

	ret = -ENOMEM;
	irq_wq = alloc_workqueue("mve", WQ_MEM_RECLAIM, 1);
	if (!irq_wq)
		goto no_engine;
	ret = request_irq(MVE_IRQ, irq_handler, IRQF_SHARED, "open_mve", &regs);
	if (ret) {
		pr_err("mve: no interrupt %d: %d\n", MVE_IRQ, ret);
		goto no_irq;
	}
	pr_info("mve: version %08x, %d core(s), %d slots\n", version, ncores,
		nslots);
	return 0;
no_irq:
	destroy_workqueue(irq_wq);
no_engine:
	iounmap(regs);
no_map:
	release_mem_region(MVE_BASE, MVE_SIZE);
	return ret;
}

/* no session is left */
void mve_hw_exit(void)
{
	free_irq(MVE_IRQ, &regs);
	destroy_workqueue(irq_wq);
	iounmap(regs);
	release_mem_region(MVE_BASE, MVE_SIZE);
}
