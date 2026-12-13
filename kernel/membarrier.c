/*
 * membarrier(2) for the j13g 3.10 kernel, after Linux 4.3-5.10
 * kernel/sched/membarrier.c.
 *
 * Every command is implemented. Registration is recorded per process, but
 * the expedited commands interrupt all online CPUs (not only the ones
 * running the caller's threads): this kernel has no lockless view of
 * rq->curr->mm, and with at most four CPUs the extra IPIs cost little. An
 * exception return is context synchronizing on ARM, so the SYNC_CORE
 * variants need nothing more than the IPI.
 */

#include <linux/syscalls.h>
#include <linux/sched.h>
#include <linux/smp.h>
#include <linux/cpu.h>
#include <linux/rcupdate.h>
#include <linux/mm_types.h>

enum {
	MEMBARRIER_CMD_QUERY				= 0,
	MEMBARRIER_CMD_GLOBAL				= (1 << 0),
	MEMBARRIER_CMD_GLOBAL_EXPEDITED			= (1 << 1),
	MEMBARRIER_CMD_REGISTER_GLOBAL_EXPEDITED	= (1 << 2),
	MEMBARRIER_CMD_PRIVATE_EXPEDITED		= (1 << 3),
	MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED	= (1 << 4),
	MEMBARRIER_CMD_PRIVATE_EXPEDITED_SYNC_CORE	= (1 << 5),
	MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED_SYNC_CORE = (1 << 6),
	MEMBARRIER_CMD_PRIVATE_EXPEDITED_RSEQ		= (1 << 7),
	MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED_RSEQ	= (1 << 8),
};

#define MEMBARRIER_CMD_FLAG_CPU	(1U << 0)

/* rseq is not available on this kernel, so its commands are not offered. */
#define MEMBARRIER_CMD_BITMASK						\
	(MEMBARRIER_CMD_GLOBAL | MEMBARRIER_CMD_GLOBAL_EXPEDITED |	\
	 MEMBARRIER_CMD_REGISTER_GLOBAL_EXPEDITED |			\
	 MEMBARRIER_CMD_PRIVATE_EXPEDITED |				\
	 MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED |			\
	 MEMBARRIER_CMD_PRIVATE_EXPEDITED_SYNC_CORE |			\
	 MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED_SYNC_CORE)

/* Per-process registration state, kept in the mm (see mm_types.h). */
#define MEMBARRIER_STATE_PRIVATE_EXPEDITED	(1U << 0)
#define MEMBARRIER_STATE_GLOBAL_EXPEDITED	(1U << 1)
#define MEMBARRIER_STATE_PRIVATE_SYNC_CORE	(1U << 2)

static void ipi_mb(void *info)
{
	smp_mb();	/* IPIs should be serializing but paranoid. */
}

static void membarrier_ipi_all(void)
{
	smp_mb();	/* system call entry is not a mb. */
	/* Runs ipi_mb() on every other online CPU and waits for them. */
	smp_call_function(ipi_mb, NULL, 1);
	smp_mb();	/* exit from system call is not a mb */
}

static int membarrier_expedited(unsigned int need_state)
{
	struct mm_struct *mm = current->mm;

	if (!(ACCESS_ONCE(mm->membarrier_state) & need_state))
		return -EPERM;
	if (num_online_cpus() == 1)
		return 0;
	preempt_disable();
	membarrier_ipi_all();
	preempt_enable();
	return 0;
}

static int membarrier_register(unsigned int state)
{
	struct mm_struct *mm = current->mm;
	unsigned int old;

	do {
		old = ACCESS_ONCE(mm->membarrier_state);
		if ((old & state) == state)
			return 0;
	} while (cmpxchg(&mm->membarrier_state, old, old | state) != old);
	/* Make the registration visible before later expedited calls. */
	synchronize_sched();
	return 0;
}

SYSCALL_DEFINE3(membarrier, int, cmd, unsigned int, flags, int, cpu_id)
{
	if (flags & ~MEMBARRIER_CMD_FLAG_CPU)
		return -EINVAL;
	if (flags && cmd != MEMBARRIER_CMD_PRIVATE_EXPEDITED &&
	    cmd != MEMBARRIER_CMD_PRIVATE_EXPEDITED_SYNC_CORE)
		return -EINVAL;
	if ((flags & MEMBARRIER_CMD_FLAG_CPU) &&
	    (cpu_id < 0 || cpu_id >= nr_cpu_ids))
		return -EINVAL;

	switch (cmd) {
	case MEMBARRIER_CMD_QUERY:
		return MEMBARRIER_CMD_BITMASK;
	case MEMBARRIER_CMD_GLOBAL:
		/* MEMBARRIER_CMD_GLOBAL is not compatible with nohz_full. */
		if (num_online_cpus() > 1)
			synchronize_sched();
		return 0;
	case MEMBARRIER_CMD_GLOBAL_EXPEDITED:
		if (num_online_cpus() > 1) {
			preempt_disable();
			membarrier_ipi_all();
			preempt_enable();
		}
		return 0;
	case MEMBARRIER_CMD_REGISTER_GLOBAL_EXPEDITED:
		return membarrier_register(MEMBARRIER_STATE_GLOBAL_EXPEDITED);
	case MEMBARRIER_CMD_PRIVATE_EXPEDITED:
		return membarrier_expedited(MEMBARRIER_STATE_PRIVATE_EXPEDITED);
	case MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED:
		return membarrier_register(MEMBARRIER_STATE_PRIVATE_EXPEDITED);
	case MEMBARRIER_CMD_PRIVATE_EXPEDITED_SYNC_CORE:
		return membarrier_expedited(MEMBARRIER_STATE_PRIVATE_SYNC_CORE);
	case MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED_SYNC_CORE:
		return membarrier_register(MEMBARRIER_STATE_PRIVATE_SYNC_CORE);
	default:
		return -EINVAL;
	}
}
