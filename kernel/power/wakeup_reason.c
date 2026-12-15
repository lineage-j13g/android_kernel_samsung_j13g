/*
 * kernel/power/wakeup_reason.c
 *
 * Logs the reasons which caused the kernel to resume from
 * the suspend mode.
 *
 * Backported to the 3.10 SC8830 kernel from the Android common kernel
 * (android-4.9: last_resume_reason and last_suspend_time), for Android's
 * SystemSuspend service.
 *
 * Copyright (C) 2014 Google, Inc.
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 */

#include <linux/wakeup_reason.h>
#include <linux/kernel.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/init.h>
#include <linux/spinlock.h>
#include <linux/notifier.h>
#include <linux/suspend.h>
#include <linux/ktime.h>

#define MAX_WAKEUP_REASON_IRQS 32
#define MAX_SUSPEND_ABORT_LEN 256

static int irq_list[MAX_WAKEUP_REASON_IRQS];
static int irqcount;
static bool suspend_abort;
static char abort_reason[MAX_SUSPEND_ABORT_LEN];
static bool capture_reasons;
static DEFINE_SPINLOCK(resume_reason_lock);

static ktime_t last_monotime;	/* monotonic time before last suspend */
static ktime_t curr_monotime;	/* monotonic time after last suspend */
static ktime_t last_stime;	/* boottime before last suspend */
static ktime_t curr_stime;	/* boottime after last suspend */

static ssize_t last_resume_reason_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	int irq_no, buf_offset = 0;
	struct irq_desc *desc;
	unsigned long flags;

	spin_lock_irqsave(&resume_reason_lock, flags);
	if (suspend_abort) {
		buf_offset = scnprintf(buf, PAGE_SIZE, "Abort: %s\n",
				       abort_reason);
	} else {
		for (irq_no = 0; irq_no < irqcount; irq_no++) {
			desc = irq_to_desc(irq_list[irq_no]);
			if (desc && desc->action && desc->action->name)
				buf_offset += scnprintf(buf + buf_offset,
						PAGE_SIZE - buf_offset, "%d %s\n",
						irq_list[irq_no],
						desc->action->name);
			else
				buf_offset += scnprintf(buf + buf_offset,
						PAGE_SIZE - buf_offset, "%d\n",
						irq_list[irq_no]);
		}
	}
	spin_unlock_irqrestore(&resume_reason_lock, flags);
	return buf_offset;
}

static ssize_t last_suspend_time_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	struct timespec sleep_time;
	struct timespec total_time;
	struct timespec suspend_resume_time;

	/*
	 * total_time is calculated from monotonic boottimes (which include
	 * the time spent in suspend); suspend_resume_time from monotonic time,
	 * which does not. Their difference is the time spent asleep.
	 */
	total_time = ktime_to_timespec(ktime_sub(curr_stime, last_stime));
	suspend_resume_time = ktime_to_timespec(ktime_sub(curr_monotime,
							  last_monotime));
	sleep_time = timespec_sub(total_time, suspend_resume_time);

	/* Export suspend_resume_time and sleep_time in pair here. */
	return sprintf(buf, "%lu.%09lu %lu.%09lu\n",
		       suspend_resume_time.tv_sec, suspend_resume_time.tv_nsec,
		       sleep_time.tv_sec, sleep_time.tv_nsec);
}

static struct kobj_attribute resume_reason = __ATTR_RO(last_resume_reason);
static struct kobj_attribute suspend_time = __ATTR_RO(last_suspend_time);

static struct attribute *attrs[] = {
	&resume_reason.attr,
	&suspend_time.attr,
	NULL,
};
static struct attribute_group attr_group = {
	.attrs = attrs,
};

/*
 * Logs the wake-up IRQ of a resume (called by the platform's suspend code
 * with the hardware's pending interrupts).
 */
void log_wakeup_reason(int irq)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&resume_reason_lock, flags);
	if (!capture_reasons || suspend_abort) {
		spin_unlock_irqrestore(&resume_reason_lock, flags);
		return;
	}
	for (i = 0; i < irqcount; i++)
		if (irq_list[i] == irq)
			goto out;
	if (irqcount == MAX_WAKEUP_REASON_IRQS) {
		printk(KERN_WARNING "Resume caused by more than %d IRQs\n",
				MAX_WAKEUP_REASON_IRQS);
		goto out;
	}
	irq_list[irqcount++] = irq;
out:
	spin_unlock_irqrestore(&resume_reason_lock, flags);
}

void log_suspend_abort_reason(const char *fmt, ...)
{
	unsigned long flags;
	va_list args;

	spin_lock_irqsave(&resume_reason_lock, flags);

	/* Suspend abort reason has already been logged. */
	if (suspend_abort) {
		spin_unlock_irqrestore(&resume_reason_lock, flags);
		return;
	}

	suspend_abort = true;
	va_start(args, fmt);
	vsnprintf(abort_reason, MAX_SUSPEND_ABORT_LEN, fmt, args);
	va_end(args);
	spin_unlock_irqrestore(&resume_reason_lock, flags);
}

/* Detects a suspend and clears all the previous wake up reasons. */
static int wakeup_reason_pm_event(struct notifier_block *notifier,
		unsigned long pm_event, void *unused)
{
	unsigned long flags;

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&resume_reason_lock, flags);
		irqcount = 0;
		suspend_abort = false;
		capture_reasons = true;
		spin_unlock_irqrestore(&resume_reason_lock, flags);
		/* monotonic time since boot */
		last_monotime = ktime_get();
		/* monotonic time since boot including the time spent in suspend */
		last_stime = ktime_get_boottime();
		break;
	case PM_POST_SUSPEND:
		spin_lock_irqsave(&resume_reason_lock, flags);
		capture_reasons = false;
		spin_unlock_irqrestore(&resume_reason_lock, flags);
		/* monotonic time since boot */
		curr_monotime = ktime_get();
		/* monotonic time since boot including the time spent in suspend */
		curr_stime = ktime_get_boottime();
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block wakeup_reason_pm_notifier_block = {
	.notifier_call = wakeup_reason_pm_event,
};

/* Initializes the sysfs parameter that registers the pm_event notifier. */
static int __init wakeup_reason_init(void)
{
	struct kobject *wakeup_reason;
	int retval;

	retval = register_pm_notifier(&wakeup_reason_pm_notifier_block);
	if (retval)
		printk(KERN_WARNING "[%s] failed to register PM notifier %d\n",
				__func__, retval);

	wakeup_reason = kobject_create_and_add("wakeup_reasons", kernel_kobj);
	if (!wakeup_reason) {
		printk(KERN_WARNING "[%s] failed to create a sysfs kobject\n",
				__func__);
		return 1;
	}
	retval = sysfs_create_group(wakeup_reason, &attr_group);
	if (retval) {
		kobject_put(wakeup_reason);
		printk(KERN_WARNING "[%s] failed to create a sysfs group %d\n",
				__func__, retval);
	}
	return 0;
}

late_initcall(wakeup_reason_init);
