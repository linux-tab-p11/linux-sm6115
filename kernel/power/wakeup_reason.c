// SPDX-License-Identifier: GPL-2.0
/*
 * Why and for how long the system last slept, in /sys/kernel/wakeup_reasons,
 * in the format of the Android Common Kernel that Android's suspend service
 * reads:
 *
 *  - last_resume_reason: "<irq> <name>" for the IRQ that woke the system up,
 *    or "Abort: <wakeup source>" when the suspend did not happen;
 *  - last_suspend_time: "<overhead> <sleep>", in seconds: the time spent
 *    suspending and resuming, and the time spent asleep.
 */

#include <linux/init.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>

#define WAKEUP_REASON_LEN	256

static DEFINE_MUTEX(wakeup_reason_lock);
static char resume_reason[WAKEUP_REASON_LEN];
static ktime_t suspend_overhead, suspend_sleep;
static ktime_t prepare_mono, prepare_boot;

static void wakeup_reason_of_irq(char *buf, size_t len, unsigned int irq)
{
	struct irq_desc *desc = irq_to_desc(irq);
	const char *name = NULL;
	unsigned long flags;

	if (desc) {
		raw_spin_lock_irqsave(&desc->lock, flags);
		if (desc->action && desc->action->name)
			name = desc->action->name;
		else if (desc->name)
			name = desc->name;
		scnprintf(buf, len, "%u %s\n", irq, name ?: "unknown");
		raw_spin_unlock_irqrestore(&desc->lock, flags);
	} else {
		scnprintf(buf, len, "%u unknown\n", irq);
	}
}

static int wakeup_reason_pm_event(struct notifier_block *nb,
				  unsigned long event, void *unused)
{
	char reason[WAKEUP_REASON_LEN] = "";
	char ws[WAKEUP_REASON_LEN];
	ktime_t mono, sleep;
	unsigned int irq;

	switch (event) {
	case PM_SUSPEND_PREPARE:
		prepare_mono = ktime_get();
		prepare_boot = ktime_get_boottime();
		break;
	case PM_POST_SUSPEND:
		/* The monotonic clock stops while asleep, the boot time does not */
		mono = ktime_sub(ktime_get(), prepare_mono);
		sleep = ktime_sub(ktime_sub(ktime_get_boottime(), prepare_boot),
				  mono);
		if (sleep < 0)
			sleep = 0;

		irq = pm_wakeup_irq();
		if (irq)
			wakeup_reason_of_irq(reason, sizeof(reason), irq);
		else if (!sleep && !pm_get_active_wakeup_source(ws, sizeof(ws)))
			scnprintf(reason, sizeof(reason), "Abort: %s\n", ws);

		mutex_lock(&wakeup_reason_lock);
		strscpy(resume_reason, reason, sizeof(resume_reason));
		suspend_overhead = mono;
		suspend_sleep = sleep;
		mutex_unlock(&wakeup_reason_lock);
		break;
	}

	return NOTIFY_DONE;
}

static struct notifier_block wakeup_reason_pm_nb = {
	.notifier_call = wakeup_reason_pm_event,
};

static ssize_t last_resume_reason_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	ssize_t len;

	mutex_lock(&wakeup_reason_lock);
	len = sysfs_emit(buf, "%s", resume_reason);
	mutex_unlock(&wakeup_reason_lock);

	return len;
}

static ssize_t last_suspend_time_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	struct timespec64 overhead, sleep;

	mutex_lock(&wakeup_reason_lock);
	overhead = ktime_to_timespec64(suspend_overhead);
	sleep = ktime_to_timespec64(suspend_sleep);
	mutex_unlock(&wakeup_reason_lock);

	return sysfs_emit(buf, "%llu.%09lu %llu.%09lu\n",
			  (unsigned long long)overhead.tv_sec, overhead.tv_nsec,
			  (unsigned long long)sleep.tv_sec, sleep.tv_nsec);
}

static struct kobj_attribute last_resume_reason_attr = __ATTR_RO(last_resume_reason);
static struct kobj_attribute last_suspend_time_attr = __ATTR_RO(last_suspend_time);

static struct attribute *wakeup_reason_attrs[] = {
	&last_resume_reason_attr.attr,
	&last_suspend_time_attr.attr,
	NULL,
};

static const struct attribute_group wakeup_reason_group = {
	.attrs = wakeup_reason_attrs,
};

static int __init wakeup_reason_init(void)
{
	struct kobject *kobj;
	int ret;

	kobj = kobject_create_and_add("wakeup_reasons", kernel_kobj);
	if (!kobj)
		return -ENOMEM;

	ret = sysfs_create_group(kobj, &wakeup_reason_group);
	if (ret) {
		kobject_put(kobj);
		return ret;
	}

	return register_pm_notifier(&wakeup_reason_pm_nb);
}
late_initcall(wakeup_reason_init);
