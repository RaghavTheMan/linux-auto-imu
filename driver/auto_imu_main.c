// SPDX-License-Identifier: GPL-2.0
/*
 * linux-auto-imu — Virtual 6-Axis Automotive IMU Platform & Character Driver
 *
 * Implements:
 *   - Dual-mode platform_driver (of_match_table + PROPERTY_ENTRY_U32 fallback)
 *   - Disconnect-safe embedded struct device + cdev_device_add/del lifetime
 *   - evdev-style per-open() kfifo fan-out (max 16 clients, drop-newest policy)
 *   - 4-level lock hierarchy:
 *       read_mutex (L1) -> cfg_mutex (L2) -> clients_lock (L3) -> fifo_lock (L4)
 */

#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/idr.h>
#include <linux/init.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <uapi/auto_imu.h>
#include "auto_imu_synth.h"

static_assert(sizeof(struct auto_imu_sample) == 32);
static_assert(sizeof(struct auto_imu_config) == 32);
static_assert(sizeof(struct auto_imu_client_stats) == 32);

#define AUTO_IMU_MAX_DEVICES		16
#define AUTO_IMU_READ_BATCH_MAX		64U

static bool create_virtual_dev = true;
module_param(create_virtual_dev, bool, 0444);
MODULE_PARM_DESC(create_virtual_dev,
		 "Register default virtual platform device (default: true)");

static unsigned int default_rate_hz = AUTO_IMU_DEFAULT_RATE_HZ;
module_param(default_rate_hz, uint, 0444);
MODULE_PARM_DESC(default_rate_hz,
		 "Default sampling rate in Hz (50..1000, default: 200)");

static unsigned int default_profile = AUTO_IMU_PROFILE_IDLE;
module_param(default_profile, uint, 0444);
MODULE_PARM_DESC(default_profile,
		 "Default waveform profile index (0..4, default: 0=idle)");

static unsigned int default_noise_level = 5;
module_param(default_noise_level, uint, 0444);
MODULE_PARM_DESC(default_noise_level,
		 "Default synthetic noise level (0..100, default: 5)");

struct auto_imu_dev {
	struct device dev;
	struct cdev cdev;
	int minor;

	struct mutex cfg_mutex;		/* L2: config, removed, timer start/cancel */
	struct auto_imu_config cfg;
	bool removed;
	bool streaming;
	ktime_t period_ns;
	struct hrtimer timer;
	struct auto_imu_synth_state synth;

	spinlock_t clients_lock;	/* L3 (irqsave): clients list & telemetry */
	struct list_head clients;
	unsigned int active_clients;
	u64 seq;
	u64 total_samples;
	u64 total_overruns;
};

struct auto_imu_client {
	struct auto_imu_dev *idev;
	struct list_head node;

	struct mutex read_mutex;	/* L1: serializes read() & FLUSH */
	spinlock_t fifo_lock;		/* L4 (irqsave): kfifo & per-client stats */
	wait_queue_head_t wq;
	DECLARE_KFIFO(fifo, struct auto_imu_sample, AUTO_IMU_CLIENT_FIFO_CAP);
	struct auto_imu_sample bounce_buf[AUTO_IMU_READ_BATCH_MAX];

	u64 enqueued;
	u64 read_samples;
	u64 overruns;
};

static dev_t auto_imu_devt;
static struct class *auto_imu_class;
static DEFINE_IDA(auto_imu_minor_ida);
static struct platform_device *auto_imu_virt_pdev;

static const char * const auto_imu_profile_names[AUTO_IMU_PROFILE_MAX] = {
	[AUTO_IMU_PROFILE_IDLE]		= "idle",
	[AUTO_IMU_PROFILE_CONST_ACCEL]	= "const_accel",
	[AUTO_IMU_PROFILE_CORNERING]	= "cornering",
	[AUTO_IMU_PROFILE_VIBRATION]	= "vibration",
	[AUTO_IMU_PROFILE_HARD_BRAKE]	= "hard_brake",
};

static ktime_t auto_imu_rate_to_period(u32 rate_hz)
{
	return ns_to_ktime(div_u64(NSEC_PER_SEC, rate_hz));
}

static bool auto_imu_config_valid(const struct auto_imu_config *cfg)
{
	if (cfg->rate_hz < AUTO_IMU_MIN_RATE_HZ ||
	    cfg->rate_hz > AUTO_IMU_MAX_RATE_HZ)
		return false;
	if (cfg->accel_range_idx >= AUTO_IMU_ACCEL_RANGE_MAX)
		return false;
	if (cfg->gyro_range_idx >= AUTO_IMU_GYRO_RANGE_MAX)
		return false;
	if (cfg->profile >= AUTO_IMU_PROFILE_MAX)
		return false;
	if (cfg->fault_mask & ~AUTO_IMU_FAULT_VALID_MASK)
		return false;
	if (cfg->noise_level > AUTO_IMU_MAX_NOISE_LEVEL)
		return false;
	if (cfg->reserved[0] != 0U || cfg->reserved[1] != 0U)
		return false;
	return true;
}

static unsigned int auto_imu_client_fifo_len(struct auto_imu_client *client)
{
	unsigned long flags;
	unsigned int len;

	spin_lock_irqsave(&client->fifo_lock, flags);
	len = kfifo_len(&client->fifo);
	spin_unlock_irqrestore(&client->fifo_lock, flags);

	return len;
}

/*
 * Caller must hold idev->cfg_mutex (L2) and have validated new_cfg.
 * Never calls hrtimer_cancel() while holding any spinlock.
 */
static void auto_imu_apply_config_locked(struct auto_imu_dev *idev,
					 const struct auto_imu_config *new_cfg)
{
	unsigned long flags;
	bool rate_changed;
	bool was_streaming;
	bool need_restart = false;
	ktime_t new_period;

	lockdep_assert_held(&idev->cfg_mutex);

	rate_changed = (new_cfg->rate_hz != idev->cfg.rate_hz);
	new_period = auto_imu_rate_to_period(new_cfg->rate_hz);

	spin_lock_irqsave(&idev->clients_lock, flags);
	was_streaming = idev->streaming && !idev->removed;
	if (rate_changed && was_streaming)
		idev->streaming = false;
	if (!rate_changed)
		idev->cfg = *new_cfg;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	if (!rate_changed)
		return;

	if (was_streaming)
		hrtimer_cancel(&idev->timer);

	spin_lock_irqsave(&idev->clients_lock, flags);
	idev->cfg = *new_cfg;
	idev->period_ns = new_period;
	if (was_streaming && !idev->removed && idev->active_clients > 0) {
		idev->streaming = true;
		need_restart = true;
	}
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	if (need_restart)
		hrtimer_start(&idev->timer, new_period, HRTIMER_MODE_REL);
}

static enum hrtimer_restart auto_imu_timer_cb(struct hrtimer *timer)
{
	struct auto_imu_dev *idev = container_of(timer, struct auto_imu_dev, timer);
	struct auto_imu_sample sample;
	struct auto_imu_client *client;
	unsigned long cflags;
	unsigned long fflags;
	ktime_t period;

	spin_lock_irqsave(&idev->clients_lock, cflags);
	if (idev->removed || !idev->streaming) {
		spin_unlock_irqrestore(&idev->clients_lock, cflags);
		return HRTIMER_NORESTART;
	}

	sample.timestamp_ns = ktime_get_ns();
	sample.seq = ++idev->seq;
	auto_imu_synth_next(&idev->synth, &idev->cfg, &sample);
	idev->total_samples++;
	period = idev->period_ns;

	list_for_each_entry(client, &idev->clients, node) {
		bool pushed = false;

		spin_lock_irqsave(&client->fifo_lock, fflags);
		if (kfifo_is_full(&client->fifo)) {
			/* Drop-newest policy: preserve older buffered samples */
			client->overruns++;
			idev->total_overruns++;
		} else {
			kfifo_put(&client->fifo, sample);
			client->enqueued++;
			pushed = true;
		}
		spin_unlock_irqrestore(&client->fifo_lock, fflags);

		if (pushed)
			wake_up_interruptible(&client->wq);
	}

	/* Prevent QEMU TCG catch-up storms after host scheduling pauses */
	hrtimer_forward_now(timer, period);
	spin_unlock_irqrestore(&idev->clients_lock, cflags);

	return HRTIMER_RESTART;
}

static int auto_imu_open(struct inode *inode, struct file *filp)
{
	struct auto_imu_dev *idev = container_of(inode->i_cdev,
						 struct auto_imu_dev, cdev);
	struct auto_imu_client *client;
	unsigned long flags;
	ktime_t period;
	bool need_start = false;
	int ret;

	client = kvzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	client->idev = idev;
	mutex_init(&client->read_mutex);
	spin_lock_init(&client->fifo_lock);
	init_waitqueue_head(&client->wq);
	INIT_KFIFO(client->fifo);

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		ret = -ENODEV;
		goto err_unlock;
	}

	spin_lock_irqsave(&idev->clients_lock, flags);
	if (idev->active_clients >= AUTO_IMU_MAX_CLIENTS) {
		spin_unlock_irqrestore(&idev->clients_lock, flags);
		ret = -EBUSY;
		goto err_unlock;
	}
	list_add_tail(&client->node, &idev->clients);
	idev->active_clients++;
	period = idev->period_ns;
	if (!idev->streaming) {
		idev->streaming = true;
		need_start = true;
	}
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	get_device(&idev->dev);

	if (need_start)
		hrtimer_start(&idev->timer, period, HRTIMER_MODE_REL);

	mutex_unlock(&idev->cfg_mutex);

	filp->private_data = client;
	return nonseekable_open(inode, filp);

err_unlock:
	mutex_unlock(&idev->cfg_mutex);
	kvfree(client);
	return ret;
}

static int auto_imu_release(struct inode *inode, struct file *filp)
{
	struct auto_imu_client *client = filp->private_data;
	struct auto_imu_dev *idev;
	unsigned long flags;
	bool need_stop = false;

	if (!client)
		return 0;

	idev = client->idev;

	mutex_lock(&idev->cfg_mutex);
	spin_lock_irqsave(&idev->clients_lock, flags);
	list_del(&client->node);
	if (idev->active_clients > 0)
		idev->active_clients--;
	if (idev->active_clients == 0 && idev->streaming) {
		idev->streaming = false;
		need_stop = true;
	}
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	if (need_stop)
		hrtimer_cancel(&idev->timer);
	mutex_unlock(&idev->cfg_mutex);

	kvfree(client);
	put_device(&idev->dev);
	return 0;
}

static ssize_t auto_imu_read(struct file *filp, char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct auto_imu_client *client = filp->private_data;
	struct auto_imu_dev *idev = client->idev;
	size_t max_samples;
	size_t total_copied = 0;
	ssize_t ret = 0;

	if (count < sizeof(struct auto_imu_sample))
		return -EINVAL;

	max_samples = count / sizeof(struct auto_imu_sample);

	if (mutex_lock_interruptible(&client->read_mutex))
		return -ERESTARTSYS;

	while (total_copied < max_samples) {
		unsigned long flags;
		unsigned int batch;
		unsigned int popped;
		size_t bytes;
		int wait_rc;

		if (auto_imu_client_fifo_len(client) == 0U) {
			if (total_copied > 0U)
				break;
			if (READ_ONCE(idev->removed)) {
				ret = -ENODEV;
				goto out_unlock;
			}
			if (filp->f_flags & O_NONBLOCK) {
				ret = -EAGAIN;
				goto out_unlock;
			}

			wait_rc = wait_event_interruptible(
				client->wq,
				READ_ONCE(idev->removed) ||
				auto_imu_client_fifo_len(client) > 0U);
			if (wait_rc) {
				ret = wait_rc;
				goto out_unlock;
			}

			if (READ_ONCE(idev->removed) &&
			    auto_imu_client_fifo_len(client) == 0U) {
				ret = -ENODEV;
				goto out_unlock;
			}
		}

		batch = min_t(size_t, max_samples - total_copied,
			      AUTO_IMU_READ_BATCH_MAX);

		spin_lock_irqsave(&client->fifo_lock, flags);
		popped = kfifo_out(&client->fifo, client->bounce_buf, batch);
		spin_unlock_irqrestore(&client->fifo_lock, flags);

		if (popped == 0U)
			continue;

		bytes = (size_t)popped * sizeof(struct auto_imu_sample);
		if (copy_to_user(buf + total_copied * sizeof(struct auto_imu_sample),
				 client->bounce_buf, bytes)) {
			if (total_copied == 0U)
				ret = -EFAULT;
			else
				ret = (ssize_t)(total_copied * sizeof(struct auto_imu_sample));
			goto out_unlock;
		}

		spin_lock_irqsave(&client->fifo_lock, flags);
		client->read_samples += popped;
		spin_unlock_irqrestore(&client->fifo_lock, flags);

		total_copied += popped;

		if (popped < batch)
			break;
	}

	ret = (ssize_t)(total_copied * sizeof(struct auto_imu_sample));

out_unlock:
	mutex_unlock(&client->read_mutex);
	return ret;
}

static __poll_t auto_imu_poll(struct file *filp, poll_table *wait)
{
	struct auto_imu_client *client = filp->private_data;
	struct auto_imu_dev *idev = client->idev;
	__poll_t mask = 0;

	poll_wait(filp, &client->wq, wait);

	if (READ_ONCE(idev->removed))
		mask |= EPOLLHUP | EPOLLERR;

	if (auto_imu_client_fifo_len(client) > 0U)
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static long auto_imu_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct auto_imu_client *client = filp->private_data;
	struct auto_imu_dev *idev = client->idev;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case AUTO_IMU_IOC_GET_CONFIG: {
		struct auto_imu_config cfg_reply;

		memset(&cfg_reply, 0, sizeof(cfg_reply));
		mutex_lock(&idev->cfg_mutex);
		if (idev->removed) {
			mutex_unlock(&idev->cfg_mutex);
			return -ENODEV;
		}
		cfg_reply = idev->cfg;
		mutex_unlock(&idev->cfg_mutex);

		if (copy_to_user(uarg, &cfg_reply, sizeof(cfg_reply)))
			return -EFAULT;
		return 0;
	}

	case AUTO_IMU_IOC_SET_CONFIG: {
		struct auto_imu_config new_cfg;

		if (copy_from_user(&new_cfg, uarg, sizeof(new_cfg)))
			return -EFAULT;
		if (!auto_imu_config_valid(&new_cfg))
			return -EINVAL;

		mutex_lock(&idev->cfg_mutex);
		if (idev->removed) {
			mutex_unlock(&idev->cfg_mutex);
			return -ENODEV;
		}
		auto_imu_apply_config_locked(idev, &new_cfg);
		mutex_unlock(&idev->cfg_mutex);
		return 0;
	}

	case AUTO_IMU_IOC_GET_CLIENT_STATS: {
		struct auto_imu_client_stats stats;
		unsigned long flags;

		if (READ_ONCE(idev->removed))
			return -ENODEV;

		memset(&stats, 0, sizeof(stats));
		spin_lock_irqsave(&client->fifo_lock, flags);
		stats.enqueued = client->enqueued;
		stats.read_samples = client->read_samples;
		stats.overruns = client->overruns;
		stats.fifo_used = kfifo_len(&client->fifo);
		stats.fifo_cap = kfifo_size(&client->fifo);
		spin_unlock_irqrestore(&client->fifo_lock, flags);

		if (copy_to_user(uarg, &stats, sizeof(stats)))
			return -EFAULT;
		return 0;
	}

	case AUTO_IMU_IOC_FLUSH: {
		unsigned long flags;

		if (mutex_lock_interruptible(&client->read_mutex))
			return -ERESTARTSYS;
		if (READ_ONCE(idev->removed)) {
			mutex_unlock(&client->read_mutex);
			return -ENODEV;
		}
		spin_lock_irqsave(&client->fifo_lock, flags);
		kfifo_reset(&client->fifo);
		spin_unlock_irqrestore(&client->fifo_lock, flags);
		mutex_unlock(&client->read_mutex);
		return 0;
	}

	case AUTO_IMU_IOC_INJECT_FAULT: {
		__u32 fault_mask;
		struct auto_imu_config new_cfg;

		if (copy_from_user(&fault_mask, uarg, sizeof(fault_mask)))
			return -EFAULT;
		if (fault_mask & ~AUTO_IMU_FAULT_VALID_MASK)
			return -EINVAL;

		mutex_lock(&idev->cfg_mutex);
		if (idev->removed) {
			mutex_unlock(&idev->cfg_mutex);
			return -ENODEV;
		}
		new_cfg = idev->cfg;
		new_cfg.fault_mask = fault_mask;
		auto_imu_apply_config_locked(idev, &new_cfg);
		mutex_unlock(&idev->cfg_mutex);
		return 0;
	}

	case AUTO_IMU_IOC_RESET_STATS: {
		struct auto_imu_client *c;
		unsigned long cflags;
		unsigned long fflags;

		mutex_lock(&idev->cfg_mutex);
		if (idev->removed) {
			mutex_unlock(&idev->cfg_mutex);
			return -ENODEV;
		}
		spin_lock_irqsave(&idev->clients_lock, cflags);
		idev->total_samples = 0;
		idev->total_overruns = 0;
		list_for_each_entry(c, &idev->clients, node) {
			spin_lock_irqsave(&c->fifo_lock, fflags);
			c->enqueued = 0;
			c->read_samples = 0;
			c->overruns = 0;
			spin_unlock_irqrestore(&c->fifo_lock, fflags);
		}
		spin_unlock_irqrestore(&idev->clients_lock, cflags);
		mutex_unlock(&idev->cfg_mutex);
		return 0;
	}

	default:
		return -ENOTTY;
	}
}

static const struct file_operations auto_imu_fops = {
	.owner		= THIS_MODULE,
	.open		= auto_imu_open,
	.release	= auto_imu_release,
	.read		= auto_imu_read,
	.poll		= auto_imu_poll,
	.unlocked_ioctl	= auto_imu_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

/* --- Sysfs attributes (attached via dev.groups before cdev_device_add) --- */

static ssize_t rate_hz_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 val;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	val = idev->cfg.rate_hz;
	mutex_unlock(&idev->cfg_mutex);

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t rate_hz_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val < AUTO_IMU_MIN_RATE_HZ || val > AUTO_IMU_MAX_RATE_HZ)
		return -EINVAL;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.rate_hz = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(rate_hz);

static ssize_t accel_range_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 val;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	val = idev->cfg.accel_range_idx;
	mutex_unlock(&idev->cfg_mutex);

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t accel_range_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val >= AUTO_IMU_ACCEL_RANGE_MAX)
		return -EINVAL;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.accel_range_idx = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(accel_range);

static ssize_t gyro_range_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 val;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	val = idev->cfg.gyro_range_idx;
	mutex_unlock(&idev->cfg_mutex);

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t gyro_range_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val >= AUTO_IMU_GYRO_RANGE_MAX)
		return -EINVAL;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.gyro_range_idx = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(gyro_range);

static ssize_t profile_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 prof;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	prof = idev->cfg.profile;
	mutex_unlock(&idev->cfg_mutex);

	if (prof >= AUTO_IMU_PROFILE_MAX)
		prof = AUTO_IMU_PROFILE_IDLE;

	return sysfs_emit(buf, "%s\n", auto_imu_profile_names[prof]);
}

static ssize_t profile_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val = AUTO_IMU_PROFILE_MAX;
	int i;

	for (i = 0; i < AUTO_IMU_PROFILE_MAX; i++) {
		if (sysfs_streq(buf, auto_imu_profile_names[i])) {
			val = (u32)i;
			break;
		}
	}

	if (val >= AUTO_IMU_PROFILE_MAX) {
		int ret = kstrtou32(buf, 10, &val);

		if (ret)
			return ret;
		if (val >= AUTO_IMU_PROFILE_MAX)
			return -EINVAL;
	}

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.profile = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(profile);

static ssize_t noise_level_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 val;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	val = idev->cfg.noise_level;
	mutex_unlock(&idev->cfg_mutex);

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t noise_level_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val > AUTO_IMU_MAX_NOISE_LEVEL)
		return -EINVAL;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.noise_level = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(noise_level);

static ssize_t fault_mask_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	u32 val;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	val = idev->cfg.fault_mask;
	mutex_unlock(&idev->cfg_mutex);

	return sysfs_emit(buf, "0x%x\n", val);
}

static ssize_t fault_mask_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	struct auto_imu_config new_cfg;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;
	if (val & ~AUTO_IMU_FAULT_VALID_MASK)
		return -EINVAL;

	mutex_lock(&idev->cfg_mutex);
	if (idev->removed) {
		mutex_unlock(&idev->cfg_mutex);
		return -ENODEV;
	}
	new_cfg = idev->cfg;
	new_cfg.fault_mask = val;
	auto_imu_apply_config_locked(idev, &new_cfg);
	mutex_unlock(&idev->cfg_mutex);

	return count;
}
static DEVICE_ATTR_RW(fault_mask);

static ssize_t active_clients_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	unsigned long flags;
	unsigned int val;

	spin_lock_irqsave(&idev->clients_lock, flags);
	val = idev->active_clients;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(active_clients);

static ssize_t streaming_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	unsigned long flags;
	bool val;

	spin_lock_irqsave(&idev->clients_lock, flags);
	val = idev->streaming;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	return sysfs_emit(buf, "%u\n", val ? 1U : 0U);
}
static DEVICE_ATTR_RO(streaming);

static ssize_t total_samples_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	unsigned long flags;
	u64 val;

	spin_lock_irqsave(&idev->clients_lock, flags);
	val = idev->total_samples;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	return sysfs_emit(buf, "%llu\n", val);
}
static DEVICE_ATTR_RO(total_samples);

static ssize_t total_overruns_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	unsigned long flags;
	u64 val;

	spin_lock_irqsave(&idev->clients_lock, flags);
	val = idev->total_overruns;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	return sysfs_emit(buf, "%llu\n", val);
}
static DEVICE_ATTR_RO(total_overruns);

static ssize_t seq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);
	unsigned long flags;
	u64 val;

	spin_lock_irqsave(&idev->clients_lock, flags);
	val = idev->seq;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	return sysfs_emit(buf, "%llu\n", val);
}
static DEVICE_ATTR_RO(seq);

static struct attribute *auto_imu_attrs[] = {
	&dev_attr_rate_hz.attr,
	&dev_attr_accel_range.attr,
	&dev_attr_gyro_range.attr,
	&dev_attr_profile.attr,
	&dev_attr_noise_level.attr,
	&dev_attr_fault_mask.attr,
	&dev_attr_active_clients.attr,
	&dev_attr_streaming.attr,
	&dev_attr_total_samples.attr,
	&dev_attr_total_overruns.attr,
	&dev_attr_seq.attr,
	NULL,
};
ATTRIBUTE_GROUPS(auto_imu);

/* --- Disconnect-safe device lifetime & platform_driver --- */

static void auto_imu_dev_release(struct device *dev)
{
	struct auto_imu_dev *idev = container_of(dev, struct auto_imu_dev, dev);

	ida_free(&auto_imu_minor_ida, idev->minor);
	kfree(idev);
}

static void auto_imu_read_fw_props(struct device *pdev_dev,
				   struct auto_imu_config *cfg)
{
	u32 val;

	cfg->rate_hz = AUTO_IMU_DEFAULT_RATE_HZ;
	cfg->accel_range_idx = AUTO_IMU_ACCEL_RANGE_4G;
	cfg->gyro_range_idx = AUTO_IMU_GYRO_RANGE_500DPS;
	cfg->profile = AUTO_IMU_PROFILE_IDLE;
	cfg->fault_mask = AUTO_IMU_FAULT_NONE;
	cfg->noise_level = 5;
	cfg->reserved[0] = 0;
	cfg->reserved[1] = 0;

	if (device_property_read_u32(pdev_dev, "autoimu,default-rate-hz", &val) == 0 &&
	    val >= AUTO_IMU_MIN_RATE_HZ && val <= AUTO_IMU_MAX_RATE_HZ)
		cfg->rate_hz = val;

	if (device_property_read_u32(pdev_dev, "autoimu,accel-range", &val) == 0 &&
	    val < AUTO_IMU_ACCEL_RANGE_MAX)
		cfg->accel_range_idx = val;

	if (device_property_read_u32(pdev_dev, "autoimu,gyro-range", &val) == 0 &&
	    val < AUTO_IMU_GYRO_RANGE_MAX)
		cfg->gyro_range_idx = val;

	if (device_property_read_u32(pdev_dev, "autoimu,default-profile", &val) == 0 &&
	    val < AUTO_IMU_PROFILE_MAX)
		cfg->profile = val;

	if (device_property_read_u32(pdev_dev, "autoimu,noise-level", &val) == 0 &&
	    val <= AUTO_IMU_MAX_NOISE_LEVEL)
		cfg->noise_level = val;
}

static int auto_imu_probe(struct platform_device *pdev)
{
	struct auto_imu_dev *idev;
	int minor;
	int ret;

	idev = kzalloc(sizeof(*idev), GFP_KERNEL);
	if (!idev)
		return -ENOMEM;

	minor = ida_alloc_max(&auto_imu_minor_ida, AUTO_IMU_MAX_DEVICES - 1,
			      GFP_KERNEL);
	if (minor < 0) {
		kfree(idev);
		return minor;
	}

	idev->minor = minor;
	mutex_init(&idev->cfg_mutex);
	spin_lock_init(&idev->clients_lock);
	INIT_LIST_HEAD(&idev->clients);
	auto_imu_read_fw_props(&pdev->dev, &idev->cfg);
	idev->period_ns = auto_imu_rate_to_period(idev->cfg.rate_hz);
	auto_imu_synth_init(&idev->synth, 0x9E3779B9U ^ (u32)minor);

	hrtimer_init(&idev->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	idev->timer.function = auto_imu_timer_cb;

	device_initialize(&idev->dev);
	idev->dev.parent = &pdev->dev;
	idev->dev.class = auto_imu_class;
	idev->dev.devt = MKDEV(MAJOR(auto_imu_devt), idev->minor);
	idev->dev.groups = auto_imu_groups;
	idev->dev.release = auto_imu_dev_release;

	if (idev->minor == 0)
		ret = dev_set_name(&idev->dev, AUTO_IMU_DEVICE_NAME);
	else
		ret = dev_set_name(&idev->dev, "%s%d", AUTO_IMU_DEVICE_NAME,
				   idev->minor);
	if (ret) {
		put_device(&idev->dev);
		return ret;
	}

	cdev_init(&idev->cdev, &auto_imu_fops);
	idev->cdev.owner = THIS_MODULE;

	ret = cdev_device_add(&idev->cdev, &idev->dev);
	if (ret) {
		put_device(&idev->dev);
		return ret;
	}

	platform_set_drvdata(pdev, idev);
	dev_info(&pdev->dev,
		 "probed %s (rate=%u Hz, accel_range=%u, gyro_range=%u, profile=%u, noise=%u)\n",
		 dev_name(&idev->dev), idev->cfg.rate_hz,
		 idev->cfg.accel_range_idx, idev->cfg.gyro_range_idx,
		 idev->cfg.profile, idev->cfg.noise_level);
	return 0;
}

static void auto_imu_remove(struct platform_device *pdev)
{
	struct auto_imu_dev *idev = platform_get_drvdata(pdev);
	struct auto_imu_client *client;
	unsigned long flags;

	if (!idev)
		return;

	cdev_device_del(&idev->cdev, &idev->dev);

	mutex_lock(&idev->cfg_mutex);
	spin_lock_irqsave(&idev->clients_lock, flags);
	WRITE_ONCE(idev->removed, true);
	idev->streaming = false;
	spin_unlock_irqrestore(&idev->clients_lock, flags);

	hrtimer_cancel(&idev->timer);

	spin_lock_irqsave(&idev->clients_lock, flags);
	list_for_each_entry(client, &idev->clients, node)
		wake_up_interruptible_all(&client->wq);
	spin_unlock_irqrestore(&idev->clients_lock, flags);
	mutex_unlock(&idev->cfg_mutex);

	put_device(&idev->dev);
}

static const struct of_device_id auto_imu_of_match[] = {
	{ .compatible = "autoimu,virtual-imu-v1" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, auto_imu_of_match);

static struct platform_driver auto_imu_driver = {
	.probe	= auto_imu_probe,
	.remove	= auto_imu_remove,
	.driver	= {
		.name		= AUTO_IMU_DEVICE_NAME,
		.of_match_table	= auto_imu_of_match,
	},
};

static int __init auto_imu_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&auto_imu_devt, 0, AUTO_IMU_MAX_DEVICES,
				  AUTO_IMU_DEVICE_NAME);
	if (ret)
		return ret;

	auto_imu_class = class_create(AUTO_IMU_DEVICE_NAME);
	if (IS_ERR(auto_imu_class)) {
		ret = PTR_ERR(auto_imu_class);
		goto err_chrdev;
	}

	ret = platform_driver_register(&auto_imu_driver);
	if (ret)
		goto err_class;

	if (create_virtual_dev) {
		u32 init_rate = clamp_t(u32, default_rate_hz,
					AUTO_IMU_MIN_RATE_HZ,
					AUTO_IMU_MAX_RATE_HZ);
		u32 init_prof = (default_profile < AUTO_IMU_PROFILE_MAX) ?
				default_profile : AUTO_IMU_PROFILE_IDLE;
		u32 init_noise = min_t(u32, default_noise_level,
				       AUTO_IMU_MAX_NOISE_LEVEL);
		const struct property_entry props[] = {
			PROPERTY_ENTRY_U32("autoimu,default-rate-hz", init_rate),
			PROPERTY_ENTRY_U32("autoimu,accel-range",
					   AUTO_IMU_ACCEL_RANGE_4G),
			PROPERTY_ENTRY_U32("autoimu,gyro-range",
					   AUTO_IMU_GYRO_RANGE_500DPS),
			PROPERTY_ENTRY_U32("autoimu,default-profile", init_prof),
			PROPERTY_ENTRY_U32("autoimu,noise-level", init_noise),
			{ }
		};
		const struct platform_device_info pdevinfo = {
			.name		= AUTO_IMU_DEVICE_NAME,
			.id		= PLATFORM_DEVID_NONE,
			.properties	= props,
		};

		auto_imu_virt_pdev = platform_device_register_full(&pdevinfo);
		if (IS_ERR(auto_imu_virt_pdev)) {
			ret = PTR_ERR(auto_imu_virt_pdev);
			auto_imu_virt_pdev = NULL;
			goto err_driver;
		}
	}

	return 0;

err_driver:
	platform_driver_unregister(&auto_imu_driver);
err_class:
	class_destroy(auto_imu_class);
err_chrdev:
	unregister_chrdev_region(auto_imu_devt, AUTO_IMU_MAX_DEVICES);
	return ret;
}

static void __exit auto_imu_exit(void)
{
	if (auto_imu_virt_pdev) {
		platform_device_unregister(auto_imu_virt_pdev);
		auto_imu_virt_pdev = NULL;
	}
	platform_driver_unregister(&auto_imu_driver);
	class_destroy(auto_imu_class);
	unregister_chrdev_region(auto_imu_devt, AUTO_IMU_MAX_DEVICES);
	ida_destroy(&auto_imu_minor_ida);
}

module_init(auto_imu_init);
module_exit(auto_imu_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("linux-auto-imu contributors");
MODULE_DESCRIPTION("Virtual 6-axis automotive IMU driver with hrtimer fan-out kfifo");
MODULE_VERSION("0.1.0");
