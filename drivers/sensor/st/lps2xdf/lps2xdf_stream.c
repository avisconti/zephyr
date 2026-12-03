/*
 * Copyright (c) 2026 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lps2xdf.h"

#if DT_HAS_COMPAT_STATUS_OKAY(st_ilps22qs)
#include "ilps22qs.h"
#endif

#include <string.h>
#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/dt-bindings/sensor/lps2xdf.h>

static const uint16_t lps2xdf_stream_odr[] = {
	0, 1, 4, 10, 25, 50, 75, 100, 200
};

static void lps2xdf_stream_drive(const struct device *dev);
static void lps2xdf_stream_enable_irq(const struct device *dev);

static void lps2xdf_stream_schedule(const struct device *dev,
				   enum lps2xdf_stream_action action, int result)
{
	struct lps2xdf_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->async.lock);

	data->async.stream.action = action;
	data->async.stream.result = result;
	k_spin_unlock(&data->async.lock, key);
	lps2xdf_stream_drive(dev);
}

static int lps2xdf_stream_bus_result(struct rtio *r, int result)
{
	int queued_result = rtio_flush_completion_queue(r);

	return result < 0 ? result : queued_result;
}

static void lps2xdf_fifo_read_cb(struct rtio *r, const struct rtio_sqe *sqe,
				int result, void *arg)
{
	const struct device *dev = arg;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	int ret = lps2xdf_stream_bus_result(r, result);

	ARG_UNUSED(sqe);
	lps2xdf_stream_schedule(dev,
		ret != 0 || s->read_count == s->count ?
		LPS2XDF_STREAM_COMPLETE : LPS2XDF_STREAM_DATA, ret);
}

static void lps2xdf_fifo_drop_cb(struct rtio *r, const struct rtio_sqe *sqe,
				int result, void *arg)
{
	ARG_UNUSED(sqe);
	lps2xdf_stream_schedule(arg, LPS2XDF_STREAM_COMPLETE,
			       lps2xdf_stream_bus_result(r, result));
}

static void lps2xdf_fifo_status_cb(struct rtio *r, const struct rtio_sqe *sqe,
				  int result, void *arg)
{
	const struct device *dev = arg;
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	struct lps2xdf_encoded_fifo header = {0};
	uint32_t buffer_len;
	uint64_t cycles;
	int ret = lps2xdf_stream_bus_result(r, result);

	ARG_UNUSED(sqe);
	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
		return;
	}
	if (rtio_iodev_sqe_is_canceled(s->request)) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, -ECANCELED);
		return;
	}
	if ((s->status[1] & BIT(7)) == 0) {
		/* Spurious interrupt: wait for a new edge, without completing a frame. */
		s->nop_hold = true;
		lps2xdf_stream_enable_irq(dev);
		return;
	}
	s->count = s->status[0];
	s->read_count = 0;
	if (s->count == 0 || s->count > LPS2XDF_FIFO_CAPACITY) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, -EIO);
		return;
	}

	ret = sensor_clock_get_cycles(&cycles);
	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
		return;
	}
	header.sample.timestamp_ns = sensor_clock_cycles_to_ns(cycles);
	header.sample.channels = LPS2XDF_SAMPLE_FIFO;
	header.sample.fs = cfg->fs;
	header.period_ns = UINT64_C(1000000000) / lps2xdf_stream_odr[data->odr];
	if (s->opt == SENSOR_STREAM_DATA_INCLUDE) {
		header.count = s->count;
	}
	ret = rtio_sqe_rx_buf(s->request,
		sizeof(header) + 3U * header.count,
		sizeof(header) + 3U * header.count, &s->buffer, &buffer_len);
	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
		return;
	}
	memcpy(s->buffer, &header, sizeof(header));

	if (s->opt != SENSOR_STREAM_DATA_NOP) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_DATA, 0);
	} else {
		/*
		 * NOP leaves the FIFO untouched. Do not repeatedly complete
		 * frames merely because the same watermark condition is high.
		 */
		s->nop_hold = true;
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, 0);
	}
}

static void lps2xdf_drdy_data_cb(struct rtio *r, const struct rtio_sqe *sqe,
				int result, void *arg)
{
	ARG_UNUSED(sqe);

	lps2xdf_stream_schedule(arg, LPS2XDF_STREAM_COMPLETE,
			       lps2xdf_stream_bus_result(r, result));
}

static void lps2xdf_drdy_status_cb(struct rtio *r, const struct rtio_sqe *sqe,
				  int result, void *arg)
{
	const struct device *dev = arg;
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	struct lps2xdf_encoded_sample sample = {
		.channels = LPS2XDF_SAMPLE_DRDY,
		.fs = cfg->fs,
	};
	uint32_t buffer_len;
	uint64_t cycles;
	int ret = lps2xdf_stream_bus_result(r, result);

	ARG_UNUSED(sqe);

	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
		return;
	}
	if (rtio_iodev_sqe_is_canceled(s->request)) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, -ECANCELED);
		return;
	}
	if ((s->status[0] & BIT(0)) == 0) {
		/* Do not publish a sample for a spurious pressure DRDY interrupt. */
		s->nop_hold = true;
		lps2xdf_stream_enable_irq(dev);
		return;
	}

	ret = sensor_clock_get_cycles(&cycles);
	if (ret == 0) {
		ret = rtio_sqe_rx_buf(s->request, sizeof(sample), sizeof(sample),
				      &s->buffer, &buffer_len);
	}
	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
		return;
	}

	sample.timestamp_ns = sensor_clock_cycles_to_ns(cycles);
	if (s->opt == SENSOR_STREAM_DATA_INCLUDE) {
		sample.channels |= LPS2XDF_SAMPLE_PRESS;
		/* Only advertise temperature when its status indicates new data. */
		if ((s->status[0] & BIT(1)) != 0) {
			sample.channels |= LPS2XDF_SAMPLE_TEMP;
		}
	}
	memcpy(s->buffer, &sample, sizeof(sample));

	if (s->opt == SENSOR_STREAM_DATA_NOP) {
		/*
		 * Preserve output data and report this event only once while
		 * the same latched condition remains asserted.
		 */
		s->nop_hold = true;
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, 0);
	} else {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_DATA, 0);
	}
}

static int lps2xdf_stream_read_regs(const struct device *dev,
				   struct rtio_regs *regs, rtio_callback_t cb)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;

	if (rtio_sqe_acquirable(cfg->rtio) < 2U * regs->rtio_regs_num + 1U) {
		return -ENOMEM;
	}
	rtio_read_regs_async(cfg->rtio, cfg->iodev, cfg->bus_type, regs,
			     data->async.stream.request, dev, cb);
	return 0;
}

static int lps2xdf_drdy_read(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	struct lps2xdf_encoded_sample *sample =
		(struct lps2xdf_encoded_sample *)s->buffer;
	struct rtio_regs_list regs_list[1];
	struct rtio_regs regs = {
		.rtio_regs_list = regs_list,
		.rtio_regs_num = 0,
	};

	if (rtio_iodev_sqe_is_canceled(s->request)) {
		return -ECANCELED;
	}

	/*
	 * Read LPS2XDF_PRESS_OUT_XL and the following output registers
	 * where pressure and temperature data are available.
	 *
	 * STMEMSC API equivalent code for LPS22DF:
	 *
	 *   lps22df_data_t raw_data;
	 *
	 *   lps22df_data_get(&dev_ctx, &raw_data);
	 *
	 * DROP consumes the output into private storage and returns only
	 * event metadata. INCLUDE retains the five raw register bytes.
	 */
	regs_list[regs.rtio_regs_num].reg_addr =
		lps2xdf_bus_reg(cfg->bus_type, LPS2XDF_PRESS_OUT_XL);
	regs_list[regs.rtio_regs_num].bufp =
		s->opt == SENSOR_STREAM_DATA_INCLUDE ? sample->raw : s->discard;
	regs_list[regs.rtio_regs_num].len = sizeof(sample->raw);
	regs.rtio_regs_num++;

	return lps2xdf_stream_read_regs(dev, &regs, lps2xdf_drdy_data_cb);
}

static int lps2xdf_fifo_read_batch(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	struct rtio_regs_list regs_list[LPS2XDF_FIFO_READ_BATCH];
	struct rtio_regs regs = {
		.rtio_regs_list = regs_list,
		.rtio_regs_num = 0,
	};
	uint16_t n = MIN(s->count - s->read_count, LPS2XDF_FIFO_READ_BATCH);

	if (rtio_iodev_sqe_is_canceled(s->request)) {
		return -ECANCELED;
	}
	for (uint16_t i = 0; i < n; ++i) {
		/*
		 * Read LPS2XDF_FIFO_DATA_OUT_PRESS_XL where one pressure
		 * FIFO entry is available.
		 *
		 * STMEMSC API equivalent code for LPS22DF:
		 *
		 *   lps22df_fifo_data_t entry;
		 *
		 *   lps22df_fifo_data_get(&dev_ctx, 1, &entry);
		 *
		 * Retain the three raw register bytes, without HAL conversion.
		 */
		regs_list[regs.rtio_regs_num].reg_addr =
			lps2xdf_bus_reg(cfg->bus_type, LPS2XDF_FIFO_DATA_OUT_PRESS_XL);
		regs_list[regs.rtio_regs_num].bufp =
			s->buffer + sizeof(struct lps2xdf_encoded_fifo) +
			3U * (s->read_count + i);
		regs_list[regs.rtio_regs_num].len = 3;
		regs.rtio_regs_num++;
	}
	/* Publish the next position before a backend can complete synchronously. */
	s->read_count += n;
	return lps2xdf_stream_read_regs(dev, &regs, lps2xdf_fifo_read_cb);
}

static int lps2xdf_fifo_drop(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct rtio_sqe *bypass;
	struct rtio_sqe *restore;
	struct rtio_sqe *done;
	uint8_t bypass_cmd[] = {
		LPS2XDF_FIFO_CTRL, data->async.stream.fifo_ctrl & ~GENMASK(2, 0)
	};
	uint8_t restore_cmd[] = {
		LPS2XDF_FIFO_CTRL, data->async.stream.fifo_ctrl
	};

	if (rtio_sqe_acquirable(cfg->rtio) < 3) {
		return -ENOMEM;
	}
	bypass = rtio_sqe_acquire(cfg->rtio);
	restore = rtio_sqe_acquire(cfg->rtio);
	done = rtio_sqe_acquire(cfg->rtio);
	__ASSERT_NO_MSG(bypass != NULL && restore != NULL && done != NULL);

	/*
	 * Flush pressure FIFO by selecting bypass, then restore stream mode.
	 *
	 * STMEMSC API equivalent code for LPS22DF:
	 *
	 *   lps22df_fifo_mode_set(&dev_ctx, LPS22DF_BYPASS);
	 *   lps22df_fifo_mode_set(&dev_ctx, LPS22DF_STREAM);
	 */
	rtio_sqe_prep_tiny_write(bypass, cfg->iodev, RTIO_PRIO_NORM,
				 bypass_cmd, sizeof(bypass_cmd), NULL);
	bypass->flags = RTIO_SQE_CHAINED;
	rtio_sqe_prep_tiny_write(restore, cfg->iodev, RTIO_PRIO_NORM,
				 restore_cmd, sizeof(restore_cmd), NULL);
	restore->flags = RTIO_SQE_CHAINED;
	if (rtio_is_i2c(cfg->bus_type)) {
		bypass->iodev_flags = RTIO_IODEV_I2C_STOP;
		restore->iodev_flags = RTIO_IODEV_I2C_STOP;
	}
	rtio_sqe_prep_callback_no_cqe(done, lps2xdf_fifo_drop_cb,
				     (void *)dev, data->async.stream.request);
	rtio_submit(cfg->rtio, 0);
	return 0;
}

/*
 * Enable the selected stream interrupt.
 * The runner serializes any resulting bus submission.
 */
static void lps2xdf_stream_enable_irq(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_stream *s = &data->async.stream;
	int ret;

	ret = gpio_pin_interrupt_configure_dt(&cfg->gpio_int,
					      GPIO_INT_EDGE_TO_ACTIVE);
	if (ret == 0 && !s->nop_hold) {
		int level = gpio_pin_get_dt(&cfg->gpio_int);

		if (level < 0) {
			ret = level;
		} else if (level != 0) {
			lps2xdf_stream_irq(dev);
		}
	}

	if (ret != 0) {
		lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
	}
}

/*
 * Consume one scheduled operation. Release runner ownership atomically
 * with observing an empty action slot, so a concurrent scheduler can
 * either leave work for this runner or start another runner.
 */
static bool lps2xdf_stream_next_action(struct lps2xdf_async *a,
				       enum lps2xdf_stream_action *action,
				       int *result)
{
	struct lps2xdf_stream *s = &a->stream;
	k_spinlock_key_t key = k_spin_lock(&a->lock);

	*action = s->action;
	*result = s->result;
	s->action = LPS2XDF_STREAM_IDLE;

	if (*action == LPS2XDF_STREAM_IDLE) {
		s->driving = false;
		k_spin_unlock(&a->lock, key);
		return false;
	}

	k_spin_unlock(&a->lock, key);
	return true;
}

static void lps2xdf_stream_drive(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_async *a = &data->async;
	struct lps2xdf_stream *s = &a->stream;
	k_spinlock_key_t key;
	enum lps2xdf_stream_action action;
	int ret;

	/*
	 * Callbacks may run synchronously inside rtio_submit(). They only
	 * schedule the next stage while driving is true. The outer runner
	 * starts it after the preceding submit has returned.
	 *
	 * No spinlock is held while calling a bus, GPIO or RTIO completion API.
	 */
	key = k_spin_lock(&a->lock);
	if (s->driving) {
		k_spin_unlock(&a->lock, key);
		return;
	}
	s->driving = true;
	k_spin_unlock(&a->lock, key);

	while (lps2xdf_stream_next_action(a, &action, &ret)) {
		switch (action) {
		case LPS2XDF_STREAM_STATUS: {
			struct rtio_regs_list regs_list[1];
			struct rtio_regs regs = {
				.rtio_regs_list = regs_list,
				.rtio_regs_num = 0,
			};

			if (rtio_iodev_sqe_is_canceled(s->request)) {
				ret = -ECANCELED;
				break;
			}
			if (s->trigger == SENSOR_TRIG_DATA_READY) {
				/*
				 * Read LPS2XDF_STATUS where pressure and temperature
				 * data-ready flags are available.
				 *
				 * STMEMSC API equivalent code for LPS28DFW:
				 *
				 *   lps28dfw_data_ready_t status;
				 *
				 *   lps28dfw_flag_data_ready_get(&dev_ctx, &status);
				 */
				regs_list[regs.rtio_regs_num].reg_addr =
					lps2xdf_bus_reg(cfg->bus_type, LPS2XDF_STATUS);
				regs_list[regs.rtio_regs_num].bufp = s->status;
				regs_list[regs.rtio_regs_num].len = 1;
				regs.rtio_regs_num++;
				ret = lps2xdf_stream_read_regs(dev, &regs,
							      lps2xdf_drdy_status_cb);
				break;
			}
			/*
			 * Read LPS2XDF_FIFO_STATUS1 and FIFO_STATUS2 where
			 * unread pressure count and watermark status are available.
			 *
			 * STMEMSC API equivalent code for LPS28DFW:
			 *
			 *   lps28dfw_fifo_status_t status;
			 *
			 *   lps28dfw_fifo_status_get(&dev_ctx, &status);
			 */
			regs_list[regs.rtio_regs_num].reg_addr =
				lps2xdf_bus_reg(cfg->bus_type, LPS2XDF_FIFO_STATUS1);
			regs_list[regs.rtio_regs_num].bufp = s->status;
			regs_list[regs.rtio_regs_num].len = sizeof(s->status);
			regs.rtio_regs_num++;
			ret = lps2xdf_stream_read_regs(dev, &regs, lps2xdf_fifo_status_cb);
			break;
		}
		case LPS2XDF_STREAM_DATA:
			if (s->trigger == SENSOR_TRIG_DATA_READY) {
				ret = lps2xdf_drdy_read(dev);
			} else if (s->opt == SENSOR_STREAM_DATA_INCLUDE) {
				ret = lps2xdf_fifo_read_batch(dev);
			} else {
				/* NOP bypasses DATA; only DROP reaches this branch. */
				ret = lps2xdf_fifo_drop(dev);
			}
			break;
		case LPS2XDF_STREAM_COMPLETE: {
			struct rtio_iodev_sqe *request = s->request;

			if (ret == 0 && rtio_iodev_sqe_is_canceled(request)) {
				ret = -ECANCELED;
			}
			if (ret != 0) {
				(void)gpio_pin_interrupt_configure_dt(&cfg->gpio_int,
								      GPIO_INT_DISABLE);
			}
			key = k_spin_lock(&a->lock);
			s->request_pending = false;
			if (ret != 0) {
				atomic_clear(&s->active);
				s->request = NULL;
				atomic_set(&a->request_state, LPS2XDF_REQUEST_IDLE);
			}
			k_spin_unlock(&a->lock, key);

			/* Successful multishot completion synchronously rearms via submit. */
			if (ret == 0) {
				rtio_iodev_sqe_ok(request, 0);
			} else {
				rtio_iodev_sqe_err(request, ret);
			}
			ret = 0;
			break;
		}
		default:
			ret = -EINVAL;
			break;
		}
		if (ret != 0) {
			key = k_spin_lock(&a->lock);
			s->result = ret;
			s->action = LPS2XDF_STREAM_COMPLETE;
			k_spin_unlock(&a->lock, key);
		}
	}
}

void lps2xdf_stream_irq(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_async *a = &data->async;
	struct lps2xdf_stream *s = &a->stream;
	k_spinlock_key_t key;

	(void)gpio_pin_interrupt_configure_dt(&cfg->gpio_int, GPIO_INT_DISABLE);
	key = k_spin_lock(&a->lock);
	if (!atomic_get(&s->active) || !s->request_pending ||
	    s->action != LPS2XDF_STREAM_IDLE || s->driving) {
		/*
		 * We may observe an already-active GPIO while driving
		 * Queue STATUS only when there is no scheduled action.
		 */
		if (atomic_get(&s->active) && s->request_pending &&
		    s->driving && s->action == LPS2XDF_STREAM_IDLE) {
			s->action = LPS2XDF_STREAM_STATUS;
			s->nop_hold = false;
		}
		k_spin_unlock(&a->lock, key);
		return;
	}
	s->nop_hold = false;
	s->action = LPS2XDF_STREAM_STATUS;
	k_spin_unlock(&a->lock, key);
	lps2xdf_stream_drive(dev);
}

static int lps2xdf_stream_configure(const struct device *dev)
{
	const struct lps2xdf_config *cfg = dev->config;
	struct lps2xdf_data *data = dev->data;
	stmdev_ctx_t *ctx = (stmdev_ctx_t *)&cfg->ctx;
	uint8_t route;
	uint8_t fifo_ctrl;
	uint8_t watermark = data->async.stream.watermark;
	bool drdy = data->async.stream.trigger == SENSOR_TRIG_DATA_READY;
	int ret;

	/*
	 * Initial configuration is synchronous, as in the reference driver.
	 * No configuration access is performed by the FIFO data callbacks.
	 */
	ret = gpio_pin_interrupt_configure_dt(&cfg->gpio_int, GPIO_INT_DISABLE);
	if (ret != 0) {
		return ret;
	}
	ret = ctx->read_reg(ctx->handle, LPS2XDF_CTRL_REG4, &route, 1);
	if (ret == 0) {
		ret = ctx->read_reg(ctx->handle, LPS2XDF_FIFO_CTRL, &fifo_ctrl, 1);
	}
	if (ret != 0) {
		return ret;
	}
	fifo_ctrl &= ~GENMASK(3, 0);
	ret = ctx->write_reg(ctx->handle, LPS2XDF_FIFO_CTRL, &fifo_ctrl, 1);
	if (ret == 0 && !drdy) {
		ret = ctx->write_reg(ctx->handle, LPS2XDF_FIFO_WTM, &watermark, 1);
	}

	/* Select one acquisition mode, preserving unrelated register bits. */
	route &= ~(BIT(0) | BIT(1) | BIT(2) | BIT(4) | BIT(5));
	if (drdy) {
		/*
		 * Use latched DRDY during streaming. A dummy output read
		 * clears stale data before enabling its interrupt route.
		 */
		route &= ~BIT(6);
		route |= BIT(5);
		if (ret == 0) {
			ret = ctx->read_reg(ctx->handle, LPS2XDF_PRESS_OUT_XL,
					    data->async.stream.discard,
					    sizeof(data->async.stream.discard));
		}
	} else {
		route |= BIT(1) | BIT(4);
	}
	if (ret == 0) {
		ret = ctx->write_reg(ctx->handle, LPS2XDF_CTRL_REG4, &route, 1);
	}
	if (!drdy) {
		fifo_ctrl |= 2; /* Continuous pressure FIFO stream mode. */
		if (ret == 0) {
			ret = ctx->write_reg(ctx->handle, LPS2XDF_FIFO_CTRL, &fifo_ctrl, 1);
		}
	}
	data->async.stream.fifo_ctrl = fifo_ctrl;
	return ret;
}

void lps2xdf_submit_stream(const struct device *dev, struct rtio_iodev_sqe *request)
{
	const struct lps2xdf_config *cfg = dev->config;
	const struct sensor_read_config *read_cfg = request->sqe.iodev->data;
	struct lps2xdf_data *data = dev->data;
	struct lps2xdf_async *a = &data->async;
	struct lps2xdf_stream *s = &a->stream;
	k_spinlock_key_t key;
	bool first;
	int ret;

	if (cfg->rtio == NULL || cfg->iodev == NULL ||
	    ON_I3C_BUS(cfg) || !cfg->trig_enabled ||
	    !gpio_is_ready_dt(&cfg->gpio_int)) {
		rtio_iodev_sqe_err(request, -ENOTSUP);
		return;
	}
#if DT_HAS_COMPAT_STATUS_OKAY(st_ilps22qs)
	if (cfg->chip_api == &st_ilps22qs_chip_api) {
		rtio_iodev_sqe_err(request, -ENOTSUP);
		return;
	}
#endif
	if (read_cfg->count != 1 ||
	    (read_cfg->triggers[0].trigger != SENSOR_TRIG_FIFO_WATERMARK &&
	     read_cfg->triggers[0].trigger != SENSOR_TRIG_DATA_READY)) {
		rtio_iodev_sqe_err(request, -ENOTSUP);
		return;
	}
	if ((request->sqe.flags & RTIO_SQE_MULTISHOT) == 0 ||
	    read_cfg->triggers[0].opt > SENSOR_STREAM_DATA_DROP ||
	    read_cfg->triggers[0].opt < SENSOR_STREAM_DATA_INCLUDE ||
	    data->odr == 0 || data->odr >= ARRAY_SIZE(lps2xdf_stream_odr)) {
		rtio_iodev_sqe_err(request, -EINVAL);
		return;
	}
	key = k_spin_lock(&a->lock);
	first = !atomic_get(&s->active);

	if (read_cfg->triggers[0].trigger == SENSOR_TRIG_FIFO_WATERMARK &&
	    (s->watermark == 0 || s->watermark > 127)) {
		k_spin_unlock(&a->lock, key);
		rtio_iodev_sqe_err(request, -EINVAL);
		return;
	}

	if (s->request_pending || atomic_get(&a->submit_busy) ||
	    (!first && (s->request != request ||
			s->trigger != read_cfg->triggers[0].trigger)) ||
	    data->handler_drdy != NULL) {
		k_spin_unlock(&a->lock, key);
		rtio_iodev_sqe_err(request, -EBUSY);
		return;
	}
	if (first && k_is_in_isr()) {
		k_spin_unlock(&a->lock, key);
		rtio_iodev_sqe_err(request, -EWOULDBLOCK);
		return;
	}
	if (first && !atomic_cas(&a->request_state, LPS2XDF_REQUEST_IDLE,
				 LPS2XDF_REQUEST_STREAMING)) {
		k_spin_unlock(&a->lock, key);
		rtio_iodev_sqe_err(request, -EBUSY);
		return;
	}

	s->request = request;
	s->opt = read_cfg->triggers[0].opt;
	s->trigger = read_cfg->triggers[0].trigger;
	s->request_pending = true;
	atomic_set(&s->active, 1);
	k_spin_unlock(&a->lock, key);

	if (first) {
		s->nop_hold = false;
		ret = lps2xdf_stream_configure(dev);
		if (ret != 0) {
			lps2xdf_stream_schedule(dev, LPS2XDF_STREAM_COMPLETE, ret);
			return;
		}
	}
	lps2xdf_stream_enable_irq(dev);
}
