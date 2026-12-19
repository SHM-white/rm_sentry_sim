#define DT_DRV_COMPAT rm_sentry_hil_async_uart

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sim_tty_bottom.h"

LOG_MODULE_REGISTER(rm_sentry_hil_async_uart, LOG_LEVEL_INF);

struct sim_uart_async_config {
	const char *serial_port;
};

struct sim_uart_async_data {
	int fd;
	struct k_mutex lock;
#ifdef CONFIG_UART_ASYNC_API
	uart_callback_t cb;
	void *user_data;
	bool rx_enabled;
	uint8_t *rx_buf;
	size_t rx_len;
	size_t rx_offset;
	uint8_t *rx_next_buf;
	size_t rx_next_len;
	struct k_thread rx_thread;
	K_KERNEL_STACK_MEMBER(rx_stack, 4096);
#endif
};

static int sim_uart_ensure_open(const struct device *dev)
{
	const struct sim_uart_async_config *cfg = dev->config;
	struct sim_uart_async_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->fd < 0) {
		int fd = sim_tty_open(cfg->serial_port);
		if (fd >= 0) {
			data->fd = fd;
		}
	}
	int fd = data->fd;
	k_mutex_unlock(&data->lock);
	return fd;
}

static int sim_uart_poll_in(const struct device *dev, unsigned char *p_char)
{
	int fd = sim_uart_ensure_open(dev);
	if (fd < 0) {
		return -1;
	}

	int n = sim_tty_read_nonblock(fd, p_char, 1);
	return (n == 1) ? 0 : -1;
}

static void sim_uart_poll_out(const struct device *dev, unsigned char out_char)
{
	int fd = sim_uart_ensure_open(dev);
	if (fd < 0) {
		return;
	}
	(void)sim_tty_write_nonblock(fd, &out_char, 1);
}

#ifdef CONFIG_UART_ASYNC_API
static int sim_uart_async_callback_set(const struct device *dev, uart_callback_t callback,
				       void *user_data)
{
	struct sim_uart_async_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->cb = callback;
	data->user_data = user_data;
	k_mutex_unlock(&data->lock);
	return 0;
}

static int sim_uart_async_tx(const struct device *dev, const uint8_t *buf, size_t len,
			     int32_t timeout)
{
	ARG_UNUSED(timeout);
	struct sim_uart_async_data *data = dev->data;

	if (buf == NULL && len > 0U) {
		return -EINVAL;
	}

	int fd = sim_uart_ensure_open(dev);
	size_t total = 0U;

	if (fd >= 0 && len > 0U) {
		/* Best-effort non-blocking write so TX never stalls when no reader is attached. */
		int retries = 0;
		while (total < len && retries < 4) {
			int n = sim_tty_write_nonblock(fd, buf + total, (int)(len - total));
			if (n > 0) {
				total += (size_t)n;
			} else if (n == 0) {
				retries++;
			} else {
				break;
			}
		}
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	uart_callback_t cb = data->cb;
	void *user_data = data->user_data;
	k_mutex_unlock(&data->lock);

	if (cb != NULL) {
		struct uart_event evt = {
			.type = UART_TX_DONE,
			.data.tx = {
				.buf = buf,
				.len = total,
			},
		};
		cb(dev, &evt, user_data);
	}

	return 0;
}

static int sim_uart_async_tx_abort(const struct device *dev)
{
	ARG_UNUSED(dev);
	return -EFAULT;
}

static int sim_uart_async_rx_enable(const struct device *dev, uint8_t *buf, size_t len,
				    int32_t timeout)
{
	ARG_UNUSED(timeout);
	struct sim_uart_async_data *data = dev->data;

	if (buf == NULL || len == 0U) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->rx_enabled) {
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}
	data->rx_buf = buf;
	data->rx_len = len;
	data->rx_offset = 0U;
	data->rx_next_buf = NULL;
	data->rx_next_len = 0U;
	data->rx_enabled = true;
	uart_callback_t cb = data->cb;
	void *user_data = data->user_data;
	k_mutex_unlock(&data->lock);

	/* Match STM32 async UART behavior: request the second ping-pong buffer immediately. */
	if (cb != NULL) {
		struct uart_event req = {
			.type = UART_RX_BUF_REQUEST,
		};
		cb(dev, &req, user_data);
	}

	return 0;
}

static int sim_uart_async_rx_buf_rsp(const struct device *dev, uint8_t *buf, size_t len)
{
	struct sim_uart_async_data *data = dev->data;

	if (buf == NULL || len == 0U) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->rx_enabled) {
		k_mutex_unlock(&data->lock);
		return -EACCES;
	}
	if (data->rx_next_buf != NULL) {
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}
	data->rx_next_buf = buf;
	data->rx_next_len = len;
	k_mutex_unlock(&data->lock);
	return 0;
}

static int sim_uart_async_rx_disable(const struct device *dev)
{
	struct sim_uart_async_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->rx_enabled) {
		k_mutex_unlock(&data->lock);
		return -EFAULT;
	}
	uint8_t *buf1 = data->rx_buf;
	uint8_t *buf2 = data->rx_next_buf;
	data->rx_enabled = false;
	data->rx_buf = NULL;
	data->rx_len = 0U;
	data->rx_offset = 0U;
	data->rx_next_buf = NULL;
	data->rx_next_len = 0U;
	uart_callback_t cb = data->cb;
	void *user_data = data->user_data;
	k_mutex_unlock(&data->lock);

	if (cb != NULL) {
		if (buf1 != NULL) {
			struct uart_event rel1 = {
				.type = UART_RX_BUF_RELEASED,
				.data.rx_buf.buf = buf1,
			};
			cb(dev, &rel1, user_data);
		}
		if (buf2 != NULL) {
			struct uart_event rel2 = {
				.type = UART_RX_BUF_RELEASED,
				.data.rx_buf.buf = buf2,
			};
			cb(dev, &rel2, user_data);
		}
		struct uart_event dis = {
			.type = UART_RX_DISABLED,
		};
		cb(dev, &dis, user_data);
	}

	return 0;
}

static void sim_uart_rx_thread(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);
	const struct device *dev = (const struct device *)arg1;
	struct sim_uart_async_data *data = dev->data;

	for (;;) {
		bool got_any = false;
		int fd = sim_uart_ensure_open(dev);

		if (fd >= 0) {
			for (;;) {
				k_mutex_lock(&data->lock, K_FOREVER);
				if (!data->rx_enabled || data->rx_buf == NULL) {
					k_mutex_unlock(&data->lock);
					break;
				}
				uint8_t *buf = data->rx_buf;
				size_t offset = data->rx_offset;
				size_t avail = data->rx_len - offset;
				uart_callback_t cb = data->cb;
				void *user_data = data->user_data;
				k_mutex_unlock(&data->lock);

				if (avail == 0U) {
					break;
				}

				int n = sim_tty_read_nonblock(fd, buf + offset, (int)avail);
				if (n <= 0) {
					break;
				}
				got_any = true;

				bool rotated = false;
				bool disabled = false;
				uint8_t *released_buf = NULL;

				k_mutex_lock(&data->lock, K_FOREVER);
				if (data->rx_enabled && data->rx_buf == buf) {
					data->rx_offset += (size_t)n;
					if (data->rx_offset >= data->rx_len) {
						released_buf = data->rx_buf;
						if (data->rx_next_buf != NULL) {
							data->rx_buf = data->rx_next_buf;
							data->rx_len = data->rx_next_len;
							data->rx_offset = 0U;
							data->rx_next_buf = NULL;
							data->rx_next_len = 0U;
							rotated = true;
						} else {
							data->rx_buf = NULL;
							data->rx_len = 0U;
							data->rx_offset = 0U;
							data->rx_enabled = false;
							disabled = true;
						}
					}
					cb = data->cb;
					user_data = data->user_data;
				} else {
					cb = NULL;
				}
				k_mutex_unlock(&data->lock);

				if (cb != NULL) {
					struct uart_event rdy = {
						.type = UART_RX_RDY,
						.data.rx = {
							.buf = buf,
							.offset = offset,
							.len = (size_t)n,
						},
					};
					cb(dev, &rdy, user_data);

					if (released_buf != NULL) {
						struct uart_event rel = {
							.type = UART_RX_BUF_RELEASED,
							.data.rx_buf.buf = released_buf,
						};
						cb(dev, &rel, user_data);
					}
					if (rotated) {
						struct uart_event req = {
							.type = UART_RX_BUF_REQUEST,
						};
						cb(dev, &req, user_data);
					} else if (disabled) {
						struct uart_event dis = {
							.type = UART_RX_DISABLED,
						};
						cb(dev, &dis, user_data);
					}
				}
			}
		}

		k_sleep(got_any ? K_USEC(500) : K_MSEC(1));
	}
}
#endif /* CONFIG_UART_ASYNC_API */

static DEVICE_API(uart, sim_uart_async_driver_api) = {
	.poll_in = sim_uart_poll_in,
	.poll_out = sim_uart_poll_out,
#ifdef CONFIG_UART_ASYNC_API
	.callback_set = sim_uart_async_callback_set,
	.tx = sim_uart_async_tx,
	.tx_abort = sim_uart_async_tx_abort,
	.rx_enable = sim_uart_async_rx_enable,
	.rx_disable = sim_uart_async_rx_disable,
	.rx_buf_rsp = sim_uart_async_rx_buf_rsp,
#endif
};

static int sim_uart_async_init(const struct device *dev)
{
	const struct sim_uart_async_config *cfg = dev->config;
	struct sim_uart_async_data *data = dev->data;

	k_mutex_init(&data->lock);
	data->fd = sim_tty_open(cfg->serial_port);
	if (data->fd < 0) {
		LOG_WRN("sim_uart_async(%s) deferred open on %s (err=%d)", dev->name,
			cfg->serial_port, data->fd);
	} else {
		LOG_INF("sim_uart_async(%s) ready on %s", dev->name, cfg->serial_port);
	}

#ifdef CONFIG_UART_ASYNC_API
	k_thread_create(&data->rx_thread, data->rx_stack,
			K_KERNEL_STACK_SIZEOF(data->rx_stack), sim_uart_rx_thread,
			(void *)dev, NULL, NULL, K_PRIO_PREEMPT(11), 0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, "hil_diag_rx");
#endif

	return 0;
}

#define SIM_UART_ASYNC_INIT(inst)                                                                  \
	static const struct sim_uart_async_config sim_uart_async_cfg_##inst = {                    \
		.serial_port = DT_INST_PROP(inst, serial_port),                                    \
	};                                                                                         \
	static struct sim_uart_async_data sim_uart_async_data_##inst;                              \
	DEVICE_DT_INST_DEFINE(inst, sim_uart_async_init, NULL, &sim_uart_async_data_##inst,        \
			      &sim_uart_async_cfg_##inst, POST_KERNEL,                             \
			      CONFIG_SERIAL_INIT_PRIORITY, &sim_uart_async_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_UART_ASYNC_INIT)
