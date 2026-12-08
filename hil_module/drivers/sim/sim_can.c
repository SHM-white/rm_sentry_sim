#define DT_DRV_COMPAT rm_sentry_hil_can

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sim_udp_bottom.h"

LOG_MODULE_REGISTER(rm_sentry_hil_can, LOG_LEVEL_INF);

struct __attribute__((packed)) sim_can_packet {
	uint8_t board_id;
	uint8_t bus_id;
	uint8_t dlc;
	uint8_t flags;
	uint32_t can_id;
	uint8_t data[8];
	uint32_t seq;
};

struct sim_can_filter {
	can_rx_callback_t rx_cb;
	void *cb_data;
	struct can_filter filter;
};

struct sim_can_config {
	struct can_driver_config common;
	uint8_t board_id;
	uint8_t bus_id;
	uint16_t tx_port;
	uint16_t rx_port;
};

struct sim_can_data {
	struct can_driver_data common;
	struct k_mutex mtx;
	int tx_fd;
	int rx_fd;
	uint32_t tx_seq;
	struct sim_can_filter filters[CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS];
	struct k_thread rx_thread;
	K_KERNEL_STACK_MEMBER(rx_stack, 4096);
};

static bool filter_match(const struct can_filter *filter, const struct can_frame *frame)
{
	if ((frame->flags & CAN_FRAME_IDE) != 0U) {
		if ((filter->flags & CAN_FILTER_IDE) == 0U) {
			return false;
		}
	} else {
		if ((filter->flags & CAN_FILTER_IDE) != 0U) {
			return false;
		}
	}

	return (frame->id & filter->mask) == (filter->id & filter->mask);
}

static void sim_can_rx_thread(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);
	const struct device *dev = (const struct device *)arg1;
	const struct sim_can_config *cfg = dev->config;
	struct sim_can_data *data = dev->data;
	struct sim_can_packet pkt;

	for (;;) {
		int got_any = 0;

		for (;;) {
			int n = sim_udp_recv_nonblock(data->rx_fd, &pkt, (int)sizeof(pkt));
			if (n <= 0) {
				break;
			}
			got_any = 1;
			if (n != (int)sizeof(pkt)) {
				continue;
			}
			if (!data->common.started) {
				continue;
			}
			if (pkt.board_id != cfg->board_id || pkt.bus_id != cfg->bus_id) {
				continue;
			}

			struct can_frame frame;
			memset(&frame, 0, sizeof(frame));
			frame.id = pkt.can_id;
			frame.dlc = pkt.dlc > CAN_MAX_DLC ? CAN_MAX_DLC : pkt.dlc;
			frame.flags = pkt.flags;
			memcpy(frame.data, pkt.data, sizeof(frame.data));

			k_mutex_lock(&data->mtx, K_FOREVER);
			for (int i = 0; i < CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS; i++) {
				if (data->filters[i].rx_cb != NULL &&
				    filter_match(&data->filters[i].filter, &frame)) {
					struct can_frame copy = frame;
					data->filters[i].rx_cb(dev, &copy, data->filters[i].cb_data);
				}
			}
			k_mutex_unlock(&data->mtx);
		}

		k_sleep(got_any ? K_USEC(500) : K_MSEC(1));
	}
}

static int sim_can_get_capabilities(const struct device *dev, can_mode_t *cap)
{
	ARG_UNUSED(dev);
	*cap = CAN_MODE_NORMAL | CAN_MODE_LOOPBACK;
	return 0;
}

static int sim_can_start(const struct device *dev)
{
	struct sim_can_data *data = dev->data;

	if (data->common.started) {
		return -EALREADY;
	}
	data->common.started = true;
	return 0;
}

static int sim_can_stop(const struct device *dev)
{
	struct sim_can_data *data = dev->data;

	if (!data->common.started) {
		return -EALREADY;
	}
	data->common.started = false;
	return 0;
}

static int sim_can_set_mode(const struct device *dev, can_mode_t mode)
{
	struct sim_can_data *data = dev->data;

	if (data->common.started) {
		return -EBUSY;
	}
	if ((mode & ~(CAN_MODE_NORMAL | CAN_MODE_LOOPBACK)) != 0U) {
		return -ENOTSUP;
	}
	data->common.mode = mode;
	return 0;
}

static int sim_can_set_timing(const struct device *dev, const struct can_timing *timing)
{
	struct sim_can_data *data = dev->data;
	ARG_UNUSED(timing);

	if (data->common.started) {
		return -EBUSY;
	}
	return 0;
}

static int sim_can_send(const struct device *dev, const struct can_frame *frame,
			k_timeout_t timeout, can_tx_callback_t callback, void *user_data)
{
	ARG_UNUSED(timeout);
	const struct sim_can_config *cfg = dev->config;
	struct sim_can_data *data = dev->data;

	if (!data->common.started) {
		return -ENETDOWN;
	}
	if (frame->dlc > CAN_MAX_DLC) {
		return -EINVAL;
	}

	struct sim_can_packet pkt;
	memset(&pkt, 0, sizeof(pkt));
	pkt.board_id = cfg->board_id;
	pkt.bus_id = cfg->bus_id;
	pkt.dlc = frame->dlc;
	pkt.flags = frame->flags;
	pkt.can_id = frame->id;
	memcpy(pkt.data, frame->data, sizeof(pkt.data));
	pkt.seq = ++data->tx_seq;

	int ret = sim_udp_send(data->tx_fd, cfg->tx_port, &pkt, (int)sizeof(pkt));
	if (ret < 0) {
		if (callback != NULL) {
			callback(dev, ret, user_data);
		}
		return ret;
	}

	if (callback != NULL) {
		callback(dev, 0, user_data);
	}
	return 0;
}

static int sim_can_add_rx_filter(const struct device *dev, can_rx_callback_t callback,
				 void *user_data, const struct can_filter *filter)
{
	struct sim_can_data *data = dev->data;
	int filter_id = -ENOSPC;

	if (callback == NULL || filter == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->mtx, K_FOREVER);
	for (int i = 0; i < CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS; i++) {
		if (data->filters[i].rx_cb == NULL) {
			data->filters[i].rx_cb = callback;
			data->filters[i].cb_data = user_data;
			data->filters[i].filter = *filter;
			filter_id = i;
			break;
		}
	}
	k_mutex_unlock(&data->mtx);
	return filter_id;
}

static void sim_can_remove_rx_filter(const struct device *dev, int filter_id)
{
	struct sim_can_data *data = dev->data;

	if (filter_id < 0 || filter_id >= CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS) {
		return;
	}
	k_mutex_lock(&data->mtx, K_FOREVER);
	data->filters[filter_id].rx_cb = NULL;
	data->filters[filter_id].cb_data = NULL;
	k_mutex_unlock(&data->mtx);
}

static int sim_can_get_state(const struct device *dev, enum can_state *state,
			     struct can_bus_err_cnt *err_cnt)
{
	struct sim_can_data *data = dev->data;

	if (state != NULL) {
		*state = data->common.started ? CAN_STATE_ERROR_ACTIVE : CAN_STATE_STOPPED;
	}
	if (err_cnt != NULL) {
		err_cnt->tx_err_cnt = 0;
		err_cnt->rx_err_cnt = 0;
	}
	return 0;
}

static void sim_can_set_state_change_callback(const struct device *dev,
					      can_state_change_callback_t callback,
					      void *user_data)
{
	struct sim_can_data *data = dev->data;
	data->common.state_change_cb = callback;
	data->common.state_change_cb_user_data = user_data;
}

static int sim_can_get_core_clock(const struct device *dev, uint32_t *rate)
{
	ARG_UNUSED(dev);
	*rate = 16000000U;
	return 0;
}

static int sim_can_get_max_filters(const struct device *dev, bool ide)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ide);
	return CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS;
}

static DEVICE_API(can, sim_can_driver_api) = {
	.get_capabilities = sim_can_get_capabilities,
	.start = sim_can_start,
	.stop = sim_can_stop,
	.set_mode = sim_can_set_mode,
	.set_timing = sim_can_set_timing,
	.send = sim_can_send,
	.add_rx_filter = sim_can_add_rx_filter,
	.remove_rx_filter = sim_can_remove_rx_filter,
	.get_state = sim_can_get_state,
	.set_state_change_callback = sim_can_set_state_change_callback,
	.get_core_clock = sim_can_get_core_clock,
	.get_max_filters = sim_can_get_max_filters,
	.timing_min = {.sjw = 1, .prop_seg = 0, .phase_seg1 = 2, .phase_seg2 = 2, .prescaler = 1},
	.timing_max = {.sjw = 128, .prop_seg = 0, .phase_seg1 = 256, .phase_seg2 = 128, .prescaler = 32},
};

static int sim_can_init(const struct device *dev)
{
	const struct sim_can_config *cfg = dev->config;
	struct sim_can_data *data = dev->data;

	k_mutex_init(&data->mtx);
	for (int i = 0; i < CONFIG_RM_SENTRY_HIL_CAN_MAX_FILTERS; i++) {
		data->filters[i].rx_cb = NULL;
	}

	data->tx_fd = sim_udp_open_tx();
	data->rx_fd = sim_udp_open_rx(cfg->rx_port);
	if (data->tx_fd < 0 || data->rx_fd < 0) {
		LOG_ERR("sim_can(%s) UDP open failed: tx=%d rx=%d (port %u)", dev->name, data->tx_fd,
			data->rx_fd, cfg->rx_port);
		return -EIO;
	}

	k_tid_t tid = k_thread_create(&data->rx_thread, data->rx_stack,
				      K_KERNEL_STACK_SIZEOF(data->rx_stack),
				      sim_can_rx_thread, (void *)dev, NULL, NULL,
				      K_PRIO_COOP(4), 0, K_NO_WAIT);
	k_thread_name_set(tid, dev->name);

	LOG_INF("sim_can(%s) ready: board=%u bus=%u tx_port=%u rx_port=%u", dev->name,
		cfg->board_id, cfg->bus_id, cfg->tx_port, cfg->rx_port);
	return 0;
}

#define SIM_CAN_INIT(inst)                                                                         \
	static const struct sim_can_config sim_can_config_##inst = {                               \
		.common = CAN_DT_DRIVER_CONFIG_INST_GET(inst, 0, 1000000),                         \
		.board_id = DT_INST_PROP(inst, sim_board_id),                                      \
		.bus_id = DT_INST_PROP(inst, sim_bus_id),                                          \
		.tx_port = DT_INST_PROP(inst, sim_tx_port),                                        \
		.rx_port = DT_INST_PROP(inst, sim_rx_port),                                        \
	};                                                                                         \
	static struct sim_can_data sim_can_data_##inst;                                            \
	CAN_DEVICE_DT_INST_DEFINE(inst, sim_can_init, NULL, &sim_can_data_##inst,                  \
				  &sim_can_config_##inst, POST_KERNEL, CONFIG_CAN_INIT_PRIORITY,   \
				  &sim_can_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_CAN_INIT)
