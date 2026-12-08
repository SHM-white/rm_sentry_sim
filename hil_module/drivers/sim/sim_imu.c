#define DT_DRV_COMPAT rm_sentry_hil_imu

#include <errno.h>
#include <math.h>
#include <string.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "sim_udp_bottom.h"

LOG_MODULE_REGISTER(rm_sentry_hil_imu, LOG_LEVEL_INF);

struct __attribute__((packed)) sim_imu_packet {
	float ax;
	float ay;
	float az;
	float gx;
	float gy;
	float gz;
	float temp_c;
};

struct sim_imu_config {
	uint8_t board_id;
	uint16_t rx_port;
};

struct sim_imu_data {
	int rx_fd;
	struct sim_imu_packet latest;
};

static int sim_imu_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	ARG_UNUSED(chan);
	struct sim_imu_data *data = dev->data;
	struct sim_imu_packet pkt;

	for (;;) {
		int n = sim_udp_recv_nonblock(data->rx_fd, &pkt, (int)sizeof(pkt));
		if (n <= 0) {
			break;
		}
		if (n == (int)sizeof(pkt) && isfinite(pkt.ax) && isfinite(pkt.ay) &&
		    isfinite(pkt.az) && isfinite(pkt.gx) && isfinite(pkt.gy) && isfinite(pkt.gz)) {
			data->latest = pkt;
		}
	}
	return 0;
}

static int sim_imu_channel_get(const struct device *dev, enum sensor_channel chan,
			       struct sensor_value *val)
{
	struct sim_imu_data *data = dev->data;
	const struct sim_imu_packet *p = &data->latest;

	switch (chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
		sensor_value_from_double(&val[0], (double)p->ax);
		sensor_value_from_double(&val[1], (double)p->ay);
		sensor_value_from_double(&val[2], (double)p->az);
		return 0;
	case SENSOR_CHAN_GYRO_XYZ:
		sensor_value_from_double(&val[0], (double)p->gx);
		sensor_value_from_double(&val[1], (double)p->gy);
		sensor_value_from_double(&val[2], (double)p->gz);
		return 0;
	case SENSOR_CHAN_DIE_TEMP:
		sensor_value_from_double(&val[0], (double)p->temp_c);
		return 0;
	default:
		return -ENOTSUP;
	}
}

static DEVICE_API(sensor, sim_imu_driver_api) = {
	.sample_fetch = sim_imu_sample_fetch,
	.channel_get = sim_imu_channel_get,
};

static int sim_imu_init(const struct device *dev)
{
	const struct sim_imu_config *cfg = dev->config;
	struct sim_imu_data *data = dev->data;

	data->latest.ax = 0.0f;
	data->latest.ay = 0.0f;
	data->latest.az = 9.80665f;
	data->latest.gx = 0.0f;
	data->latest.gy = 0.0f;
	data->latest.gz = 0.0f;
	data->latest.temp_c = 25.0f;

	data->rx_fd = sim_udp_open_rx(cfg->rx_port);
	if (data->rx_fd < 0) {
		LOG_ERR("sim_imu(%s) UDP bind port %u failed: %d", dev->name, cfg->rx_port,
			data->rx_fd);
		return -EIO;
	}

	LOG_INF("sim_imu(%s) ready: board=%u rx_port=%u", dev->name, cfg->board_id, cfg->rx_port);
	return 0;
}

#define SIM_IMU_INIT(inst)                                                                         \
	static const struct sim_imu_config sim_imu_config_##inst = {                               \
		.board_id = DT_INST_PROP(inst, sim_board_id),                                      \
		.rx_port = DT_INST_PROP(inst, sim_rx_port),                                        \
	};                                                                                         \
	static struct sim_imu_data sim_imu_data_##inst;                                            \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, sim_imu_init, NULL, &sim_imu_data_##inst,               \
				     &sim_imu_config_##inst, POST_KERNEL,                          \
				     CONFIG_SENSOR_INIT_PRIORITY, &sim_imu_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SIM_IMU_INIT)
