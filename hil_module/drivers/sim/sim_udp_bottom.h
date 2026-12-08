#ifndef RM_SENTRY_HIL_UDP_BOTTOM_H
#define RM_SENTRY_HIL_UDP_BOTTOM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int sim_udp_open_rx(uint16_t port);
int sim_udp_open_tx(void);
int sim_udp_send(int fd, uint16_t dst_port, const void *buf, int len);
int sim_udp_recv_nonblock(int fd, void *buf, int max_len);
void sim_udp_close(int fd);

#ifdef __cplusplus
}
#endif

#endif /* RM_SENTRY_HIL_UDP_BOTTOM_H */
