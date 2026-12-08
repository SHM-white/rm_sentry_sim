#include "sim_udp_bottom.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

int sim_udp_open_rx(uint16_t port)
{
	int fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0) {
		return -errno;
	}

	int reuse = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

	int flags = fcntl(fd, F_GETFL, 0);
	if (flags >= 0) {
		fcntl(fd, F_SETFL, flags | O_NONBLOCK);
	}

	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	addr.sin_port = htons(port);

	if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		int err = -errno;
		close(fd);
		return err;
	}

	return fd;
}

int sim_udp_open_tx(void)
{
	int fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0) {
		return -errno;
	}

	int flags = fcntl(fd, F_GETFL, 0);
	if (flags >= 0) {
		fcntl(fd, F_SETFL, flags | O_NONBLOCK);
	}

	return fd;
}

int sim_udp_send(int fd, uint16_t dst_port, const void *buf, int len)
{
	if (fd < 0 || !buf || len <= 0) {
		return -EINVAL;
	}

	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	addr.sin_port = htons(dst_port);

	ssize_t sent = sendto(fd, buf, (size_t)len, 0, (struct sockaddr *)&addr, sizeof(addr));
	if (sent < 0) {
		return -errno;
	}
	return (int)sent;
}

int sim_udp_recv_nonblock(int fd, void *buf, int max_len)
{
	if (fd < 0 || !buf || max_len <= 0) {
		return -EINVAL;
	}

	ssize_t n = recv(fd, buf, (size_t)max_len, 0);
	if (n < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) {
			return 0;
		}
		return -errno;
	}
	return (int)n;
}

void sim_udp_close(int fd)
{
	if (fd >= 0) {
		close(fd);
	}
}
