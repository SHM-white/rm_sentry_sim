#include "sim_tty_bottom.h"

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

int sim_tty_open(const char *path)
{
	if (!path || path[0] == '\0') {
		return -EINVAL;
	}

	int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
	if (fd < 0) {
		return -errno;
	}

	struct termios tio;
	if (tcgetattr(fd, &tio) == 0) {
		tio.c_iflag &= ~(tcflag_t)(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR |
					   ICRNL | IXON);
		tio.c_oflag &= ~(tcflag_t)OPOST;
		tio.c_lflag &= ~(tcflag_t)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
		tio.c_cflag &= ~(tcflag_t)(CSIZE | PARENB);
		tio.c_cflag |= (CS8 | CLOCAL | CREAD);
		tio.c_cc[VMIN] = 0;
		tio.c_cc[VTIME] = 0;
		(void)tcsetattr(fd, TCSANOW, &tio);
	}

	return fd;
}

int sim_tty_write_nonblock(int fd, const void *buf, int len)
{
	if (fd < 0 || !buf || len <= 0) {
		return -EINVAL;
	}

	ssize_t n = write(fd, buf, (size_t)len);
	if (n < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) {
			return 0;
		}
		return -errno;
	}
	return (int)n;
}

int sim_tty_read_nonblock(int fd, void *buf, int max_len)
{
	if (fd < 0 || !buf || max_len <= 0) {
		return -EINVAL;
	}

	ssize_t n = read(fd, buf, (size_t)max_len);
	if (n < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) {
			return 0;
		}
		return -errno;
	}
	return (int)n;
}

void sim_tty_close(int fd)
{
	if (fd >= 0) {
		close(fd);
	}
}
