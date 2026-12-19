#ifndef RM_SENTRY_SIM_TTY_BOTTOM_H_
#define RM_SENTRY_SIM_TTY_BOTTOM_H_

int sim_tty_open(const char *path);
int sim_tty_write_nonblock(int fd, const void *buf, int len);
int sim_tty_read_nonblock(int fd, void *buf, int max_len);
void sim_tty_close(int fd);

#endif /* RM_SENTRY_SIM_TTY_BOTTOM_H_ */
