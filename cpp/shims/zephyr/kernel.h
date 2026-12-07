#pragma once
#include <cstdint>

#ifndef CONFIG_SKYWALKER_COMMAND_SERVICE
#define CONFIG_SKYWALKER_COMMAND_SERVICE 1
#endif
#ifndef CONFIG_SKYWALKER_COMMAND_STACK_SIZE
#define CONFIG_SKYWALKER_COMMAND_STACK_SIZE 2048
#endif
#define K_KERNEL_STACK_MEMBER(name, size) std::uint8_t name[size]{}

inline std::int64_t k_uptime_ticks() {
    return 0;
}
inline std::uint64_t k_ticks_to_us_floor64(std::int64_t t) {
    return static_cast<std::uint64_t>(t);
}
struct k_mutex {
    int dummy = 0;
};
struct k_sem {
    int dummy = 0;
};
struct k_thread {
    int dummy = 0;
};
