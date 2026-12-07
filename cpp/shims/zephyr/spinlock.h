#pragma once
struct k_spinlock {
    int dummy = 0;
};
using k_spinlock_key_t = int;

inline k_spinlock_key_t k_spin_lock(struct k_spinlock *) {
    return 0;
}
inline void k_spin_unlock(struct k_spinlock *, k_spinlock_key_t) {
}
