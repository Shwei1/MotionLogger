#include "ring_buffer.h"
#include <stdatomic.h>
#include <string.h>

void ring_core_init(struct RingCore__ *r, void *storage, size_t esize,
                    size_t n) {
    atomic_init(&r->head, 0u);
    atomic_init(&r->tail, 0u);
    r->mask  = n - 1;
    r->esize = esize;
    r->data  = storage;
}

bool ring_core_push(struct RingCore__ *r, void const *el) {
    size_t head = atomic_load_explicit(&r->head, memory_order_relaxed);

    if (head - r->tail_cached > r->mask) {     // == n, i.e. looks full
        r->tail_cached = atomic_load_explicit(&r->tail, memory_order_acquire);
        if (head - r->tail_cached > r->mask) { // really full
            return false;
        }
    }
    memcpy(r->data + (head & r->mask) * r->esize, el, r->esize);
    atomic_store_explicit(&r->head, head + 1, memory_order_release);
    return true;
}

bool ring_core_pop(struct RingCore__ *r, void *out) {
    size_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);

    if (tail == r->head_cached) { // looks empty
        r->head_cached = atomic_load_explicit(&r->head, memory_order_acquire);
        if (tail == r->head_cached) {
            return false;
        }
    }
    memcpy(out, r->data + (tail & r->mask) * r->esize, r->esize);
    atomic_store_explicit(&r->tail, tail + 1, memory_order_release);
    return true;
}

bool ring_core_peek(struct RingCore__ *r, void *out) {
    size_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);

    if (tail == r->head_cached) {
        r->head_cached = atomic_load_explicit(&r->head, memory_order_acquire);
        if (tail == r->head_cached) {
            return false;
        }
    }
    memcpy(out, r->data + (tail & r->mask) * r->esize, r->esize);
    return true;
}
