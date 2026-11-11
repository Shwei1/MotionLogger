#pragma once
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

// The implementation of ring buffer is inspired by kfifo from the Linux kernel.

// Type-erased ring buffer core. Should not be used directly, but only through the RING() macros.
struct RingCore__ {
    alignas(64) atomic_size_t head;
    size_t tail_cached;

    alignas(64) atomic_size_t tail;
    size_t head_cached;

    size_t mask;
    size_t esize;

    uint8_t *data;
};

void ring_core_init(struct RingCore__ *r, void *storage, size_t esize,
                    size_t n);

bool ring_core_push(struct RingCore__ *r, void const *el);

bool ring_core_pop(struct RingCore__ *r, void *out);

bool ring_core_peek(struct RingCore__ *r, void *out);

// RING(T, N) is an anonymous struct that can hold N elements of type T, representing a ring buffer.
// Each expansion defines a distinct type, so to use an instance of it make a typedef:
// typedef RING(float[3], 128) Float3RingBuffer;
// N must be a power of two. type member is only needed for macros to recover T via the typeof operator.
// The ring cannot be relocated. core.data always points into buf. Never copy by value after ring_init()
#define RING(T, N)                                                             \
    struct {                                                                   \
        union {                                                                \
            struct RingCore__ core;                                            \
            typeof(T)        *type;                                            \
        };                                                                     \
        typeof(T) buf[N];                                                      \
        static_assert((N) >= 2 && ((N) & ((N) - 1)) == 0,                      \
                      "RING size must be a power of two >= 2");                \
    }

// Initialises a ring. r is a pointer to a RING.
#define ring_init(r)                                                           \
    ({                                                                         \
        typeof(r) ri__ = (r);                                                  \
        ring_core_init(&ri__->core, ri__->buf, sizeof ri__->buf[0],            \
                       sizeof ri__->buf / sizeof ri__->buf[0]);                \
    })

// Push a value into a ring buffer.
// r is a ring instance
// value should be exactly the ring's element type
// returns true on success, false if the buffer is full.
#define ring_push(r, val)                                                      \
    ({                                                                         \
        typeof(r) rp__ = (r);                                                  \
        static_assert(                                                         \
            __builtin_types_compatible_p(typeof(*rp__->type), typeof(val)),    \
            "ring_push: value type does not match ring type.");                \
        typeof(*rp__->type) vp__ = (val);                                      \
        ring_core_push(&rp__->core, &vp__);                                    \
    })

// Pop an element from a ring buffer into *out.
// r is a ring instance
// out must be a pointer to ring's element type (T *)
// returns true on success, false if the ring is empty
#define ring_pop(r, out)                                                       \
    ({                                                                         \
        typeof(r) rq__ = (r);                                                  \
        static_assert(                                                         \
            __builtin_types_compatible_p(typeof(rq__->type), typeof(out)),     \
            "ring_pop: out must be a pointer to the ring type.");              \
        ring_core_pop(&rq__->core, (out));                                     \
    })

#define ring_peek(r, out)                                                      \
    ({                                                                         \
        typeof(r) rpo__ = (r);                                                 \
        static_assert(                                                         \
            __builtin_types_compatible_p(typeof(rpo__->type), typeof(out)),    \
            "ring_peek: out must be a pointer to the ring type.");             \
        ring_core_peek(&rpo__->core, (out));                                   \
    })
