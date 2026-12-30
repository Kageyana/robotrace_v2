#ifndef LOG_TRANSFER_COLUMN_H_
#define LOG_TRANSFER_COLUMN_H_
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define LOG_COLUMN_CONTEXTS 192U
#define LOG_COLUMN_NODES 30U
#define LOG_COLUMN_SHARED_CONTEXTS 102U
#define LOG_COLUMN_SHARED_BYTES (LOG_COLUMN_SHARED_CONTEXTS * LOG_COLUMN_NODES * 2U)
#define LOG_COLUMN_LOOKAHEAD_BYTES 64U
_Static_assert((LOG_COLUMN_LOOKAHEAD_BYTES & (LOG_COLUMN_LOOKAHEAD_BYTES - 1U)) == 0U,
               "lookahead ring size must be a power of two");
#if defined(__GNUC__)
#define LOG_COLUMN_INLINE static inline __attribute__((always_inline))
#else
#define LOG_COLUMN_INLINE static inline
#endif

/* Model storage borrows the closed SD writer's 6 KiB, under its FatFs lock.
 * Byte accesses through memcpy preserve the shared buffer's declared type. */
typedef struct {
    uint8_t *shared;
    uint8_t local[(LOG_COLUMN_CONTEXTS - LOG_COLUMN_SHARED_CONTEXTS) * LOG_COLUMN_NODES * 2U];
    uint8_t history[2048];
    uint16_t stride, phase;
} LogTransferColumn;

LOG_COLUMN_INLINE uint8_t *logColumnModel(LogTransferColumn *model, unsigned column)
{
    column %= LOG_COLUMN_CONTEXTS;
    return column < LOG_COLUMN_SHARED_CONTEXTS ? model->shared + column * LOG_COLUMN_NODES * 2U :
        model->local + (column - LOG_COLUMN_SHARED_CONTEXTS) * LOG_COLUMN_NODES * 2U;
}

static inline int logColumnReset(LogTransferColumn *model, uint8_t *shared, size_t bytes, unsigned stride)
{
    if (!shared || bytes < LOG_COLUMN_SHARED_BYTES || !stride || stride > 2048U) return 0;
    model->shared = shared; model->stride = (uint16_t)stride; model->phase = 0;
    memset(model->history, 0, sizeof(model->history));
    for (unsigned column = 0; column < LOG_COLUMN_CONTEXTS; column++) {
        uint8_t *base = logColumnModel(model, column);
        for (unsigned node = 0; node < LOG_COLUMN_NODES; node++) {
            const uint16_t probability = 8192;
            memcpy(base + 2U * node, &probability, sizeof(probability));
        }
    }
    return 1;
}

typedef struct {
    uint64_t low;
    uint32_t range, pending;
    uint8_t cache, overflow, *output;
    size_t count, capacity;
} LogColumnRange;

LOG_COLUMN_INLINE void logColumnByte(LogColumnRange *coder, uint8_t value)
{
    if (coder->count < coder->capacity) coder->output[coder->count] = value;
    else coder->overflow = 1U;
    coder->count++;
}

LOG_COLUMN_INLINE void logColumnShift(LogColumnRange *coder)
{
    uint32_t low = (uint32_t)coder->low;
    unsigned carry = (unsigned)(coder->low >> 32);
    if (low < 0xff000000U || carry) {
        uint8_t next = coder->cache;
        do { logColumnByte(coder, (uint8_t)(next + carry)); next = 255; } while (--coder->pending);
        coder->cache = (uint8_t)(low >> 24);
    }
    coder->pending++;
    coder->low = (uint32_t)(low << 8);
}

LOG_COLUMN_INLINE void logColumnNibble(LogColumnRange *coder, uint8_t *models, unsigned value)
{
    unsigned node = 1;
#if defined(__GNUC__)
#pragma GCC unroll 4
#endif
    for (int bit = 3; bit >= 0; bit--) {
        uint16_t probability;
        uint8_t *at = models + 2U * (node - 1U);
        memcpy(&probability, at, sizeof(probability));
        uint32_t bound = (coder->range >> 14) * probability;
        unsigned one = (value >> bit) & 1U;
        if (one) {
            coder->low += bound; coder->range -= bound;
            probability -= probability >> 5;
        } else {
            coder->range = bound;
            probability += (16384U - probability) >> 5;
        }
        memcpy(at, &probability, sizeof(probability));
        while (coder->range < (1U << 24)) { coder->range <<= 8; logColumnShift(coder); }
        node = 2U * node + one;
    }
}

/* Each range block is independent; probabilities and the record history span
 * the file. Raw fallback still advances both models, so the receiver mirrors it.
 * Separate input/output keeps input unchanged. For input == output, writes
 * never pass the input retained in a small lookahead ring. RAW requires a read
 * the original block again: an encoded prefix may have overwritten it. */
#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static __attribute__((unused)) uint32_t logColumnEncode(LogTransferColumn *model, const uint8_t *input,
                                size_t length, uint8_t output[8192])
{
    if (!length || length > 8192U || !model->stride || model->stride > 2048U) return 0;
    const int inPlace = input == output;
    uint8_t ahead[LOG_COLUMN_LOOKAHEAD_BYTES];
    if (inPlace) memcpy(ahead, input, length < sizeof(ahead) ? length : sizeof(ahead));
    LogColumnRange coder = { .range = UINT32_MAX, .pending = 1, .output = output, .capacity = 8192U };
    for (size_t i = 0; i < length; i++) {
        unsigned column = model->phase;
        uint8_t original;
        if (inPlace) {
            const unsigned slot = i & (LOG_COLUMN_LOOKAHEAD_BYTES - 1U);
            original = ahead[slot];
            if (i + sizeof(ahead) < length) {
                ahead[slot] = input[i + sizeof(ahead)];
                coder.capacity = i + sizeof(ahead) + 1U;
            } else coder.capacity = length;
        } else original = input[i];
        uint8_t delta = (uint8_t)(original - model->history[column]);
        uint8_t symbol = (uint8_t)((delta << 1) ^ -(delta >> 7));
        uint8_t *base = logColumnModel(model, column);
        logColumnNibble(&coder, base, symbol >> 4);
        logColumnNibble(&coder, base + 30, symbol & 15U);
        model->history[column] = original;
        if (++model->phase == model->stride) model->phase = 0;
    }
    for (unsigned i = 0; i < 5; i++) logColumnShift(&coder);
    if (!coder.overflow && coder.count < length) return (uint32_t)coder.count | (uint32_t)(model->stride | 0x2000U) << 16;
    if (!inPlace) memcpy(output, input, length);
    return (uint32_t)length | (uint32_t)(model->stride | 0x1000U) << 16;
}
#endif
