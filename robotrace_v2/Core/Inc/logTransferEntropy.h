#ifndef LOG_TRANSFER_ENTROPY_H_
#define LOG_TRANSFER_ENTROPY_H_
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* One bounded model per file. The previous LZ4 block supplies probabilities;
 * no probability table is sent over BLE and no heap is used by this stage. */
typedef struct {
    uint16_t frequency[256];
    uint16_t cumulative[257];
} LogTransferEntropy;

static inline void logTransferEntropyReset(LogTransferEntropy *model)
{
    for (unsigned i = 0; i < 256; i++) {
        model->frequency[i] = 16;
        model->cumulative[i] = (uint16_t)(16 * i);
    }
    model->cumulative[256] = 4096;
}

#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static void logTransferEntropyUpdate(LogTransferEntropy *model, const uint8_t *data, size_t length)
{
    memset(model->frequency, 0, sizeof(model->frequency));
    for (size_t i = 0; i < length; i++) model->frequency[data[i]]++;
    unsigned most = 0, sum = 0;
    for (unsigned i = 1; i < 256; i++)
        if (model->frequency[i] > model->frequency[most]) most = i;
    for (unsigned i = 0; i < 256; i++) {
        model->frequency[i] = (uint16_t)(1U + (uint32_t)model->frequency[i] * 3840U / length);
        sum += model->frequency[i];
    }
    model->frequency[most] += (uint16_t)(4096U - sum);
    sum = 0;
    for (unsigned i = 0; i < 256; i++) {
        model->cumulative[i] = (uint16_t)sum;
        sum += model->frequency[i];
    }
    model->cumulative[256] = (uint16_t)sum;
}

/* rANS, scale 12 bits, lower state bound 2^23. Encoded bytes grow backwards
 * in a separate output buffer. Zero requests the unchanged LZ4 fallback.
 * Header: LZ4 length LE16, initial decoder state LE32, renormalization bytes. */
#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static size_t logTransferEntropyPack(const uint8_t *data, size_t length, uint8_t *output,
                                    size_t capacity, const LogTransferEntropy *model)
{
    if (!length || length > 8192 || capacity < 6) return 0;
    uint8_t *end = output + capacity, *at = end;
    uint32_t state = 1U << 23;
    for (size_t i = length; i--;) {
        unsigned byte = data[i];
        uint32_t frequency = model->frequency[byte];
        uint32_t limit = (1U << 19) * frequency;
        while (state >= limit) {
            if (at == output) return 0;
            *--at = (uint8_t)state;
            state >>= 8;
        }
        uint32_t quotient = state / frequency;
        state = (quotient << 12) + state - quotient * frequency + model->cumulative[byte];
    }
    if ((size_t)(at - output) < 6) return 0;
    at -= 6;
    at[0] = (uint8_t)length; at[1] = (uint8_t)(length >> 8);
    for (unsigned i = 0; i < 4; i++) at[2 + i] = (uint8_t)(state >> (8 * i));
    size_t bytes = (size_t)(end - at);
    if (bytes >= length) return 0;
    memmove(output, at, bytes);
    return bytes;
}
#endif
