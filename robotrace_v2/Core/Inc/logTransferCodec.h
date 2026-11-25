#ifndef LOG_TRANSFER_CODEC_H_
#define LOG_TRANSFER_CODEC_H_
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "logTransferEntropy.h"

/* Independent LZ4 blocks. The caller owns all storage; no heap/ISR work.
 * Leave the final five bytes literal, as required by the LZ4 block format.
 * Zero means that the raw block should be sent instead. */
static inline uint32_t logTransferHash(const uint8_t *p)
{
    uint32_t value;
    memcpy(&value, p, sizeof(value));
    return (value * 2654435761U) >> 22;
}

#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static size_t logTransferPack(const uint8_t *src, size_t length, uint8_t *dst,
                              size_t capacity, uint16_t table[1024])
{
    size_t at = 0, anchor = 0, out = 0;
    memset(table, 0xff, 1024 * sizeof(*table));
#define PACK_BYTE(v) do { if (out >= capacity) return 0; dst[out++] = (uint8_t)(v); } while (0)
#define PACK_LENGTH(v) do { size_t extra_ = (v); while (extra_ >= 255) { PACK_BYTE(255); extra_ -= 255; } PACK_BYTE(extra_); } while (0)
    while (at + 12 <= length) {
        uint32_t hash = logTransferHash(src + at);
        size_t previous = table[hash];
        table[hash] = (uint16_t)at;
        if (previous >= at || memcmp(src + previous, src + at, 4)) { at++; continue; }
        size_t match = 4;
        while (at + match < length - 5 && src[previous + match] == src[at + match]) match++;
        size_t literals = at - anchor, code = match - 4;
        PACK_BYTE(((literals < 15 ? literals : 15) << 4) | (code < 15 ? code : 15));
        if (literals >= 15) PACK_LENGTH(literals - 15);
        if (literals > capacity - out) return 0;
        memcpy(dst + out, src + anchor, literals); out += literals;
        size_t distance = at - previous;
        PACK_BYTE(distance); PACK_BYTE(distance >> 8);
        if (code >= 15) PACK_LENGTH(code - 15);
        at += match; anchor = at;
        if (at >= 2 && at + 4 <= length) table[logTransferHash(src + at - 2)] = (uint16_t)(at - 2);
    }
    size_t literals = length - anchor;
    PACK_BYTE((literals < 15 ? literals : 15) << 4);
    if (literals >= 15) PACK_LENGTH(literals - 15);
    if (literals > capacity - out) return 0;
    memcpy(dst + out, src + anchor, literals); out += literals;
#undef PACK_BYTE
#undef PACK_LENGTH
    return out < length ? out : 0;
}

/* Reversible record-stride XOR and byte-column shuffle improve compression of
 * slowly changing numeric logs. Both halves of the existing mailbox are reused.
 * Low 16 bits: wire bytes. High 16 bits: predictor stride (zero for raw).
 * Input is in the upper half; output is always published in the lower half. */
#if defined(__GNUC__)
__attribute__((optimize("O3")))
#endif
static uint32_t logTransferEncodeMode(uint8_t mailbox[16384], size_t length,
                                     size_t stride, uint16_t table[1024], LogTransferEntropy *entropy)
{
    uint8_t *raw = mailbox + 8192;
    if (!length || length > 8192 || !stride || stride > 2048) return 0;
    for (size_t i = length; i-- > stride;) {
        if (entropy) {
            uint8_t delta = (uint8_t)(raw[i] - raw[i - stride]);
            raw[i] = (uint8_t)((delta << 1) ^ -(delta >> 7));
        } else raw[i] ^= raw[i - stride];
    }
    size_t out = 0;
    for (size_t column = 0; column < stride; column++)
        for (size_t i = column; i < length; i += stride) mailbox[out++] = raw[i];
    size_t packed = logTransferPack(mailbox, length, raw, 8192, table);
    if (packed) {
        if (entropy) {
            size_t coded = logTransferEntropyPack(raw, packed, mailbox, 8192, entropy);
            logTransferEntropyUpdate(entropy, raw, packed);
            if (coded) return (uint32_t)coded | (uint32_t)(stride | 0xc000U) << 16;
        }
        memcpy(mailbox, raw, packed);
        return (uint32_t)packed | (uint32_t)(stride | (entropy ? 0x4000U : 0U)) << 16;
    }
    /* The shuffled input remains intact even when packing fills its output. */
    out = 0;
    for (size_t column = 0; column < stride; column++)
        for (size_t i = column; i < length; i += stride) raw[i] = mailbox[out++];
    for (size_t i = stride; i < length; i++) {
        if (entropy) raw[i] = (uint8_t)(raw[i - stride] + ((raw[i] >> 1) ^ -(raw[i] & 1U)));
        else raw[i] ^= raw[i - stride];
    }
    memcpy(mailbox, raw, length);
    return (uint32_t)length;
}
static inline uint32_t logTransferEncode(uint8_t mailbox[16384], size_t length,
                                         size_t stride, uint16_t table[1024])
{
    return logTransferEncodeMode(mailbox, length, stride, table, NULL);
}
static inline uint32_t logTransferEncodeV4(uint8_t mailbox[16384], size_t length,
                                           size_t stride, uint16_t table[1024], LogTransferEntropy *entropy)
{
    return logTransferEncodeMode(mailbox, length, stride, table, entropy);
}
#endif
