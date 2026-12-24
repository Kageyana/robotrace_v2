#ifndef CAPTURE_GATE_H
#define CAPTURE_GATE_H
#include <stdbool.h>
#include <stdint.h>

// waitId only reserves the stationary Start screen. A fresh local long press,
// its release, the matching request AND a new autonomous session are required.
typedef struct {
    uint32_t magic, version, ticket, mode, ready, millivolts, echo, request;
    uint32_t waitId, waitAck;
} CaptureMailbox;
typedef struct {
    uint32_t since, pendingAt, session, mode, previousHost;
    uint32_t active, waitingAt, idleAt;
    bool holding, blocked, releasing;
    bool disturbing;
    uint32_t disturbedAt, lastLeft, heldMs;
} CaptureGate;

static inline void captureCancel(CaptureGate *g, volatile CaptureMailbox *box, uint32_t now)
{
    g->blocked = true;
    g->idleAt = now;
    g->holding = g->releasing = g->disturbing = false;
    g->active = 0;
    box->ticket = box->request = box->echo = 0;
    box->waitAck = box->waitId = 0;
}

static inline bool captureStep(CaptureGate *g, volatile CaptureMailbox *box,
    uint32_t now, uint32_t host, uint32_t mode, bool eligible, bool left, bool released)
{
    const uint32_t id = box->waitId;
    if (g->blocked) {
        if (!released) g->idleAt = now;
        if (released && (uint32_t)(now-g->idleAt) >= 250U) g->blocked = false;
        return false;
    }
    if (!g->active) {
        if (!id) return false;
        if (!eligible || !released || id == host || id > 0x7fffffffU ||
            box->request || box->echo || box->ticket) {
            captureCancel(g,box,now);
            return false;
        }
        g->mode = mode;
        g->heldMs = 0;
        g->waitingAt = now;
        g->active = id;
        box->mode = mode;
        box->waitAck = id;
        return false;
    }
    if (!eligible || id != g->active || mode != g->mode ||
        (uint32_t)(now-g->waitingAt) >= 60000U ||
        (box->ticket && (!released || (uint32_t)(now-g->since) >= 30000U))) {
        captureCancel(g,box,now);
        return false;
    }
    if (!box->ticket) {
        if (box->request || box->echo) {
            captureCancel(g,box,now);
            return false;
        }
        // Only debounce during local authorization. No unobserved time, other
        // directions or release samples count toward the 1500 ms of LEFT.
        if (!left && !released) {
            if (!g->disturbing) g->disturbedAt = now;
            g->disturbing = true;
            g->releasing = false;
            if ((uint32_t)(now-g->disturbedAt) >= 20U) captureCancel(g,box,now);
            return false;
        }
        if (g->disturbing && (uint32_t)(now-g->disturbedAt) >= 20U) {
            captureCancel(g,box,now);
            return false;
        }
        if (left) {
            const uint32_t dt = now-g->lastLeft;
            if (!g->holding || dt > 50U) {
                g->since = now;
                g->heldMs = 0;
            } else if (!g->disturbing && !g->releasing && dt<=20U) {
                g->heldMs += dt;
            }
            g->lastLeft = now;
            g->holding = true;
            g->releasing = false;
        } else if (g->holding) {
            if (!g->releasing) {
                g->releasing = true;
                g->idleAt = now;
            } else if (g->heldMs<1500U && (uint32_t)(now-g->idleAt)>=40U) {
                g->holding = g->releasing = false;
                g->heldMs = 0;
            } else if ((uint32_t)(now-g->idleAt) >= 150U) {
                g->holding = g->releasing = false;
                g->since = g->pendingAt = now;
                g->previousHost = host;
                box->ticket = now | 1U;
            }
        }
        g->disturbing = false;
        return false;
    }
    const uint32_t request = box->request;
    if (!request) {
        g->pendingAt = now;
        g->previousHost = host;
        return false;
    }
    const bool valid = request == id && request != g->previousHost &&
        box->echo == box->ticket && (uint32_t)(now-g->pendingAt) < 1500U;
    if (valid && (host == 0U || host == g->previousHost)) return false;
    captureCancel(g,box,now);
    if (!valid || host != request) return false;
    g->session = request;
    return true;
}
#endif
