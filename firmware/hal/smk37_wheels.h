/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 dspaudio
 * Ported to the M-Vave SMK-37 by andrii.tsyhanok (ra5ta). */
/* Self-calibrating pitch bend and modulation wheel trackers for the SMK-37.
 * Pure C (no hardware registers), so host tests can include this header directly. */
#ifndef SMK37_WHEELS_H
#define SMK37_WHEELS_H
#include <stdint.h>

#define SMK_WHEEL_DEADBAND  12
#define SMK_WHEEL_DRIFT_WIN 24
#define SMK_WHEEL_MIN_SPAN  80
#define SMK_WHEEL_DRIFT_MS  250u

typedef struct {
    uint8_t  primed;
    uint16_t rest;
    uint16_t lo;
    uint16_t hi;
    int16_t  bend;       /* -8192..8191 */
    uint32_t drift_ms;
} SmkPitchWheel;

typedef struct {
    uint8_t  primed;
    uint16_t lo;
    uint16_t hi;
    uint8_t  value;      /* 0..127 */
} SmkModWheel;

static inline uint16_t smk_wheel_clamp10(int v)
{
    return (uint16_t)(v < 0 ? 0 : v > 1023 ? 1023 : v);
}

static inline void smk_pitch_wheel_init(SmkPitchWheel *w)
{
    w->primed = 0;
    w->rest = 512u;
    w->lo = (uint16_t)(512u - SMK_WHEEL_MIN_SPAN);
    w->hi = (uint16_t)(512u + SMK_WHEEL_MIN_SPAN);
    w->bend = 0;
    w->drift_ms = 0;
}

/* Feed one 10-bit ADC sample (0..1023) and current ms timestamp.
 * Returns 1 if `w->bend` (-8192..8191) changed, 0 otherwise. */
static inline int smk_pitch_wheel_step(SmkPitchWheel *w, uint16_t adc, uint32_t now_ms)
{
    adc = smk_wheel_clamp10((int)adc);
    if (!w->primed) {
        w->primed = 1;
        w->rest = adc;
        w->lo = smk_wheel_clamp10((int)adc - SMK_WHEEL_MIN_SPAN);
        w->hi = smk_wheel_clamp10((int)adc + SMK_WHEEL_MIN_SPAN);
        w->bend = 0;
        w->drift_ms = now_ms;
        return 0;
    }
    if (adc < w->lo)
        w->lo = adc;
    if (adc > w->hi)
        w->hi = adc;

    int diff = (int)adc - (int)w->rest;
    int abs_diff = diff < 0 ? -diff : diff;

    /* Slow rest-center drift compensation while near center */
    if (abs_diff <= SMK_WHEEL_DRIFT_WIN) {
        if ((uint32_t)(now_ms - w->drift_ms) >= SMK_WHEEL_DRIFT_MS) {
            w->drift_ms = now_ms;
            if (diff > 0 && w->rest < 1023u)
                w->rest++;
            else if (diff < 0 && w->rest > 0u)
                w->rest--;
            if (w->lo > smk_wheel_clamp10((int)w->rest - SMK_WHEEL_MIN_SPAN))
                w->lo = smk_wheel_clamp10((int)w->rest - SMK_WHEEL_MIN_SPAN);
            if (w->hi < smk_wheel_clamp10((int)w->rest + SMK_WHEEL_MIN_SPAN))
                w->hi = smk_wheel_clamp10((int)w->rest + SMK_WHEEL_MIN_SPAN);
            diff = (int)adc - (int)w->rest;
            abs_diff = diff < 0 ? -diff : diff;
        }
    } else {
        w->drift_ms = now_ms;
    }

    int16_t next = 0;
    if (abs_diff > SMK_WHEEL_DEADBAND) {
        if (diff > 0) {
            int span = (int)w->hi - (int)w->rest - SMK_WHEEL_DEADBAND;
            if (span < 1)
                span = 1;
            int v = ((diff - SMK_WHEEL_DEADBAND) * 8191) / span;
            if (v > 8191)
                v = 8191;
            next = (int16_t)v;
        } else {
            int span = (int)w->rest - (int)w->lo - SMK_WHEEL_DEADBAND;
            if (span < 1)
                span = 1;
            int v = ((-diff - SMK_WHEEL_DEADBAND) * 8192) / span;
            if (v > 8192)
                v = 8192;
            next = (int16_t)-v;
        }
    }
    if (next != w->bend) {
        w->bend = next;
        return 1;
    }
    return 0;
}

static inline void smk_mod_wheel_init(SmkModWheel *w)
{
    w->primed = 0;
    w->lo = 0;
    w->hi = SMK_WHEEL_MIN_SPAN;
    w->value = 0;
}

/* Feed one 10-bit ADC sample (0..1023).
 * Returns 1 if `w->value` (0..127) changed, 0 otherwise. */
static inline int smk_mod_wheel_step(SmkModWheel *w, uint16_t adc)
{
    adc = smk_wheel_clamp10((int)adc);
    if (!w->primed) {
        w->primed = 1;
        w->lo = adc;
        w->hi = smk_wheel_clamp10((int)adc + SMK_WHEEL_MIN_SPAN);
        w->value = 0;
        return 0;
    }
    if (adc < w->lo) {
        w->lo = adc;
        if (w->hi < smk_wheel_clamp10((int)w->lo + SMK_WHEEL_MIN_SPAN))
            w->hi = smk_wheel_clamp10((int)w->lo + SMK_WHEEL_MIN_SPAN);
    }
    if (adc > w->hi)
        w->hi = adc;

    uint8_t next = 0;
    int above = (int)adc - (int)w->lo - SMK_WHEEL_DEADBAND;
    if (above > 0) {
        int span = (int)w->hi - (int)w->lo - SMK_WHEEL_DEADBAND;
        if (span < 1)
            span = 1;
        int v = (above * 127) / span;
        if (v > 127)
            v = 127;
        next = (uint8_t)v;
    }
    if (next != w->value) {
        w->value = next;
        return 1;
    }
    return 0;
}
#endif
