/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments
 * Ported to the M-Vave SMK-37 by andrii.tsyhanok (ra5ta). */
/* SMK-37 Pro / Elite / MKE-P37 panel & 37-key velocity keybed scanner.
 *
 * Driven from the 2 kHz TIMER5 ISR via fm1_input_step():
 *   - Two HC164 shift registers (SER = PA1):
 *       SR1 (CLK = PA6) scans the 8 keybed columns (KC0..KC7) for 37 velocity
 *       keys (each key has first-make A and second-make B contacts on
 *       PE9/PE8/PH8/PC9/PA3/PE7/PA4/PA8/PA9/PA10; C6 is direct on PB3/PB1).
 *       SR2 (CLK = PA5) scans 8 panel columns:
 *         cols 0..2: 18 buttons (active-low on PH7/PH5/PH4/PH3/PH2/PH1/PH0)
 *         cols 3..5: 8 quadrature encoders (K1..K8, active-low on PH7..PH2)
 *         cols 6..7 + col 2: 19 single-colour button LEDs (sinks on PH5..PH0,
 *                            PB9, PE6, PH9; col 7 is shared with analog mux)
 *   - When SR2 reaches col 7, the 4051 mux on (PH0, PH2, PH1) selects one of
 *     the 4 faders (ch 0..3 -> PA2, GPADC ch 1) and theGPADC also samples the
 *     pitch wheel (PB0, ch 4), mod wheel (PB4, ch 6) and battery (PA7, ch 2).
 *   - 16 velocity pads: 2x8 pressure grid driven on (PC7, PC6) and read on 8
 *     GPADC channels (PB8/PC3/PC0/PA10/PA9/PA8/PA4/PA3); while the two pad
 *     rows are sampled, those 5 PORTA/PORTC pins are briefly switched from
 *     digital key-row inputs to analog inputs and then restored.
 *
 * Exposes the same `fm1_in` struct and `fm1_led_key()` / `fm1_adc_read()` API
 * as `fm1_input.h` + `fm1_adc.h`, plus SMK-37 extras (`key_vel[37]`,
 * `fader[4]`, `adc_pitch`, `adc_mod`, `pad_vel[16]`, outer keys C3..E3 and
 * G#5..C6). */
#ifndef SMK_INPUT_H
#define SMK_INPUT_H
#include "fm1_gpio.h"

#define FM1_NCOL 11u
#define FM1_NENC 7u
#define SMK_NENC_HW 8u
#define SMK_NBTN 18u
#define SMK_NKEYS 37u
#define SMK_NPADS 16u
/* Key index of F3 in the 37-key C3..C6 keybed (0 = C3 .. 5 = F3 .. 31 = G5 .. 36 = C6) */
#define SMK_KEY_F3 5u

#define FM1_GPADC_CON FM1_REG(0x11000)
#define FM1_GPADC_RES FM1_REG(0x11004)
#define FM1_ADC_BAT 2u
#define FM1_ADC_MASTER 9u

struct fm1_input {
    uint8_t raw[FM1_NCOL];
    uint8_t deb[FM1_NCOL];
    uint8_t cnt[FM1_NCOL][8];
    uint8_t enc_prev[FM1_NENC];
    uint8_t enc_last[FM1_NENC];
    int8_t enc_steps[FM1_NENC];
    int8_t enc8_steps[SMK_NENC_HW];
    uint8_t enc8_prev[SMK_NENC_HW];
    uint8_t enc8_last[SMK_NENC_HW];
    uint32_t buttons;       /* debounced 18 SMK buttons (bits 0..17, 1 = pressed) */
    uint32_t btn_Down;      /* rising edges */
    uint32_t btn_up;        /* falling edges */
    uint32_t notes;         /* 27 keys F3..G5 (bits 0..26, 1 = held) + 16 pads ORed in */
    uint32_t note_dn;       /* rising edges of notes */
    uint32_t note_up;       /* falling edges of notes */
    uint8_t key_vel[SMK_NKEYS]; /* last note-on velocity (1..127) per physical key 0..36 */
    uint8_t pad_vel[SMK_NPADS]; /* last note-on velocity (1..127) per pad 0..15 */
    uint16_t pads;          /* 16 pads (bits 0..15, 1 = held) */
    uint16_t pad_dn;
    uint16_t pad_up;
    uint16_t fader[4];      /* 4 faders, 0..1023 */
    uint16_t adc_pitch;     /* pitch bend wheel, 0..1023 (~512 center) */
    uint16_t adc_mod;       /* mod wheel, 0..1023 */
    uint16_t adc_bat;       /* battery divider on PA7, 0..1023 */
    uint16_t virtual_master;/* 0..1023, steered by encoder K1 (enc8[0]) for fm1_adc_read(FM1_ADC_MASTER) */
    uint8_t col;
    uint32_t frames;
};

static volatile struct fm1_input fm1_in;
static volatile uint8_t fm1_led[FM1_NCOL];
/* 19 SMK-37 button LEDs (active-low sinks across SR2 cols 6, 7, 2) */
static volatile uint32_t smk_btn_leds = 0x7FFFFu;

/* Outer-key events (keys 0..4 = C3..E3, keys 32..36 = G#5..C6) queued for main loop */
#define SMK_EXTQ 32u
static volatile uint16_t smk_ext_q[SMK_EXTQ]; /* bit 15 = down, bits 14..8 = vel, bits 7..0 = key 0..36 */
static volatile uint8_t smk_ext_w, smk_ext_r;

static inline int smk_extkey_take(uint8_t *key, uint8_t *vel, int *down)
{
    if (smk_ext_r == smk_ext_w)
        return 0;
    uint16_t ev = smk_ext_q[smk_ext_r & (SMK_EXTQ - 1u)];
    smk_ext_r++;
    *key = (uint8_t)(ev & 0x7Fu);
    *vel = (uint8_t)((ev >> 8) & 0x7Fu);
    *down = (ev >> 15) & 1;
    return 1;
}

/* Pad layout mode:
 *   0 = keyboard order (bottom row = low notes F3..F4, top row = high notes G4..G5)
 *   1 = reading order (top-left pad 1 = step 1 / layer 1, bottom-right pad 16 = step 16) */
static volatile uint8_t smk_pad_grid;

/* Map hardware pad 0..15 (0..7 = top row L->R, 8..15 = bottom row L->R) to white key 0..26 */
static const uint8_t SMK_WHITE_KEY[16] = {
    0, 2, 4, 5, 7, 9, 11, 12, 14, 16, 17, 19, 21, 23, 24, 26
};

static inline uint8_t smk_pad_to_key(uint32_t pad)
{
    uint32_t logical = smk_pad_grid ? (pad & 15u) : ((pad ^ 8u) & 15u);
    return SMK_WHITE_KEY[logical];
}

/* Map FM-1's 14 button LED IDs (0..13) onto SMK-37's 19 button LEDs:
 *   SMK button LED indices (stock Scan_all, 3 columns x 9 sinks):
 *     col 0 (SR2 bit 6): 0=OCT-, 1=OCT+, 2=ARP, 3=NOTE_REPEAT, 4=SCALE, 5=CHORD, 6=GLOBE, 7=BT, 8=FADER_BANK
 *     col 1 (SR2 bit 7): 9=PATCH, 10=PARA, 11=FX, 12=SEQ, 13=SEQ_PLAY, 14=SEQ_REC, 15=<, 16=>, 17=KNOB_BANK
 *     col 2 (SR2 bit 2): 18=PLAY_RED */
static const uint8_t SMK_FM1_LED_MAP[14] = {
    0,  /*  0 OCT-  -> OCT- */
    1,  /*  1 OCT+  -> OCT+ */
    11, /*  2 FX    -> FX */
    4,  /*  3 SEL   -> SCALE */
    5,  /*  4 ENV   -> CHORD */
    3,  /*  5 LFO   -> NOTE REPEAT */
    10, /*  6 EDIT  -> PARA */
    6,  /*  7 GLO   -> GLOBE */
    9,  /*  8 HOME  -> PATCH */
    7,  /*  9 SAVE  -> BT */
    2,  /* 10 ARP   -> ARP */
    12, /* 11 SEQ   -> SEQ */
    13, /* 12 PLAY  -> SEQ PLAY */
    14, /* 13 REC   -> SEQ REC */
};

static inline void fm1_led_key(uint32_t id, int on)
{
    if (id < 14u) {
        uint32_t b = SMK_FM1_LED_MAP[id];
        if (on)
            smk_btn_leds |= (1u << b);
        else
            smk_btn_leds &= ~(1u << b);
        if (id == 12u)
            smk_btn_leds &= ~(1u << 18); /* keep red PLAY die off */
    }
}

static inline void smk_led_btn(uint32_t smk_id, int on)
{
    if (smk_id < 19u) {
        if (on)
            smk_btn_leds |= (1u << smk_id);
        else
            smk_btn_leds &= ~(1u << smk_id);
    }
}

static inline void fm1_led_all(int on)
{
    smk_btn_leds = on ? 0x3FFFFu : 0u; /* bit 18 (red PLAY die) stays off */
}

static inline uint16_t smk_gpadc_once(uint32_t ch)
{
    uint32_t n = 800;
    FM1_GPADC_CON = (4u << 19) | (3u << 16) | ((ch & 0xFu) << 8) | (1u << 4) | (1u << 3) | 1u;
    FM1_GPADC_CON |= (1u << 6);
    while (!(FM1_GPADC_CON & (1u << 7)) && --n)
        ;
    return (uint16_t)(FM1_GPADC_RES & 0x3FFu);
}

static inline void fm1_adc_init(void)
{
    fm1_pin_analog(FM1_PORTA, 7); /* ch 2: battery */
    fm1_pin_analog(FM1_PORTA, 2); /* ch 1: 4051 mux (faders) */
    fm1_pin_analog(FM1_PORTB, 0); /* ch 4: pitch wheel */
    fm1_pin_analog(FM1_PORTB, 4); /* ch 6: mod wheel */
    fm1_pin_analog(FM1_PORTB, 8); /* ch 7: pad col 0 */
    fm1_pin_analog(FM1_PORTC, 3); /* ch 8: pad col 1 */
    fm1_pin_analog(FM1_PORTC, 0); /* ch 9: pad col 2 */
}

static inline uint16_t fm1_adc_read(uint32_t ch)
{
    if (ch == FM1_ADC_MASTER)
        return fm1_in.virtual_master;
    if (ch == FM1_ADC_BAT)
        return fm1_in.adc_bat;
    return smk_gpadc_once(ch);
}

/* ------------------------------------------- 37-key velocity scanner --- */
/* Keybed scan state: each key has first contact A and second contact B.
 * While A is closed and B is still open, `t_ab[k]` counts scan ticks (at 250 Hz
 * per key column, or 1 kHz if we scan 4 key columns per 2 kHz ISR tick) up to
 * 255 so we can map Δt -> velocity 1..127. */
static struct {
    uint8_t state[SMK_NKEYS]; /* 0 = up, 1 = A closed (timing), 2 = down (B closed), 3 = release debounce */
    uint8_t rel[SMK_NKEYS];
    uint16_t t_ab[SMK_NKEYS];
    uint32_t held_lo;         /* keys 0..31 bitmask */
    uint8_t held_hi;          /* keys 32..36 bitmask */
    uint8_t fader_mux;
    uint16_t fader_ema[4];
    uint8_t fader_init;
    uint8_t pad_cnt[SMK_NPADS];
    uint16_t pad_peak[SMK_NPADS];
    uint8_t btn_cnt[SMK_NBTN];
    uint16_t trim_fast[SMK_NKEYS]; /* factory fast-strike count per key (from 0xC1000, or 0) */
    uint16_t trim_slow[SMK_NKEYS]; /* factory slow-strike count per key (from 0xC1000, or 0) */
} smk_ks;

/* Read-only factory keybed velocity calibration in `trimdat` at flash 0xC1000.
 * If valid per-key fast/slow 16-bit LE bounds are present, load them once at
 * boot; if unprogrammed (0xFFFF) or out of range, fall back to the default curve. */
#define SMK_TRIM_FLASH 0x0C1000u

static inline void smk_trim_load(const uint8_t *trim)
{
    uint32_t k, valid = 0;
    if (!trim)
        return;
    for (k = 0; k < SMK_NKEYS; k++) {
        uint16_t a = (uint16_t)(trim[k * 4u] | ((uint16_t)trim[k * 4u + 1u] << 8));
        uint16_t b = (uint16_t)(trim[k * 4u + 2u] | ((uint16_t)trim[k * 4u + 3u] << 8));
        uint16_t fast = a < b ? a : b;
        uint16_t slow = a < b ? b : a;
        if (fast >= 1u && fast <= 40u && slow > fast + 4u && slow <= 400u) {
            smk_ks.trim_fast[k] = fast;
            smk_ks.trim_slow[k] = slow;
            valid++;
        } else {
            smk_ks.trim_fast[k] = 0;
            smk_ks.trim_slow[k] = 0;
        }
    }
    (void)valid;
}

static inline uint8_t smk_vel_from_dt(uint32_t k, uint32_t dt)
{
    uint32_t fast = (k < SMK_NKEYS && smk_ks.trim_fast[k]) ? smk_ks.trim_fast[k] : 2u;
    uint32_t slow = (k < SMK_NKEYS && smk_ks.trim_slow[k]) ? smk_ks.trim_slow[k] : 90u;
    if (dt <= fast)
        return 127u;
    if (dt >= slow)
        return 16u;
    /* Piecewise two-slope curve between [fast..mid..slow] -> [127..68..16] */
    uint32_t mid = fast + (slow - fast) / 4u;
    if (mid <= fast)
        mid = fast + 1u;
    if (dt <= mid)
        return (uint8_t)(127u - ((dt - fast) * 59u) / (mid - fast));
    return (uint8_t)(68u - ((dt - mid) * 52u) / (slow - mid));
}

static inline void smk_key_Edge(uint32_t k, uint8_t vel, int down)
{
    if (down)
        fm1_in.key_vel[k] = vel;
    if (k >= SMK_KEY_F3 && k < SMK_KEY_F3 + 27u) {
        uint32_t bit = 1u << (k - SMK_KEY_F3);
        if (down) {
            if (!(fm1_in.notes & bit)) {
                fm1_in.notes |= bit;
                fm1_in.note_dn |= bit;
            }
        } else {
            if (fm1_in.notes & bit) {
                fm1_in.notes &= ~bit;
                fm1_in.note_up |= bit;
            }
        }
    } else if ((uint8_t)(smk_ext_w - smk_ext_r) < SMK_EXTQ) {
        smk_ext_q[smk_ext_w & (SMK_EXTQ - 1u)] =
            (uint16_t)(((down ? 1u : 0u) << 15) | ((uint16_t)(vel & 0x7Fu) << 8) | (k & 0x7Fu));
        smk_ext_w++;
    }
}

static inline void smk_key_sample(uint32_t k, int a_closed, int b_closed)
{
    uint8_t st = smk_ks.state[k];
    if (st < 2u) {
        if (b_closed) {
            uint16_t dt = st == 1u ? smk_ks.t_ab[k] : 2u;
            uint8_t vel = smk_vel_from_dt(k, dt);
            smk_ks.state[k] = 2u;
            smk_ks.rel[k] = 0;
            smk_key_Edge(k, vel, 1);
        } else if (a_closed) {
            if (st == 0u) {
                smk_ks.state[k] = 1u;
                smk_ks.t_ab[k] = 1u;
            } else if (smk_ks.t_ab[k] < 500u) {
                smk_ks.t_ab[k]++;
            }
        } else {
            smk_ks.state[k] = 0u;
        }
    } else {
        if (!a_closed && !b_closed) {
            if (++smk_ks.rel[k] >= 2u) {
                smk_ks.state[k] = 0u;
                smk_key_Edge(k, 0, 0);
            }
        } else {
            smk_ks.rel[k] = 0;
        }
    }
}

/* SR1 = keybed HC164 (CLK = PA6, SER = PA1) */
static inline void smk_sr1_byte(uint8_t v)
{
    for (int b = 7; b >= 0; b--) {
        fm1_pin_write(FM1_PORTA, 1, (v >> b) & 1);
        fm1_pin_write(FM1_PORTA, 6, 1);
        fm1_delay(3);
        fm1_pin_write(FM1_PORTA, 6, 0);
    }
}

/* SR2 = panel HC164 (CLK = PA5, SER = PA1) */
static inline void smk_sr2_bit(int one)
{
    fm1_pin_write(FM1_PORTA, 1, one);
    fm1_pin_write(FM1_PORTA, 5, 1);
    fm1_delay(3);
    fm1_pin_write(FM1_PORTA, 5, 0);
}

static inline void smk_leds_off(void)
{
    /* Set all 9 LED sink pins high (LEDs off) before shifting SR2 */
    FM1_PR(FM1_PORTH, FM1_GPIO_OUT) |=
        (1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | (1u << 0) | (1u << 9);
    FM1_PR(FM1_PORTB, FM1_GPIO_OUT) |= (1u << 9);
    FM1_PR(FM1_PORTE, FM1_GPIO_OUT) |= (1u << 6);
    /* PORTH 0..5 back to inputs with pull-up for button/encoder columns */
    FM1_PR(FM1_PORTH, FM1_GPIO_DIR) |=
        (1u << 7) | (1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | (1u << 0);
    FM1_PR(FM1_PORTH, FM1_GPIO_PU) |=
        (1u << 7) | (1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | (1u << 0);
}

static inline void smk_leds_drive(uint32_t col_idx)
{
    /* col_idx: 0 -> LEDs 0..8, 1 -> LEDs 9..17, 2 -> LED 18 */
    uint32_t bits = (smk_btn_leds >> (col_idx * 9u)) & 0x1FFu;
    /* PORTH 0..5 as outputs driving active-low sinks */
    FM1_PR(FM1_PORTH, FM1_GPIO_DIR) &=
        ~((1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | (1u << 0) | (1u << 9));
    uint32_t ph = FM1_PR(FM1_PORTH, FM1_GPIO_OUT) |
                  ((1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | (1u << 0) | (1u << 9));
    if (bits & (1u << 0)) ph &= ~(1u << 5);
    if (bits & (1u << 1)) ph &= ~(1u << 4);
    if (bits & (1u << 2)) ph &= ~(1u << 3);
    if (bits & (1u << 3)) ph &= ~(1u << 2);
    if (bits & (1u << 4)) ph &= ~(1u << 1);
    if (bits & (1u << 5)) ph &= ~(1u << 0);
    if (bits & (1u << 8)) ph &= ~(1u << 9);
    FM1_PR(FM1_PORTH, FM1_GPIO_OUT) = ph;
    fm1_pin_write(FM1_PORTB, 9, (bits & (1u << 6)) ? 0 : 1);
    fm1_pin_write(FM1_PORTE, 6, (bits & (1u << 7)) ? 0 : 1);
}

static inline void smk_scan_key_col(uint32_t kc)
{
    /* Drive key column kc (0..7) low on SR1, others high */
    smk_sr1_byte((uint8_t)~(1u << kc));
    fm1_delay(12);
    uint32_t pa = FM1_PR(FM1_PORTA, FM1_GPIO_IN);
    uint32_t pc = FM1_PR(FM1_PORTC, FM1_GPIO_IN);
    uint32_t pe = FM1_PR(FM1_PORTE, FM1_GPIO_IN);
    uint32_t ph = FM1_PR(FM1_PORTH, FM1_GPIO_IN);

    /* Group 0 (even kc -> keys 0..3, odd kc -> keys 4..7): A=PE9, B=PE8 */
    smk_key_sample((kc & 1u) * 4u + (kc >> 1), !(pe & (1u << 9)), !(pe & (1u << 8)));
    /* Group 1 (keys 8..15): A=PH8, B=PC9 */
    smk_key_sample(8u + (kc & 1u) * 4u + (kc >> 1), !(ph & (1u << 8)), !(pc & (1u << 9)));
    /* Group 2 (keys 16..23): A=PA3, B=PE7 */
    smk_key_sample(16u + (kc & 1u) * 4u + (kc >> 1), !(pa & (1u << 3)), !(pe & (1u << 7)));
    /* Group 3 (keys 24..31): A=PA4, B=PA8 */
    smk_key_sample(24u + (kc & 1u) * 4u + (kc >> 1), !(pa & (1u << 4)), !(pa & (1u << 8)));
    /* Group 4 (keys 32..35, only on odd kc -> 32 + (kc >> 1)): A=PA9, B=PA10 */
    if (kc & 1u)
        smk_key_sample(32u + (kc >> 1), !(pa & (1u << 9)), !(pa & (1u << 10)));
}

static inline void smk_scan_pads_row(uint32_t row)
{
    /* Switch PA3/PA4/PA8/PA9/PA10 temporarily from digital key inputs to analog */
    const uint32_t pa_mask = (1u << 3) | (1u << 4) | (1u << 8) | (1u << 9) | (1u << 10);
    FM1_PR(FM1_PORTA, FM1_GPIO_PU) &= ~pa_mask;
    FM1_PR(FM1_PORTA, FM1_GPIO_DIE) &= ~pa_mask;
    if (row == 0u) {
        fm1_pin_output(FM1_PORTC, 7, 1);
        fm1_pin_in_Float(FM1_PORTC, 6);
    } else {
        fm1_pin_output(FM1_PORTC, 6, 1);
        fm1_pin_in_Float(FM1_PORTC, 7);
    }
    fm1_delay(15);
    static const uint8_t PAD_ADC_CH[8] = {7, 8, 9, 13, 12, 11, 10, 5};
    for (uint32_t c = 0; c < 8u; c++) {
        uint16_t v = smk_gpadc_once(PAD_ADC_CH[c]);
        /* Hardware pad index 0..15: row 0 = bottom physical row (pads 8..15),
         * row 1 = top physical row (pads 0..7) */
        uint32_t p = (row == 0u ? 8u : 0u) + c;
        uint32_t k = smk_pad_to_key(p);
        uint32_t kbit = 1u << k;
        uint16_t pbit = (uint16_t)(1u << p);
        if (v > 95u) {
            if (v > smk_ks.pad_peak[p])
                smk_ks.pad_peak[p] = v;
            if (!(fm1_in.pads & pbit) && ++smk_ks.pad_cnt[p] >= 2u) {
                uint32_t pk = smk_ks.pad_peak[p];
                uint32_t vel = 20u + ((pk - 95u) * 107u) / (900u - 95u);
                if (vel > 127u)
                    vel = 127u;
                fm1_in.pad_vel[p] = (uint8_t)vel;
                fm1_in.key_vel[SMK_KEY_F3 + k] = (uint8_t)vel;
                fm1_in.pads |= pbit;
                fm1_in.pad_dn |= pbit;
                if (!(fm1_in.notes & kbit)) {
                    fm1_in.notes |= kbit;
                    fm1_in.note_dn |= kbit;
                }
            }
        } else if (v < 55u) {
            smk_ks.pad_cnt[p] = 0;
            smk_ks.pad_peak[p] = 0;
            if (fm1_in.pads & pbit) {
                fm1_in.pads &= (uint16_t)~pbit;
                fm1_in.pad_up |= pbit;
                if (smk_ks.state[SMK_KEY_F3 + k] < 2u && (fm1_in.notes & kbit)) {
                    fm1_in.notes &= ~kbit;
                    fm1_in.note_up |= kbit;
                }
            }
        }
    }
    fm1_pin_in_Float(FM1_PORTC, 6);
    fm1_pin_in_Float(FM1_PORTC, 7);
    /* Restore PA3/PA4/PA8/PA9/PA10 digital pull-up inputs */
    FM1_PR(FM1_PORTA, FM1_GPIO_PU) |= pa_mask;
    FM1_PR(FM1_PORTA, FM1_GPIO_DIE) |= pa_mask;
}

/* Quadrature decoder (same transition table as fm1_input.h) */
static const int8_t SMK_QDEC[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

static inline void smk_enc_sample(uint32_t e, uint32_t ab)
{
    uint8_t prev = fm1_in.enc8_prev[e];
    if (prev > 3u) {
        fm1_in.enc8_prev[e] = (uint8_t)ab;
        fm1_in.enc8_last[e] = (uint8_t)ab;
        return;
    }
    if (ab != prev) {
        int8_t d = SMK_QDEC[(prev << 2) | ab];
        fm1_in.enc8_prev[e] = (uint8_t)ab;
        if (d && ab == 3u && fm1_in.enc8_last[e] == 0u) {
            int8_t step = d;
            fm1_in.enc8_steps[e] = (int8_t)(fm1_in.enc8_steps[e] + step);
            fm1_in.enc8_last[e] = 3u;
            if (e == 0u) {
                /* Encoder K1 -> virtual master volume pot (0..1023) */
                int32_t vm = (int32_t)fm1_in.virtual_master + (int32_t)step * 24;
                if (vm < 0) vm = 0;
                if (vm > 1023) vm = 1023;
                fm1_in.virtual_master = (uint16_t)vm;
            } else {
                /* Map SMK K2..K8 (e = 1..7) to FM-1 encoders 0..6:
                 *   FM-1 enc 0 (Algorithm) <- SMK K3 (e=2)
                 *   FM-1 enc 1 (Select)    <- SMK K2 (e=1)
                 *   FM-1 enc 2 (Presets)   <- SMK K4 (e=3)
                 *   FM-1 enc 3..6 (K1..K4) <- SMK K5..K8 (e=4..7) */
                static const uint8_t MAP[8] = {0, 1, 0, 2, 3, 4, 5, 6};
                uint32_t fe = MAP[e];
                fm1_in.enc_steps[fe] = (int8_t)(fm1_in.enc_steps[fe] + step);
            }
        } else if (ab == 0u || ab == 3u) {
            fm1_in.enc8_last[e] = (uint8_t)ab;
        }
    }
}

static inline void smk_btn_sample(uint32_t id, int pressed)
{
    uint32_t bit = 1u << id;
    int cur = (fm1_in.buttons & bit) != 0;
    if (pressed != cur) {
        if (++smk_ks.btn_cnt[id] >= 3u) {
            smk_ks.btn_cnt[id] = 0;
            if (pressed) {
                fm1_in.buttons |= bit;
                fm1_in.btn_Down |= bit;
            } else {
                fm1_in.buttons &= ~bit;
                fm1_in.btn_up |= bit;
            }
        }
    } else {
        smk_ks.btn_cnt[id] = 0;
    }
}

/* Host-test compatibility stub: encoder_input.c drives FM1_ENC + fm1__frame() */
static const uint8_t FM1_ENC[FM1_NENC][4] = {
    {8, 3, 7, 3}, {9, 3, 6, 3}, {10, 3, 5, 3}, {4, 3, 3, 3}, {1, 3, 2, 3}, {0, 3, 5, 4}, {4, 4, 3, 4},
};

static inline void fm1__frame(void)
{
    uint32_t e, a, b, ab;
    for (e = 0; e < FM1_NENC; e++) {
        const uint8_t *m = FM1_ENC[e];
        a = (fm1_in.raw[m[0]] >> m[1]) & 1u;
        b = (fm1_in.raw[m[2]] >> m[3]) & 1u;
        ab = (a << 1) | b;
        if (fm1_in.enc_prev[e] > 3u) {
            fm1_in.enc_prev[e] = (uint8_t)ab;
            fm1_in.enc_last[e] = (uint8_t)ab;
        } else if (ab != fm1_in.enc_prev[e]) {
            int8_t d = SMK_QDEC[(fm1_in.enc_prev[e] << 2) | ab];
            fm1_in.enc_prev[e] = (uint8_t)ab;
            if (d && (ab == 0u || ab == 3u) && ab != fm1_in.enc_last[e]) {
                if (ab == 3u)
                    fm1_in.enc_steps[e] = (int8_t)(fm1_in.enc_steps[e] + d);
                fm1_in.enc_last[e] = (uint8_t)ab;
            }
        }
    }
    fm1_in.frames++;
}

static inline void fm1_input_step(void)
{
    uint32_t c = fm1_in.col;

    /* 1. Scan two keybed columns per 2 kHz tick -> full 8-column key scan at 500 Hz */
    smk_scan_key_col((c * 2u) & 7u);
    smk_scan_key_col((c * 2u + 1u) & 7u);
    /* Direct key 36 (C6): A = PB3, B = PB1 */
    {
        uint32_t pb = FM1_PR(FM1_PORTB, FM1_GPIO_IN);
        smk_key_sample(36u, !(pb & (1u << 3)), !(pb & (1u << 1)));
    }
    smk_sr1_byte(0xFFu);

    /* 2. Advance panel SR2 by 1 column (c = 0..7) */
    smk_leds_off();
    if (c == 0u) {
        /* Clear SR2 to all 1s, then shift a single 0 into bit 0 */
        for (uint32_t i = 0; i < 8u; i++)
            smk_sr2_bit(1);
        smk_sr2_bit(0);
    } else {
        smk_sr2_bit(1);
    }
    fm1_delay(10);

    uint32_t ph = FM1_PR(FM1_PORTH, FM1_GPIO_IN);
    if (c < 3u) {
        /* Button columns 0..2: 6 buttons per column on PH5, PH7, PH3, PH2, PH1, PH0 */
        uint32_t base = c * 6u;
        smk_btn_sample(base + 0u, !(ph & (1u << 5)));
        smk_btn_sample(base + 1u, !(ph & (1u << 7)));
        smk_btn_sample(base + 2u, !(ph & (1u << 3)));
        smk_btn_sample(base + 3u, !(ph & (1u << 2)));
        smk_btn_sample(base + 4u, !(ph & (1u << 1)));
        smk_btn_sample(base + 5u, !(ph & (1u << 0)));
        if (c == 2u)
            smk_leds_drive(2u);
    } else if (c == 3u) {
        /* Encoders K1 (PH4, PH5), K2 (PH7, PH3), K3 (PH1, PH2) */
        smk_enc_sample(0u, (((ph >> 4) & 1u) << 1) | ((ph >> 5) & 1u));
        smk_enc_sample(1u, (((ph >> 7) & 1u) << 1) | ((ph >> 3) & 1u));
        smk_enc_sample(2u, (((ph >> 1) & 1u) << 1) | ((ph >> 2) & 1u));
    } else if (c == 4u) {
        /* Encoders K4 (PH4, PH5), K5 (PH7, PH3), K6 (PH1, PH2) */
        smk_enc_sample(3u, (((ph >> 4) & 1u) << 1) | ((ph >> 5) & 1u));
        smk_enc_sample(4u, (((ph >> 7) & 1u) << 1) | ((ph >> 3) & 1u));
        smk_enc_sample(5u, (((ph >> 1) & 1u) << 1) | ((ph >> 2) & 1u));
    } else if (c == 5u) {
        /* Encoders K7 (PH4, PH5), K8 (PH7, PH3) + sample pad row 0 */
        smk_enc_sample(6u, (((ph >> 4) & 1u) << 1) | ((ph >> 5) & 1u));
        smk_enc_sample(7u, (((ph >> 7) & 1u) << 1) | ((ph >> 3) & 1u));
        smk_scan_pads_row(0u);
    } else if (c == 6u) {
        /* Sample pad row 1, then light LED bank 0 (LEDs 0..8) */
        smk_scan_pads_row(1u);
        smk_leds_drive(0u);
    } else if (c == 7u) {
        /* Analog mux on (PH0, PH2, PH1) while SR2 col 7 is low */
        uint32_t f = smk_ks.fader_mux & 3u;
        smk_ks.fader_mux = (uint8_t)((f + 1u) & 3u);
        FM1_PR(FM1_PORTH, FM1_GPIO_DIR) &= ~((1u << 2) | (1u << 1) | (1u << 0));
        uint32_t out = FM1_PR(FM1_PORTH, FM1_GPIO_OUT) & ~((1u << 2) | (1u << 1) | (1u << 0));
        if (f & 1u) out |= (1u << 0);
        if (f & 2u) out |= (1u << 2);
        FM1_PR(FM1_PORTH, FM1_GPIO_OUT) = out;
        fm1_delay(12);
        uint16_t fv = smk_gpadc_once(1u); /* PA2 = 4051 mux out */
        if (!(smk_ks.fader_init & (1u << f))) {
            smk_ks.fader_init |= (uint8_t)(1u << f);
            smk_ks.fader_ema[f] = fv;
        } else {
            smk_ks.fader_ema[f] = (uint16_t)((smk_ks.fader_ema[f] * 3u + fv + 2u) >> 2);
        }
        fm1_in.fader[f] = smk_ks.fader_ema[f];
        if (f == 0u)
            fm1_in.adc_pitch = smk_gpadc_once(4u); /* PB0 */
        else if (f == 1u)
            fm1_in.adc_mod = smk_gpadc_once(6u);   /* PB4 */
        else if (f == 2u)
            fm1_in.adc_bat = smk_gpadc_once(2u);   /* PA7 */
        smk_leds_drive(1u);
    }

    c = (c + 1u) & 7u;
    fm1_in.col = (uint8_t)c;
    if (c == 0u)
        fm1_in.frames++;
}

static inline void fm1_input_init(void)
{
    uint32_t i;
    /* SR1 (PA6) + SR2 (PA5) clocks and shared SER (PA1) */
    fm1_pin_output(FM1_PORTA, 1, 1);
    fm1_pin_output(FM1_PORTA, 5, 0);
    fm1_pin_output(FM1_PORTA, 6, 0);

    /* Keybed row inputs (active-low, pull-up) */
    fm1_pin_in_pu(FM1_PORTE, 9);
    fm1_pin_in_pu(FM1_PORTE, 8);
    fm1_pin_in_pu(FM1_PORTH, 8);
    fm1_pin_in_pu(FM1_PORTC, 9);
    fm1_pin_in_pu(FM1_PORTA, 3);
    fm1_pin_in_pu(FM1_PORTE, 7);
    fm1_pin_in_pu(FM1_PORTA, 4);
    fm1_pin_in_pu(FM1_PORTA, 8);
    fm1_pin_in_pu(FM1_PORTA, 9);
    fm1_pin_in_pu(FM1_PORTA, 10);
    /* Direct key C6 on PB3, PB1 */
    fm1_pin_in_pu(FM1_PORTB, 3);
    fm1_pin_in_pu(FM1_PORTB, 1);

    /* Panel row inputs PH7, PH5..PH0 and extra LED sinks PB9, PE6, PH9 */
    fm1_pin_in_pu(FM1_PORTH, 7);
    fm1_pin_in_pu(FM1_PORTH, 5);
    fm1_pin_in_pu(FM1_PORTH, 4);
    fm1_pin_in_pu(FM1_PORTH, 3);
    fm1_pin_in_pu(FM1_PORTH, 2);
    fm1_pin_in_pu(FM1_PORTH, 1);
    fm1_pin_in_pu(FM1_PORTH, 0);
    fm1_pin_output(FM1_PORTB, 9, 1);
    fm1_pin_output(FM1_PORTE, 6, 1);
    fm1_pin_output(FM1_PORTH, 9, 1);

    /* Pad row drivers PC6, PC7 idle floating */
    fm1_pin_in_Float(FM1_PORTC, 6);
    fm1_pin_in_Float(FM1_PORTC, 7);

    smk_sr1_byte(0xFFu);
    for (i = 0; i < 8u; i++)
        smk_sr2_bit(1);

    for (i = 0; i < FM1_NENC; i++) {
        fm1_in.enc_prev[i] = 0xFFu;
        fm1_in.enc_last[i] = 0xFFu;
    }
    for (i = 0; i < SMK_NENC_HW; i++) {
        fm1_in.enc8_prev[i] = 0xFFu;
        fm1_in.enc8_last[i] = 0xFFu;
    }
    fm1_in.virtual_master = 800u; /* ~78% default master volume */
    fm1_in.adc_pitch = 512u;
    fm1_adc_init();

    for (i = 0; i < 64u; i++)
        fm1_input_step();
    fm1_in.btn_Down = 0;
    fm1_in.btn_up = 0;
    fm1_in.note_dn = 0;
    fm1_in.note_up = 0;
    fm1_in.pad_dn = 0;
    fm1_in.pad_up = 0;
    smk_ext_w = smk_ext_r = 0;
    for (i = 0; i < FM1_NENC; i++)
        fm1_in.enc_steps[i] = 0;
    for (i = 0; i < SMK_NENC_HW; i++)
        fm1_in.enc8_steps[i] = 0;
}

static inline int fm1_enc_take(uint32_t e)
{
    int v = fm1_in.enc_steps[e];
    fm1_in.enc_steps[e] = 0;
    return v;
}
#endif
