/*
 * Open-loop voltage control of a 3-phase BLDC/PMSM through a SimpleFOC Mini
 * v1.0 (DRV8313) from an ESP32-C6.
 *
 *  - MCPWM, one timer, three operators: center-aligned PWM on IN1..IN3.
 *  - Optional hobby ESC on RMT: DShot with spin-direction commands and
 *    bidirectional-DShot telemetry (eRPM, temperature, voltage).
 *  - The PWM ISR (every period) advances the electrical angle and computes
 *    space-vector duty cycles in integer math (the C6 has no FPU), with
 *    first-order sigma-delta dithering for sub-tick voltage resolution.
 *  - A slow control task ramps voltage and speed toward their targets,
 *    enforces the voltage (= current) limit, and watches the nFT fault pin.
 *  - Line commands on the console set targets. Type "h" for help.
 */
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "driver/mcpwm_prelude.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "soc/soc_caps.h"

#include "freertos/semphr.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#endif
#if CONFIG_ESP_CONSOLE_UART
#include "driver/uart.h"
#endif

#include "esc_passthrough.h"
#include "foc_config.h"

static const char *TAG = "sfoc";

/* ------------------------------------------------------------------------- */
/* PWM geometry                                                              */
/* ------------------------------------------------------------------------- */
#define PWM_PERIOD_TICKS (PWM_TIMER_RES_HZ / PWM_FREQ_HZ) /* up + down      */
#define PWM_PEAK_TICKS   (PWM_PERIOD_TICKS / 2)          /* counter peak    */
#define DITHER_BITS      8                               /* fractional bits */
#define CMP_MIN          1                               /* avoid 0 / peak  */
#define CMP_MAX          (PWM_PEAK_TICKS - 1)            /* edge glitches   */

#define SIN_LUT_BITS     10
#define SIN_LUT_SIZE     (1 << SIN_LUT_BITS)
#define THIRD_TURN       0x55555555u /* 2^32 / 3 = 120 electrical degrees   */

#define TWO_PI           6.28318530718f
#define SQRT3            1.73205080757f

_Static_assert(PWM_PEAK_TICKS <= 0xFFFF, "PWM peak too large");

/* ------------------------------------------------------------------------- */
/* State shared with the ISR (32-bit writes are atomic on RV32)               */
/* ------------------------------------------------------------------------- */
static volatile bool     s_isr_run;     /* modulating?                       */
static volatile int32_t  s_isr_amp_q8;  /* phase amplitude, ticks << 8       */
static volatile int32_t  s_isr_step;    /* angle increment per PWM period    */
static volatile uint32_t s_isr_angle;   /* electrical angle, 2^32 = 1 turn   */

static DRAM_ATTR int16_t s_sin_lut[SIN_LUT_SIZE]; /* Q15 */
static mcpwm_cmpr_handle_t s_cmpr[3];

/* ------------------------------------------------------------------------- */
/* Setpoints and state owned by the control task                             */
/* ------------------------------------------------------------------------- */
typedef struct {
    float vbus;          /* V, configured bus voltage                       */
    float v_limit;       /* V, runtime phase-voltage amplitude limit        */
    float v_target;      /* V, requested phase-voltage amplitude            */
    float v_actual;      /* V, ramped value currently applied               */
    float v_ramp;        /* V/s                                             */
    float spd_target;    /* rad/s mechanical, signed                        */
    float spd_actual;    /* rad/s mechanical, ramped                        */
    float accel;         /* rad/s^2                                         */
    float k_bemf;        /* V per rad/s, speed-proportional voltage boost   */
    float v_out;         /* V, total amplitude sent to the PWM (v + boost)  */
    bool  v_limited;     /* v_out was clipped by the voltage limit          */
    bool  enabled;
    bool  fault;
} foc_state_t;

static foc_state_t s_st;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Highest phase-voltage amplitude we will ever apply, from all limits. */
static float hard_voltage_cap(float vbus)
{
    float by_current = HARD_MAX_CURRENT_A * MOTOR_PHASE_RESISTANCE;
    float by_bus     = vbus / SQRT3; /* SVPWM linear range */
    return by_current < by_bus ? by_current : by_bus;
}

/* ------------------------------------------------------------------------- */
/* PWM ISR: runs at every counter zero (valley), 25 kHz by default           */
/* ------------------------------------------------------------------------- */
static IRAM_ATTR bool pwm_isr(mcpwm_timer_handle_t timer,
                              const mcpwm_timer_event_data_t *edata, void *ctx)
{
    static int32_t err[3]; /* sigma-delta residuals, in 1/256 tick */

    if (!s_isr_run) {
        return false;
    }

    uint32_t a = s_isr_angle + (uint32_t)s_isr_step;
    s_isr_angle = a;
    int32_t amp = s_isr_amp_q8;

    const int shift = 32 - SIN_LUT_BITS;
    int32_t v[3];
    v[0] = (int32_t)(((int64_t)amp * s_sin_lut[a >> shift]) >> 15);
    v[1] = (int32_t)(((int64_t)amp * s_sin_lut[(a - THIRD_TURN) >> shift]) >> 15);
    v[2] = (int32_t)(((int64_t)amp * s_sin_lut[(a + THIRD_TURN) >> shift]) >> 15);

    /* Space-vector (min/max) common-mode injection: centers the three
     * duties in the PWM range; line-to-line voltages are unchanged. */
    int32_t vmax = v[0], vmin = v[0];
    for (int i = 1; i < 3; i++) {
        if (v[i] > vmax) vmax = v[i];
        if (v[i] < vmin) vmin = v[i];
    }
    int32_t center = ((int32_t)PWM_PEAK_TICKS << (DITHER_BITS - 1)) - ((vmax + vmin) >> 1);

    for (int i = 0; i < 3; i++) {
        int32_t want = center + v[i] + err[i];
        int32_t out  = want >> DITHER_BITS;
        if (out < CMP_MIN) out = CMP_MIN;
        if (out > CMP_MAX) out = CMP_MAX;
        err[i] = want - (out << DITHER_BITS);
        /* Keep the residual bounded if we hit the clamp. */
        if (err[i] > (1 << DITHER_BITS)) err[i] = 1 << DITHER_BITS;
        if (err[i] < -(1 << DITHER_BITS)) err[i] = -(1 << DITHER_BITS);
        mcpwm_comparator_set_compare_value(s_cmpr[i], (uint32_t)out);
    }
    return false;
}

/* ------------------------------------------------------------------------- */
/* Hardware setup                                                            */
/* ------------------------------------------------------------------------- */
static void set_all_duty_center(void)
{
    for (int i = 0; i < 3; i++) {
        mcpwm_comparator_set_compare_value(s_cmpr[i], PWM_PEAK_TICKS / 2);
    }
}

static esp_err_t pwm_init(void)
{
    for (int i = 0; i < SIN_LUT_SIZE; i++) {
        s_sin_lut[i] = (int16_t)lrintf(32767.0f * sinf(TWO_PI * i / SIN_LUT_SIZE));
    }

    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t tcfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_TIMER_RES_HZ,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks  = PWM_PERIOD_TICKS,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&tcfg, &timer), TAG, "timer");

    const int pins[3] = { PIN_IN1, PIN_IN2, PIN_IN3 };
    for (int i = 0; i < 3; i++) {
        mcpwm_oper_handle_t oper;
        mcpwm_operator_config_t ocfg = { .group_id = 0 };
        ESP_RETURN_ON_ERROR(mcpwm_new_operator(&ocfg, &oper), TAG, "operator");
        ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper, timer), TAG, "connect");

        mcpwm_comparator_config_t ccfg = { .flags.update_cmp_on_tez = true };
        ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &ccfg, &s_cmpr[i]), TAG, "cmpr");

        mcpwm_gen_handle_t gen;
        mcpwm_generator_config_t gcfg = { .gen_gpio_num = pins[i] };
        ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &gcfg, &gen), TAG, "gen");

        /* High while counter < compare: duty = compare / peak. */
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr[i], MCPWM_GEN_ACTION_LOW)), TAG, "act");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, s_cmpr[i], MCPWM_GEN_ACTION_HIGH)), TAG, "act");
    }
    set_all_duty_center();

    mcpwm_timer_event_callbacks_t cbs = { .on_empty = pwm_isr };
    ESP_RETURN_ON_ERROR(mcpwm_timer_register_event_callbacks(timer, &cbs, NULL), TAG, "cb");
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "enable");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP), TAG, "start");
    return ESP_OK;
}

static void gpio_init(void)
{
    /* EN low = DRV8313 outputs high-impedance (motor coasts). */
    gpio_config_t out = { .mode = GPIO_MODE_OUTPUT, .pin_bit_mask = 1ULL << PIN_EN };
#if PIN_NSP >= 0
    out.pin_bit_mask |= 1ULL << PIN_NSP;
#endif
#if PIN_NRT >= 0
    out.pin_bit_mask |= 1ULL << PIN_NRT;
#endif
    gpio_set_level(PIN_EN, 0);
#if PIN_NSP >= 0
    gpio_set_level(PIN_NSP, 1); /* awake */
#endif
#if PIN_NRT >= 0
    gpio_set_level(PIN_NRT, 1); /* not in reset */
#endif
    gpio_config(&out);

#if PIN_NFT >= 0
    /* nFAULT is open-drain on the DRV8313; pull it up locally. */
    gpio_config_t in = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << PIN_NFT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&in);
#endif
}

static bool driver_fault_active(void)
{
#if PIN_NFT >= 0
    return gpio_get_level(PIN_NFT) == 0;
#else
    return false;
#endif
}

static void driver_reset_pulse(void)
{
#if PIN_NRT >= 0
    gpio_set_level(PIN_NRT, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_NRT, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
#endif
}

/* ------------------------------------------------------------------------- */
/* Hobby ESC (DShot on RMT, optional bidirectional telemetry)                */
/* ------------------------------------------------------------------------- */
/*
 * A DShot frame is 16 bits, MSB first: 11-bit value, telemetry/command bit,
 * 4-bit CRC. Each bit is one period, high for 75 % ('1') or 37.5 % ('0').
 * An esp_timer sends one frame every ESC_DSHOT_FRAME_US. Values 1..47 are
 * commands (spin direction, save, ...); the ESC acts on them only when they
 * arrive several times in a row with the telemetry bit set.
 *
 * Bidirectional DShot (ESC_DSHOT_BIDIR): the line idles high (signal
 * inverted) and the CRC is inverted. That tells the ESC (Bluejay firmware)
 * to answer every frame ~30 us later on the same wire: a 21-bit GCR frame at
 * 5/4 of the bit rate carrying the eRPM or, with extended telemetry (EDT)
 * enabled, now and then temperature, voltage, current or status.
 * The pin drives push-pull while we send; the TX-done interrupt turns the
 * output off so the ESC can drive the wire (the pull-up holds it high
 * otherwise). An RMT RX channel on the same pin records the whole exchange,
 * our frame and the reply, and the next timer tick decodes it.
 */
#if PIN_ESC >= 0
#define ESC_RMT_RES_HZ   40000000u /* 80 MHz PLL / 2: 25 ns per tick        */
#define ESC_TICKS_PER_US (ESC_RMT_RES_HZ / 1000000u)
#define ESC_BIT_TICKS    ((ESC_RMT_RES_HZ + ESC_DSHOT_KBPS * 500u) / (ESC_DSHOT_KBPS * 1000u))
#define ESC_T1H_TICKS    (ESC_BIT_TICKS * 3u / 4u) /* '1': 75 % high         */
#define ESC_T0H_TICKS    (ESC_BIT_TICKS * 3u / 8u) /* '0': 37.5 % high       */
#define ESC_DSHOT_MIN    48   /* 1..47 are commands, 0 is stop            */
#define ESC_DSHOT_MAX    2047
#define ESC_CMD_REPEAT   10   /* frames per command                        */

#define DSHOT_CMD_SPIN_DIRECTION_1 7  /* normal                           */
#define DSHOT_CMD_SPIN_DIRECTION_2 8  /* reversed                         */
#define DSHOT_CMD_SAVE_SETTINGS    12
#define DSHOT_CMD_EDT_ENABLE       13 /* extended telemetry (Bluejay)     */

#if ESC_DSHOT_BIDIR
#define ESC_RX_IDLE_US   100  /* end of capture: must exceed the ~30 us reply delay */
#define ESC_RX_SYMS      64
_Static_assert(ESC_DSHOT_FRAME_US >= 400, "ESC_DSHOT_FRAME_US too short for frame + reply");
#else
_Static_assert(ESC_DSHOT_FRAME_US >= 100, "ESC_DSHOT_FRAME_US too short for a frame");
#endif

static rmt_channel_handle_t s_esc_tx;
static rmt_encoder_handle_t s_esc_enc;
static rmt_symbol_word_t    s_esc_frame[16];
static float                s_esc_throttle;     /* percent, 0..100            */
static volatile uint16_t    s_esc_value;        /* DShot throttle value       */
static volatile uint16_t    s_esc_cmd;          /* command being sent         */
static volatile int         s_esc_cmd_left;     /* frames of it still to send */
static int                  s_esc_dir = -1;     /* -1 unknown, 0 normal, 1 reversed */
static esp_timer_handle_t   s_esc_timer;
static volatile bool        s_console_binary;   /* esc-configurator session: no text output */

static uint16_t esc_pct_to_dshot(float pct)
{
    if (pct <= 0.0f) return 0; /* stop; the ESC stays armed */
    return (uint16_t)(ESC_DSHOT_MIN + lrintf(pct * (ESC_DSHOT_MAX - ESC_DSHOT_MIN) / 100.0f));
}

static void esc_build_frame(uint16_t value, bool tlm_bit)
{
    uint16_t pkt = (uint16_t)((value << 1) | (tlm_bit ? 1u : 0u));
    uint16_t crc = (uint16_t)(pkt ^ (pkt >> 4) ^ (pkt >> 8));
#if ESC_DSHOT_BIDIR
    crc = (uint16_t)~crc; /* inverted CRC asks for a telemetry reply */
#endif
    pkt = (uint16_t)((pkt << 4) | (crc & 0x0F));
    for (int i = 0; i < 16; i++) {
        uint32_t high = (pkt & (0x8000u >> i)) ? ESC_T1H_TICKS : ESC_T0H_TICKS;
        s_esc_frame[i] = (rmt_symbol_word_t) {
            .level0 = 1, .duration0 = high,
            .level1 = 0, .duration1 = ESC_BIT_TICKS - high,
        };
    }
}

#if ESC_DSHOT_BIDIR
typedef struct {
    uint32_t ok, bad, none;   /* replies decoded / corrupt / missing        */
    uint32_t erpm;
    int64_t  erpm_us;         /* esp_timer time of the last eRPM frame      */
    int      temp_c;   int64_t temp_us;
    float    volt;     int64_t volt_us;
    int      amp;      int64_t amp_us;
    uint8_t  status;   int64_t status_us;
} esc_tlm_t;

static esc_tlm_t            s_tlm;              /* written by the timer only  */
static rmt_channel_handle_t s_esc_rx;
static rmt_symbol_word_t    s_rx_buf[ESC_RX_SYMS];
static volatile size_t      s_rx_n;
static volatile bool        s_rx_done;
static bool                 s_rx_busy;
static volatile int64_t     s_tlm_print_until;  /* "tlm <s>" streaming      */

static IRAM_ATTR bool esc_tx_done(rmt_channel_handle_t ch, const rmt_tx_done_event_data_t *ed,
                                  void *ctx)
{
    gpio_ll_output_disable(&GPIO, PIN_ESC); /* release the wire for the reply */
    return false;
}

static IRAM_ATTR bool esc_rx_done(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *ed,
                                  void *ctx)
{
    s_rx_n = ed->num_symbols;
    s_rx_done = true;
    return false;
}

/* 5-bit GCR code -> 4-bit nibble, 0xFF = invalid code */
static const uint8_t s_gcr[32] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 9,    10,   11,   0xFF, 13,   14,   15,
    0xFF, 0xFF, 2,    3,    0xFF, 5,    6,    7,    0xFF, 0,    8,    1,    0xFF, 4,    12,   0xFF,
};

/* Decode the reply in a capture. Returns the 12-bit payload, -1 if corrupt,
 * -2 if there was no reply after our own frame. */
static int esc_decode_reply(const rmt_symbol_word_t *sym, size_t n)
{
    static struct { uint8_t lvl; uint32_t start, dur; } runs[2 * ESC_RX_SYMS];
    int nruns = 0;
    uint32_t t = 0;

    /* Flatten the symbols into runs of one level. */
    for (size_t i = 0; i < n; i++) {
        for (int h = 0; h < 2; h++) {
            uint32_t dur = h ? sym[i].duration1 : sym[i].duration0;
            uint8_t  lvl = h ? sym[i].level1 : sym[i].level0;
            if (nruns > 0 && runs[nruns - 1].lvl == lvl) {
                runs[nruns - 1].dur += dur;
            } else {
                runs[nruns].lvl = lvl;
                runs[nruns].start = t;
                runs[nruns].dur = dur;
                nruns++;
            }
            t += dur;
            if (dur == 0) goto flattened; /* end marker */
        }
    }
flattened:;

    /* The capture starts at our frame's first edge. Our last low pulse
     * starts at 15 bits; the reply's first low starts after 16 bits. */
    const uint32_t reply_after = 16u * ESC_BIT_TICKS - ESC_BIT_TICKS / 2u;
    int k = 0;
    while (k < nruns && !(runs[k].lvl == 0 && runs[k].start >= reply_after)) k++;
    if (k == nruns) return -2;

    /* Each run of len bits adds a 1 followed by len-1 zeros (edge coding).
     * The reply's bit time is 4/5 of ours. The final high run merges into
     * the idle line, so its length is inferred from the 21-bit total. */
    uint32_t value = 0;
    int bits = 0;
    for (; k < nruns; k++) {
        uint32_t len = (uint32_t)(((uint64_t)runs[k].dur * 5u * ESC_DSHOT_KBPS * 1000u +
                                   2u * ESC_RMT_RES_HZ) / (4u * ESC_RMT_RES_HZ));
        if (runs[k].lvl == 1 && (len > 3 || k == nruns - 1 || runs[k].dur == 0)) break;
        if (len == 0) len = 1;
        if (len > 3 || bits + (int)len > 21) return -1;
        value = (value << len) | (1u << (len - 1));
        bits += len;
    }
    if (bits < 18) return -1;
    int nlen = 21 - bits;
    if (nlen > 0) value = (value << nlen) | (1u << (nlen - 1));

    value &= 0xFFFFF; /* drop the start bit */
    uint32_t d = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t q = s_gcr[(value >> (5 * i)) & 0x1F];
        if (q == 0xFF) return -1;
        d |= (uint32_t)q << (4 * i);
    }
    uint32_t c = d ^ (d >> 8);
    c ^= c >> 4;
    if ((c & 0x0F) != 0x0F) return -1;
    return (int)(d >> 4);
}

static void esc_store_payload(uint32_t p, int64_t now)
{
    if ((p & 0x100) == 0 && (p & 0xE00) != 0) { /* extended telemetry frame */
        uint32_t v = p & 0xFF;
        switch (p >> 8) {
        case 0x2: s_tlm.temp_c = (int)v;     s_tlm.temp_us = now;   break;
        case 0x4: s_tlm.volt = v * 0.25f;    s_tlm.volt_us = now;   break;
        case 0x6: s_tlm.amp = (int)v;        s_tlm.amp_us = now;    break;
        case 0xE: s_tlm.status = (uint8_t)v; s_tlm.status_us = now; break;
        default: break; /* debug / stress frames */
        }
        return;
    }
    /* eRPM frame: eee mmmmmmmmm, period = m << e microseconds */
    uint32_t period_us = (p & 0x1FF) << (p >> 9);
    if (period_us == 0) {
        s_tlm.bad++;
        return;
    }
    s_tlm.erpm = (p == 0xFFF) ? 0 : 60000000u / period_us;
    s_tlm.erpm_us = now;
}
#endif /* ESC_DSHOT_BIDIR */

/* Every ESC_DSHOT_FRAME_US: decode the last reply, send the next frame. */
static void esc_tick(void *arg)
{
#if ESC_DSHOT_BIDIR
    if (s_rx_busy) {
        if (s_rx_done) {
            int p = esc_decode_reply(s_rx_buf, s_rx_n);
            if (p >= 0) {
                s_tlm.ok++;
                esc_store_payload((uint32_t)p, esp_timer_get_time());
            } else if (p == -2) {
                s_tlm.none++;
            } else {
                s_tlm.bad++;
            }
        } else { /* capture never ended (noise on the line): restart it */
            rmt_disable(s_esc_rx);
            rmt_enable(s_esc_rx);
            s_tlm.bad++;
        }
        s_rx_busy = false;
    }
#endif

    uint16_t value = s_esc_value;
    bool tlm_bit = false;
    if (s_esc_cmd_left > 0) {
        value = s_esc_cmd;
        tlm_bit = true; /* commands need it */
        s_esc_cmd_left--;
    }
    esc_build_frame(value, tlm_bit);

#if ESC_DSHOT_BIDIR
    s_rx_done = false;
    rmt_receive_config_t rcfg = {
        .signal_range_min_ns = 200,
        .signal_range_max_ns = ESC_RX_IDLE_US * 1000u,
    };
    if (rmt_receive(s_esc_rx, s_rx_buf, sizeof(s_rx_buf), &rcfg) == ESP_OK) s_rx_busy = true;
    gpio_ll_output_enable(&GPIO, PIN_ESC); /* drive the wire for our frame */
#endif
    rmt_transmit_config_t tx = { .loop_count = 0 };
    rmt_transmit(s_esc_tx, s_esc_enc, s_esc_frame, sizeof(s_esc_frame), &tx);
}

static void esc_set_throttle(float pct)
{
    pct = clampf(pct, 0.0f, 100.0f);
    s_esc_value = esc_pct_to_dshot(pct);
    s_esc_throttle = pct;
}

/* Send a DShot command ESC_CMD_REPEAT times, then go back to throttle. */
static void esc_send_command(uint16_t cmd)
{
    s_esc_cmd = cmd;
    s_esc_cmd_left = ESC_CMD_REPEAT;
    while (s_esc_cmd_left > 0) vTaskDelay(1);
}

#if ESC_DSHOT_BIDIR
static void esc_print_tlm(void)
{
    int64_t now = esp_timer_get_time();
    esc_tlm_t t = s_tlm;
    printf("tlm      : ");
    if (t.erpm_us && now - t.erpm_us < 100000) {
        printf("%u eRPM = %u rpm", (unsigned)t.erpm, (unsigned)(t.erpm / ESC_MOTOR_POLE_PAIRS));
    } else {
        printf("no eRPM reply");
    }
    const int64_t edt_fresh = 5000000; /* EDT values arrive about once a second */
    if (t.temp_us && now - t.temp_us < edt_fresh) printf(", %d C", t.temp_c);
    if (t.volt_us && now - t.volt_us < edt_fresh) printf(", %.2f V", t.volt);
    if (t.amp_us && now - t.amp_us < edt_fresh) printf(", %d A", t.amp);
    if (t.status_us && now - t.status_us < edt_fresh) printf(", status 0x%02x", t.status);
    printf("  (replies ok %u, bad %u, none %u)\n",
           (unsigned)t.ok, (unsigned)t.bad, (unsigned)t.none);
}

static void esc_tlm_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(200));
        if (!s_console_binary && esp_timer_get_time() < s_tlm_print_until) esc_print_tlm();
    }
}
#endif

/* Word commands for the ESC. Returns true if the line was one of them. */
static bool word_is(const char *line, const char *w, const char **arg)
{
    size_t n = strlen(w);
    if (strncasecmp(line, w, n) != 0) return false;
    if (line[n] != '\0' && !isspace((unsigned char)line[n])) return false;
    *arg = line + n;
    return true;
}

static bool esc_handle_word(const char *line)
{
    const char *arg;
    char *end;
    if (word_is(line, "dir", &arg)) {
        long d = strtol(arg, &end, 10);
        if (end == arg || (d != 0 && d != 1)) {
            printf("dir = %s ('dir 0' normal, 'dir 1' reversed)\n",
                   s_esc_dir < 0 ? "unknown" : (s_esc_dir ? "reversed" : "normal"));
            return true;
        }
        if (s_esc_value != 0) {
            printf("  set throttle to 0 first ('t 0')\n");
            return true;
        }
        esc_send_command(d ? DSHOT_CMD_SPIN_DIRECTION_2 : DSHOT_CMD_SPIN_DIRECTION_1);
        s_esc_dir = (int)d;
        printf("dir = %s (until ESC power-off; 'save' keeps it)\n", d ? "reversed" : "normal");
        return true;
    }
    if (word_is(line, "blcheck", &arg)) {
        esc_bootloader_check();
        return true;
    }
    if (word_is(line, "save", &arg)) {
        if (s_esc_value != 0) {
            printf("  set throttle to 0 first ('t 0')\n");
            return true;
        }
        esc_send_command(DSHOT_CMD_SAVE_SETTINGS);
        vTaskDelay(pdMS_TO_TICKS(50)); /* let the ESC write its flash */
        printf("ESC settings saved\n");
        return true;
    }
#if ESC_DSHOT_BIDIR
    if (word_is(line, "edt", &arg)) {
        if (s_esc_value != 0) {
            printf("  set throttle to 0 first ('t 0')\n");
            return true;
        }
        esc_send_command(DSHOT_CMD_EDT_ENABLE);
        printf("extended telemetry requested (temperature, voltage, status)\n");
        return true;
    }
    if (word_is(line, "tlm", &arg)) {
        float s = strtof(arg, &end);
        if (end != arg && isfinite(s) && s > 0.0f) {
            s_tlm_print_until = esp_timer_get_time() + (int64_t)(s * 1e6f);
            printf("streaming telemetry for %.1f s ('tlm 0' stops)\n", s);
        } else if (end != arg) {
            s_tlm_print_until = 0;
        } else {
            esc_print_tlm();
        }
        return true;
    }
#endif
    return false;
}

static esp_err_t esc_init(void)
{
    rmt_tx_channel_config_t tcfg = {
        .gpio_num          = PIN_ESC,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = ESC_RMT_RES_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 4,
#if ESC_DSHOT_BIDIR
        .flags.invert_out  = 1, /* bidirectional DShot idles high */
#endif
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tcfg, &s_esc_tx), TAG, "esc tx");
    rmt_copy_encoder_config_t ecfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&ecfg, &s_esc_enc), TAG, "esc encoder");

#if ESC_DSHOT_BIDIR
    rmt_rx_channel_config_t rcfg = {
        .gpio_num          = PIN_ESC, /* same pin: records our frame and the reply */
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = ESC_RMT_RES_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
    };
    ESP_RETURN_ON_ERROR(rmt_new_rx_channel(&rcfg, &s_esc_rx), TAG, "esc rx");
    rmt_rx_event_callbacks_t rcbs = { .on_recv_done = esc_rx_done };
    ESP_RETURN_ON_ERROR(rmt_rx_register_event_callbacks(s_esc_rx, &rcbs, NULL), TAG, "esc rx cb");
    rmt_tx_event_callbacks_t tcbs = { .on_trans_done = esc_tx_done };
    ESP_RETURN_ON_ERROR(rmt_tx_register_event_callbacks(s_esc_tx, &tcbs, NULL), TAG, "esc tx cb");
    /* Take output enable from GPIO_ENABLE instead of the RMT, so the TX-done
     * interrupt can release the wire. The pull-up holds it high meanwhile. */
    gpio_ll_set_output_enable_ctrl(&GPIO, PIN_ESC, false, false);
    gpio_pullup_en(PIN_ESC);
    ESP_RETURN_ON_ERROR(rmt_enable(s_esc_rx), TAG, "esc rx enable");
    xTaskCreate(esc_tlm_task, "esc_tlm", 3072, NULL, 3, NULL);
#endif
    ESP_RETURN_ON_ERROR(rmt_enable(s_esc_tx), TAG, "esc tx enable");

    esc_set_throttle(0.0f); /* DShot 0 from boot: lets the ESC arm */
    const esp_timer_create_args_t targs = { .callback = esc_tick, .name = "dshot" };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_esc_timer), TAG, "esc timer");
    return esp_timer_start_periodic(s_esc_timer, ESC_DSHOT_FRAME_US);
}

/* Passthrough (esc_passthrough.c) takes the pin over: stop DShot. */
void esc_dshot_suspend(void)
{
    esp_timer_stop(s_esc_timer);
    vTaskDelay(pdMS_TO_TICKS(2)); /* let the last frame / reply finish */
#if ESC_DSHOT_BIDIR
    rmt_disable(s_esc_rx);
    s_rx_busy = false;
#endif
    rmt_disable(s_esc_tx);
    esc_set_throttle(0.0f);
    s_esc_cmd_left = 0;
}

/* Give the pin back to the RMT and restart DShot (throttle 0). */
void esc_dshot_resume(void)
{
    gpio_od_disable(PIN_ESC);
    rmt_tx_switch_gpio(s_esc_tx, PIN_ESC, ESC_DSHOT_BIDIR);
#if ESC_DSHOT_BIDIR
    gpio_ll_set_output_enable_ctrl(&GPIO, PIN_ESC, false, false);
    gpio_ll_output_enable(&GPIO, PIN_ESC);
    gpio_pullup_en(PIN_ESC);
    rmt_enable(s_esc_rx);
#endif
    rmt_enable(s_esc_tx);
    esp_timer_start_periodic(s_esc_timer, ESC_DSHOT_FRAME_US);
}
#endif

/* ------------------------------------------------------------------------- */
/* Enable / disable                                                          */
/* ------------------------------------------------------------------------- */
static void motor_disable(void)
{
    gpio_set_level(PIN_EN, 0);
    s_isr_run = false;
    s_isr_amp_q8 = 0;
    s_isr_step = 0;
    set_all_duty_center();
    portENTER_CRITICAL(&s_lock);
    s_st.enabled = false;
    s_st.v_actual = 0;
    s_st.v_out = 0;
    s_st.spd_actual = 0;
    portEXIT_CRITICAL(&s_lock);
}

static bool motor_enable(void)
{
    if (driver_fault_active()) {
        driver_reset_pulse();
        if (driver_fault_active()) {
            printf("! nFT still low, driver fault persists: not enabling\n");
            return false;
        }
    }
    portENTER_CRITICAL(&s_lock);
    s_st.fault = false;
    s_st.v_actual = 0;   /* always ramp up from zero */
    s_st.spd_actual = 0;
    s_st.enabled = true;
    portEXIT_CRITICAL(&s_lock);
    s_isr_amp_q8 = 0;
    s_isr_step = 0;
    s_isr_run = true;
    gpio_set_level(PIN_EN, 1);
    return true;
}

/* ------------------------------------------------------------------------- */
/* Control task: ramps, limits, fault monitoring                             */
/* ------------------------------------------------------------------------- */
static float ramp_toward(float cur, float target, float max_step)
{
    if (target > cur + max_step) return cur + max_step;
    if (target < cur - max_step) return cur - max_step;
    return target;
}

static void control_task(void *arg)
{
    const float dt = 1.0f / CONTROL_LOOP_HZ;
    TickType_t last = xTaskGetTickCount();
    TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_LOOP_HZ);
    if (period == 0) period = 1;

    for (;;) {
        vTaskDelayUntil(&last, period);

        if (s_st.enabled && driver_fault_active()) {
            motor_disable();
            s_st.fault = true;
            printf("! DRV8313 fault (nFT low): overcurrent, overtemperature or "
                   "undervoltage. Driver disabled. Send 'e' to retry.\n");
            continue;
        }
        if (!s_st.enabled) {
            continue;
        }

        portENTER_CRITICAL(&s_lock);
        float vcap = hard_voltage_cap(s_st.vbus);
        float vlim = s_st.v_limit < vcap ? s_st.v_limit : vcap;
        float vt   = clampf(s_st.v_target, 0.0f, vlim);
        s_st.v_actual   = clampf(ramp_toward(s_st.v_actual, vt, s_st.v_ramp * dt), 0.0f, vlim);
        s_st.spd_actual = ramp_toward(s_st.spd_actual, s_st.spd_target, s_st.accel * dt);
        /* Back-EMF compensation: the boost follows the ramped speed, so it
         * rises smoothly with acceleration. The total stays under the limit. */
        float v_want = s_st.v_actual + s_st.k_bemf * fabsf(s_st.spd_actual);
        s_st.v_limited = v_want > vlim;
        s_st.v_out = s_st.v_limited ? vlim : v_want;
        float v   = s_st.v_out;
        float spd = s_st.spd_actual;
        float vbus = s_st.vbus;
        portEXIT_CRITICAL(&s_lock);

        /* Phase amplitude in PWM ticks (Q8). duty = 0.5 + v_phase / Vbus. */
        float amp_ticks = v / vbus * (float)PWM_PEAK_TICKS;
        s_isr_amp_q8 = (int32_t)lrintf(amp_ticks * (float)(1 << DITHER_BITS));

        /* Electrical angle increment per PWM period, 2^32 = one turn. */
        float f_elec = spd * MOTOR_POLE_PAIRS / TWO_PI;
        s_isr_step = (int32_t)lrintf(f_elec / PWM_FREQ_HZ * 4294967296.0f);
    }
}

/* ------------------------------------------------------------------------- */
/* Command interface                                                         */
/* ------------------------------------------------------------------------- */
static void print_help(void)
{
    printf(
        "\nCommands (one per line, case-insensitive):\n"
        "  e          enable driver (voltage and speed ramp up from 0)\n"
        "  d          disable driver immediately (outputs Hi-Z, motor coasts)\n"
        "  v <V>     target phase voltage amplitude [V]\n"
        "  i <A>      target phase current; sets v = A * R\n"
        "  s <rad/s>  target mechanical speed (negative = reverse)\n"
        "  l <V>      voltage limit [V] (capped by HARD_MAX_CURRENT_A * R)\n"
        "  r <V/s>    voltage ramp rate\n"
        "  a <rad/s2> acceleration\n"
        "  k <V/(rad/s)> speed boost: output V = v + k*|speed| (back-EMF comp.)\n"
        "  u <V>      supply (bus) voltage the board is powered with\n"
        "  p          print status\n"
        "  h          this help\n");
#if PIN_ESC >= 0
    printf("  t <%%>      hobby ESC throttle (DShot%d) on GPIO%d, 0..100 %% ('d' also sets 0 %%)\n",
           ESC_DSHOT_KBPS, PIN_ESC);
    printf("  dir <0|1>  ESC spin direction: 0 normal, 1 reversed (throttle must be 0)\n"
           "  save       store ESC settings (direction) in the ESC\n"
           "  blcheck    test the link to the ESC bootloader (as esc-configurator uses it)\n");
#if ESC_DSHOT_BIDIR
    printf("  edt        enable ESC extended telemetry (temperature, voltage, status)\n"
           "  tlm [s]    print ESC telemetry once, or 5x/s for s seconds ('tlm 0' stops)\n");
#endif
#endif
    printf("\n");
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_EXT:      return "reset pin";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_USB:      return "USB (serial port opened?)";
    case ESP_RST_JTAG:     return "JTAG";
    default:               return "other";
    }
}

static void print_status(void)
{
    foc_state_t st;
    portENTER_CRITICAL(&s_lock);
    st = s_st;
    portEXIT_CRITICAL(&s_lock);
    float vcap = hard_voltage_cap(st.vbus);
    float step_mv = st.vbus / PWM_PEAK_TICKS * 1000.0f;
    printf("state    : %s%s\n", st.enabled ? "ENABLED" : "disabled", st.fault ? " (FAULT)" : "");
    printf("bus      : %.2f V   R = %.2f ohm   pole pairs = %d\n",
           st.vbus, MOTOR_PHASE_RESISTANCE, MOTOR_POLE_PAIRS);
    printf("voltage  : target %.3f V, ramped %.3f V (~%.3f A), limit %.3f V (hard cap %.3f V)\n",
           st.v_target, st.v_actual, st.v_actual / MOTOR_PHASE_RESISTANCE, st.v_limit, vcap);
    printf("boost    : k = %.4f V/(rad/s) -> +%.3f V, output %.3f V%s\n",
           st.k_bemf, st.k_bemf * fabsf(st.spd_actual), st.v_out,
           st.v_limited ? "  ** CLIPPED BY VOLTAGE LIMIT **" : "");
    printf("speed    : target %.2f rad/s, applied %.2f rad/s (%.1f rpm)\n",
           st.spd_target, st.spd_actual, st.spd_actual * 60.0f / TWO_PI);
    printf("ramps    : %.3f V/s, %.2f rad/s^2\n", st.v_ramp, st.accel);
    printf("PWM      : %d Hz, %d ticks/half-period, %.2f mV/tick, ~%.3f mV with dithering\n",
           PWM_FREQ_HZ, PWM_PEAK_TICKS, step_mv, step_mv / (1 << DITHER_BITS));
    printf("nFT      : %s\n", driver_fault_active() ? "LOW (fault)" : "ok");
    printf("uptime   : %.1f s (last reset: %s)\n", esp_timer_get_time() / 1e6,
           reset_reason_str(esp_reset_reason()));
#if PIN_ESC >= 0
    printf("ESC      : throttle %.1f %% (DShot%d value %u, frame every %d us on GPIO%d)\n",
           s_esc_throttle, ESC_DSHOT_KBPS, (unsigned)s_esc_value,
           ESC_DSHOT_FRAME_US, PIN_ESC);
    printf("ESC dir  : %s\n",
           s_esc_dir < 0 ? "not set since boot" : (s_esc_dir ? "reversed" : "normal"));
#if ESC_DSHOT_BIDIR
    esc_print_tlm();
#endif
#endif
}

static void handle_line(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    if (*line == '\0') return;

#if PIN_ESC >= 0
    if (esc_handle_word(line)) return; /* dir, save, edt, tlm */
#endif

    char cmd = (char)tolower((unsigned char)line[0]);
    char *arg = line + 1;
    char *end;
    float val = strtof(arg, &end);
    bool has_val = end != arg;

    switch (cmd) {
    case 'e':
        if (motor_enable()) printf("enabled\n");
        return;
    case 'd':
        motor_disable();
#if PIN_ESC >= 0
        esc_set_throttle(0.0f);
        printf("disabled, ESC throttle 0 %%\n");
#else
        printf("disabled\n");
#endif
        return;
    case 'p': print_status(); return;
    case 'h': case '?': print_help(); return;
    default: break;
    }

    if (!has_val || !isfinite(val)) {
        printf("? '%s' (h for help)\n", line);
        return;
    }

#if PIN_ESC >= 0
    if (cmd == 't') {
        if (val < 0.0f || val > 100.0f) {
            printf("  throttle must be 0..100 %%, clamped\n");
        }
        esc_set_throttle(val);
        printf("t = %.1f %%\n", s_esc_throttle);
        return;
    }
#endif

    portENTER_CRITICAL(&s_lock);
    float vcap = hard_voltage_cap(s_st.vbus);
    switch (cmd) {
    case 'v': s_st.v_target = clampf(val, 0.0f, vcap); val = s_st.v_target; break;
    case 'i': s_st.v_target = clampf(val * MOTOR_PHASE_RESISTANCE, 0.0f, vcap); val = s_st.v_target; break;
    case 's': s_st.spd_target = clampf(val, -MAX_SPEED_RAD_S, MAX_SPEED_RAD_S); val = s_st.spd_target; break;
    case 'l': s_st.v_limit = clampf(val, 0.0f, vcap); val = s_st.v_limit; break;
    case 'r': s_st.v_ramp = clampf(val, 0.001f, 100.0f); val = s_st.v_ramp; break;
    case 'a': s_st.accel = clampf(val, 0.01f, 10000.0f); val = s_st.accel; break;
    case 'k': s_st.k_bemf = clampf(val, 0.0f, 1.0f); val = s_st.k_bemf; break;
    case 'u': s_st.vbus = clampf(val, 8.0f, 35.0f); val = s_st.vbus; break;
    default: cmd = 0; break;
    }
    float vlim = s_st.v_limit;
    float vt = s_st.v_target;
    portEXIT_CRITICAL(&s_lock);

    if (cmd == 0) {
        printf("? '%s' (h for help)\n", line);
    } else {
        printf("%c = %.4f\n", cmd, val);
        if ((cmd == 'v' || cmd == 'i') && vt > vlim) {
            printf("  note: above voltage limit %.3f V, will be clamped to it\n", vlim);
        }
    }
}

/* Commands are accepted from every console port that is enabled: UART0
 * (pins TXD0/RXD0, or a USB-UART bridge) and the C6's native USB
 * (USB-Serial-JTAG on GPIO12/13). Output already goes to both through the
 * IDF primary/secondary console. Each port gets its own reader task. */
#define CON_HAS_UART (CONFIG_ESP_CONSOLE_UART)
#define CON_HAS_USB  (CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG)

typedef enum { PORT_UART, PORT_USB } con_port_t;

static SemaphoreHandle_t s_cli_mutex;

static int console_read_to(con_port_t port, uint8_t *buf, size_t len, TickType_t ticks)
{
#if CON_HAS_USB
    if (port == PORT_USB) return usb_serial_jtag_read_bytes(buf, len, ticks);
#endif
#if CON_HAS_UART
    if (port == PORT_UART) return uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, buf, len, ticks);
#endif
    return 0;
}

static int console_read(con_port_t port, uint8_t *c)
{
    return console_read_to(port, c, 1, portMAX_DELAY);
}

#if PIN_ESC >= 0
/* esc-configurator talks binary MSP on the console port: hand it over. */
static int pt_read(void *ctx, uint8_t *buf, size_t n, uint32_t timeout_ms)
{
    return console_read_to((con_port_t)(intptr_t)ctx, buf, n,
                           pdMS_TO_TICKS(timeout_ms) ? pdMS_TO_TICKS(timeout_ms) : 1);
}

static void pt_write(void *ctx, const uint8_t *buf, size_t n)
{
    con_port_t port = (con_port_t)(intptr_t)ctx;
#if CON_HAS_USB
    if (port == PORT_USB) usb_serial_jtag_write_bytes(buf, n, portMAX_DELAY);
#endif
#if CON_HAS_UART
    if (port == PORT_UART) uart_write_bytes(CONFIG_ESP_CONSOLE_UART_NUM, buf, n);
#endif
}

static void run_passthrough(con_port_t port, uint8_t first)
{
    fflush(stdout);
    s_console_binary = true;
    esp_log_level_set("*", ESP_LOG_NONE); /* nothing but MSP on the wire */
    motor_disable();                      /* SimpleFOC Mini off while away */
    pt_io_t io = { .read = pt_read, .write = pt_write, .ctx = (void *)(intptr_t)port };
    esc_passthrough_session(&io, first);
    esp_log_level_set("*", CONFIG_LOG_DEFAULT_LEVEL);
    s_console_binary = false;
}
#endif

static void console_task(void *arg)
{
    con_port_t port = (con_port_t)(intptr_t)arg;
    char line[64];
    size_t n = 0;
    for (;;) {
        uint8_t c;
        if (console_read(port, &c) != 1) continue;
        xSemaphoreTake(s_cli_mutex, portMAX_DELAY);
#if PIN_ESC >= 0
        if (c == '$' && n == 0) { /* MSP frame from esc-configurator */
            run_passthrough(port, c);
            xSemaphoreGive(s_cli_mutex);
            continue;
        }
#endif
        if (c == '\r' || c == '\n') {
            if (n > 0) {
                line[n] = '\0';
                printf("\n");
                handle_line(line);
                n = 0;
            }
        } else if ((c == 0x08 || c == 0x7f) && n > 0) {
            n--;
            printf("\b \b");
            fflush(stdout);
        } else if (n < sizeof(line) - 1 && c >= 0x20) {
            line[n++] = (char)c;
            putchar(c); /* echo */
            fflush(stdout);
        }
        xSemaphoreGive(s_cli_mutex);
    }
}

static void console_start(void)
{
    s_cli_mutex = xSemaphoreCreateMutex();
#if CON_HAS_UART
    ESP_ERROR_CHECK(uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0));
    xTaskCreate(console_task, "cli_uart", 4096, (void *)(intptr_t)PORT_UART, 5, NULL);
#endif
#if CON_HAS_USB
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    xTaskCreate(console_task, "cli_usb", 4096, (void *)(intptr_t)PORT_USB, 5, NULL);
#endif
    /* Under the console lock, so this text can't land inside an MSP reply
     * if esc-configurator starts talking while we boot. */
    xSemaphoreTake(s_cli_mutex, portMAX_DELAY);
    print_help();
    print_status();
    fflush(stdout);
    xSemaphoreGive(s_cli_mutex);
}

/* ------------------------------------------------------------------------- */
void app_main(void)
{
    s_st = (foc_state_t) {
        .vbus       = SUPPLY_VOLTAGE_V,
        .v_limit    = DEFAULT_CURRENT_LIMIT_A * MOTOR_PHASE_RESISTANCE,
        .v_target   = DEFAULT_VOLTAGE_V,
        .v_ramp     = DEFAULT_VOLTAGE_RAMP_V_S,
        .accel      = DEFAULT_ACCEL_RAD_S2,
        .k_bemf     = DEFAULT_BEMF_K_V_PER_RAD_S,
    };
    s_st.v_limit  = clampf(s_st.v_limit, 0.0f, hard_voltage_cap(s_st.vbus));
    s_st.v_target = clampf(s_st.v_target, 0.0f, s_st.v_limit);

    gpio_init();           /* EN low first: driver stays off during setup */
    ESP_ERROR_CHECK(pwm_init());
#if PIN_ESC >= 0
    ESP_ERROR_CHECK(esc_init()); /* outputs 0 % throttle from here on */
#endif

    ESP_LOGI(TAG, "SimpleFOC Mini open loop ready: PWM %d Hz, %d ticks peak",
             PWM_FREQ_HZ, PWM_PEAK_TICKS);

    xTaskCreate(control_task, "foc_ctrl", 4096, NULL, 10, NULL);
    console_start();
}
