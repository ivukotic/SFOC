/*
 * Open-loop voltage control of a 3-phase BLDC/PMSM through a SimpleFOC Mini
 * v1.0 (DRV8313) from an ESP32-C6.
 *
 *  - MCPWM, one timer, three operators: center-aligned PWM on IN1..IN3.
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

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "freertos/semphr.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#endif
#if CONFIG_ESP_CONSOLE_UART
#include "driver/uart.h"
#endif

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
/* Hobby ESC (RC PWM on LEDC)                                                */
/* ------------------------------------------------------------------------- */
#if PIN_ESC >= 0
#define ESC_DUTY_BITS   14
#define ESC_LEDC_TIMER  LEDC_TIMER_0
#define ESC_LEDC_CHAN   LEDC_CHANNEL_0

_Static_assert(ESC_PULSE_MAX_US < 1000000 / ESC_PWM_FREQ_HZ, "ESC pulse longer than period");

static float s_esc_throttle; /* percent, 0..100 */

static uint32_t esc_us_to_duty(uint32_t us)
{
    return (uint32_t)(((uint64_t)us * ESC_PWM_FREQ_HZ << ESC_DUTY_BITS) / 1000000u);
}

static void esc_set_throttle(float pct)
{
    pct = clampf(pct, 0.0f, 100.0f);
    uint32_t us = ESC_PULSE_MIN_US +
                  (uint32_t)lrintf(pct * (ESC_PULSE_MAX_US - ESC_PULSE_MIN_US) / 100.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ESC_LEDC_CHAN, esc_us_to_duty(us));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ESC_LEDC_CHAN);
    s_esc_throttle = pct;
}

static esp_err_t esc_init(void)
{
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = ESC_DUTY_BITS,
        .timer_num       = ESC_LEDC_TIMER,
        .freq_hz         = ESC_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "esc timer");
    ledc_channel_config_t ccfg = {
        .gpio_num   = PIN_ESC,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = ESC_LEDC_CHAN,
        .timer_sel  = ESC_LEDC_TIMER,
        .duty       = esc_us_to_duty(ESC_PULSE_MIN_US), /* 0 %: lets the ESC arm */
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "esc channel");
    s_esc_throttle = 0.0f;
    return ESP_OK;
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
    printf("  t <%%>      hobby ESC throttle on GPIO%d, 0..100 %% ('d' also sets 0 %%)\n",
           PIN_ESC);
#endif
    printf("\n");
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
#if PIN_ESC >= 0
    printf("ESC      : throttle %.1f %% (%u us pulse @ %d Hz on GPIO%d)\n",
           s_esc_throttle,
           (unsigned)(ESC_PULSE_MIN_US + lrintf(s_esc_throttle *
                      (ESC_PULSE_MAX_US - ESC_PULSE_MIN_US) / 100.0f)),
           ESC_PWM_FREQ_HZ, PIN_ESC);
#endif
}

static void handle_line(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    if (*line == '\0') return;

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

static int console_read(con_port_t port, uint8_t *c)
{
#if CON_HAS_USB
    if (port == PORT_USB) return usb_serial_jtag_read_bytes(c, 1, portMAX_DELAY);
#endif
#if CON_HAS_UART
    if (port == PORT_UART) return uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, c, 1, portMAX_DELAY);
#endif
    return 0;
}

static void console_task(void *arg)
{
    con_port_t port = (con_port_t)(intptr_t)arg;
    char line[64];
    size_t n = 0;
    for (;;) {
        uint8_t c;
        if (console_read(port, &c) != 1) continue;
        xSemaphoreTake(s_cli_mutex, portMAX_DELAY);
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
    print_help();
    print_status();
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
