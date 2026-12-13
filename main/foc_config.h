#pragma once
/*
 * User configuration for the SimpleFOC Mini v1.0 open-loop driver.
 * Everything you are likely to change lives here.
 */

/* ---------------------------------------------------------------------------
 * Pin mapping (ESP32-C6 GPIO numbers). See README.md for the wiring table.
 * Set an optional pin to -1 if it is not connected.
 * ------------------------------------------------------------------------- */
#define PIN_IN1        1   /* SimpleFOC Mini IN1  - phase A PWM            */
#define PIN_IN2        2   /* SimpleFOC Mini IN2  - phase B PWM            */
#define PIN_IN3        3   /* SimpleFOC Mini IN3  - phase C PWM            */
#define PIN_EN         18  /* SimpleFOC Mini EN   - driver enable (high)   */
#define PIN_NFT        19  /* SimpleFOC Mini nFT  - fault, active low (opt.) */
#define PIN_NSP        20  /* SimpleFOC Mini nSP  - sleep, active low (opt.) */
#define PIN_NRT        21  /* SimpleFOC Mini nRT  - reset, active low (opt.) */

/* ---------------------------------------------------------------------------
 * Hobby ESC output (e.g. ReadyToSky 45A, BLHeli_S). Independent of the
 * SimpleFOC Mini: digital DShot frames from the RMT peripheral. Throttle
 * 0 % = DShot 0 (motor stop, keeps the ESC armed), 0 % < t <= 100 % =
 * DShot 48..2047. The pin sends 0 from boot so the ESC arms. Set PIN_ESC
 * to -1 to remove this feature.
 * ------------------------------------------------------------------------- */
#define PIN_ESC        22  /* ESC signal wire (white/yellow)               */
#define ESC_DSHOT_KBPS     300  /* DShot150 / 300 / 600                      */
#define ESC_DSHOT_FRAME_US 1000 /* frame period: 1000 us = 1 kHz (>= 400 bidir) */
/* 1 = bidirectional DShot: the ESC replies with eRPM (and, after "edt",
 * temperature / voltage / status) on the same wire. Needs Bluejay firmware;
 * stock BLHeli_S does not recognise the inverted signal and will not arm.
 * 0 = plain DShot, works with BLHeli_S 16.5+. */
#define ESC_DSHOT_BIDIR      1
#define ESC_MOTOR_POLE_PAIRS 7  /* ESC motor: rpm = eRPM / pole pairs (14 magnets = 7) */

/* ---------------------------------------------------------------------------
 * Power stage
 * ------------------------------------------------------------------------- */
/* Bus voltage on the board's +/- terminals. The board has no voltage sense,
 * so applied voltage is computed from this value: keep it accurate.
 * Can also be changed at runtime with the "U" command. */
#define SUPPLY_VOLTAGE_V        12.0f

/* PWM: center-aligned (up-down counting). 25 kHz is inaudible and well below
 * the DRV8313's 250 kHz limit. With an 80 MHz timer clock the counter peak is
 * 1600 ticks, i.e. one tick = Vbus/1600 (7.5 mV at 12 V); sigma-delta dithering
 * in the PWM ISR adds another 8 bits of effective resolution on average. */
#define PWM_FREQ_HZ             25000
#define PWM_TIMER_RES_HZ        80000000

/* ---------------------------------------------------------------------------
 * Motor
 * ------------------------------------------------------------------------- */
#define MOTOR_POLE_PAIRS        7
/* Phase resistance in ohms (one winding). For a star-wound motor this is half
 * the resistance measured between two motor leads.
 * This motor: 3.05 ohm line-to-line -> 1.525 ohm per phase. */
#define MOTOR_PHASE_RESISTANCE  1.525f

/* ---------------------------------------------------------------------------
 * Limits. In open loop the only thing bounding current is V / R, so voltage
 * limits ARE current limits.
 * ------------------------------------------------------------------------- */
/* Hard ceiling on phase current. The runtime voltage limit can never be set
 * above HARD_MAX_CURRENT_A * MOTOR_PHASE_RESISTANCE (2.0 A -> 3.05 V).
 * This is also the current if the rotor stalls at full output voltage.
 * DRV8313 is rated 2.5 A peak: keep this at or below 2.0 A. */
#define HARD_MAX_CURRENT_A      2.0f
/* Default voltage limit at boot, expressed as a current. */
#define DEFAULT_CURRENT_LIMIT_A 2.0f

/* Default base voltage (phase amplitude) at boot. The driver still starts
 * disabled; on "e" the voltage ramps from 0 up to this value. */
#define DEFAULT_VOLTAGE_V       0.4f

/* Default ramp rates (changeable at runtime). */
#define DEFAULT_VOLTAGE_RAMP_V_S   1.0f    /* volts per second             */
#define DEFAULT_ACCEL_RAD_S2       20.0f   /* mechanical rad/s per second  */
#define MAX_SPEED_RAD_S            300.0f  /* mechanical, absolute ceiling */

/* Speed-proportional voltage boost (back-EMF compensation), in volts of phase
 * amplitude per mechanical rad/s. Applied voltage = v + k * |speed|, still
 * capped by the voltage limit. Ideally k = the motor's back-EMF constant:
 * k ~= 60 / (2*pi * KV_rpm_per_V * sqrt(3)). Set at runtime with "k". */
#define DEFAULT_BEMF_K_V_PER_RAD_S 0.04f   /* tuned: 7 pole pairs, ~140 KV */

/* Rate of the setpoint/ramp/fault-poll loop. */
#define CONTROL_LOOP_HZ            100
