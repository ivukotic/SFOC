#pragma once
/*
 * ESC configurator passthrough: makes the board look like a Betaflight
 * flight controller to esc-configurator.com (MSP over the USB / UART
 * console), and bridges the BLHeli "4-way interface" to the ESC's
 * bootloader on PIN_ESC (SiLabs BLHeli_S / Bluejay ESCs).
 */
#include <stddef.h>
#include <stdint.h>

typedef struct {
    /* Read up to n bytes, waiting at most timeout_ms. Returns bytes read. */
    int  (*read)(void *ctx, uint8_t *buf, size_t n, uint32_t timeout_ms);
    void (*write)(void *ctx, const uint8_t *buf, size_t n);
    void *ctx;
} pt_io_t;

/* Serve one MSP / 4-way session on a console port. The caller has already
 * read the first byte ('$'). Returns when the host goes quiet (MSP only) or
 * leaves the 4-way interface; DShot is running again on return. */
void esc_passthrough_session(const pt_io_t *io, uint8_t first);

/* Console self-test of the bootloader link ("blcheck"). Prints results. */
void esc_bootloader_check(void);

/* Provided by main.c: stop / restart the DShot output on PIN_ESC. */
void esc_dshot_suspend(void);
void esc_dshot_resume(void);
