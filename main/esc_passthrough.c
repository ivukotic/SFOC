/*
 * ESC configurator passthrough (see esc_passthrough.h).
 *
 * Three layers:
 *  1. MSP v1 ("$M<" ... ) on the console port: just enough of Betaflight's
 *     replies for esc-configurator to connect, and MSP_SET_PASSTHROUGH.
 *  2. BLHeli 4-way interface frames ('/' request, '.' reply, CRC-16/XMODEM)
 *     on the same port after passthrough is enabled.
 *  3. The ESC's BLHeli bootloader: 19200 8N1 half-duplex on the ESC signal
 *     wire, CRC-16 (poly 0xA001) on every command. UART1 drives the pin in
 *     single-wire open-drain mode with the pull-up, so our own bytes echo
 *     back on RX and are discarded.
 *
 * Only SiLabs (EFM8, BLHeli_S / Bluejay) ESCs are supported, one ESC.
 */
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"

#include "esc_passthrough.h"
#include "foc_config.h"

#if PIN_ESC >= 0

#define PT_UART           UART_NUM_1
#define BL_BAUD           19200
#define MSP_IDLE_END_US   3000000  /* MSP only: end session after 3 s quiet  */
#define FOURWAY_IDLE_US   5000000  /* 4-way: host sends keep-alives ~1/s     */

/* MSP command ids */
#define MSP_API_VERSION      1
#define MSP_FC_VARIANT       2
#define MSP_FC_VERSION       3
#define MSP_BOARD_INFO       4
#define MSP_BUILD_INFO       5
#define MSP_FEATURE_CONFIG   36
#define MSP_STATUS           101
#define MSP_MOTOR            104
#define MSP_MOTOR_3D_CONFIG  124
#define MSP_BATTERY_STATE    130
#define MSP_UID              160
#define MSP_SET_MOTOR        214
#define MSP_SET_PASSTHROUGH  245

/* 4-way interface */
#define FW_REQ   0x2F /* '/' */
#define FW_REPLY 0x2E /* '.' */
enum {
    FW_TEST_ALIVE = 0x30, FW_PROTOCOL_VERSION, FW_IF_NAME, FW_IF_VERSION, FW_IF_EXIT,
    FW_DEVICE_RESET, FW_DEVICE_INIT_FLASH = 0x37, FW_DEVICE_ERASE_ALL, FW_DEVICE_PAGE_ERASE,
    FW_DEVICE_READ, FW_DEVICE_WRITE, FW_DEVICE_C2CK_LOW, FW_DEVICE_READ_EEPROM,
    FW_DEVICE_WRITE_EEPROM, FW_IF_SET_MODE, FW_DEVICE_VERIFY,
};
enum {
    ACK_OK = 0x00, ACK_I_INVALID_CMD = 0x02, ACK_I_INVALID_CRC = 0x03,
    ACK_I_INVALID_CHANNEL = 0x08, ACK_I_INVALID_PARAM = 0x09, ACK_D_GENERAL_ERROR = 0x0F,
};
#define FW_PROTOCOL       108
#define FW_IF_NAME_STR    "m4wFCIntf"
#define FW_IF_VER_HI      200 /* interface version 20006 = 200 * 100 + 6 */
#define FW_IF_VER_LO      6
#define FW_MODE_SIL_BLB   1

/* BLHeli bootloader */
#define BL_CMD_RUN        0x00
#define BL_CMD_PROG_FLASH 0x01
#define BL_CMD_ERASE      0x02
#define BL_CMD_READ_FLASH 0x03
#define BL_CMD_KEEP_ALIVE 0xFD
#define BL_CMD_SET_BUFFER 0xFE
#define BL_CMD_SET_ADDR   0xFF
#define BL_SUCCESS        0x30
#define BL_ERROR_COMMAND  0xC1
#define BL_NONE           -1

static const pt_io_t *s_io;
static bool    s_fourway;    /* passthrough active: DShot stopped, UART1 on pin */
static bool    s_connected;  /* bootloader answered BootInit                     */
static uint8_t s_info[4];    /* signature lo, signature hi, bootloader ver, mode */
static int     s_last_read_got;     /* diagnostics for the "blcheck" command */
static bool    s_last_read_crc_ok;
static uint8_t s_last_read_ack;

static TickType_t ms_ticks(uint32_t ms)
{
    return (TickType_t)((ms + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS + 1);
}

/* Read exactly n bytes from the host, or fail. */
static bool host_read(uint8_t *buf, size_t n, uint32_t timeout_ms)
{
    size_t got = 0;
    while (got < n) {
        int r = s_io->read(s_io->ctx, buf + got, n - got, timeout_ms);
        if (r <= 0) return false;
        got += (size_t)r;
    }
    return true;
}

/* ------------------------------------------------------------------------- */
/* ESC bootloader on UART1 (single wire)                                     */
/* ------------------------------------------------------------------------- */
static uint16_t bl_crc(uint16_t crc, const uint8_t *b, size_t n)
{
    while (n--) {
        crc ^= *b++;
        for (int i = 0; i < 8; i++) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
    }
    return crc;
}

/* Send bytes (plus CRC, low byte first) and consume their echo: on a single
 * wire our own bytes come back on RX, ahead of the ESC's reply. Returns false
 * if the echo is missing or wrong (line stuck or a collision). */
static bool bl_send(const uint8_t *b, size_t n, bool with_crc)
{
    static uint8_t tx[256 + 2];
    memcpy(tx, b, n);
    size_t total = n;
    if (with_crc) {
        uint16_t c = bl_crc(0, b, n);
        tx[total++] = (uint8_t)c;
        tx[total++] = (uint8_t)(c >> 8);
    }
    uart_flush_input(PT_UART);
    uart_write_bytes(PT_UART, tx, total);

    uint8_t echo[64];
    size_t done = 0;
    uint32_t wait_ms = (uint32_t)(total * 11 * 1000 / BL_BAUD) + 50;
    while (done < total) {
        size_t want = total - done < sizeof(echo) ? total - done : sizeof(echo);
        int r = uart_read_bytes(PT_UART, echo, want, ms_ticks(wait_ms));
        if (r <= 0 || memcmp(echo, tx + done, (size_t)r) != 0) return false;
        done += (size_t)r;
    }
    return true;
}

static int bl_recv(uint8_t *b, size_t n, uint32_t timeout_ms)
{
    return uart_read_bytes(PT_UART, b, n, ms_ticks(timeout_ms));
}

static int bl_ack(uint32_t timeout_ms)
{
    uint8_t a;
    return bl_recv(&a, 1, timeout_ms) == 1 ? a : BL_NONE;
}

static bool bl_connect(void)
{
    static const uint8_t boot_init[] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0x0D, 'B', 'L', 'H', 'e', 'l', 'i', 0xF4, 0x7D,
    };
    s_connected = false;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (!bl_send(boot_init, sizeof(boot_init), false)) continue;
        uint8_t r[9];
        if (bl_recv(r, sizeof(r), 100) == (int)sizeof(r) && r[8] == BL_SUCCESS &&
            r[0] == '4' && r[1] == '7' && r[2] == '1') {
            s_info[0] = r[5]; /* signature low  */
            s_info[1] = r[4]; /* signature high */
            s_info[2] = r[3]; /* bootloader version */
            s_info[3] = FW_MODE_SIL_BLB;
            s_connected = true;
            return true;
        }
    }
    return false;
}

static bool bl_set_address(uint16_t addr)
{
    if (addr == 0xFFFF) return true;
    uint8_t b[4] = { BL_CMD_SET_ADDR, 0, (uint8_t)(addr >> 8), (uint8_t)addr };
    if (!bl_send(b, sizeof(b), true)) return false;
    return bl_ack(50) == BL_SUCCESS;
}

static bool bl_set_buffer(const uint8_t *data, size_t n)
{
    uint8_t b[4] = { BL_CMD_SET_BUFFER, 0, n == 256 ? 1 : 0, (uint8_t)n };
    if (!bl_send(b, sizeof(b), true)) return false;
    if (bl_ack(5) != BL_NONE) return false; /* the bootloader stays silent here */
    if (!bl_send(data, n, true)) return false;
    return bl_ack(200) == BL_SUCCESS;
}

static bool bl_read_flash(uint16_t addr, uint8_t *out, size_t n)
{
    s_last_read_got = -1; /* -1: failed before the read command */
    s_last_read_crc_ok = false;
    s_last_read_ack = 0;
    if (!bl_set_address(addr)) return false;
    uint8_t b[2] = { BL_CMD_READ_FLASH, (uint8_t)n };
    if (!bl_send(b, sizeof(b), true)) return false;
    static uint8_t r[256 + 3];
    uint32_t t = (uint32_t)((n + 3) * 11 * 1000 / BL_BAUD) + 100;
    int got = bl_recv(r, n + 3, t);
    s_last_read_got = got;
    if (got != (int)(n + 3)) return false;
    uint16_t c = bl_crc(0, r, n);
    s_last_read_crc_ok = r[n] == (uint8_t)c && r[n + 1] == (uint8_t)(c >> 8);
    s_last_read_ack = r[n + 2];
    if (!s_last_read_crc_ok || r[n + 2] != BL_SUCCESS) return false;
    memcpy(out, r, n);
    return true;
}

static bool bl_write_flash(uint16_t addr, const uint8_t *data, size_t n)
{
    if (!bl_set_address(addr) || !bl_set_buffer(data, n)) return false;
    uint8_t b[2] = { BL_CMD_PROG_FLASH, 1 };
    if (!bl_send(b, sizeof(b), true)) return false;
    return bl_ack(1000) == BL_SUCCESS;
}

static bool bl_page_erase(uint16_t addr)
{
    if (!bl_set_address(addr)) return false;
    uint8_t b[2] = { BL_CMD_ERASE, 1 };
    if (!bl_send(b, sizeof(b), true)) return false;
    return bl_ack(3000) == BL_SUCCESS;
}

static bool bl_keep_alive(void)
{
    uint8_t b[2] = { BL_CMD_KEEP_ALIVE, 0 };
    if (!bl_send(b, sizeof(b), true)) return false;
    return bl_ack(50) == BL_ERROR_COMMAND; /* "unknown command" means alive */
}

/* Restart the bootloader (it then waits for BootInit again). */
static void bl_restart(void)
{
    uint8_t b[2] = { BL_CMD_RUN, 0 };
    bl_send(b, sizeof(b), true);
    s_connected = false;
}

static void fourway_enter(void)
{
    esc_dshot_suspend();
    uart_config_t cfg = {
        .baud_rate  = BL_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(PT_UART, 1024, 0, 0, NULL, 0);
    uart_param_config(PT_UART, &cfg);
    /* Hand every byte over at once: by default the driver waits for 120
     * bytes or ~10 idle characters, which merges our echo into the reply. */
    uart_set_rx_full_threshold(PT_UART, 1);
    uart_set_rx_timeout(PT_UART, 1);
    /* Open drain + pull-up first, so we never fight the ESC's driver. */
    gpio_pullup_en(PIN_ESC);
    gpio_od_enable(PIN_ESC);
    uart_set_pin(PT_UART, PIN_ESC, PIN_ESC, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_od_enable(PIN_ESC);
    gpio_ll_set_output_enable_ctrl(&GPIO, PIN_ESC, false, false);
    gpio_ll_output_enable(&GPIO, PIN_ESC); /* idles high: the ESC drops into its bootloader */
    s_connected = false;
    s_fourway = true;
}

static void fourway_leave(void)
{
    uart_driver_delete(PT_UART);
    /* Hold the line low briefly, as flight controllers do: the bootloader
     * then starts the ESC firmware. */
    gpio_od_disable(PIN_ESC);
    esp_rom_gpio_connect_out_signal(PIN_ESC, SIG_GPIO_OUT_IDX, false, false);
    gpio_set_level(PIN_ESC, 0);
    gpio_ll_output_enable(&GPIO, PIN_ESC);
    vTaskDelay(pdMS_TO_TICKS(100));
    esc_dshot_resume();
    s_fourway = false;
    s_connected = false;
}

/* ------------------------------------------------------------------------- */
/* 4-way interface                                                            */
/* ------------------------------------------------------------------------- */
static uint16_t xmodem_crc(uint16_t crc, const uint8_t *b, size_t n)
{
    while (n--) {
        crc ^= (uint16_t)(*b++ << 8);
        for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* Handle one request (the '/' is already read). Returns false on exit. */
static bool fourway_frame(void)
{
    static uint8_t req[5 + 256 + 2];
    static uint8_t rep[5 + 256 + 3];
    req[0] = FW_REQ;
    if (!host_read(req + 1, 4, 100)) return true;
    uint8_t cmd = req[1];
    size_t plen = req[4] ? req[4] : 256;
    if (!host_read(req + 5, plen + 2, 200)) return true;
    const uint8_t *prm = req + 5;
    uint16_t want = (uint16_t)(req[5 + plen] << 8 | req[5 + plen + 1]);
    uint16_t addr = (uint16_t)(req[2] << 8 | req[3]);

    uint8_t *out = rep + 5;
    size_t olen = 1;
    out[0] = 0;
    uint8_t ack = ACK_OK;
    bool keep_going = true;

    if (xmodem_crc(0, req, 5 + plen) != want) {
        ack = ACK_I_INVALID_CRC;
    } else {
        switch (cmd) {
        case FW_TEST_ALIVE:
            if (s_connected && !bl_keep_alive()) {
                ack = ACK_D_GENERAL_ERROR;
                s_connected = false;
            }
            break;
        case FW_PROTOCOL_VERSION:
            out[0] = FW_PROTOCOL;
            break;
        case FW_IF_NAME:
            olen = strlen(FW_IF_NAME_STR);
            memcpy(out, FW_IF_NAME_STR, olen);
            break;
        case FW_IF_VERSION:
            out[0] = FW_IF_VER_HI;
            out[1] = FW_IF_VER_LO;
            olen = 2;
            break;
        case FW_IF_EXIT:
            keep_going = false;
            break;
        case FW_DEVICE_RESET:
            if (prm[0] != 0) {
                ack = ACK_I_INVALID_CHANNEL;
            } else {
                bl_restart();
            }
            break;
        case FW_DEVICE_INIT_FLASH: {
            s_connected = false;
            if (prm[0] != 0) {
                ack = ACK_I_INVALID_CHANNEL;
                break;
            }
            bool ok = bl_connect();
            uint16_t sig = (uint16_t)(s_info[0] | s_info[1] << 8);
            if (ok && !(sig > 0xE800 && sig < 0xF900)) ok = false; /* not a SiLabs EFM8 */
            if (!ok) {
                ack = ACK_D_GENERAL_ERROR;
                s_connected = false;
            }
            memcpy(out, s_info, 4);
            olen = 4;
            break;
        }
        case FW_DEVICE_PAGE_ERASE: {
            /* SiLabs: 512-byte pages, address = page * 512 */
            req[2] = (uint8_t)(prm[0] << 1);
            req[3] = 0;
            if (!bl_page_erase((uint16_t)(req[2] << 8))) ack = ACK_D_GENERAL_ERROR;
            break;
        }
        case FW_DEVICE_READ: {
            size_t n = prm[0] ? prm[0] : 256;
            if (bl_read_flash(addr, out, n)) {
                olen = n;
            } else {
                ack = ACK_D_GENERAL_ERROR;
            }
            break;
        }
        case FW_DEVICE_WRITE:
            if (!bl_write_flash(addr, prm, plen)) ack = ACK_D_GENERAL_ERROR;
            break;
        case FW_IF_SET_MODE:
            if (prm[0] != FW_MODE_SIL_BLB) ack = ACK_I_INVALID_PARAM;
            break;
        default: /* erase-all, EEPROM, C2, verify: not used for SiLabs */
            ack = ACK_I_INVALID_CMD;
            break;
        }
    }

    rep[0] = FW_REPLY;
    rep[1] = cmd;
    rep[2] = req[2];
    rep[3] = req[3];
    rep[4] = (uint8_t)olen; /* 256 is sent as 0 */
    rep[5 + olen] = ack;
    uint16_t c = xmodem_crc(0, rep, 5 + olen + 1);
    rep[5 + olen + 1] = (uint8_t)(c >> 8);
    rep[5 + olen + 2] = (uint8_t)c;
    s_io->write(s_io->ctx, rep, 5 + olen + 3);
    return keep_going;
}

/* ------------------------------------------------------------------------- */
/* MSP (enough of Betaflight for esc-configurator)                            */
/* ------------------------------------------------------------------------- */
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static void msp_reply(uint8_t cmd, const uint8_t *payload, uint8_t len, bool error)
{
    uint8_t buf[6 + 255];
    buf[0] = '$';
    buf[1] = 'M';
    buf[2] = error ? '!' : '>';
    buf[3] = len;
    buf[4] = cmd;
    uint8_t ck = len ^ cmd;
    for (int i = 0; i < len; i++) {
        buf[5 + i] = payload[i];
        ck ^= payload[i];
    }
    buf[5 + len] = ck;
    s_io->write(s_io->ctx, buf, 6u + len);
}

static void msp_handle(uint8_t cmd)
{
    uint8_t r[32] = { 0 };
    uint8_t n = 0;
    switch (cmd) {
    case MSP_API_VERSION:
        r[0] = 0; r[1] = 1; r[2] = 46; /* MSP protocol 0, API 1.46 */
        n = 3;
        break;
    case MSP_FC_VARIANT:
        memcpy(r, "BTFL", 4);
        n = 4;
        break;
    case MSP_FC_VERSION:
        r[0] = 4; r[1] = 5; r[2] = 0;
        n = 3;
        break;
    case MSP_BOARD_INFO:
        memcpy(r, "ESC6", 4); /* board id, then hardware revision 0 */
        n = 6;
        break;
    case MSP_BUILD_INFO:
        memcpy(r, __DATE__, 11);
        memcpy(r + 11, __TIME__, 8);
        memcpy(r + 19, "0000000", 7); /* git revision */
        n = 26;
        break;
    case MSP_UID: {
        uint8_t mac[6];
        esp_efuse_mac_get_default(mac);
        memcpy(r, mac, 6);
        n = 12;
        break;
    }
    case MSP_MOTOR:
        put16(r, 1000); /* one motor present, the other seven absent */
        n = 16;
        break;
    case MSP_FEATURE_CONFIG:
        n = 4; /* no features (no 3D) */
        break;
    case MSP_STATUS:
        r[15] = 0;           /* flight-mode byte count       */
        r[16] = 25;          /* arming-disable flag count    */
        r[17] = 1 << 2;      /* RX_FAILSAFE: "no radio"      */
        n = 22;
        break;
    case MSP_BATTERY_STATE:
        n = 11; /* no battery sensing */
        break;
    case MSP_MOTOR_3D_CONFIG:
        n = 6;
        break;
    case MSP_SET_MOTOR:
        n = 0; /* motor test from the app is ignored */
        break;
    case MSP_SET_PASSTHROUGH:
        r[0] = 1; /* one ESC */
        msp_reply(cmd, r, 1, false);
        if (!s_fourway) fourway_enter();
        return;
    default:
        msp_reply(cmd, NULL, 0, true);
        return;
    }
    msp_reply(cmd, r, n, false);
}

/* Parse one MSP v1 frame (the '$' is already read). */
static void msp_frame(void)
{
    uint8_t h[4]; /* 'M', '<', size, cmd */
    if (!host_read(h, 2, 100) || h[0] != 'M' || h[1] != '<') return;
    if (!host_read(h + 2, 2, 100)) return;
    uint8_t size = h[2], cmd = h[3];
    uint8_t payload[256];
    if (!host_read(payload, (size_t)size + 1, 100)) return;
    uint8_t ck = size ^ cmd;
    for (int i = 0; i < size; i++) ck ^= payload[i];
    if (ck != payload[size]) return;
    msp_handle(cmd);
}

/* Console self-test: talk to the ESC bootloader without esc-configurator. */
void esc_bootloader_check(void)
{
    printf("ESC bootloader check on GPIO%d: DShot paused.\n"
           "If the ESC does not answer within ~6 s, unplug and replug its battery.\n", PIN_ESC);
    fflush(stdout);
    esp_log_level_set("*", ESP_LOG_ERROR); /* hide the expected GPIO reuse warnings */
    fourway_enter();
    vTaskDelay(pdMS_TO_TICKS(500)); /* line high: give the ESC time to enter its bootloader */
    bool ok = false;
    for (int i = 0; i < 15 && !ok; i++) {
        ok = bl_connect();
        if (!ok) vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!ok) {
        printf("  no answer to BootInit: check the signal and ground wires, then replug\n"
               "  the ESC battery while this runs\n");
    } else {
        uint16_t sig = (uint16_t)(s_info[0] | s_info[1] << 8);
        printf("  bootloader answered: signature 0x%04X (%s), version '%c'\n", sig,
               sig > 0xE800 && sig < 0xF900 ? "SiLabs EFM8" : "not SiLabs: unsupported", s_info[2]);
        uint8_t buf[16];
        if (bl_read_flash(0x1A00, buf, sizeof(buf))) {
            printf("  read 0x1A00:");
            for (int i = 0; i < (int)sizeof(buf); i++) printf(" %02X", buf[i]);
            printf("  -> flash reads OK\n");
        } else if (s_last_read_got < 0) {
            printf("  read 0x1A00 FAILED: set-address or read command not acknowledged\n");
        } else {
            printf("  read 0x1A00 FAILED: got %d of %d bytes, CRC %s, ack 0x%02X\n",
                   s_last_read_got, (int)sizeof(buf) + 3, s_last_read_crc_ok ? "ok" : "bad",
                   s_last_read_ack);
        }
        printf("  keep-alive: %s\n", bl_keep_alive() ? "ok" : "FAILED");
        bl_restart();
    }
    fourway_leave();
    esp_log_level_set("*", CONFIG_LOG_DEFAULT_LEVEL);
    printf("  DShot resumed (throttle 0)\n");
}

void esc_passthrough_session(const pt_io_t *io, uint8_t first)
{
    s_io = io;
    uint8_t c = first;
    bool have = true;
    int64_t last = esp_timer_get_time();
    for (;;) {
        if (!have) {
            if (io->read(io->ctx, &c, 1, 100) != 1) {
                int64_t quiet = esp_timer_get_time() - last;
                if (!s_fourway && quiet > MSP_IDLE_END_US) return;
                if (s_fourway && quiet > FOURWAY_IDLE_US) { /* host vanished */
                    fourway_leave();
                    return;
                }
                continue;
            }
        }
        have = false;
        last = esp_timer_get_time();
        if (c == '$') {
            msp_frame();
        } else if (c == FW_REQ && s_fourway) {
            if (!fourway_frame()) {
                fourway_leave();
                return;
            }
        }
    }
}

#endif /* PIN_ESC >= 0 */
