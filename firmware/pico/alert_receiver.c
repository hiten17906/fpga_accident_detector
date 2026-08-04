//=====================================================================
// alert_receiver.c -- Raspberry Pi Pico W accident-alert receiver
//
// Replaces the ESP32 that previously sat on the far end of the FPGA's
// UART link.
//
// Role: receive the alert frame the FPGA emits on a confirmed impact
// and get the accident data off the vehicle as fast as possible.
//
//   FPGA GPIO ---- UART 115200 8N1 ----> Pico W GP1 (UART0 RX)
//                                            |
//                          +-----------------+-----------------+
//                          |                                   |
//                   GP15 hard alert                     Wi-Fi UDP datagram
//                   (fires from the ISR,                (fires once the
//                    microseconds)                       frame completes)
//
// Frame format produced by src/uart_accel_sender.v (31 bytes):
//
//     ALERT X=+1500 Y=+0000 Z=+0256\r\n
//
//---------------------------------------------------------------------
// LATENCY DESIGN
//
// The requirement is minimum time from impact to the data leaving the
// vehicle, so every avoidable delay is pulled out of the critical path:
//
//  1. UART RX is interrupt-driven, not polled. A polling loop would add
//     up to one loop period of jitter per byte.
//
//  2. The alert is recognised from the 5-byte "ALERT" tag rather than
//     waiting for the frame to finish. Those 5 bytes land ~435 us into
//     a 2.7 ms frame, so the hard alert on GP15 asserts about 2.3 ms
//     earlier than a wait-for-CRLF design would manage.
//
//  3. Wi-Fi association and the UDP PCB are established at boot, so
//     neither association (~seconds) nor socket setup is ever in the
//     accident path.
//
//  4. The datagram is UDP, not TCP and not TLS. TCP would add a
//     three-way handshake before any payload moved; TLS would add two
//     more round trips. UDP puts the payload on the air in one packet.
//     The trade-off is no delivery guarantee, which is why the frame is
//     retransmitted a few times -- see ALERT_REPEATS.
//
//  5. The hard alert uses a plain GPIO, NOT the on-board LED. On a
//     Pico W the on-board LED hangs off the CYW43 Wi-Fi chip and is
//     driven over SPI, which is orders of magnitude slower than a
//     direct pad. The on-board LED is used only for non-critical
//     status.
//=====================================================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/uart.h"
#include "hardware/irq.h"

#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"

#include "wifi_config.h"   // copy wifi_config.h.example and edit

// ---------------------------------------------------------------------
// Board wiring
// ---------------------------------------------------------------------
#define UART_ID          uart0
#define UART_BAUD        115200
#define UART_RX_PIN      1        // GP1 = UART0 RX  <- FPGA uart_tx_pin
#define UART_TX_PIN      0        // GP0 = UART0 TX  (unused, link is one-way)

#define ALERT_GPIO       15       // hard alert output, asserted from the ISR
#define ALERT_TAG        "ALERT"
#define ALERT_TAG_LEN    5

#define FRAME_MAX        64
#define ALERT_REPEATS    3        // UDP is unreliable; send the alert N times
#define ALERT_REPEAT_US  20000    // 20 ms apart

// ---------------------------------------------------------------------
// Shared with the ISR
// ---------------------------------------------------------------------
static volatile char     rx_buf[FRAME_MAX];
static volatile uint8_t  rx_len;
static volatile bool     frame_ready;
static volatile bool     tag_seen;
static volatile uint64_t t_first_byte;
static volatile uint64_t t_tag_seen;

static struct udp_pcb   *alert_pcb;
static ip_addr_t         alert_dest;

// ---------------------------------------------------------------------
// UART RX interrupt
//
// Kept deliberately short: copy the byte, recognise the tag, mark the
// frame complete. All parsing and networking happens in the main loop.
// ---------------------------------------------------------------------
static void on_uart_rx(void)
{
    while (uart_is_readable(UART_ID)) {
        uint8_t c = uart_getc(UART_ID);

        if (rx_len == 0) {
            t_first_byte = time_us_64();
        }

        if (rx_len < FRAME_MAX - 1) {
            rx_buf[rx_len++] = (char)c;
        }

        // Fire the hard alert the instant the tag is recognised, well
        // before the axis values have finished arriving.
        if (!tag_seen && rx_len == ALERT_TAG_LEN &&
            memcmp((const void *)rx_buf, ALERT_TAG, ALERT_TAG_LEN) == 0) {
            gpio_put(ALERT_GPIO, 1);
            tag_seen   = true;
            t_tag_seen = time_us_64();
        }

        if (c == '\n') {
            rx_buf[rx_len] = '\0';
            frame_ready = true;
            break;                  // main loop consumes and resets rx_len
        }

        // Never-terminated frame: discard rather than wedge the buffer.
        if (rx_len >= FRAME_MAX - 1) {
            rx_len   = 0;
            tag_seen = false;
        }
    }
}

// ---------------------------------------------------------------------
// Parse "X=+1500" style fields out of the frame.
// Returns true if the axis was found.
// ---------------------------------------------------------------------
static bool parse_axis(const char *frame, char axis, int *out)
{
    char key[3] = { axis, '=', '\0' };
    const char *p = strstr(frame, key);
    if (!p) return false;
    *out = (int)strtol(p + 2, NULL, 10);   // strtol handles the +/- sign
    return true;
}

// ---------------------------------------------------------------------
// Transmit the alert as a UDP datagram.
// ---------------------------------------------------------------------
static void send_alert_udp(const char *payload, uint16_t len)
{
    if (!alert_pcb) return;

    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
    if (p) {
        memcpy(p->payload, payload, len);
        udp_sendto(alert_pcb, p, &alert_dest, ALERT_UDP_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

// ---------------------------------------------------------------------
int main(void)
{
    stdio_init_all();

    // ---- hard alert output, up before anything that can block ----
    gpio_init(ALERT_GPIO);
    gpio_set_dir(ALERT_GPIO, GPIO_OUT);
    gpio_put(ALERT_GPIO, 0);

    // ---- UART from the FPGA ----
    uart_init(UART_ID, UART_BAUD);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);   // 8N1
    uart_set_fifo_enabled(UART_ID, false);              // per-byte IRQ, lower latency

    irq_set_exclusive_handler(UART0_IRQ, on_uart_rx);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irq_enables(UART_ID, true, false);         // RX only

    printf("\n[pico] accident alert receiver up, listening at %d 8N1\n",
           UART_BAUD);

    // ---- Wi-Fi: associate now so it is never in the accident path ----
    if (cyw43_arch_init()) {
        printf("[pico] ERROR: cyw43_arch_init failed\n");
    } else {
        cyw43_arch_enable_sta_mode();
        printf("[pico] associating with \"%s\" ...\n", WIFI_SSID);

        if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                               CYW43_AUTH_WPA2_AES_PSK,
                                               30000)) {
            printf("[pico] WARNING: Wi-Fi association failed. "
                   "Hard alert on GP%d still works.\n", ALERT_GPIO);
        } else {
            printf("[pico] Wi-Fi up\n");

            cyw43_arch_lwip_begin();
            alert_pcb = udp_new();
            cyw43_arch_lwip_end();

            if (!ipaddr_aton(ALERT_DEST_IP, &alert_dest)) {
                printf("[pico] ERROR: bad ALERT_DEST_IP\n");
                alert_pcb = NULL;
            } else {
                printf("[pico] alerts will be sent to %s:%d\n",
                       ALERT_DEST_IP, ALERT_UDP_PORT);
            }
        }
    }

    printf("[pico] ready\n");

    // ---- main loop ----
    char     frame[FRAME_MAX];
    uint64_t t0, t_tag;

    while (true) {
        if (frame_ready) {
            // snapshot with the IRQ masked so the ISR cannot race us
            irq_set_enabled(UART0_IRQ, false);
            memcpy(frame, (const void *)rx_buf, FRAME_MAX);
            t0          = t_first_byte;
            t_tag       = t_tag_seen;
            rx_len      = 0;
            frame_ready = false;
            tag_seen    = false;
            irq_set_enabled(UART0_IRQ, true);

            int ax = 0, ay = 0, az = 0;
            bool ok = parse_axis(frame, 'X', &ax) &&
                      parse_axis(frame, 'Y', &ay) &&
                      parse_axis(frame, 'Z', &az);

            if (!ok) {
                printf("[pico] malformed frame, ignored\n");
                gpio_put(ALERT_GPIO, 0);
                continue;
            }

            // Values are ADXL345 LSBs at 3.9 mg/LSB (FULL_RES, +/-16 g)
            // 1 g = 256 LSB.
            int peak = abs(ax);
            if (abs(ay) > peak) peak = abs(ay);
            if (abs(az) > peak) peak = abs(az);

            char msg[128];
            int  n = snprintf(msg, sizeof(msg),
                              "ACCIDENT x=%d y=%d z=%d peak_lsb=%d "
                              "peak_mg=%d\n",
                              ax, ay, az, peak, (peak * 39) / 10);

            for (int i = 0; i < ALERT_REPEATS; i++) {
                send_alert_udp(msg, (uint16_t)n);
                if (i + 1 < ALERT_REPEATS) sleep_us(ALERT_REPEAT_US);
            }

            uint64_t t_sent = time_us_64();
            printf("[pico] %s", msg);
            printf("[pico]   tag recognised  : %llu us after first byte\n",
                   (unsigned long long)(t_tag - t0));
            printf("[pico]   datagram(s) out : %llu us after first byte\n",
                   (unsigned long long)(t_sent - t0));

            // status blink is non-critical, so the slow on-board LED is fine
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
            sleep_ms(200);
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);

            gpio_put(ALERT_GPIO, 0);
        }

        tight_loop_contents();
    }
}
