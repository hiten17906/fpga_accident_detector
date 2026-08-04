# Raspberry Pi Pico W — Accident Alert Receiver

Firmware for the microcontroller on the far end of the FPGA's UART link.
Replaces the ESP32 used in the earlier revision.

Its job is narrow: **get the accident data off the vehicle as fast as
possible** once the FPGA confirms an impact. Everything here is organized
around minimizing the time between the first UART byte arriving and the alert
leaving the board.

## Wiring

| FPGA (DE10-Standard) | Pico W | Note |
|---|---|---|
| `uart_tx_pin` (GPIO header) | **GP1** — UART0 RX | 115200 8N1, one-way |
| GND | GND | **required** — common ground reference |
| — | **GP15** | Hard alert output, asserts within microseconds |
| — | USB | Diagnostics over USB CDC |

The FPGA drives 3.3 V LVTTL and the Pico's GPIOs are 3.3 V tolerant, so no
level shifting is needed. The link is one-way: the Pico never transmits back.

## Build

Requires the [Pico SDK](https://github.com/raspberrypi/pico-sdk).

```bash
export PICO_SDK_PATH=/path/to/pico-sdk
cp wifi_config.h.example wifi_config.h    # then edit it
mkdir build && cd build
cmake .. && make
```

Hold BOOTSEL while plugging the Pico in, then copy `build/alert_receiver.uf2`
onto the mass-storage device that appears.

`wifi_config.h` holds your real credentials and is gitignored. Only the
`.example` template is tracked — do not put real values in it.

## How latency is minimized

The FPGA's own detection latency is 20–30 ms (sample quantization plus the
20 ms persistence window). The receiver is designed so it adds as little as
possible on top of that.

**1. Interrupt-driven UART, FIFO disabled.**
A polling loop adds up to one loop period of jitter per byte. The RX FIFO is
deliberately turned off so the interrupt fires on each byte rather than after
a fill threshold — throughput is trivial at 115200 baud, and latency is what
matters here.

**2. The alert fires on the tag, not on the complete frame.**
The frame is `ALERT X=+1500 Y=+0000 Z=+0256\r\n` — 31 bytes, 2.7 ms on the
wire. The `ALERT` tag is recognized after 5 bytes, roughly 435 µs in, and
GP15 asserts right there inside the ISR. Waiting for the terminating CRLF
would have cost about **2.3 ms more**. The axis values are only needed for the
payload, not for the decision that something happened.

**3. Wi-Fi association happens at boot.**
Associating takes seconds. Doing it lazily on the first alert would put that
entire cost in the accident path. The Pico associates during startup and the
UDP PCB is allocated then too, so nothing but the send remains at alert time.

**4. UDP rather than TCP or TLS.**
TCP costs a three-way handshake before any payload moves; TLS adds two more
round trips on top. UDP puts the payload on the air in a single packet. The
trade-off is no delivery guarantee, so the datagram is sent `ALERT_REPEATS`
times, 20 ms apart, to survive a dropped packet. Fire-and-forget with
repetition beats a reliable protocol that hasn't finished its handshake yet.

**5. The hard alert uses a plain GPIO, not the on-board LED.**
On a Pico W the on-board LED is wired to the CYW43 Wi-Fi chip and driven over
SPI, which is orders of magnitude slower than a direct pad. The on-board LED
is used only for non-critical status indication after the fact.

## Output

Over USB CDC:

```
[pico] accident alert receiver up, listening at 115200 8N1
[pico] associating with "..." ...
[pico] Wi-Fi up
[pico] alerts will be sent to 192.168.1.255:9000
[pico] ready
[pico] ACCIDENT x=1500 y=0 z=256 peak_lsb=1500 peak_mg=5850
[pico]   tag recognised  : 437 us after first byte
[pico]   datagram(s) out : 2914 us after first byte
```

The two timing lines are instrumentation, so the receiver's contribution to
end-to-end latency can be measured on real hardware rather than assumed.

Values are ADXL345 LSBs at 3.9 mg/LSB (FULL_RES, ±16 g), where 1 g = 256 LSB.

## Receiving the alert

Any UDP listener works. To watch on a laptop on the same network:

```bash
nc -u -l 9000
```

## Status

**Not yet tested on hardware.** This firmware compiles against the Pico SDK
but has not been run on a physical Pico W against a physical DE10-Standard,
because the FPGA side has not been brought up either. The timing figures in
the sample output above are illustrative of the format, not measured results.

If Wi-Fi association fails, the firmware logs a warning and continues — the
GP15 hard alert still works, since it does not depend on the network.
