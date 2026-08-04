# FPGA-Based Vehicular Accident Detection System

A Verilog RTL implementation of an automotive impact-detection and alerting
system, targeting the **Terasic DE10-Standard** (Intel Cyclone V SoC,
`5CSXFC6D6F31C6`).

The design continuously samples a 3-axis accelerometer over SPI, applies a
threshold-plus-persistence filter to distinguish a genuine collision from
road noise, and emits a serial alert frame to a companion microcontroller.

**Verification status:** fully verified in simulation — 8 directed test
vectors, 19 assertions, all passing. Measured impact-to-alert latency
**27.5 ms**. See [Results](#results). Hardware bring-up is not yet done;
see [Current Limitations](#current-limitations) for exactly what that means.

---

## Contents

- [System Architecture](#system-architecture)
- [FSM Design](#fsm-design)
- [Repository Layout](#repository-layout)
- [Running the Simulation](#running-the-simulation)
- [Key Design Decisions and Trade-offs](#key-design-decisions-and-trade-offs)
- [Results](#results)
- [Resource Utilization](#resource-utilization)
- [Current Limitations](#current-limitations)

---

## System Architecture

```
   ADXL345                    FPGA -- Cyclone V 5CSXFC6D6F31C6                      Pico W
  (external,                                                                      (receiver)
   GPIO header)
                 SPI mode 3
  +-----------+   1 MHz      +---------------------------------------------+
  |           |<-- SCLK -----|                                             |
  |  3-axis   |<-- MOSI -----|  adxl345_spi_master                         |
  |  accel-   |--- MISO ---->|  - config: DATA_FORMAT/BW_RATE/POWER_CTL    |
  |  erometer |<-- CS_n -----|  - burst read 0x32..0x37 @ 100 Hz           |
  |           |              |  - outputs signed x/y/z + data_valid        |
  +-----------+              +----------------------+----------------------+
                                                    |  ax, ay, az (16-bit signed)
                                                    v
                             +---------------------------------------------+
                             |  g_force_compare                            |
                             |  |a| > 1026 LSB on any axis  (= 4 g)        |
                             +----------------------+----------------------+
                                                    |  impact
                                                    v
                             +---------------------------------------------+
                             |  crash_fsm                                  |
                             |  IDLE -> MONITOR -> IMPACT -> CONFIRM       |
                             |  20 ms persistence filter                   |
                             +------+--------------------------+-----------+
                                    |  alert_pulse             |  crash_confirmed
                                    v                          v
                     +-------------------------------+     +--------------+
                     |  uart_accel_sender            |     |  LEDR[0]     |
                     |  - latches x/y/z snapshot     |     |  LEDR[1] rdy |
                     |  - ascii_converter x3         |     |  LEDR[3:2]   |
                     |  - builds 31-byte frame       |     |    fsm_state |
                     |  +-------------------------+  |     +--------------+
                     |  |  uart_tx  8N1 115200    |--|-------- TX ------------>
                     |  +-------------------------+  |
                     +-------------------------------+
```

### Clock and rate summary

| Domain | Rate | Derivation from 50 MHz `CLOCK_50` |
|---|---|---|
| System clock | 50 MHz | `CLOCK_50` direct, single clock domain |
| SPI `SCLK` | 1 MHz | ÷50 (25 clocks per half period) |
| Sample rate | 100 Hz | ÷500,000 |
| UART | 115200 8N1 | 434 clocks/bit → 115207 baud, 0.006% error |
| Persistence window | 20 ms | 1,000,000 clocks |

The whole design runs in **one clock domain**. The only asynchronous input is
the reset pushbutton, which passes through a two-flop synchronizer in the top
level.

### Sensor scaling

The SPI master writes `DATA_FORMAT = 0x0B` (FULL_RES, ±16 g), which fixes the
ADXL345 scale factor at **3.9 mg/LSB**:

```
1 g  =  256 LSB
4 g  =  4000 mg / 3.9 mg-per-LSB  =  1026 LSB   <- THRESHOLD_LSB
```

The threshold is expressed in LSBs and traceable back to a register the design
actually writes, rather than being a magic constant.

---

## FSM Design

`crash_fsm` is a 4-state Moore machine implementing the persistence filter.

```
                    reset
                      |
                      v
                 +---------+
                 |  IDLE   |   crash_confirmed = 0
                 |  2'b00  |   waits for the ADXL345 config
                 +---------+   sequence to finish
                      |
                      | sensor_ready
                      v
                 +---------+
            +--->| MONITOR |   crash_confirmed = 0
            |    |  2'b01  |   armed, counter held at 0
            |    +---------+
            |         |
            |         | impact          (|a| > 4 g on any axis)
            |         v
            |    +---------+
            |    | IMPACT  |   counter++ while impact holds
            |    |  2'b10  |
            |    +---------+
            |      |     |
   !impact  |      |     | counter == 1,000,000   (20 ms sustained)
  (transient|      |     v
   rejected)|      | +---------+
            +------+ | CONFIRM |   crash_confirmed = 1
            |        |  2'b11  |   alert_pulse fires the UART frame
            |        +---------+
            |             |
            +-------------+
                 !impact  (re-arms for the next event)
```

**Why the persistence filter matters.** A pothole, a slammed door, or the board
being knocked off a desk all produce accelerations well past 4 g — but they ring
for a few milliseconds. A real collision loads the chassis for tens of
milliseconds. Requiring the threshold to hold *continuously* for 20 ms is what
separates the two, and it is the single most important piece of logic in the
design. Vectors 5 and 6 exist specifically to prove it rejects transients.

**Why `CONFIRM` returns to `MONITOR`.** An earlier revision latched in `CONFIRM`
until reset, which meant the system could only ever report one accident per
power cycle. It now re-arms once the impact clears, so a secondary collision is
still detected (vector 8).

---

## Repository Layout

```
.
├── src/                            synthesizable RTL
│   ├── accident_detector_top.v     top level, reset sync, instantiation
│   ├── adxl345_spi_master.v        SPI mode-3 master + config sequencer
│   ├── gforce_calc.v               per-axis absolute threshold comparator
│   ├── crash_fsm.v                 4-state persistence FSM
│   ├── uart_accel_sender.v         alert frame builder
│   ├── uart_tx.v                   8N1 UART transmitter
│   └── ascii_convertor.v           signed value -> sign + 4 ASCII digits
├── tb/                             simulation only, not synthesizable
│   ├── accident_detector_tb.v      8 directed vectors, self-checking
│   └── adxl345_model.v             behavioural ADXL345 SPI slave
├── constraints/
│   ├── accident_detector.qpf       Quartus project
│   ├── accident_detector.qsf       device, sources, pin TODOs
│   └── accident_detector.sdc       TimeQuest constraints
├── firmware/pico/                  Raspberry Pi Pico W alert receiver
│   ├── alert_receiver.c            interrupt-driven UART RX -> UDP alert
│   ├── CMakeLists.txt              Pico SDK build
│   ├── wifi_config.h.example       template; real copy is gitignored
│   └── README.md                   wiring, build, latency rationale
├── sim/                            simulation output (gitignored)
└── Makefile
```

---

## Alert Receiver

The far end of the UART link is a **Raspberry Pi Pico W**, replacing the ESP32
used in an earlier revision. Full detail in
[`firmware/pico/README.md`](firmware/pico/README.md).

The requirement is to get accident data off the vehicle as quickly as
possible, so the receiver is built around latency rather than around any
particular notification mechanism:

- **UART RX is interrupt-driven with the FIFO disabled**, so each byte raises
  an interrupt immediately instead of waiting for a fill threshold.
- **The alert fires on the 5-byte `ALERT` tag, not on the completed frame.**
  The tag lands ~435 µs into a 2.7 ms frame, so the hard alert on GP15
  asserts about **2.3 ms earlier** than a wait-for-CRLF design. The axis
  values matter for the payload, not for the decision.
- **Wi-Fi association and the UDP PCB are set up at boot**, keeping seconds of
  association cost permanently out of the accident path.
- **The alert is a UDP datagram**, repeated three times 20 ms apart. TCP would
  require a three-way handshake before any payload moved and TLS two more
  round trips; UDP puts the data on the air in one packet, and repetition
  covers the lack of delivery guarantee.
- **The hard alert drives a plain GPIO, not the on-board LED**, because on a
  Pico W the on-board LED hangs off the CYW43 Wi-Fi chip over SPI and is far
  slower than a direct pad.

Total budget: 20–30 ms of detection in the FPGA, plus ~0.4 ms to tag
recognition and ~2.9 ms to the datagram leaving the Pico.

---

## Running the Simulation

Requires [Icarus Verilog](http://iverilog.icarus.com/) (`brew install
icarus-verilog` / `apt install iverilog`). GTKWave is optional, for waveforms.

```bash
make sim
```

Other targets:

```bash
make lint    # elaboration + full warning check, no simulation
make wave    # run with waveform dumping, then open in GTKWave
make clean   # remove simulation products
```

The regression runs ~292 ms of simulated time and takes about 80 s of wall
clock on a laptop. That runtime is dominated by the 20 ms persistence window
and the 100 Hz sample rate — both are kept at their real values so the bench
verifies the shipping configuration rather than a scaled-down one.

Waveform dumping is **opt-in** (`make wave`, or `vvp sim/accident_sim +dump`).
A full VCD of this run is roughly 900 MB, so `make sim` does not produce one;
the regression is self-checking and reports pass/fail on stdout.

The design is Verilog-2001 and simulator-agnostic. To run under
ModelSim/QuestaSim instead:

```bash
vlib work
vlog src/*.v tb/*.v
vsim -c accident_detector_tb -do "run -all; quit"
```

---

## Key Design Decisions and Trade-offs

**Per-axis absolute value instead of Euclidean magnitude.**
A true `sqrt(x² + y² + z²)` needs three multipliers and a square-root core.
Testing `|a| > T` on each axis independently costs three comparators and
detects any single-axis impact, which is the dominant collision signature.
*Trade-off:* a perfectly diagonal impact is under-reported by up to √3, so a
3.9 g diagonal hit reads below threshold. Accepted deliberately — collisions
are rarely equal across all three axes, and the persistence filter matters far
more for false-positive rejection than the last few percent of magnitude
accuracy.

**Persistence in clock cycles, not samples.**
The window is derived as `(CLK_HZ / 1000) * PERSIST_MS`, so changing either the
clock or the window cannot silently desynchronize them. An earlier revision
hard-coded a raw cycle count that had drifted three orders of magnitude away
from the intended 20 ms.

**Threshold parameterized in LSBs, tied to a register the design writes.**
`THRESHOLD_LSB = 1026` is meaningless without knowing the ADXL345 range, so the
master explicitly configures `DATA_FORMAT = 0x0B` rather than assuming a
power-on default. The comment chain from `4 g` → `3.9 mg/LSB` → `1026` is
reproducible by anyone reading the code.

**ASCII alert frame instead of raw binary.**
`ALERT X=+1500 Y=+0000 Z=+0256\r\n` costs 31 bytes and 2.7 ms of line time
versus 6 bytes for a raw register dump. In exchange, the link is debuggable
with any serial terminal, the receiver needs no endianness agreement, and the
CRLF gives a framing marker that resynchronizes after a dropped byte. At a
20 ms detection budget, 2.7 ms of serialization is affordable.

**Single clock domain.**
SPI `SCLK` is a *generated enable pattern* driven from `CLOCK_50`, not a
separate clock feeding logic. An earlier revision ran the SPI FSM off
`always @(posedge sclk)` where `sclk` was a register output — a derived clock
that Quartus would flag and that STA cannot properly constrain. Everything now
runs on `CLOCK_50` with the SPI phases produced by a counter.

**Synchronous reset plus an input synchronizer.**
The pushbutton is asynchronous to `CLOCK_50`. It is captured by a two-flop
synchronizer in the top level; all internal resets are synchronous. This avoids
recovery/removal timing violations on the async-reset paths.

**Values latched at alert time.**
`uart_accel_sender` snapshots x/y/z on `alert_pulse`. Without this, the 2.7 ms
frame would be built from samples taken up to 27 sample periods apart, so the
reported reading would not correspond to the impact that triggered it.

---

## Results

`make sim` — **19 assertions, 8 vectors, 0 failures.**

| # | Vector | Intent | Result |
|---|---|---|---|
| 1 | Reset + configuration | FSM holds in `IDLE`; master writes `DATA_FORMAT=0x0B`, `BW_RATE=0x0A`, `POWER_CTL=0x08`; advances to `MONITOR` | PASS |
| 2 | Quiescent 1 g on Z | No alert at rest; SPI master correctly recovers 256 LSB over the bus | PASS |
| 3 | Sub-threshold 900 LSB (3.5 g), 40 ms | Below the 1026 LSB threshold — must not alert | PASS |
| 4 | Sustained 1500 LSB (5.9 g) | Alert fires; frame contents and latency verified | PASS |
| 5 | 5 ms spike at 2000 LSB | Pothole transient — rejected by persistence filter | PASS |
| 6 | 18 ms above threshold | Just under the 20 ms window — rejected (boundary case) | PASS |
| 7 | Sustained −2000 LSB on Y | Negative-going impact detected via the signed absolute-value path | PASS |
| 8 | Second crash after the first clears | FSM re-arms out of `CONFIRM` and detects again | PASS |

### Measured latency

| Interval | Measured |
|---|---|
| Impact → `crash_confirmed` asserted | **27.509 ms** |
| Impact → 31-byte UART frame complete | **30.196 ms** |
| ADXL345 configuration (6 bytes @ 1 MHz) | 48.71 µs |

The 27.5 ms decomposes as up to 10 ms of sample-rate quantization (100 Hz)
plus the 20 ms persistence window, bounding detection latency to **20–30 ms**.
The additional 2.7 ms is the serialization time of the 31-byte frame at
115200 baud.

### Verified frame output

```
Vector 4:  ALERT X=+1500 Y=+0000 Z=+0256\r\n
Vector 7:  ALERT X=+0000 Y=-2000 Z=+0256\r\n
```

The testbench decodes the UART line bit-by-bit at 115200 8N1 rather than
peeking at internal signals, so the frame is verified as it would appear on the
wire at the receiver.

---

## Resource Utilization

Measured with **Yosys 0.67**, `synth_intel_alm -family cyclonev`, mapping to
Cyclone V ALM primitives. **These are open-source synthesis results, not
Quartus Fitter results.** Quartus generally packs Cyclone V more aggressively,
so treat these as an upper bound.

### Post-synthesis cell counts (whole design, flattened)

| Cell | Count |
|---|---|
| `MISTRAL_FF` (registers) | **285** |
| `MISTRAL_ALUT_ARITH` (carry-chain LUTs) | 176 |
| `MISTRAL_ALUT6` | 73 |
| `MISTRAL_ALUT5` | 156 |
| `MISTRAL_ALUT4` | 105 |
| `MISTRAL_ALUT3` | 90 |
| `MISTRAL_ALUT2` | 124 |
| `MISTRAL_NOT` | 14 |
| **Total combinational LUTs** | **724** |
| I/O buffers (`IB`/`OB`) + clock buffer | 3 + 8 + 1 |

The 285 registers cross-check against an independent hand count of every
clocked `reg` in the RTL, which gives 281 — the four extra come from control
logic synthesis infers. Two independent methods agreeing to within 1.4% is a
reasonable confidence check on the register figure specifically.

**Derived ALM estimate: roughly 350–450 ALMs.** A Cyclone V ALM holds one
fracturable 8-input LUT (one 6-input function, or two smaller functions
subject to input-sharing rules), two adders, and four registers. The 73
6-LUTs each occupy a full ALM; the 475 smaller LUTs pack roughly two per ALM;
the 176 arithmetic LUTs pack two per ALM; and the 285 registers are largely
absorbed into ALMs already used for logic. This is arithmetic on the cell
counts above, not a Fitter result — quote it as an estimate or not at all.

For scale, the `5CSXFC6D6F31C6` provides 41,910 ALMs, so this design occupies
on the order of **1%** of the device.

### Where the area goes

Per-module standalone synthesis, and combinational depth measured with `ltp`
on the blocks that contain no registers:

| Module | Registers | LUTs | Logic depth |
|---|---|---|---|
| `adxl345_spi_master` | 170 | 255 | — (sequential) |
| `uart_accel_sender` (incl. 3× `ascii_converter`, `uart_tx`) | 91 | 1140 | — (sequential) |
| `crash_fsm` | 24 | 128 | — (sequential) |
| `uart_tx` | 24 | 91 | — (sequential) |
| `ascii_converter` (×3 instances) | 0 | 273 | **27 levels** |
| `g_force_compare` | 0 | 273 | 19 levels |

Standalone figures are larger than the in-context flattened total because
cross-boundary optimization is unavailable when a module is synthesized alone.

**The ASCII converter dominates both area and depth.** Its `/1000`, `/100`,
`/10` and `%10` chains are constant divides, which synthesis expands into
wide shift-and-add networks — 27 levels of logic and three instantiations of
it. That makes it the design's longest register-to-register path.

This is a good target for a future revision: replacing it with a double-dabble
(shift-and-add-3) binary-to-BCD converter, or sharing one converter across the
three axes and sequencing it, would cut both the area and the depth
substantially. It is worth noting that this path is **not** latency-critical —
the converter only runs while the alert frame is being serialized, long after
the detection decision has been made.

### F_max

**Not reported.** F_max requires the Cyclone V cell and routing delay models,
which exist only inside Quartus TimeQuest. No open-source flow can produce a
credible number for this device, so none is quoted here.

What can be said from the measurements above: the deepest register-to-register
path is 27 levels of logic, in the ASCII conversion block, and it sits off the
detection critical path. The design targets 50 MHz (a 20 ns period), which the
[SDC](constraints/accident_detector.sdc) constrains.

To obtain sign-off numbers, fill in the pin assignments marked `TODO` in
[`constraints/accident_detector.qsf`](constraints/accident_detector.qsf), then:

```bash
quartus_sh --flow compile constraints/accident_detector
```

The numbers then appear in:

- `output_files/accident_detector.fit.rpt` — ALMs, registers, pins
- `output_files/accident_detector.sta.rpt` — F_max, setup/hold slack

To reproduce the Yosys figures above:

```bash
yosys -p "read_verilog src/*.v; synth_intel_alm -family cyclonev -top accident_detector_top; stat"
```

---

## Current Limitations

Stated explicitly rather than glossed over:

- **Simulation-verified, not hardware-verified.** The design has not been
  programmed onto a DE10-Standard. The behavioural ADXL345 model implements the
  parts of the protocol the master exercises; it is not a substitute for the
  real part's timing, noise, or startup behaviour. The Pico W firmware likewise
  compiles but has not been run against a physical board.
- **Utilization figures come from Yosys, not Quartus,** and no F_max is
  reported. See [Resource Utilization](#resource-utilization) for exactly what
  was measured and what was not.
- **Pin assignments are not filled in.** They were deliberately left as `TODO`
  rather than guessed, because a wrong pin can drive an I/O bank at the wrong
  voltage. Copy them from the DE10-Standard User Manual before programming.
- **The on-board ADXL345 is not what this targets.** The DE10-Standard's
  on-board accelerometer is wired to the HPS I²C bus, not to FPGA GPIO. This
  design assumes an **external ADXL345 on the GPIO header over SPI**. Using the
  on-board part would require an I²C interface through the HPS instead.
- **No CRC or acknowledgement on the UART link.** The alert is fire-and-forget.
  A production system would want a checksum and a retry.
- **Diagonal-impact sensitivity** is reduced by up to √3, as described above.
