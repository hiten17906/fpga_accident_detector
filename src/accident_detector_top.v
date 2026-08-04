`timescale 1ns / 1ps
//=====================================================================
// accident_detector_top
//---------------------------------------------------------------------
// Top level for the FPGA-based vehicular accident detection system.
// Target: Terasic DE10-Standard, Cyclone V SoC 5CSXFC6D6F31C6, 50 MHz.
//
// Datapath:
//
//   ADXL345 --SPI 1MHz--> adxl345_spi_master --100Hz--> g_force_compare
//        --> crash_fsm (20 ms persistence) --> uart_accel_sender
//        --115200 8N1--> Raspberry Pi Pico W
//
// Fixes vs. the original black_box.v:
//   - `ip` was declared `input` but was simultaneously driven by
//     g_force_compare's output through a port connection, while the
//     testbench also drove it as a reg. Multiple drivers on an input
//     port. The signal is gone; stimulus now enters through a
//     behavioural ADXL345 model on the real MISO pin.
//   - the `uart_tx` output was driven by TWO instances at once
//     (uart and uart_values). There is now exactly one UART driver.
//   - the `uart` instance left `reset` and `data_in` unconnected, so
//     it transmitted X. That redundant instance is removed;
//     uart_accel_sender owns the single uart_tx.
//   - output `UART_TX` was declared and never driven anywhere.
//   - there were two parallel unrelated datapaths: internal fake
//     accel_x/y/z registers fed crash_detector, while the SPI outputs
//     fed g_force_compare, and the two never met. There is now one
//     datapath from the real sensor.
//   - the synthesis-time fake accelerometer stimulus has been removed
//     from RTL entirely and lives in tb/adxl345_model.v where it
//     belongs.
//   - crash_detector.v and sensor_interface.v are deleted: the former
//     duplicated g_force_compare with a different threshold and a
//     16-bit sum that overflowed, the latter was an unused passthrough.
//   - added a two-flop reset synchroniser; KEY is asynchronous to
//     CLOCK_50 and was previously used directly as an async reset.
//=====================================================================
module accident_detector_top #(
    parameter integer CLK_HZ        = 50_000_000,
    parameter integer SPI_HZ        = 1_000_000,
    parameter integer SAMPLE_HZ     = 100,
    parameter integer BAUD          = 115200,
    parameter integer THRESHOLD_LSB = 1026,   // 4 g at 3.9 mg/LSB
    parameter integer PERSIST_MS    = 20
)(
    input  wire       clk,           // CLOCK_50
    input  wire       rst_n,         // KEY[0], active low, asynchronous

    // --- ADXL345 SPI bus (GPIO header) ---
    input  wire       adxl_miso,
    output wire       adxl_mosi,
    output wire       adxl_sclk,
    output wire       adxl_cs_n,

    // --- alert link to Raspberry Pi Pico W ---
    output wire       uart_tx_pin,

    // --- board indicators ---
    output wire       crash_led,     // LEDR[0]
    output wire       ready_led,     // LEDR[1]
    output wire [1:0] fsm_state      // LEDR[3:2]
);

    // -----------------------------------------------------------------
    // Reset synchroniser: assert asynchronously, release synchronously
    // -----------------------------------------------------------------
    reg [1:0] rst_sync;
    wire      reset = rst_sync[1];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rst_sync <= 2'b11;
        else        rst_sync <= {rst_sync[0], 1'b0};
    end

    // -----------------------------------------------------------------
    // Sensor front end
    // -----------------------------------------------------------------
    wire signed [15:0] ax, ay, az;
    wire               data_valid;
    wire               sensor_ready;

    adxl345_spi_master #(
        .CLK_HZ    (CLK_HZ),
        .SPI_HZ    (SPI_HZ),
        .SAMPLE_HZ (SAMPLE_HZ)
    ) u_spi (
        .clk          (clk),
        .reset        (reset),
        .sclk         (adxl_sclk),
        .mosi         (adxl_mosi),
        .miso         (adxl_miso),
        .cs_n         (adxl_cs_n),
        .accel_x      (ax),
        .accel_y      (ay),
        .accel_z      (az),
        .data_valid   (data_valid),
        .sensor_ready (sensor_ready)
    );

    // -----------------------------------------------------------------
    // Threshold comparator
    // -----------------------------------------------------------------
    wire impact_detected;

    g_force_compare #(
        .THRESHOLD_LSB (THRESHOLD_LSB)
    ) u_compare (
        .accel_x        (ax),
        .accel_y        (ay),
        .accel_z        (az),
        .crash_detected (impact_detected)
    );

    // -----------------------------------------------------------------
    // Persistence filter / confirmation FSM
    // -----------------------------------------------------------------
    wire crash_confirmed;
    wire alert_pulse;

    crash_fsm #(
        .CLK_HZ     (CLK_HZ),
        .PERSIST_MS (PERSIST_MS)
    ) u_fsm (
        .clk             (clk),
        .reset           (reset),
        .sensor_ready    (sensor_ready),
        .impact          (impact_detected),
        .crash_confirmed (crash_confirmed),
        .alert_pulse     (alert_pulse),
        .state           (fsm_state)
    );

    // -----------------------------------------------------------------
    // Alert transmitter (single driver of the UART pin)
    // -----------------------------------------------------------------
    uart_accel_sender #(
        .CLK_HZ (CLK_HZ),
        .BAUD   (BAUD)
    ) u_alert (
        .clk         (clk),
        .reset       (reset),
        .alert_pulse (alert_pulse),
        .accel_x     (ax),
        .accel_y     (ay),
        .accel_z     (az),
        .tx          (uart_tx_pin),
        .frame_busy  ()
    );

    // -----------------------------------------------------------------
    // Indicators
    // -----------------------------------------------------------------
    assign crash_led = crash_confirmed;
    assign ready_led = sensor_ready;

endmodule
