`timescale 1ns / 1ps
//=====================================================================
// g_force_compare
//---------------------------------------------------------------------
// Per-axis absolute-value threshold comparator.
//
// THRESHOLD_LSB is expressed in ADXL345 LSBs. The master configures
// DATA_FORMAT = 0x0B (FULL_RES, +/-16 g) which fixes the scale factor
// at 3.9 mg/LSB, so:
//
//        4 g  =  4000 mg / 3.9 mg-per-LSB  =  1026 LSB
//
// Design trade-off: a true Euclidean magnitude sqrt(x^2+y^2+z^2) needs
// a multiplier and a square-root core. A per-axis |a| > T test costs
// three comparators and detects any single-axis impact, which is the
// dominant crash signature. It under-reports purely diagonal impacts
// by at most a factor of sqrt(3); this is documented in the README.
//
// Fixes vs. the original gforce_calc.v:
//   - inputs are now signed, and the absolute value is computed at
//     17-bit width. The old 16-bit `accel[15] ? -accel : accel` mapped
//     -32768 back onto -32768, so a full-negative-scale impact read as
//     a large negative number and never tripped the comparator.
//   - THRESHOLD is 1026 (a real 4 g) rather than the previous 3000,
//     which corresponded to no documented ADXL345 range.
//=====================================================================
module g_force_compare #(
    parameter integer THRESHOLD_LSB = 1026      // 4 g at 3.9 mg/LSB
)(
    input  wire signed [15:0] accel_x,
    input  wire signed [15:0] accel_y,
    input  wire signed [15:0] accel_z,
    output wire               crash_detected
);

    // Widen to 17 bits before negating so that -32768 negates cleanly.
    wire signed [16:0] sx = {accel_x[15], accel_x};
    wire signed [16:0] sy = {accel_y[15], accel_y};
    wire signed [16:0] sz = {accel_z[15], accel_z};

    wire signed [16:0] abs_x = sx[16] ? -sx : sx;
    wire signed [16:0] abs_y = sy[16] ? -sy : sy;
    wire signed [16:0] abs_z = sz[16] ? -sz : sz;

    wire signed [16:0] thr = THRESHOLD_LSB[16:0];

    assign crash_detected = (abs_x > thr) || (abs_y > thr) || (abs_z > thr);

endmodule
