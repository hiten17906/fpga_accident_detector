`timescale 1ns / 1ps
//=====================================================================
// ascii_converter
//---------------------------------------------------------------------
// Converts a signed 16-bit accelerometer reading into a sign character
// plus four ASCII decimal digits, for the UART telemetry frame.
//
// In FULL_RES / +/-16 g mode the ADXL345 output is 13-bit signed, so
// the magnitude never exceeds 4095 and four digits are sufficient.
//
// This module existed in the original tree but was never instantiated
// anywhere; it is now wired into uart_accel_sender.
//
// Note on cost: the divides below are all by compile-time constants,
// so Quartus reduces them to shift-and-add networks rather than
// inferring real dividers. The module is purely combinational.
//=====================================================================
module ascii_converter (
    input  wire signed [15:0] value,

    output wire [7:0] sign,       // "+" or "-"
    output wire [7:0] thousands,
    output wire [7:0] hundreds,
    output wire [7:0] tens,
    output wire [7:0] ones
);

    // Widen before negating so -32768 does not fold back onto itself.
    wire signed [16:0] wide = {value[15], value};
    wire        [16:0] mag  = wide[16] ? -wide : wide;

    // Saturate at 9999 so the 4-digit field can never silently wrap.
    wire [13:0] m = (mag > 17'd9999) ? 14'd9999 : mag[13:0];

    assign sign      = wide[16] ? 8'h2D : 8'h2B;   // '-' : '+'
    assign thousands = ((m / 1000) % 10) + 8'd48;
    assign hundreds  = ((m / 100)  % 10) + 8'd48;
    assign tens      = ((m / 10)   % 10) + 8'd48;
    assign ones      = ( m         % 10) + 8'd48;

endmodule
