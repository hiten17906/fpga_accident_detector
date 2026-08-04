`timescale 1ns / 1ps
//=====================================================================
// uart_tx
//---------------------------------------------------------------------
// 8N1 UART transmitter.
//
//   50 MHz / 115200 baud = 434.03 -> 434 clocks per bit.
//   Actual rate 50e6/434 = 115207 baud, an error of 0.006 %, far
//   inside the ~2 % budget an 8N1 receiver tolerates.
//
// Shift register layout, transmitted LSB-first:
//   tx_data[0]   = start bit (0)
//   tx_data[8:1] = data bits, LSB first
//   tx_data[9]   = stop bit (1)
//
// Fixes vs. the original uart_tx.v:
//   - BAUD was 9600, not the intended 115200.
//   - clk_count was never cleared when a transmission began, so a
//     stale count from the previous byte truncated the first bit.
//   - the start bit was not driven until one full bit period after
//     `send`, so the line sat high and the frame was malformed.
//   - `busy` was assigned in a branch that could re-trigger on the
//     same cycle it cleared; the load is now gated on !busy only.
//   - clk_count was reg [15:0] for a value that needs 9 bits.
//   - async `posedge reset` replaced with a synchronous reset.
//=====================================================================
module uart_tx #(
    parameter integer CLK_HZ = 50_000_000,
    parameter integer BAUD   = 115200
)(
    input  wire       clk,
    input  wire       reset,        // synchronous, active high
    input  wire       send,
    input  wire [7:0] data_in,
    output reg        tx,
    output reg        busy
);

    localparam integer CLKS_PER_BIT = CLK_HZ / BAUD;        // 434
    localparam integer CNT_W        = $clog2(CLKS_PER_BIT); // 9

    reg [CNT_W-1:0] clk_count;
    reg [3:0]       bit_index;   // 0 = start, 1..8 = data, 9 = stop
    reg [9:0]       tx_data;

    always @(posedge clk) begin
        if (reset) begin
            tx        <= 1'b1;     // idle mark
            busy      <= 1'b0;
            clk_count <= {CNT_W{1'b0}};
            bit_index <= 4'd0;
            tx_data   <= 10'h3FF;
        end
        else if (!busy) begin
            tx <= 1'b1;
            if (send) begin
                tx_data   <= {1'b1, data_in, 1'b0};
                tx        <= 1'b0;               // start bit, driven now
                busy      <= 1'b1;
                bit_index <= 4'd0;
                clk_count <= {CNT_W{1'b0}};
            end
        end
        else begin
            if (clk_count == CLKS_PER_BIT[CNT_W-1:0] - 1'b1) begin
                clk_count <= {CNT_W{1'b0}};
                if (bit_index == 4'd9) begin
                    tx   <= 1'b1;                // return to idle
                    busy <= 1'b0;
                end
                else begin
                    tx        <= tx_data[bit_index + 4'd1];
                    bit_index <= bit_index + 4'd1;
                end
            end
            else begin
                clk_count <= clk_count + 1'b1;
            end
        end
    end

endmodule
