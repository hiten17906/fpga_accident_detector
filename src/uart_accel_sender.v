`timescale 1ns / 1ps
//=====================================================================
// uart_accel_sender
//---------------------------------------------------------------------
// Builds and transmits the alert frame when the FSM confirms a crash.
//
// Frame (31 bytes, 8N1 @ 115200):
//
//     A L E R T _ X = s d d d d _ Y = s d d d d _ Z = s d d d d CR LF
//
//   e.g.  "ALERT X=+1420 Y=-0233 Z=+1026\r\n"
//
// 31 bytes x 10 bits / 115200 baud = 2.7 ms of line time, which is the
// serial component of the end-to-end impact-to-alert latency.
//
// The axis values are latched on alert_pulse so the frame is a coherent
// snapshot rather than a mix of samples taken during transmission.
//
// Fixes vs. the original uart_accel_sender.v:
//   - the original ended its always block with an unconditional
//     `send <= 0;` placed after the case statement. Under Verilog's
//     last-assignment-wins rule for nonblocking assignments this beat
//     every `send <= 1` inside the case, so `send` was permanently low
//     and the module never transmitted a single byte. Verified by
//     simulation: 0 cycles with send asserted. `send` is now a properly
//     sequenced one-cycle strobe.
//   - the original advanced its state whenever `!busy` was true, which
//     is many consecutive cycles, so the sequencer free-ran through all
//     14 states instead of one state per byte. It now handshakes on the
//     rising and falling edges of `busy`.
//   - it streamed raw binary register bytes; it now emits printable
//     ASCII via ascii_converter, so the Pico can parse the frame and a
//     plain serial terminal can read it.
//   - it transmitted continuously; it now transmits only on a confirmed
//     crash, which is what the UART link is for.
//=====================================================================
module uart_accel_sender #(
    parameter integer CLK_HZ = 50_000_000,
    parameter integer BAUD   = 115200
)(
    input  wire               clk,
    input  wire               reset,       // synchronous, active high
    input  wire               alert_pulse, // 1-cycle strobe from crash_fsm

    input  wire signed [15:0] accel_x,
    input  wire signed [15:0] accel_y,
    input  wire signed [15:0] accel_z,

    output wire               tx,
    output reg                frame_busy
);

    localparam integer FRAME_LEN = 31;

    // ---- latched snapshot of the impact sample ----
    reg signed [15:0] lx, ly, lz;

    wire [7:0] xs, xt, xh, xe, xo;
    wire [7:0] ys, yt, yh, ye, yo;
    wire [7:0] zs, zt, zh, ze, zo;

    ascii_converter cx (.value(lx), .sign(xs), .thousands(xt),
                        .hundreds(xh), .tens(xe), .ones(xo));
    ascii_converter cy (.value(ly), .sign(ys), .thousands(yt),
                        .hundreds(yh), .tens(ye), .ones(yo));
    ascii_converter cz (.value(lz), .sign(zs), .thousands(zt),
                        .hundreds(zh), .tens(ze), .ones(zo));

    // ---- UART byte engine ----
    reg        send;
    reg  [7:0] data;
    wire       busy;

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk     (clk),
        .reset   (reset),
        .send    (send),
        .data_in (data),
        .tx      (tx),
        .busy    (busy)
    );

    // ---- frame sequencer ----
    localparam [1:0] S_IDLE = 2'd0,
                     S_LOAD = 2'd1,
                     S_ACK  = 2'd2,
                     S_WAIT = 2'd3;

    reg [1:0] state;
    reg [4:0] idx;

    always @(posedge clk) begin
        if (reset) begin
            state      <= S_IDLE;
            idx        <= 5'd0;
            send       <= 1'b0;
            data       <= 8'h00;
            frame_busy <= 1'b0;
            lx         <= 16'sd0;
            ly         <= 16'sd0;
            lz         <= 16'sd0;
        end
        else begin
            case (state)

            S_IDLE: begin
                send       <= 1'b0;
                frame_busy <= 1'b0;
                if (alert_pulse) begin
                    lx         <= accel_x;   // coherent snapshot
                    ly         <= accel_y;
                    lz         <= accel_z;
                    idx        <= 5'd0;
                    frame_busy <= 1'b1;
                    state      <= S_LOAD;
                end
            end

            S_LOAD: begin
                case (idx)
                    5'd0 : data <= "A";
                    5'd1 : data <= "L";
                    5'd2 : data <= "E";
                    5'd3 : data <= "R";
                    5'd4 : data <= "T";
                    5'd5 : data <= " ";
                    5'd6 : data <= "X";
                    5'd7 : data <= "=";
                    5'd8 : data <= xs;
                    5'd9 : data <= xt;
                    5'd10: data <= xh;
                    5'd11: data <= xe;
                    5'd12: data <= xo;
                    5'd13: data <= " ";
                    5'd14: data <= "Y";
                    5'd15: data <= "=";
                    5'd16: data <= ys;
                    5'd17: data <= yt;
                    5'd18: data <= yh;
                    5'd19: data <= ye;
                    5'd20: data <= yo;
                    5'd21: data <= " ";
                    5'd22: data <= "Z";
                    5'd23: data <= "=";
                    5'd24: data <= zs;
                    5'd25: data <= zt;
                    5'd26: data <= zh;
                    5'd27: data <= ze;
                    5'd28: data <= zo;
                    5'd29: data <= 8'h0D;   // CR
                    5'd30: data <= 8'h0A;   // LF
                    default: data <= 8'h00;
                endcase
                send  <= 1'b1;
                state <= S_ACK;
            end

            // hold the strobe for exactly one cycle, then wait for the
            // transmitter to actually pick the byte up
            S_ACK: begin
                send <= 1'b0;
                if (busy)
                    state <= S_WAIT;
            end

            S_WAIT: begin
                if (!busy) begin
                    if (idx == FRAME_LEN[4:0] - 1'b1) begin
                        frame_busy <= 1'b0;
                        state      <= S_IDLE;
                    end
                    else begin
                        idx   <= idx + 1'b1;
                        state <= S_LOAD;
                    end
                end
            end

            default: state <= S_IDLE;
            endcase
        end
    end

endmodule
