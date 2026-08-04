`timescale 1ns / 1ps
//=====================================================================
// crash_fsm
//---------------------------------------------------------------------
// 4-state impact-confirmation FSM implementing the persistence filter.
//
//   IDLE    : held until the SPI master reports sensor_ready
//   MONITOR : armed, waiting for the threshold comparator
//   IMPACT  : candidate impact, counting sustained cycles
//   CONFIRM : impact persisted for PERSIST_CYCLES -> alert
//
// A real collision loads the chassis for tens of milliseconds, while a
// pothole or a dropped board rings for well under one. Requiring the
// threshold to hold continuously for 20 ms rejects those transients.
//
//   20 ms x 50 MHz = 1_000_000 clock cycles
//
// Fixes vs. the original crash_fsm.v:
//   - VERIFY_TIME was 50 cycles = 1 us at 50 MHz, not the intended
//     20 ms. It is now PERSIST_CYCLES = 1_000_000 and is derived from
//     CLK_HZ / PERSIST_MS so it cannot drift out of sync again.
//   - IDLE previously fell through to MONITOR unconditionally on the
//     next clock, so the state was dead. It now gates on sensor_ready,
//     which prevents arming on garbage before the ADXL345 is configured.
//   - CONFIRM was a terminal lock with no exit but reset, contradicting
//     the testbench comment. It now returns to MONITOR once the impact
//     clears, so the FSM can detect a second event.
//   - counter was reg [31:0] for a value that needs 20 bits.
//   - async `posedge reset` replaced with a synchronous reset; the
//     original inferred an asynchronous load on a divided clock.
//=====================================================================
module crash_fsm #(
    parameter integer CLK_HZ     = 50_000_000,
    parameter integer PERSIST_MS = 20
)(
    input  wire       clk,
    input  wire       reset,           // synchronous, active high
    input  wire       sensor_ready,
    input  wire       impact,          // from g_force_compare

    output reg        crash_confirmed, // level: high while confirmed
    output reg        alert_pulse,     // 1-cycle strobe on entry to CONFIRM
    output reg [1:0]  state
);

    localparam [1:0] IDLE    = 2'b00,
                     MONITOR = 2'b01,
                     IMPACT  = 2'b10,
                     CONFIRM = 2'b11;

    localparam integer PERSIST_CYCLES = (CLK_HZ / 1000) * PERSIST_MS; // 1_000_000
    localparam integer CNT_W          = $clog2(PERSIST_CYCLES);       // 20

    reg [CNT_W-1:0] counter;

    always @(posedge clk) begin
        alert_pulse <= 1'b0;

        if (reset) begin
            state           <= IDLE;
            crash_confirmed <= 1'b0;
            counter         <= {CNT_W{1'b0}};
        end
        else begin
            case (state)

            // ------------------------- IDLE -------------------------
            IDLE: begin
                crash_confirmed <= 1'b0;
                counter         <= {CNT_W{1'b0}};
                if (sensor_ready)
                    state <= MONITOR;
            end

            // ------------------------ MONITOR -----------------------
            MONITOR: begin
                crash_confirmed <= 1'b0;
                counter         <= {CNT_W{1'b0}};
                if (impact)
                    state <= IMPACT;
            end

            // ------------------------ IMPACT ------------------------
            IMPACT: begin
                if (impact) begin
                    if (counter == PERSIST_CYCLES[CNT_W-1:0] - 1'b1) begin
                        state           <= CONFIRM;
                        crash_confirmed <= 1'b1;
                        alert_pulse     <= 1'b1;   // fires the UART frame
                    end
                    else begin
                        counter <= counter + 1'b1;
                    end
                end
                else begin
                    // transient -> discard and re-arm
                    counter <= {CNT_W{1'b0}};
                    state   <= MONITOR;
                end
            end

            // ------------------------ CONFIRM -----------------------
            CONFIRM: begin
                crash_confirmed <= 1'b1;
                if (!impact) begin
                    counter <= {CNT_W{1'b0}};
                    state   <= MONITOR;
                end
            end

            default: state <= IDLE;
            endcase
        end
    end

endmodule
